"""
Real-time teleoperation node: Quest 3 SMPL-X -> openarm_ik -> ROS2 joint commands.

Data flow:
  Quest 3 (SMPL-X body via rosbridge)
    -> /quest3/smplx_body (String, JSON)
    -> extract keypoints {left_shoulder, right_shoulder, left_wrist, right_wrist, ...}
    -> IKBridge.retarget_frame(keypoints)
    -> /left_forward_position_controller/commands  (Float64MultiArray, 8 DOF)
    -> /right_forward_position_controller/commands (Float64MultiArray, 8 DOF)
    -> /joint_states (JointState, for RViz)

Clutch (dead-man switch):
  /quest3/clutch (Bool) controls enable/disable.
  Gain ramps from 0->1 on engage, returns to home on release.

Gripper:
  /quest3/left_gripper, /quest3/right_gripper (Float32) -> finger joint
"""

import json
import time
import threading

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Float64MultiArray, Bool, String, Float32
from sensor_msgs.msg import JointState

from . import config as cfg
from .tracker import ArmTracker
from .ik_bridge import IKBridge


def _parse_smplx_keypoints(json_str: str) -> dict | None:
    """
    Parse a JSON SMPL-X body message into keypoint dict.

    Expected JSON format:
    {
        "left_shoulder": [x, y, z],
        "right_shoulder": [x, y, z],
        "left_wrist": [x, y, z],
        "right_wrist": [x, y, z],
        "left_elbow": [x, y, z],    // optional
        "right_elbow": [x, y, z],   // optional
    }

    Input coordinates are in Quest/OpenGL frame (X=right, Y=up, Z=backward).
    Output coordinates are in SMPL Y-up frame (X=right, Y=up, Z=forward).
    Conversion: negate Z axis.
    """
    try:
        data = json.loads(json_str)
    except (json.JSONDecodeError, TypeError):
        return None

    required = ["left_shoulder", "right_shoulder", "left_wrist", "right_wrist"]
    if not all(k in data for k in required):
        return None

    keypoints = {}
    for name in required + ["left_elbow", "right_elbow"]:
        if name in data:
            pos = np.array(data[name], dtype=np.float64)
            pos[2] = -pos[2]  # Quest Z-backward -> SMPL Z-forward
            keypoints[name] = pos

    return keypoints


class TeleopNode(Node):
    """Real-time Quest 3 SMPL-X teleoperation node."""

    def __init__(self):
        super().__init__("openarmx_teleop")

        self.declare_parameter("publish_joint_states", True)

        self.tracker = ArmTracker()

        # IK bridge (loaded in background)
        self._ik: IKBridge | None = None
        self._ik_ready = False
        self._ik_lock = threading.Lock()

        # QoS for Quest 3 topics (via rosbridge)
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions
        self.create_subscription(
            String, cfg.TOPIC_SMPLX_BODY,
            self._on_smplx_body, sub_qos)
        self.create_subscription(
            Bool, cfg.TOPIC_CLUTCH,
            self._on_clutch, sub_qos)
        self.create_subscription(
            Float32, cfg.TOPIC_LEFT_GRIPPER,
            self._on_left_gripper, sub_qos)
        self.create_subscription(
            Float32, cfg.TOPIC_RIGHT_GRIPPER,
            self._on_right_gripper, sub_qos)

        # Publishers
        self._pub_left = self.create_publisher(
            Float64MultiArray, cfg.TOPIC_LEFT_CMD, 10)
        self._pub_right = self.create_publisher(
            Float64MultiArray, cfg.TOPIC_RIGHT_CMD, 10)

        self._publish_js = self.get_parameter("publish_joint_states").value
        if self._publish_js:
            self._pub_js = self.create_publisher(JointState, cfg.TOPIC_JOINT_STATES, 10)

        # State
        self._latest_keypoints: dict | None = None
        self._left_pinch: float = 0.0
        self._right_pinch: float = 0.0

        # Last published values (for smoothing and return-to-home)
        self._last_left: list[float] | None = None
        self._last_right: list[float] | None = None
        self._last_left_gripper: float = 0.0
        self._last_right_gripper: float = 0.0

        # Background IK load
        threading.Thread(target=self._load_ik, daemon=True).start()

        # Control loop timer
        self.create_timer(1.0 / cfg.CONTROL_HZ, self._loop)

        self.get_logger().info(
            f"Teleop node started @ {cfg.CONTROL_HZ}Hz, loading IK...")

    # ── Callbacks ─────────────────────────────────────────────────────

    def _on_smplx_body(self, msg: String):
        kp = _parse_smplx_keypoints(msg.data)
        if kp is not None:
            self._latest_keypoints = kp
            self.tracker.on_data(time.time())

    def _on_clutch(self, msg: Bool):
        log_msg = self.tracker.on_clutch(msg.data, time.time())
        if log_msg:
            self.get_logger().info(log_msg)

    def _on_left_gripper(self, msg: Float32):
        self._left_pinch = max(0.0, min(1.0, msg.data))

    def _on_right_gripper(self, msg: Float32):
        self._right_pinch = max(0.0, min(1.0, msg.data))

    # ── IK loading ────────────────────────────────────────────────────

    def _load_ik(self):
        try:
            ik = IKBridge(smoothing=cfg.IK_REALTIME_SMOOTHING, verbose=True)
            with self._ik_lock:
                self._ik = ik
                self._ik_ready = True
            self._last_left = list(ik.home_left)
            self._last_right = list(ik.home_right)
            self.get_logger().info("IK ready. Waiting for Quest 3 data...")
        except Exception as e:
            self.get_logger().error(f"IK load failed: {e}")
            import traceback
            traceback.print_exc()

    # ── Control loop ──────────────────────────────────────────────────

    def _loop(self):
        if not self._ik_ready:
            return

        now = time.time()
        self.tracker.tick(now)

        with self._ik_lock:
            if self.tracker.should_control() and self._latest_keypoints is not None:
                self._do_teleop()
            elif self.tracker.should_return_home():
                self._do_return_home()
            else:
                self._do_hold()

    def _do_teleop(self):
        """Active teleoperation: run IK and publish."""
        left_cmd, right_cmd = self._ik.retarget_frame(self._latest_keypoints)

        # Apply gain ramp (blend between last position and IK result)
        g = self.tracker.gain
        if g < 1.0 and self._last_left is not None:
            left_cmd = [
                (1.0 - g) * last + g * ik
                for last, ik in zip(self._last_left, left_cmd)
            ]
            right_cmd = [
                (1.0 - g) * last + g * ik
                for last, ik in zip(self._last_right, right_cmd)
            ]

        # Gripper
        left_grip = cfg.GRIPPER_MAX_M * (1.0 - self._left_pinch)
        right_grip = cfg.GRIPPER_MAX_M * (1.0 - self._right_pinch)
        left_cmd[7] = self.tracker.smooth_gripper(left_grip, self._last_left_gripper)
        right_cmd[7] = self.tracker.smooth_gripper(right_grip, self._last_right_gripper)

        self._publish_commands(left_cmd, right_cmd)

    def _do_return_home(self):
        """Smoothly return to home pose."""
        cur_left = self._last_left or list(self._ik.home_left)
        cur_right = self._last_right or list(self._ik.home_right)

        new_left, new_right = self.tracker.step_towards_home(
            cur_left, cur_right,
            list(self._ik.home_left),
            list(self._ik.home_right),
        )

        self._publish_commands(new_left, new_right)

        if self.tracker.at_home:
            self._ik.reset()

    def _do_hold(self):
        """Hold current position (idle or timeout)."""
        left = self._last_left or list(self._ik.home_left)
        right = self._last_right or list(self._ik.home_right)
        self._publish_commands(left, right)

    # ── Publishing ────────────────────────────────────────────────────

    def _publish_commands(self, left: list[float], right: list[float]):
        self._pub_left.publish(Float64MultiArray(data=left))
        self._pub_right.publish(Float64MultiArray(data=right))

        self._last_left = list(left)
        self._last_right = list(right)
        self._last_left_gripper = left[7] if len(left) > 7 else 0.0
        self._last_right_gripper = right[7] if len(right) > 7 else 0.0

        if self._publish_js:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = cfg.ALL_JOINT_NAMES
            js.position = [float(v) for v in left + right]
            self._pub_js.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
