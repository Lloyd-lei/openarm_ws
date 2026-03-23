"""
Offline motion playback node: load a retargeted .pkl -> publish at correct FPS.

Publishes to both forward_position_controller topics and /joint_states (for RViz).

Usage:
  ros2 run openarmx_shadow motion_player_node --ros-args \
    -p motion_file:=/path/to/openarmx_motion.pkl \
    -p loop:=true \
    -p speed:=1.0
"""

import time
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from . import config as cfg
from .ik_bridge import load_motion_pkl, mujoco_to_ros2, build_joint_state_arrays


class MotionPlayerNode(Node):
    """Play back a pre-retargeted motion .pkl file."""

    def __init__(self):
        super().__init__("motion_player")

        self.declare_parameter("motion_file", "")
        self.declare_parameter("loop", True)
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("publish_controller_cmds", True)
        self.declare_parameter("start_delay", 2.0)

        motion_file = self.get_parameter("motion_file").value
        if not motion_file:
            self.get_logger().error("No motion_file specified! Use: -p motion_file:=/path/to/file.pkl")
            return

        self._loop = self.get_parameter("loop").value
        self._speed = self.get_parameter("speed").value
        self._publish_ctrl = self.get_parameter("publish_controller_cmds").value
        self._start_delay = self.get_parameter("start_delay").value

        # Load motion data
        self.get_logger().info(f"Loading motion: {motion_file}")
        self._dof_pos, self._fps = load_motion_pkl(motion_file)
        self._n_frames = self._dof_pos.shape[0]
        self._frame_idx = 0
        self._started = False
        self._start_time = time.time()

        effective_fps = self._fps * self._speed
        self.get_logger().info(
            f"  {self._n_frames} frames @ {self._fps} FPS "
            f"(speed={self._speed}x -> {effective_fps:.1f} FPS), "
            f"loop={self._loop}")

        # Publishers
        if self._publish_ctrl:
            self._pub_left = self.create_publisher(
                Float64MultiArray, cfg.TOPIC_LEFT_CMD, 10)
            self._pub_right = self.create_publisher(
                Float64MultiArray, cfg.TOPIC_RIGHT_CMD, 10)

        self._pub_js = self.create_publisher(JointState, cfg.TOPIC_JOINT_STATES, 10)

        # Timer at effective FPS
        period = 1.0 / effective_fps
        self.create_timer(period, self._tick)

        self.get_logger().info(
            f"  Waiting {self._start_delay}s for robot_state_publisher...")

    def _tick(self):
        if not self._started:
            if (time.time() - self._start_time) < self._start_delay:
                return
            self._started = True
            self.get_logger().info("Playback started!")

        if self._frame_idx >= self._n_frames:
            if self._loop:
                self._frame_idx = 0
                self.get_logger().info("Looping...")
            else:
                return

        dof = self._dof_pos[self._frame_idx]
        left_cmd, right_cmd = mujoco_to_ros2(dof)

        # Publish controller commands
        if self._publish_ctrl:
            self._pub_left.publish(Float64MultiArray(data=left_cmd))
            self._pub_right.publish(Float64MultiArray(data=right_cmd))

        # Publish joint states (for RViz)
        names, positions = build_joint_state_arrays(dof)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = names
        js.position = positions
        self._pub_js.publish(js)

        self._frame_idx += 1


def main(args=None):
    rclpy.init(args=args)
    node = MotionPlayerNode()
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
