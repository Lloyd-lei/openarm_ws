"""
Consolidated configuration for openarmx_shadow.

IK parameters are inherited from openarm_ik.config.
This file only adds ROS2-specific parameters.
"""

# ── Control loop ──────────────────────────────────────────────────────

CONTROL_HZ = 30  # Teleop control rate (Hz), matches IK safety filter tuning

# ── ROS2 Topics ───────────────────────────────────────────────────────

TOPIC_LEFT_CMD = "/left_forward_position_controller/commands"
TOPIC_RIGHT_CMD = "/right_forward_position_controller/commands"
TOPIC_JOINT_STATES = "/joint_states"

TOPIC_SMPLX_BODY = "/quest3/smplx_body"
TOPIC_CLUTCH = "/quest3/clutch"
TOPIC_LEFT_GRIPPER = "/quest3/left_gripper"
TOPIC_RIGHT_GRIPPER = "/quest3/right_gripper"

# ── Clutch mechanism ──────────────────────────────────────────────────

CLUTCH_BYPASS = False  # True = no clutch needed (debug only!)
GAIN_RAMP_ENABLED = True
GAIN_RAMP_DURATION = 0.5  # seconds for gain to ramp 0 -> 1

# ── Safety ────────────────────────────────────────────────────────────

DATA_TIMEOUT_SEC = 0.5  # Freeze if no SMPL-X data for this long

# ── Return to home ────────────────────────────────────────────────────

RETURN_TO_HOME_ENABLED = True
RETURN_TO_HOME_SPEED = 0.02  # rad/frame, per joint
RETURN_TO_HOME_THRESHOLD = 0.01  # rad, considered "at home"

# ── Home pose (joint angles when idle / clutch OFF) ───────────────────
# 7 arm joints per side. Arms forward at ~90deg.

HOME_POSE_LEFT = [-1.5708, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
HOME_POSE_RIGHT = [1.5708, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# ── Gripper ───────────────────────────────────────────────────────────

GRIPPER_MAX_M = 0.05  # Full open travel (meters)
GRIPPER_SMOOTH_ALPHA = 0.2  # EMA smoothing for gripper

# ── Joint name mapping (MuJoCo -> ROS2) ──────────────────────────────

LEFT_JOINT_NAMES = [
    "openarmx_left_joint1",
    "openarmx_left_joint2",
    "openarmx_left_joint3",
    "openarmx_left_joint4",
    "openarmx_left_joint5",
    "openarmx_left_joint6",
    "openarmx_left_joint7",
    "openarmx_left_finger_joint1",
]

RIGHT_JOINT_NAMES = [
    "openarmx_right_joint1",
    "openarmx_right_joint2",
    "openarmx_right_joint3",
    "openarmx_right_joint4",
    "openarmx_right_joint5",
    "openarmx_right_joint6",
    "openarmx_right_joint7",
    "openarmx_right_finger_joint1",
]

ALL_JOINT_NAMES = LEFT_JOINT_NAMES + RIGHT_JOINT_NAMES

# ── IK realtime smoothing ────────────────────────────────────────────
# Override openarm_ik's default (0.0) for real-time teleoperation.

IK_REALTIME_SMOOTHING = 0.25
