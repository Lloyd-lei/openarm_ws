"""
Robot-specific constants and tunable IK parameters.

See docs/TECHNICAL.md for derivation details.

Supports both OpenArm (original) and OpenArmX (v10 hardware upgrade).
Default: OpenArmX with optimized parameters.
"""

import numpy as np
from pathlib import Path

# ─── paths ────────────────────────────────────────────────────────────
# This copy lives under openarmx_shadow for on-robot deploy (OpenArmX + assets
# bundled). GMR / legacy OpenArm XML are optional if third_party/GMR exists
# upward in the filesystem (e.g. full Gen2Humanoid checkout).

PACKAGE_ROOT = Path(__file__).resolve().parent
ASSETS_DIR = PACKAGE_ROOT / "assets"
OPENARMX_XML = str(ASSETS_DIR / "openarmx_bimanual.xml")


def _find_gmr_dir() -> Path | None:
    p = PACKAGE_ROOT
    for _ in range(14):
        cand = p / "third_party" / "GMR"
        if cand.is_dir():
            return cand
        p = p.parent
    return None


GMR_DIR = _find_gmr_dir()
OPENARM_XML = (
    str(GMR_DIR / "assets" / "openarm" / "openarm_bimanual.xml")
    if GMR_DIR
    else ""
)
BODY_MODEL_DIR = (
    str(GMR_DIR / "assets" / "body_models") if GMR_DIR else ""
)


def _project_root_for_outputs() -> Path:
    """Prefer Gen2Humanoid root (smpl_data / GMR); else CWD for CLI outputs."""
    p = PACKAGE_ROOT
    for _ in range(14):
        if (p / "smpl_data_2_eric").is_dir() or (p / "third_party" / "GMR").is_dir():
            return p
        p = p.parent
    return Path.cwd()


PROJECT_ROOT = _project_root_for_outputs()

# Default robot model
DEFAULT_ROBOT = "openarmx"


# ═══════════════════════════════════════════════════════════════════════
# Robot-specific configurations
# ═══════════════════════════════════════════════════════════════════════

ROBOT_CONFIGS = {
    "openarm": {
        "xml": OPENARM_XML,
        "arm_scale": 1.10,
        "prefix": "openarm",
        # OpenArm: shoulder_width=0.186m, arm_length=0.440m
    },
    "openarmx": {
        "xml": OPENARMX_XML,
        "arm_scale": 1.20,
        "prefix": "openarmx",
        # OpenArmX: shoulder_width=0.178m, arm_length=0.578m (max extension)
        # ARM_SCALE=1.20 optimized for:
        #   - Average wrist error: 12.5cm
        #   - Initial J4 (elbow): ~6° left, ~3° right
        #   - Clapping minimum distance: 11.8cm
    },
}


def get_robot_xml(robot: str = None) -> str:
    """Get the MuJoCo XML path for the specified robot."""
    robot = robot or DEFAULT_ROBOT
    if robot not in ROBOT_CONFIGS:
        raise ValueError(f"Unknown robot: {robot}. Use 'openarm' or 'openarmx'.")
    xml_path = ROBOT_CONFIGS[robot]["xml"]
    if not xml_path:
        raise RuntimeError(
            f"Robot '{robot}' XML is not available without third_party/GMR "
            "(e.g. full Gen2Humanoid). Use robot='openarmx' for bundled deployment."
        )
    p = Path(xml_path)
    if not p.is_file():
        raise FileNotFoundError(
            f"Robot XML missing: {xml_path}. For 'openarm', install GMR under an ancestor path."
        )
    return xml_path


def get_arm_scale(robot: str = None) -> float:
    """Get the optimal ARM_SCALE for the specified robot."""
    robot = robot or DEFAULT_ROBOT
    return ROBOT_CONFIGS.get(robot, {}).get("arm_scale", 1.10)


def get_ik_targets(robot: str = None) -> dict:
    """Get IK target mapping for the specified robot."""
    robot = robot or DEFAULT_ROBOT
    prefix = ROBOT_CONFIGS.get(robot, {}).get("prefix", "openarmx")
    return {
        "left_wrist":  (f"{prefix}_left_link7",  100.0),
        "left_elbow":  (f"{prefix}_left_link4",   20.0),
        "right_wrist": (f"{prefix}_right_link7", 100.0),
        "right_elbow": (f"{prefix}_right_link4",  20.0),
    }


def get_shoulder_bodies(robot: str = None) -> tuple:
    """Get shoulder body names for the specified robot."""
    robot = robot or DEFAULT_ROBOT
    prefix = ROBOT_CONFIGS.get(robot, {}).get("prefix", "openarmx")
    return f"{prefix}_left_link1", f"{prefix}_right_link1"


# ─── SMPL body shape override ────────────────────────────────────────
# Reshapes SMPL-X to narrow shoulders and short arms.
# This allows ARM_SCALE to stretch targets to robot's reachable space.
#
# Default SMPL-X: shoulder_width=0.316m, arm_length=0.510m
# With these betas: shoulder_width=0.187m, arm_length=0.445m
#
# Works well for both OpenArm and OpenArmX.

OPENARM_BETAS = np.array(
    [-2.6, -3.7, 0, 0, 0, 0, 0, 0, 0, 0], dtype=np.float32
)

# ─── arm scaling (legacy, use get_arm_scale() instead) ───────────────
# For OpenArmX: 1.20 is optimal
# For OpenArm: 1.10 is optimal

DEFAULT_ARM_SCALE = 1.20  # Default for OpenArmX

# ─── IK target mapping (legacy, use get_ik_targets() instead) ───────

IK_TARGETS = {
    "left_wrist":  ("openarmx_left_link7",  100.0),
    "left_elbow":  ("openarmx_left_link4",   20.0),
    "right_wrist": ("openarmx_right_link7", 100.0),
    "right_elbow": ("openarmx_right_link4",  20.0),
}

# ─── joint regularization ───────────────────────────────────────────
# (qpos_index, neutral_value, weight)
# Soft constraints pulling rotation joints toward neutral.
# Prevents unnatural upper-arm and forearm twisting.

JOINT_REGULARIZATION = [
    (2,  0.0, 1.5),    # left  J3 — upper arm rotation
    (11, 0.0, 1.5),    # right J3 — upper arm rotation
    (4,  0.0, 1.0),    # left  J5 — forearm rotation
    (13, 0.0, 1.0),    # right J5 — forearm rotation
]

# ─── IK solver parameters ───────────────────────────────────────────

IK_STEP_SIZE = 0.05        # gradient step multiplier (alpha)
IK_DAMPING = 0.01          # damped least-squares regularization
IK_MAX_DQ = 0.15           # per-iteration joint angle clamp (rad)
IK_MAX_ITER = 600          # warm-start iterations
IK_MAX_ITER_MULTISTART = 800
IK_CONVERGENCE = 1e-6      # weighted squared error threshold
IK_MULTISTART_THRESHOLD = 0.06  # wrist error (m) that triggers multi-start

# ─── IK continuity regularization (prevents solution jumps) ─────────
# Weight for penalizing deviation from previous frame's solution.
# Higher = smoother but may sacrifice accuracy for fast motions.
IK_CONTINUITY_WEIGHT = 2.0

# ─── hardware safety limits ─────────────────────────────────────────
# These are HARD limits applied after IK, cannot be violated.

# Maximum joint velocity per frame (rad/frame)
# At 30Hz: 0.35 rad/frame ≈ 600°/s max joint speed
MAX_JOINT_VELOCITY = 0.35

# Maximum joint acceleration (rad/frame²)
# Limits jerk to protect gearboxes
MAX_JOINT_ACCELERATION = 0.15

# Output smoothing factor (exponential moving average)
# 0.0 = no smoothing (instant), 1.0 = full smoothing (frozen)
# 0.2-0.3 is good for teleoperation
OUTPUT_SMOOTHING = 0.0  # disabled by default for offline, enable for realtime

# ─── workspace safety ───────────────────────────────────────────────
# Maximum reach from shoulder (meters), with safety margin
MAX_REACH_OPENARM = 0.42   # OpenArm: 0.44m * 0.95
MAX_REACH_OPENARMX = 0.55  # OpenArmX: 0.578m * 0.95

# ─── multi-start seed configurations ────────────────────────────────
# (J1_left, J2_left, J4_left) — right arm is mirrored automatically.

SEED_CONFIGS = [
    ( 1.05, -3.3,  1.6),   # arms forward, elbow bent
    ( 0.0,   0.0,  0.0),   # default / arms outward
    ( 1.05, -3.3,  0.0),   # arms forward, straight
    (-1.0,  -1.5,  1.2),   # arms down-ish
    ( 0.5,  -2.0,  2.0),   # arms forward, elbow more bent
]

# ─── robot shoulder body names (legacy, use get_shoulder_bodies()) ───

LEFT_SHOULDER_BODY = "openarm_left_link1"
RIGHT_SHOULDER_BODY = "openarm_right_link1"


# ═══════════════════════════════════════════════════════════════════════
# FK (direct joint mapping) configuration
# ═══════════════════════════════════════════════════════════════════════

SMPL_LEFT_SHOULDER = slice(45, 48)
SMPL_RIGHT_SHOULDER = slice(48, 51)
SMPL_LEFT_ELBOW = slice(51, 54)
SMPL_RIGHT_ELBOW = slice(54, 57)
SMPL_LEFT_WRIST = slice(57, 60)
SMPL_RIGHT_WRIST = slice(60, 63)

# SMPL rest pose (natural standing, arms down)
# In SMPL, pose_body=0 is T-pose (arms horizontal).
# To get arms-down, shoulder joints need rotation.
# Using clapping_hands frame 0 as reference (typical standing pose).
# This offset is subtracted before FK mapping so that:
#   SMPL rest pose -> Robot zero pose (both = arms down)
SMPL_REST_POSE = {
    "left_shoulder": np.array([0.208, -0.053, -0.905]),
    "right_shoulder": np.array([0.323, 0.149, 0.893]),
    "left_elbow": np.array([0.141, -0.296, 0.003]),
    "right_elbow": np.array([0.062, 0.219, 0.020]),
    "left_wrist": np.array([0.0, 0.0, 0.0]),
    "right_wrist": np.array([0.0, 0.0, 0.0]),
}

FK_MAPPING_OPENARMX = {
    "left_shoulder": {
        "smpl_slice": SMPL_LEFT_SHOULDER,
        "qpos_slice": slice(0, 3),
        "R": np.array([
            [+0.7196, +1.1720, -0.2747],
            [-0.0373, +0.0772, -0.1132],
            [-0.3886, -1.0271, +0.1787],
        ]),
    },
    "left_elbow": {
        "smpl_slice": SMPL_LEFT_ELBOW,
        "qpos_slice": slice(3, 5),
        "R": np.array([
            [+0.0696, -0.7048, +0.8311],
            [-0.0002, +0.0002, +0.0001],
        ]),
    },
    "left_wrist": {
        "smpl_slice": SMPL_LEFT_WRIST,
        "qpos_slice": slice(5, 7),
        "R": np.zeros((2, 3)),
    },
    "right_shoulder": {
        "smpl_slice": SMPL_RIGHT_SHOULDER,
        "qpos_slice": slice(9, 12),
        "R": np.array([
            [-0.3381, +0.9790, -0.1723],
            [+0.0895, -0.0608, -0.0512],
            [+0.0559, -0.8662, +0.5572],
        ]),
    },
    "right_elbow": {
        "smpl_slice": SMPL_RIGHT_ELBOW,
        "qpos_slice": slice(12, 14),
        "R": np.array([
            [-0.4873, +0.6195, -0.7537],
            [-0.0026, +0.0001, +0.0001],
        ]),
    },
    "right_wrist": {
        "smpl_slice": SMPL_RIGHT_WRIST,
        "qpos_slice": slice(14, 16),
        "R": np.zeros((2, 3)),
    },
}


def get_fk_mapping(robot: str = None) -> dict:
    robot = robot or DEFAULT_ROBOT
    if robot == "openarmx":
        return FK_MAPPING_OPENARMX
    raise ValueError(f"FK mapping not configured for robot '{robot}'.")
