"""
Bridge between openarm_ik (MuJoCo 18-DOF) and ROS2 (2 x 8-DOF controllers).

Handles:
  - MuJoCo qpos[18] -> left[8] + right[8] for forward_position_controller
  - Real-time single-frame IK via OpenArmRetargeter.retarget_frame()
  - Batch playback of pre-computed pkl trajectories
  - JointState message construction for RViz

The openarm_ik dependency is lazily imported so that motion_player_node
(which only uses load/map functions) works without mujoco installed.
"""

import sys
from pathlib import Path
import numpy as np
import pickle

from . import config as cfg


# MuJoCo qpos index layout (18 DOF total):
#   [0:7]   left arm joints 1-7
#   [7]     left finger
#   [8]     left finger mimic (skip for ROS2)
#   [9:16]  right arm joints 1-7
#   [16]    right finger
#   [17]    right finger mimic (skip for ROS2)

_LEFT_ARM_SLICE = slice(0, 7)
_LEFT_FINGER_IDX = 7
_RIGHT_ARM_SLICE = slice(9, 16)
_RIGHT_FINGER_IDX = 16


def mujoco_to_ros2(dof_pos: np.ndarray) -> tuple[list[float], list[float]]:
    """
    Convert MuJoCo 18-DOF qpos to two 8-DOF ROS2 command arrays.

    Returns (left_8dof, right_8dof) matching forward_position_controller joint order.
    """
    left = [float(v) for v in dof_pos[_LEFT_ARM_SLICE]] + [float(dof_pos[_LEFT_FINGER_IDX])]
    right = [float(v) for v in dof_pos[_RIGHT_ARM_SLICE]] + [float(dof_pos[_RIGHT_FINGER_IDX])]
    return left, right


def ros2_to_mujoco(left_8: list[float], right_8: list[float]) -> np.ndarray:
    """
    Convert two 8-DOF ROS2 arrays back to MuJoCo 18-DOF qpos.
    """
    qpos = np.zeros(18, dtype=np.float64)
    qpos[_LEFT_ARM_SLICE] = left_8[:7]
    qpos[_LEFT_FINGER_IDX] = left_8[7] if len(left_8) > 7 else 0.0
    qpos[8] = qpos[_LEFT_FINGER_IDX]  # mimic
    qpos[_RIGHT_ARM_SLICE] = right_8[:7]
    qpos[_RIGHT_FINGER_IDX] = right_8[7] if len(right_8) > 7 else 0.0
    qpos[17] = qpos[_RIGHT_FINGER_IDX]  # mimic
    return qpos


def load_motion_pkl(path: str) -> tuple[np.ndarray, int]:
    """
    Load a pre-retargeted motion pkl file.

    Returns
    -------
    dof_pos : (T, 18) array of joint angles
    fps : int
    """
    with open(path, "rb") as f:
        data = pickle.load(f)
    return np.array(data["dof_pos"]), int(data["fps"])


def build_joint_state_arrays(dof_pos: np.ndarray) -> tuple[list[str], list[float]]:
    """
    Build (names, positions) for a sensor_msgs/JointState message.

    Maps the 18-DOF MuJoCo qpos to the 16 named joints
    (skipping mimic joints at indices 8 and 17).
    """
    names = cfg.ALL_JOINT_NAMES
    left, right = mujoco_to_ros2(dof_pos)
    positions = left + right
    return names, positions


# ── Lazy-loaded IK (requires mujoco + openarm_ik) ────────────────────

def _ensure_openarm_ik():
    """Ensure openarm_ik is importable (colcon install, bundled sibling, or Gen2Humanoid)."""
    try:
        import openarm_ik  # noqa: F401
        return
    except ImportError:
        pass
    here = Path(__file__).resolve().parent
    bundled_parent = here.parent
    if (bundled_parent / "openarm_ik" / "__init__.py").is_file():
        root = str(bundled_parent)
        if root not in sys.path:
            sys.path.insert(0, root)
        return
    p = here
    for _ in range(12):
        if (p / "openarm_ik" / "__init__.py").is_file():
            if str(p) not in sys.path:
                sys.path.insert(0, str(p))
            return
        p = p.parent
    raise RuntimeError(
        "Cannot import openarm_ik. Rebuild openarmx_shadow (bundled openarm_ik/) "
        "or add Gen2Humanoid root to PYTHONPATH."
    )


class IKBridge:
    """
    Wraps OpenArmRetargeter for real-time ROS2 use.

    Provides:
      - retarget_frame(keypoints) -> (left_8dof, right_8dof)
      - reset() to return to home pose

    Requires mujoco and openarm_ik (only imported when IKBridge is instantiated).
    """

    def __init__(self, smoothing: float = cfg.IK_REALTIME_SMOOTHING, verbose: bool = True):
        _ensure_openarm_ik()
        from openarm_ik import OpenArmRetargeter

        self.retargeter = OpenArmRetargeter(
            robot="openarmx",
            safety_enabled=True,
            smoothing=smoothing,
            verbose=verbose,
        )
        self._initialized = False

    def retarget_frame(self, keypoints: dict) -> tuple[list[float], list[float]]:
        """
        Solve IK for one SMPL-X keypoint frame.

        Parameters
        ----------
        keypoints : dict
            {joint_name: np.array([x, y, z])} in SMPL Y-up frame.
            Required: left_shoulder, right_shoulder, left_wrist, right_wrist.
            Optional: left_elbow, right_elbow.

        Returns
        -------
        (left_8dof, right_8dof) : tuple of float lists
        """
        if not self._initialized:
            self.retargeter.reset()
            self._initialized = True

        qpos = self.retargeter.retarget_frame(keypoints)
        return mujoco_to_ros2(qpos)

    def reset(self):
        """Reset IK state (call before starting a new teleop session)."""
        self.retargeter.reset()
        self._initialized = False

    @property
    def home_left(self) -> list[float]:
        return list(cfg.HOME_POSE_LEFT) + [0.0]

    @property
    def home_right(self) -> list[float]:
        return list(cfg.HOME_POSE_RIGHT) + [0.0]
