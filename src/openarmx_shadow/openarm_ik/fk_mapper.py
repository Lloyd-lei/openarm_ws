"""
FK retargeter — SMPL-X axis-angle to robot motor mapping.

For each joint group, applies a coordinate rotation R to convert
SMPL's local frame axis-angle into the robot's joint frame,
then each component maps 1:1 to a motor.

    motor_angles = R @ (smpl_axis_angle - smpl_rest_pose)

The rest pose offset ensures that SMPL's natural standing pose
(arms down) maps to robot's zero pose (also arms down).
"""

import numpy as np
import mujoco

from . import config as cfg
from .retargeter import SafetyFilter


class FKRetargeter:

    def __init__(self, robot: str = None, safety_enabled: bool = True, verbose: bool = True):
        self.robot = robot or cfg.DEFAULT_ROBOT
        self.verbose = verbose

        model = mujoco.MjModel.from_xml_path(cfg.get_robot_xml(self.robot))
        self.nq = model.nq
        self.jnt_lower = model.jnt_range[:, 0].copy()
        self.jnt_upper = model.jnt_range[:, 1].copy()

        self.mapping = cfg.get_fk_mapping(self.robot)
        self.rest_pose = cfg.SMPL_REST_POSE
        self.safety_filter = SafetyFilter(self.nq) if safety_enabled else None

    def retarget_frame(self, pose_body_frame: np.ndarray) -> np.ndarray:
        qpos = np.zeros(self.nq)
        for name, group in self.mapping.items():
            aa = pose_body_frame[group["smpl_slice"]]
            # Subtract rest pose offset so that SMPL rest -> Robot zero
            aa_offset = aa - self.rest_pose.get(name, np.zeros(3))
            qpos[group["qpos_slice"]] = group["R"] @ aa_offset
        qpos = np.clip(qpos, self.jnt_lower, self.jnt_upper)
        if self.safety_filter is not None:
            qpos = self.safety_filter.filter(qpos)
        return qpos

    def retarget_sequence(self, pose_body: np.ndarray) -> np.ndarray:
        self.reset()
        T = pose_body.shape[0]
        qpos_arr = np.zeros((T, self.nq))
        for i in range(T):
            qpos_arr[i] = self.retarget_frame(pose_body[i])
        if self.verbose:
            print(f"[FK] Retargeted {T} frames -> ({T}, {self.nq})")
        return qpos_arr

    def reset(self):
        if self.safety_filter is not None:
            self.safety_filter.reset()
