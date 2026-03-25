"""
OpenArmRetargeter — the main interface between SMPL motions and OpenArm joints.

Typical usage
-------------
Offline (batch):
    retargeter = OpenArmRetargeter()
    qpos_seq = retargeter.retarget_sequence(smplx_frames)

Real-time (single frame from Meta Quest):
    retargeter = OpenArmRetargeter()
    qpos = retargeter.retarget_frame(smpl_keypoints)

Supports both OpenArm and OpenArmX robots:
    retargeter = OpenArmRetargeter(robot="openarmx")

Safety features:
    - IK continuity regularization (prevents solution jumps)
    - Velocity limiting (protects motors)
    - Acceleration limiting (protects gearboxes)
    - Output smoothing (optional, for real-time)
    - Workspace validation (prevents unreachable targets)
"""

import numpy as np
import mujoco

from . import config as cfg
from .coords import shoulder_local_targets
from .solver import JacobianIKSolver


class SafetyFilter:
    """
    Post-IK safety filter: velocity/acceleration limiting and smoothing.
    
    This is the LAST line of defense before commands go to hardware.
    All limits here are HARD limits that cannot be violated.
    """
    
    def __init__(
        self,
        nq: int,
        max_velocity: float = cfg.MAX_JOINT_VELOCITY,
        max_acceleration: float = cfg.MAX_JOINT_ACCELERATION,
        smoothing: float = cfg.OUTPUT_SMOOTHING,
    ):
        self.nq = nq
        self.max_velocity = max_velocity
        self.max_acceleration = max_acceleration
        self.smoothing = smoothing
        
        self._qpos_prev = None
        self._qvel_prev = None
        self._qpos_smoothed = None
    
    def reset(self, qpos_init: np.ndarray = None):
        """Reset filter state (call at start of new sequence)."""
        self._qpos_prev = qpos_init.copy() if qpos_init is not None else None
        self._qvel_prev = np.zeros(self.nq)
        self._qpos_smoothed = qpos_init.copy() if qpos_init is not None else None
    
    def filter(self, qpos_raw: np.ndarray) -> np.ndarray:
        """
        Apply velocity/acceleration limits and smoothing.
        
        Parameters
        ----------
        qpos_raw : (nq,) array
            Raw IK output joint angles.
        
        Returns
        -------
        (nq,) array : Safe, filtered joint angles.
        """
        if self._qpos_prev is None:
            self._qpos_prev = qpos_raw.copy()
            self._qvel_prev = np.zeros(self.nq)
            self._qpos_smoothed = qpos_raw.copy()
            return qpos_raw.copy()
        
        # Step 1: Compute desired velocity
        qvel_desired = qpos_raw - self._qpos_prev
        
        # Step 2: Velocity limiting (protects motors)
        qvel_limited = np.clip(qvel_desired, -self.max_velocity, self.max_velocity)
        
        # Step 3: Acceleration limiting (protects gearboxes)
        qacc = qvel_limited - self._qvel_prev
        qacc_limited = np.clip(qacc, -self.max_acceleration, self.max_acceleration)
        qvel_safe = self._qvel_prev + qacc_limited
        
        # Re-apply velocity limit after acceleration limiting
        qvel_safe = np.clip(qvel_safe, -self.max_velocity, self.max_velocity)
        
        # Step 4: Compute safe position
        qpos_safe = self._qpos_prev + qvel_safe
        
        # Step 5: Smoothing (optional, for real-time)
        if self.smoothing > 0:
            qpos_out = (1 - self.smoothing) * qpos_safe + self.smoothing * self._qpos_smoothed
        else:
            qpos_out = qpos_safe
        
        # Update state
        self._qpos_prev = qpos_safe.copy()
        self._qvel_prev = qvel_safe.copy()
        self._qpos_smoothed = qpos_out.copy()
        
        return qpos_out
    
    def get_velocity_scale(self, qpos_raw: np.ndarray) -> float:
        """
        Get the velocity limiting scale factor (for diagnostics).
        
        Returns 1.0 if no limiting, < 1.0 if velocity was clamped.
        """
        if self._qpos_prev is None:
            return 1.0
        qvel_desired = qpos_raw - self._qpos_prev
        max_vel = np.max(np.abs(qvel_desired))
        if max_vel > self.max_velocity:
            return self.max_velocity / max_vel
        return 1.0


class OpenArmRetargeter:
    """
    Retarget SMPL body keypoints to OpenArm/OpenArmX joint angles.

    Parameters
    ----------
    robot : str, optional
        Robot type: "openarm" or "openarmx". Defaults to config.DEFAULT_ROBOT.
    xml_path : str, optional
        Path to the MuJoCo XML. If provided, overrides the robot parameter.
    arm_scale : float, optional
        Arm offset multiplier. Defaults to config value (1.10).
    safety_enabled : bool
        Enable hardware safety limits (velocity/acceleration clamping).
    smoothing : float
        Output smoothing factor for real-time mode. 0=disabled.
    verbose : bool
        Print progress information.
    """

    def __init__(
        self,
        robot: str = None,
        xml_path: str = None,
        arm_scale: float = None,
        safety_enabled: bool = True,
        smoothing: float = None,
        verbose: bool = True,
    ):
        self.robot = robot or cfg.DEFAULT_ROBOT
        xml_path = xml_path or cfg.get_robot_xml(self.robot)
        
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.arm_scale = arm_scale if arm_scale is not None else cfg.get_arm_scale(self.robot)
        self.safety_enabled = safety_enabled
        self.verbose = verbose
        
        self.ik_targets = cfg.get_ik_targets(self.robot)
        
        # Workspace limit for target validation
        self.max_reach = (cfg.MAX_REACH_OPENARMX if self.robot == "openarmx" 
                         else cfg.MAX_REACH_OPENARM)

        self._resolve_body_ids()
        self._build_pose_bank()
        self._compute_shoulder_positions()

        self.solver = JacobianIKSolver(
            self.model, self.data,
            regularization=cfg.JOINT_REGULARIZATION,
        )
        
        # Safety filter (velocity/acceleration limiting)
        smoothing_val = smoothing if smoothing is not None else cfg.OUTPUT_SMOOTHING
        self.safety_filter = SafetyFilter(
            nq=self.model.nq,
            smoothing=smoothing_val,
        ) if safety_enabled else None

    # ── initialization helpers ────────────────────────────────────────

    def _resolve_body_ids(self):
        """Map SMPL joint names → MuJoCo body IDs."""
        self.body_ids: dict[str, int] = {}
        for human_name, (robot_name, _) in self.ik_targets.items():
            self.body_ids[human_name] = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, robot_name
            )

    def _build_pose_bank(self):
        """Create a bank of diverse seed poses for multi-start IK."""
        qmin = self.model.jnt_range[:, 0]
        qmax = self.model.jnt_range[:, 1]
        nq = self.model.nq

        self.pose_bank: list[np.ndarray] = []
        for j1, j2, j4 in cfg.SEED_CONFIGS:
            q = np.zeros(nq)
            q[0], q[1], q[3] = j1, j2, j4
            q[9], q[10], q[12] = -j1, -j2, j4
            self.pose_bank.append(np.clip(q, qmin, qmax))

        self.initial_qpos = self.pose_bank[0]

    def _compute_shoulder_positions(self):
        """Read robot shoulder positions via FK at the initial pose."""
        self.data.qpos[:] = self.initial_qpos.copy()
        mujoco.mj_forward(self.model, self.data)

        left_shoulder_body, right_shoulder_body = cfg.get_shoulder_bodies(self.robot)
        l_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, left_shoulder_body)
        r_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, right_shoulder_body)

        self.robot_left_shoulder = self.data.xpos[l_id].copy()
        self.robot_right_shoulder = self.data.xpos[r_id].copy()

        if self.verbose:
            print(f"[OpenArmRetargeter] robot={self.robot}")
            print(f"  shoulders: L={np.round(self.robot_left_shoulder, 3)}, "
                  f"R={np.round(self.robot_right_shoulder, 3)}")
            print(f"  arm_scale={self.arm_scale}, seed_poses={len(self.pose_bank)}")

    # ── coordinate mapping ────────────────────────────────────────────

    def _clamp_to_workspace(self, target: np.ndarray, shoulder: np.ndarray) -> np.ndarray:
        """
        Clamp target position to reachable workspace.
        
        If target is beyond max_reach from shoulder, project it onto
        the sphere boundary. This prevents IK from chasing unreachable targets.
        """
        offset = target - shoulder
        dist = np.linalg.norm(offset)
        if dist > self.max_reach:
            return shoulder + offset * (self.max_reach / dist)
        return target

    def _map_targets(self, smpl_keypoints_yup: dict) -> list:
        """
        Convert SMPL keypoints → IK target list for the solver.

        Returns list of (body_id, target_pos_zup, weight).
        """
        targets_zup = shoulder_local_targets(
            smpl_keypoints_yup,
            self.robot_left_shoulder,
            self.robot_right_shoulder,
            self.arm_scale,
        )
        
        # Workspace validation: clamp targets to reachable space
        for name in ("left_wrist", "left_elbow"):
            if name in targets_zup:
                targets_zup[name] = self._clamp_to_workspace(
                    targets_zup[name], self.robot_left_shoulder
                )
        for name in ("right_wrist", "right_elbow"):
            if name in targets_zup:
                targets_zup[name] = self._clamp_to_workspace(
                    targets_zup[name], self.robot_right_shoulder
                )
        
        return [
            (self.body_ids[name], targets_zup[name], self.ik_targets[name][1])
            for name in self.ik_targets
            if name in targets_zup
        ]

    def _map_gmr_frame(self, frame: dict) -> list:
        """Convert a GMR-format frame {name: (pos, quat)} to IK target list.
        
        Workspace clamping is automatically applied via _map_targets().
        """
        flat = {
            name: np.asarray(pos, dtype=np.float64)
            for name, (pos, _quat) in frame.items()
        }
        return self._map_targets(flat)

    # ── wrist error diagnostic ────────────────────────────────────────

    def wrist_error(self, targets: list) -> float:
        """Max unweighted wrist position error in meters."""
        mujoco.mj_forward(self.model, self.data)
        max_err = 0.0
        for name in ("left_wrist", "right_wrist"):
            if name not in self.body_ids:
                continue
            bid = self.body_ids[name]
            for (target_bid, target_pos, _w) in targets:
                if target_bid == bid:
                    err = np.linalg.norm(self.data.xpos[bid] - target_pos)
                    max_err = max(max_err, err)
        return max_err

    # ── single-frame API (real-time) ──────────────────────────────────

    def retarget_frame(self, smpl_keypoints: dict) -> np.ndarray:
        """
        Retarget one SMPL frame to OpenArm joint angles.

        Warm-starts from the previous solution. Falls back to multi-start
        if the wrist error exceeds 8 cm (sudden large motion).

        Safety features applied:
        - Workspace clamping (prevents unreachable targets)
        - IK continuity regularization (prevents jumps)
        - Velocity/acceleration limiting (protects hardware)
        - Optional smoothing (for real-time teleoperation)

        Parameters
        ----------
        smpl_keypoints : dict
            ``{joint_name: np.array([x, y, z])}`` in SMPL Y-up frame.
            Required keys: ``left_shoulder``, ``right_shoulder``,
            ``left_wrist``, ``right_wrist``.  ``left_elbow``,
            ``right_elbow`` optional but recommended.

        Returns
        -------
        np.ndarray of shape (nq,) — safe joint angles.
        """
        targets = self._map_targets(smpl_keypoints)
        
        # Set previous solution for continuity regularization
        self.solver.set_previous_solution(self.data.qpos.copy())
        
        qpos, _ = self.solver.solve(targets, max_iter=100)

        if self.wrist_error(targets) > 0.08:
            qpos, _ = self.solver.solve_multistart(
                targets, self.pose_bank, max_iter=400)

        # Apply safety filter (velocity/acceleration limiting)
        if self.safety_filter is not None:
            qpos = self.safety_filter.filter(qpos)
        
        return qpos

    # ── batch API (offline) ───────────────────────────────────────────

    def retarget_sequence(self, frames: list) -> np.ndarray:
        """
        Retarget a sequence of GMR-format SMPL-X frames.

        Safety features applied:
        - Workspace clamping (prevents unreachable targets)
        - IK continuity regularization (prevents solution jumps)
        - Velocity/acceleration limiting (protects hardware)

        Parameters
        ----------
        frames : list of dict
            Each dict maps body names to ``(position, quaternion)`` tuples
            in SMPL Y-up frame (as produced by ``smpl_loader.load_smplx``).

        Returns
        -------
        np.ndarray of shape (T, nq) — safe joint trajectory.
        """
        qpos_list = []
        
        # Reset safety filter for new sequence
        if self.safety_filter is not None:
            self.safety_filter.reset(self.initial_qpos)

        for i, frame in enumerate(frames):
            targets = self._map_gmr_frame(frame)
            
            # Set previous solution for continuity regularization (skip frame 0)
            if i > 0:
                self.solver.set_previous_solution(self.data.qpos.copy())

            if i == 0:
                # First frame: use multi-start IK, NO safety filtering
                # (there's no "previous frame" to be continuous with)
                qpos, _ = self.solver.solve_multistart(
                    targets, self.pose_bank, max_iter=800)
                # Initialize safety filter with first frame's result
                if self.safety_filter is not None:
                    self.safety_filter.reset(qpos)
            else:
                qpos, _ = self.solver.solve(targets)
                if self.wrist_error(targets) > cfg.IK_MULTISTART_THRESHOLD:
                    qpos, _ = self.solver.solve_multistart(
                        targets, self.pose_bank, max_iter=400)
                # Apply safety filter (velocity/acceleration limiting)
                if self.safety_filter is not None:
                    qpos = self.safety_filter.filter(qpos)

            # Update MuJoCo data for next iteration
            self.data.qpos[:] = qpos

            qpos_list.append(qpos.copy())

            if self.verbose and i % 30 == 0:
                werr = self.wrist_error(targets)
                vel_scale = (self.safety_filter.get_velocity_scale(qpos) 
                            if self.safety_filter else 1.0)
                if vel_scale < 1.0:
                    print(f"  frame {i:4d}: max_wrist_err={werr:.4f}m [VEL LIMITED {vel_scale:.2f}]")
                else:
                    print(f"  frame {i:4d}: max_wrist_err={werr:.4f}m")

        return np.array(qpos_list)

    def reset(self):
        """Reset to initial pose (call before starting a new sequence)."""
        self.data.qpos[:] = self.initial_qpos.copy()
        self.solver.set_previous_solution(None)
        if self.safety_filter is not None:
            self.safety_filter.reset(self.initial_qpos)
