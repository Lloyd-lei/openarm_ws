"""
Arm tracking state machine for shadow mode teleoperation.

Manages:
  - Clutch engage/disengage with gain ramp
  - Data timeout detection and freeze
  - Smooth return-to-home when clutch is released
  - Per-frame gain scaling for jerk-free clutch transitions

Unlike the old shadow_mode tracker, this does NOT handle:
  - Incremental position mapping (replaced by absolute shoulder-local mapping)
  - Snapshot/reference capture (not needed with openarm_ik)
  - Coordinate axis remapping (handled by openarm_ik.coords)
"""

from enum import Enum
import numpy as np
from . import config as cfg


class TrackingState(Enum):
    IDLE = "idle"        # Clutch off, at home or returning
    ACTIVE = "active"    # Clutch on, receiving data, controlling
    TIMEOUT = "timeout"  # Data stream lost, frozen


class ArmTracker:
    """
    Bimanual tracking state machine.

    One instance manages both arms (since clutch is shared).
    """

    def __init__(self):
        self.state = TrackingState.IDLE

        # Clutch
        bypass = cfg.CLUTCH_BYPASS
        self.clutch_engaged: bool = bypass
        self.clutch_ever_received: bool = bypass
        self._gain_ramp_start: float = 0.0
        self.gain: float = 1.0 if bypass else 0.0

        # Data freshness
        self.last_data_time: float = 0.0
        self.has_data: bool = False

        # Return-to-home state
        self.left_joints: list[float] | None = None
        self.right_joints: list[float] | None = None
        self.left_gripper: float = 0.0
        self.right_gripper: float = 0.0
        self._left_at_home: bool = True
        self._right_at_home: bool = True

    # ── Clutch ────────────────────────────────────────────────────────

    def on_clutch(self, engaged: bool, now: float) -> str | None:
        """
        Handle clutch state change.

        Returns a log message string on state transitions, or None.
        """
        self.clutch_ever_received = True
        msg = None

        if engaged and not self.clutch_engaged:
            self._gain_ramp_start = now
            self.gain = 0.0
            self._left_at_home = False
            self._right_at_home = False
            msg = f"Clutch ON -> gain ramp ({cfg.GAIN_RAMP_DURATION}s)"

        if not engaged and self.clutch_engaged:
            self.gain = 0.0
            msg = "Clutch OFF -> return to home"

        self.clutch_engaged = engaged
        self._update_state(now)
        return msg

    def on_data(self, now: float):
        """Mark that fresh SMPL-X data arrived."""
        self.last_data_time = now
        self.has_data = True
        self._update_state(now)

    # ── Per-frame update ──────────────────────────────────────────────

    def tick(self, now: float) -> None:
        """
        Call once per control loop iteration.

        Updates gain ramp and checks for data timeout.
        """
        # Timeout check
        if self.has_data and self.clutch_engaged:
            if (now - self.last_data_time) > cfg.DATA_TIMEOUT_SEC:
                if self.state != TrackingState.TIMEOUT:
                    self.state = TrackingState.TIMEOUT
                    self.gain = 0.0

        # Gain ramp
        if self.clutch_engaged and self.state == TrackingState.ACTIVE:
            if cfg.GAIN_RAMP_ENABLED:
                elapsed = now - self._gain_ramp_start
                self.gain = min(1.0, elapsed / max(cfg.GAIN_RAMP_DURATION, 1e-6))
            else:
                self.gain = 1.0
        elif not self.clutch_engaged:
            self.gain = 0.0

    def should_control(self) -> bool:
        """True if IK output should be sent to the robot."""
        return self.state == TrackingState.ACTIVE and self.gain > 0.0

    def should_return_home(self) -> bool:
        """True if we should smoothly return to home pose."""
        if not cfg.RETURN_TO_HOME_ENABLED:
            return False
        if not self.clutch_ever_received:
            return False
        if self.clutch_engaged:
            return False
        return not (self._left_at_home and self._right_at_home)

    @property
    def at_home(self) -> bool:
        return self._left_at_home and self._right_at_home

    # ── Return-to-home logic ──────────────────────────────────────────

    def step_towards_home(
        self,
        current_left: list[float],
        current_right: list[float],
        home_left: list[float],
        home_right: list[float],
    ) -> tuple[list[float], list[float]]:
        """
        Move current joint positions one step towards home.

        Returns (new_left, new_right).
        """
        speed = cfg.RETURN_TO_HOME_SPEED
        threshold = cfg.RETURN_TO_HOME_THRESHOLD

        new_left = self._move_towards(current_left, home_left, speed)
        new_right = self._move_towards(current_right, home_right, speed)

        self._left_at_home = all(
            abs(a - b) < threshold for a, b in zip(new_left, home_left))
        self._right_at_home = all(
            abs(a - b) < threshold for a, b in zip(new_right, home_right))

        return new_left, new_right

    def smooth_gripper(self, target: float, last: float) -> float:
        """EMA smooth gripper value."""
        alpha = cfg.GRIPPER_SMOOTH_ALPHA
        return alpha * target + (1.0 - alpha) * last

    # ── Internal ──────────────────────────────────────────────────────

    def _update_state(self, now: float):
        if self.clutch_engaged and self.has_data:
            if (now - self.last_data_time) <= cfg.DATA_TIMEOUT_SEC:
                self.state = TrackingState.ACTIVE
            else:
                self.state = TrackingState.TIMEOUT
        elif not self.clutch_engaged:
            self.state = TrackingState.IDLE

    @staticmethod
    def _move_towards(
        current: list[float], target: list[float], speed: float
    ) -> list[float]:
        result = []
        for c, t in zip(current, target):
            delta = t - c
            if abs(delta) <= speed:
                result.append(float(t))
            else:
                result.append(float(c + speed * np.sign(delta)))
        return result
