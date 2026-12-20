"""Reference stance/drive controller and policy-action mapping helpers."""

from __future__ import annotations

import math

import numpy as np

from .constants import (
    DEFAULT_LEG_POSITION_RAD,
    LEG_ACTION_CUTOFF_HZ,
    LEG_ACTION_SCALE_RAD,
    MAX_WHEEL_VELOCITY_RAD_S,
    POLICY_CONTROL_HZ,
    WHEEL_ACTION_CUTOFF_HZ,
    WHEEL_ACTION_SCALE_RAD_S,
    WHEEL_RADIUS_M,
)
from .model import WheelLegObservation


class StanceDriveController:
    """Hold the current training stance and drive straight ahead.

    This is deliberately a small reference controller for the simulation.  It
    uses the same leg targets as the current training environment.  The
    upstream trained policy is free to command much richer motions through
    the 16-DOF action interface; this helper does not pretend to be that
    policy and does not implement a turning gait.
    """

    def __init__(self) -> None:
        self.linear_velocity_mps = 0.0
        self.stance_rad = np.asarray(DEFAULT_LEG_POSITION_RAD, dtype=np.float64)

    def reset(self) -> None:
        self.linear_velocity_mps = 0.0

    def act(
        self, observation: WheelLegObservation
    ) -> tuple[np.ndarray, np.ndarray]:
        del observation  # the reference stance is open loop and stateless
        target_wheel_speed = self.linear_velocity_mps / WHEEL_RADIUS_M
        target_wheel_speed = float(
            np.clip(
                target_wheel_speed,
                -MAX_WHEEL_VELOCITY_RAD_S,
                MAX_WHEEL_VELOCITY_RAD_S,
            )
        )
        return self.stance_rad.copy(), np.full(
            4, target_wheel_speed, dtype=np.float64
        )


class PolicyActionMapper:
    """Map raw 16-D actor outputs to target legs and wheels.

    The 1st-order low-pass filters and scaling mirror the *training*
    configuration in ``env_cfgs.py``: raw actions are filtered first, then
    scaled and added to the default leg pose.  This is intentionally
    different from the later sim2sim helper, which filters the scaled target.
    The training behavior is kept here as the contract for future policy
    playback.
    """

    def __init__(
        self,
        control_hz: float = POLICY_CONTROL_HZ,
        leg_cutoff_hz: float = LEG_ACTION_CUTOFF_HZ,
        wheel_cutoff_hz: float = WHEEL_ACTION_CUTOFF_HZ,
    ) -> None:
        if not math.isfinite(control_hz) or control_hz <= 0.0:
            raise ValueError("control_hz must be finite and positive")
        self._leg_alpha = 1.0 - math.exp(
            -2.0 * math.pi * leg_cutoff_hz / control_hz
        )
        self._wheel_alpha = 1.0 - math.exp(
            -2.0 * math.pi * wheel_cutoff_hz / control_hz
        )
        self._previous_leg_action = np.zeros(12, dtype=np.float64)
        self._previous_wheel_action = np.zeros(4, dtype=np.float64)

    def reset(self) -> None:
        self._previous_leg_action.fill(0.0)
        self._previous_wheel_action.fill(0.0)

    def map(self, raw_action: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        action = np.asarray(raw_action, dtype=np.float64)
        if action.shape != (16,):
            raise ValueError(f"raw_action must have shape (16,), got {action.shape}")
        if not np.isfinite(action).all():
            raise ValueError("raw_action must be finite")
        action = np.clip(action, -100.0, 100.0)
        raw_legs = action[:12]
        raw_wheels = action[12:]

        filtered_legs = (
            self._leg_alpha * raw_legs
            + (1.0 - self._leg_alpha) * self._previous_leg_action
        )
        filtered_wheels = (
            self._wheel_alpha * raw_wheels
            + (1.0 - self._wheel_alpha) * self._previous_wheel_action
        )
        self._previous_leg_action[:] = raw_legs
        self._previous_wheel_action[:] = raw_wheels

        leg_targets = (
            np.asarray(DEFAULT_LEG_POSITION_RAD, dtype=np.float64)
            + filtered_legs * np.asarray(LEG_ACTION_SCALE_RAD, dtype=np.float64)
        )
        wheel_targets = filtered_wheels * np.asarray(
            WHEEL_ACTION_SCALE_RAD_S, dtype=np.float64
        )
        return leg_targets, wheel_targets
