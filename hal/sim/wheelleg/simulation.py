"""Closed-loop MuJoCo simulation of the wheelleg, with optional viewer."""

from __future__ import annotations

import csv
import math
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

import numpy as np

try:
    import mujoco
except ImportError as exc:  # pragma: no cover - exercised only without deps
    raise ImportError(
        "The wheelleg MuJoCo simulation needs the 'mujoco' and 'numpy' packages. "
        "Install them with: python3 -m pip install -r hal/sim/wheelleg/requirements.txt"
    ) from exc

from .constants import (
    CONTROL_PERIOD_S,
    FALL_HEIGHT_M,
    FALL_TILT_DEG,
    MAX_OBSERVATION_AGE_S,
)
from .control import StanceDriveController
from .model import WheelLegModel, WheelLegObservation

CSV_COLUMNS = (
    "t_ms",
    "sample_ms",
    "age_ms",
    "x_m",
    "y_m",
    "z_m",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "vx_mps",
    "vy_mps",
    "yaw_rate_rad_s",
    "fl_wheel_target_rad_s",
    "fr_wheel_target_rad_s",
    "rl_wheel_target_rad_s",
    "rr_wheel_target_rad_s",
    "contacts",
    "tilt_deg",
)


@dataclass(frozen=True)
class SimulationConfig:
    """Fixed conditions for a headless run; viewer uses all but duration."""

    duration_s: float = 5.0
    control_period_s: float = CONTROL_PERIOD_S
    observation_delay_s: float = 0.0
    max_observation_age_s: float = MAX_OBSERVATION_AGE_S
    fall_tilt_deg: float = FALL_TILT_DEG
    fall_height_m: float = FALL_HEIGHT_M


@dataclass(frozen=True)
class ControlRecord:
    """One control update, evaluated against the current model truth."""

    t_ms: float
    sample_ms: float
    age_ms: float
    x_m: float
    y_m: float
    z_m: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    vx_mps: float
    vy_mps: float
    yaw_rate_rad_s: float
    wheel_targets_rad_s: tuple[float, float, float, float]
    contacts: int
    tilt_deg: float

    def as_row(self) -> dict[str, object]:
        return {
            "t_ms": f"{self.t_ms:.3f}",
            "sample_ms": f"{self.sample_ms:.3f}",
            "age_ms": f"{self.age_ms:.3f}",
            "x_m": f"{self.x_m:.9f}",
            "y_m": f"{self.y_m:.9f}",
            "z_m": f"{self.z_m:.9f}",
            "roll_deg": f"{self.roll_deg:.6f}",
            "pitch_deg": f"{self.pitch_deg:.6f}",
            "yaw_deg": f"{self.yaw_deg:.6f}",
            "vx_mps": f"{self.vx_mps:.6f}",
            "vy_mps": f"{self.vy_mps:.6f}",
            "yaw_rate_rad_s": f"{self.yaw_rate_rad_s:.6f}",
            "fl_wheel_target_rad_s": f"{self.wheel_targets_rad_s[0]:.6f}",
            "fr_wheel_target_rad_s": f"{self.wheel_targets_rad_s[1]:.6f}",
            "rl_wheel_target_rad_s": f"{self.wheel_targets_rad_s[2]:.6f}",
            "rr_wheel_target_rad_s": f"{self.wheel_targets_rad_s[3]:.6f}",
            "contacts": self.contacts,
            "tilt_deg": f"{self.tilt_deg:.6f}",
        }


@dataclass(frozen=True)
class SimulationResult:
    result: str
    stop_ms: float
    control_updates: int
    peak_tilt_deg: float
    min_base_z_m: float
    final_x_m: float
    final_y_m: float
    final_z_m: float
    final_yaw_deg: float
    max_observation_age_ms: float
    physics_dt_ms: float
    control_period_ms: float
    records: list[ControlRecord] = field(default_factory=list)

    def summary(self) -> str:
        return (
            f"mode=headless result={self.result} stop_ms={self.stop_ms:.3f} "
            f"control_updates={self.control_updates} "
            f"physics_dt_ms={self.physics_dt_ms:.6f} "
            f"control_period_ms={self.control_period_ms:.6f} "
            f"max_age_ms={self.max_observation_age_ms:.3f} "
            f"peak_tilt_deg={self.peak_tilt_deg:.3f} "
            f"min_z_m={self.min_base_z_m:.3f} "
            f"final_xy_m=({self.final_x_m:.3f},{self.final_y_m:.3f}) "
            f"final_yaw_deg={self.final_yaw_deg:.3f}"
        )


class WheelLegSimulation:
    """Run stance/drive control against the modeled robot.

    Observation history follows the same rule as the cart demo: the controller
    receives the newest observation whose sample time is no later than
    ``now - delay``.  Startup clamps the target to the first sample.
    """

    def __init__(
        self,
        model: Optional[WheelLegModel] = None,
        controller: Optional[StanceDriveController] = None,
        config: Optional[SimulationConfig] = None,
    ) -> None:
        self.model = model or WheelLegModel()
        self.controller = controller or StanceDriveController()
        self.config = config or SimulationConfig()

        if not math.isfinite(self.config.control_period_s) or self.config.control_period_s <= 0:
            raise ValueError("control_period_s must be finite and positive")
        if not math.isfinite(self.config.duration_s) or self.config.duration_s <= 0:
            raise ValueError("duration_s must be finite and positive")
        if (
            not math.isfinite(self.config.observation_delay_s)
            or self.config.observation_delay_s < 0
        ):
            raise ValueError("observation_delay_s must be finite and non-negative")
        if (
            not math.isfinite(self.config.max_observation_age_s)
            or self.config.max_observation_age_s <= 0
        ):
            raise ValueError("max_observation_age_s must be finite and positive")
        if self.config.observation_delay_s > self.config.max_observation_age_s + 1e-12:
            raise ValueError("observation delay cannot exceed the maximum observation age")
        if self.config.fall_tilt_deg <= 0 or self.config.fall_height_m <= 0:
            raise ValueError("fall thresholds must be positive")

        control_every = self.config.control_period_s / self.model.physics_dt
        rounded_control_every = int(round(control_every))
        if rounded_control_every < 1 or abs(control_every - rounded_control_every) > 1e-9:
            raise ValueError(
                "control_period_s must be an integer multiple of the model timestep "
                f"({self.model.physics_dt} s)"
            )
        self.control_every = rounded_control_every
        self.delay_steps = int(
            math.ceil(self.config.observation_delay_s / self.model.physics_dt - 1e-12)
        )
        effective_delay_s = self.delay_steps * self.model.physics_dt
        if effective_delay_s > self.config.max_observation_age_s + 1e-12:
            raise ValueError(
                "quantized observation delay "
                f"({effective_delay_s * 1000.0:.3f} ms) exceeds max_observation_age_s "
                f"({self.config.max_observation_age_s * 1000.0:.3f} ms)"
            )

    @property
    def control_hz(self) -> float:
        return 1.0 / self.config.control_period_s

    def _is_fallen(self, observation: WheelLegObservation) -> bool:
        return (
            observation.tilt_rad >= math.radians(self.config.fall_tilt_deg)
            or float(observation.base_position_m[2]) < self.config.fall_height_m
        )

    def _new_history(self) -> deque[WheelLegObservation]:
        # With maxlen=delay_steps+1, history[0] is either the first sample
        # (startup) or exactly the sample delayed by delay_steps.
        return deque(maxlen=self.delay_steps + 1)

    def _record(
        self,
        truth: WheelLegObservation,
        delayed: WheelLegObservation,
        wheel_targets: np.ndarray,
        age_ms: float,
    ) -> ControlRecord:
        return ControlRecord(
            t_ms=truth.time_s * 1000.0,
            sample_ms=delayed.time_s * 1000.0,
            age_ms=age_ms,
            x_m=float(truth.base_position_m[0]),
            y_m=float(truth.base_position_m[1]),
            z_m=float(truth.base_position_m[2]),
            roll_deg=math.degrees(truth.roll_rad),
            pitch_deg=math.degrees(truth.pitch_rad),
            yaw_deg=math.degrees(truth.yaw_rad),
            vx_mps=float(truth.base_linear_velocity_mps[0]),
            vy_mps=float(truth.base_linear_velocity_mps[1]),
            yaw_rate_rad_s=float(truth.base_angular_velocity_rad_s[2]),
            wheel_targets_rad_s=tuple(float(v) for v in wheel_targets),
            contacts=int(self.model.data.ncon),
            tilt_deg=math.degrees(truth.tilt_rad),
        )

    def _check_observation_age(self, age_ms: float) -> None:
        if age_ms > self.config.max_observation_age_s * 1000.0 + 1e-6:
            raise RuntimeError(
                f"observation age {age_ms:.3f} ms exceeds "
                f"max_observation_age_s={self.config.max_observation_age_s * 1000.0:.3f} ms"
            )

    def run_headless(self) -> SimulationResult:
        """Run for the configured duration without creating a window."""

        self.model.reset()
        self.model.data.time = 0.0
        physics_dt = self.model.physics_dt
        total_steps = int(round(self.config.duration_s / physics_dt))
        if total_steps < 1:
            raise ValueError("duration_s is shorter than one physics step")

        history = self._new_history()
        records: list[ControlRecord] = []
        peak_tilt_deg = 0.0
        min_z = math.inf
        fell = False
        control_updates = 0

        for step_index in range(total_steps):
            truth = self.model.observe()
            if not np.isfinite(truth.base_position_m).all():
                raise RuntimeError("non-finite base state in MuJoCo simulation")
            peak_tilt_deg = max(peak_tilt_deg, math.degrees(truth.tilt_rad))
            min_z = min(min_z, float(truth.base_position_m[2]))

            if step_index and self._is_fallen(truth):
                fell = True
                break

            history.append(truth)
            if step_index % self.control_every == 0:
                delayed = history[0]
                age_ms = (truth.time_s - delayed.time_s) * 1000.0
                self._check_observation_age(age_ms)
                leg_targets, wheel_targets = self.controller.act(delayed)
                self.model.set_action(leg_targets, wheel_targets)
                records.append(
                    self._record(truth, delayed, wheel_targets, age_ms)
                )
                control_updates += 1

            self.model.step()

        final = self.model.observe()
        if not records:
            raise RuntimeError("simulation ended without a control update")
        max_age_ms = max(record.age_ms for record in records)
        return SimulationResult(
            result="FELL" if fell else "UPRIGHT",
            stop_ms=final.time_s * 1000.0,
            control_updates=control_updates,
            peak_tilt_deg=peak_tilt_deg,
            min_base_z_m=min_z,
            final_x_m=float(final.base_position_m[0]),
            final_y_m=float(final.base_position_m[1]),
            final_z_m=float(final.base_position_m[2]),
            final_yaw_deg=math.degrees(final.yaw_rad),
            max_observation_age_ms=max_age_ms,
            physics_dt_ms=physics_dt * 1000.0,
            control_period_ms=self.config.control_period_s * 1000.0,
            records=records,
        )

    def write_csv(self, path: Path | str, records: list[ControlRecord]) -> None:
        path = Path(path)
        if path.parent and not path.parent.exists():
            raise FileNotFoundError(f"CSV directory does not exist: {path.parent}")
        with path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=CSV_COLUMNS)
            writer.writeheader()
            for record in records:
                writer.writerow(record.as_row())

    def run_viewer(
        self,
        max_duration_s: Optional[float] = None,
        *,
        on_update: Optional[Callable[[ControlRecord], None]] = None,
    ) -> None:
        """Launch MuJoCo's interactive viewer and run in real time.

        Keys: W/S change forward speed by 0.1 m/s, R resets the robot.
        """

        try:
            import mujoco.viewer
        except ImportError as exc:  # pragma: no cover - optional rendering extra
            raise RuntimeError(
                "MuJoCo's viewer is unavailable. Install the viewer extras from "
                "hal/sim/wheelleg/requirements.txt, or run without --viewer."
            ) from exc

        if max_duration_s is not None and max_duration_s <= 0:
            raise ValueError("max_duration_s must be positive when supplied")

        self.model.reset()
        self.model.data.time = 0.0
        history = self._new_history()
        reset_requested = False
        step_index = 0
        peak_tilt_deg = 0.0

        def key_callback(keycode: int) -> None:
            nonlocal reset_requested
            try:
                key = chr(keycode).lower()
            except (ValueError, OverflowError):
                return
            if key == "w":
                self.controller.linear_velocity_mps = min(
                    1.0, self.controller.linear_velocity_mps + 0.1
                )
            elif key == "s":
                self.controller.linear_velocity_mps = max(
                    -1.0, self.controller.linear_velocity_mps - 0.1
                )
            elif key == "r":
                reset_requested = True

        try:
            with mujoco.viewer.launch_passive(
                self.model.model, self.model.data, key_callback=key_callback
            ) as viewer:
                viewer.cam.distance = 2.0
                viewer.cam.elevation = -18.0
                viewer.cam.azimuth = 135.0
                viewer.cam.lookat[:] = self.model.data.qpos[:3]
                print("viewer keys: W/S forward speed +/-0.1 m/s, R reset robot")
                print("close the window to exit")

                while viewer.is_running():
                    if max_duration_s is not None and self.model.data.time >= max_duration_s:
                        break
                    if reset_requested:
                        reset_requested = False
                        self.model.reset()
                        self.model.data.time = 0.0
                        history.clear()
                        step_index = 0

                    block_started = time.perf_counter()
                    for _ in range(self.control_every):
                        truth = self.model.observe()
                        peak_tilt_deg = max(
                            peak_tilt_deg, math.degrees(truth.tilt_rad)
                        )
                        history.append(truth)
                        if step_index % self.control_every == 0:
                            delayed = history[0]
                            age_ms = (truth.time_s - delayed.time_s) * 1000.0
                            self._check_observation_age(age_ms)
                            leg_targets, wheel_targets = self.controller.act(delayed)
                            self.model.set_action(leg_targets, wheel_targets)
                            if on_update is not None:
                                on_update(
                                    self._record(truth, delayed, wheel_targets, age_ms)
                                )
                        self.model.step()
                        step_index += 1

                    viewer.cam.lookat[:] = self.model.data.qpos[:3]
                    viewer.sync()
                    elapsed = time.perf_counter() - block_started
                    remaining = self.config.control_period_s - elapsed
                    if remaining > 0:
                        time.sleep(remaining)
        except Exception as exc:  # rendering errors should be actionable
            if isinstance(exc, (KeyboardInterrupt, SystemExit)):
                raise
            raise RuntimeError(
                "failed to start or drive the MuJoCo viewer. On a headless host, "
                "run without --viewer. On Linux, make sure a display and OpenGL "
                "libraries are available. Original error: " + str(exc)
            ) from exc

        if peak_tilt_deg >= self.config.fall_tilt_deg:
            print(f"viewer stopped at tilt {peak_tilt_deg:.2f} degrees")
