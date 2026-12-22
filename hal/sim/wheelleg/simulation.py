"""Closed-loop MuJoCo simulation of the wheelleg, with optional viewer."""

from __future__ import annotations

import csv
import math
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable, Optional, Protocol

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
    # 以下列只追加在末尾，旧 CSV 的前 18 列含义和顺序保持不变。
    "forward_vx_mps",
    "target_vx_mps",
    "observed_vx_mps",
    "feedforward_rad_s",
    "feedback_rad_s",
    "unsaturated_wheel_rad_s",
    "wheel_saturated",
    # 真值机体系速度三分量；世界系速度仍保留在前面的 vx_mps/vy_mps 列。
    "body_vx_mps",
    "body_vy_mps",
    "body_vz_mps",
)


@dataclass(frozen=True)
class SimulationConfig:
    """Fixed conditions for a headless run; viewer uses all but duration."""

    duration_s: float = 5.0                          # 无窗口仿真运行时长，单位 s。
    control_period_s: float = CONTROL_PERIOD_S       # 控制器更新周期，单位 s；必须是物理步长的整数倍。
    observation_delay_s: float = 0.0                 # 从历史队列选择观测的延迟，单位 s；不得为负。
    max_observation_age_s: float = MAX_OBSERVATION_AGE_S  # 允许的观测最大年龄，单位 s。
    fall_tilt_deg: float = FALL_TILT_DEG             # 触发停止的峰值倾角阈值，单位度。
    fall_height_m: float = FALL_HEIGHT_M             # 触发停止的最低机身高度，单位 m。


@dataclass(frozen=True)
class ControlRecord:
    """One control update, evaluated against the current model truth."""

    t_ms: float                                      # 当前真值时刻，单位毫秒。
    sample_ms: float                                 # 控制器选中观测的采样时刻，单位毫秒。
    age_ms: float                                    # 观测年龄 = 当前时刻 - 采样时刻，单位毫秒。
    x_m: float                                       # 真值机身世界系 x 坐标，单位 m。
    y_m: float                                       # 真值机身世界系 y 坐标，单位 m。
    z_m: float                                       # 真值机身世界系 z 坐标，单位 m。
    roll_deg: float                                  # 真值横滚角，单位度。
    pitch_deg: float                                 # 真值俯仰角，单位度。
    yaw_deg: float                                   # 真值偏航角，单位度。
    vx_mps: float                                    # 真值世界系 x 方向线速度，单位 m/s。
    vy_mps: float                                    # 真值世界系 y 方向线速度，单位 m/s。
    yaw_rate_rad_s: float                            # 真值绕 z 轴角速度，单位 rad/s。
    wheel_targets_rad_s: tuple[float, float, float, float]  # FL、FR、RL、RR 轮目标，单位 rad/s。
    contacts: int                                    # 当前 MuJoCo 接触约束数量。
    tilt_deg: float                                  # 真值合成倾角 hypot(roll, pitch)，单位度。
    # 真值车身前进速度，以及控制器实际看到的延迟车身速度和目标值。
    forward_vx_mps: float | None = None              # 真值机体系 x 速度，与 body_vx_mps 相同，保留旧列兼容。
    target_vx_mps: float | None = None               # 当前控制器的目标车身前进速度，单位 m/s。
    observed_vx_mps: float | None = None             # 控制器诊断中实际看到的机体系 vx；无诊断时用完整四元数投影。
    # C++ 控制器诊断；纯 Python 参考控制器没有这些量时在 CSV 中留空。
    feedforward_rad_s: float | None = None           # 前馈轮速 v_target / radius_m，单位 rad/s。
    feedback_rad_s: float | None = None              # 限幅后的比例反馈，单位 rad/s。
    unsaturated_wheel_rad_s: float | None = None     # 前馈 + 反馈、最终限幅前的轮速，单位 rad/s。
    wheel_saturated: int | None = None               # 最终轮速是否饱和：1 是、0 否；无诊断时为 None。
    body_vx_mps: float | None = None                 # 真值速度在机体系 x 轴的分量，单位 m/s。
    body_vy_mps: float | None = None                 # 真值速度在机体系 y 轴的分量，单位 m/s。
    body_vz_mps: float | None = None                 # 真值速度在机体系 z 轴的分量，单位 m/s。

    def as_row(self) -> dict[str, object]:
        """把一条控制记录格式化为 CSV 行；缺失的控制器诊断列留空。"""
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
            "forward_vx_mps": _format_optional(self.forward_vx_mps, ".6f"),
            "target_vx_mps": _format_optional(self.target_vx_mps, ".6f"),
            "observed_vx_mps": _format_optional(self.observed_vx_mps, ".6f"),
            "feedforward_rad_s": _format_optional(self.feedforward_rad_s, ".6f"),
            "feedback_rad_s": _format_optional(self.feedback_rad_s, ".6f"),
            "unsaturated_wheel_rad_s": _format_optional(
                self.unsaturated_wheel_rad_s, ".6f"
            ),
            "wheel_saturated": (
                "" if self.wheel_saturated is None else str(self.wheel_saturated)
            ),
            "body_vx_mps": _format_optional(self.body_vx_mps, ".6f"),
            "body_vy_mps": _format_optional(self.body_vy_mps, ".6f"),
            "body_vz_mps": _format_optional(self.body_vz_mps, ".6f"),
        }


def _format_optional(value: float | None, format_spec: str) -> str:
    """格式化可缺失的浮点列；没有诊断量时返回空字符串而不是伪造零值。

    参数：
        value: 待格式化的数值；None 表示控制器没有提供该诊断量。
        format_spec: Python 格式说明，例如 ".6f"。
    返回：
        格式化后的文本；value 为 None 时返回空字符串。
    """
    return "" if value is None else format(value, format_spec)


def _body_velocity(observation: WheelLegObservation) -> np.ndarray:
    """用完整四元数把世界系线速度旋转到机体系，返回 xyz 三分量。

    参数：
        observation: 包含世界系线速度和机身四元数的 MuJoCo 观测。
    返回：
        机体系线速度 [x, y, z]，单位 m/s；与 C++ StateEstimator 使用同一个 R^T 约定。
    """

    qw, qx, qy, qz = (float(value) for value in observation.base_quaternion_wxyz)
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError("observation quaternion must be finite and non-zero")
    qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    world = np.asarray(observation.base_linear_velocity_mps, dtype=np.float64)
    return np.array(
        [
            r00 * world[0] + r10 * world[1] + r20 * world[2],
            r01 * world[0] + r11 * world[1] + r21 * world[2],
            r02 * world[0] + r12 * world[1] + r22 * world[2],
        ],
        dtype=np.float64,
    )


def _body_forward_vx(observation: WheelLegObservation) -> float:
    """返回完整四元数投影后的机体系 x 向速度。

    参数：
        observation: 包含世界系线速度和机身四元数的 MuJoCo 观测。
    返回：
        机体系 x 向线速度，单位 m/s。
    """
    return float(_body_velocity(observation)[0])


class WheelLegController(Protocol):
    """纯 Python 参考控制器和 C++ 适配层都满足的最小接口。"""

    linear_velocity_mps: float

    def act(
        self, observation: WheelLegObservation
    ) -> tuple[np.ndarray, np.ndarray]:
        """由一份（可能延迟的）观测返回 12 个腿目标和 4 个轮目标。

        参数：
            observation: 控制器本周期可以使用的观测帧。
        返回：
            (leg_targets, wheel_targets)，两个数组分别有 12 和 4 个元素。
        """
        ...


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
        """生成一行人类可读的仿真摘要，供 CLI 与实验日志输出。"""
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
        controller: Optional[WheelLegController] = None,
        config: Optional[SimulationConfig] = None,
    ) -> None:
        """绑定模型、控制器和配置，并校验周期与延迟是否能由物理步长实现。

        未传入 controller 时保留旧版 StanceDriveController 作为默认后端。
        配置不合法时抛出 ValueError，避免仿真到中途才发现周期或年龄约束不匹配。

        参数：
            model: 可选的 WheelLegModel；None 时加载默认 MJCF 场景。
            controller: 可选的控制器对象，需实现 act() 和 linear_velocity_mps；
                None 时使用旧版 StanceDriveController。
            config: 可选的 SimulationConfig；None 时使用默认周期、时长和阈值。
        """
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
        """返回由控制周期换算出的控制频率（Hz）。"""
        return 1.0 / self.config.control_period_s

    def _is_fallen(self, observation: WheelLegObservation) -> bool:
        """按配置的倾角或机身高度阈值判断本轮观测是否已触发停止条件。

        参数：
            observation: 当前模型真值观测。
        返回：
            倾角达到 fall_tilt_deg 或高度低于 fall_height_m 时返回 True。
        """
        return (
            observation.tilt_rad >= math.radians(self.config.fall_tilt_deg)
            or float(observation.base_position_m[2]) < self.config.fall_height_m
        )

    def _new_history(self) -> deque[WheelLegObservation]:
        """创建长度为 delay_steps+1 的观测队列，使 history[0] 始终是待用帧。"""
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
        """把真值、选中观测、动作和控制器的可选诊断合并为一行记录。

        真值只用于评估和 CSV。若控制器提供 ``last_diagnostics``，
        observed_vx_mps 直接取控制器实际使用的诊断速度，避免 CSV 与反馈量
        使用不同的坐标定义；否则用完整四元数把 delayed 的世界系速度投影到机体系。

        参数：
            truth: 当前时刻的模型真值，用于评估和 CSV 状态列。
            delayed: 控制器本周期实际选中的历史观测。
            wheel_targets: 控制器输出的 4 个轮速目标，单位 rad/s。
            age_ms: delayed 相对于 truth 的年龄，单位毫秒。
        返回：
            合并真值、动作及可选控制器诊断的 ControlRecord。
        """
        diagnostics = getattr(self.controller, "last_diagnostics", None)
        target = getattr(self.controller, "linear_velocity_mps", None)
        truth_body_velocity = _body_velocity(truth)
        delayed_body_velocity = _body_velocity(delayed)
        observed_vx_mps = (
            float(diagnostics.observed_vx_mps)
            if diagnostics is not None
            else float(delayed_body_velocity[0])
        )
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
            forward_vx_mps=float(truth_body_velocity[0]),
            target_vx_mps=None if target is None else float(target),
            observed_vx_mps=observed_vx_mps,
            feedforward_rad_s=(
                None
                if diagnostics is None
                else float(diagnostics.feedforward_rad_s)
            ),
            feedback_rad_s=(
                None
                if diagnostics is None
                else float(diagnostics.feedback_rad_s)
            ),
            unsaturated_wheel_rad_s=(
                None
                if diagnostics is None
                else float(diagnostics.unsaturated_wheel_rad_s)
            ),
            wheel_saturated=(
                None
                if diagnostics is None
                else int(diagnostics.wheel_saturated)
            ),
            body_vx_mps=float(truth_body_velocity[0]),
            body_vy_mps=float(truth_body_velocity[1]),
            body_vz_mps=float(truth_body_velocity[2]),
        )

    def _check_observation_age(self, age_ms: float) -> None:
        """检查选中观测的年龄；超过配置上限时抛出 RuntimeError。

        参数：
            age_ms: 当前时刻减去选中观测采样时刻，单位毫秒。
        异常：
            RuntimeError: age_ms 超过 max_observation_age_s。
        """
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
                observed = replace(delayed, age_s=age_ms / 1000.0)
                leg_targets, wheel_targets = self.controller.act(observed)
                self.model.set_action(leg_targets, wheel_targets)
                records.append(
                    self._record(truth, delayed, wheel_targets, age_ms)
                )
                control_updates += 1

            self.model.step()

        final = self.model.observe()
        if not records:
            raise RuntimeError("simulation ended without a control update")
        if not np.isfinite(final.base_position_m).all():
            raise RuntimeError("non-finite final base state in MuJoCo simulation")
        # 最后一次 model.step() 后没有下一轮循环来检查新状态，必须在这里把
        # 最终姿态和高度纳入同一套峰值统计与倾倒判定。否则最后一步发生跌落时，
        # 会出现 actual_z=0.10 m 但结果仍报 UPRIGHT、最低高度仍为 0.42 m 的漏判。
        peak_tilt_deg = max(peak_tilt_deg, math.degrees(final.tilt_rad))
        min_z = min(min_z, float(final.base_position_m[2]))
        if self._is_fallen(final):
            fell = True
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
        """按固定列顺序写出逐控制周期 CSV；父目录不存在时抛出 FileNotFoundError。

        参数：
            path: 目标 CSV 文件路径。
            records: 要写出的 ControlRecord 列表，每个控制周期一条。
        异常：
            FileNotFoundError: path 的父目录不存在。
        """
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

        参数：
            max_duration_s: 可选的自动停止时长，单位 s；None 表示一直显示到关窗。
            on_update: 可选回调；每次控制更新后接收一条 ControlRecord。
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
            """处理查看器按键：W/S 调整目标速度，R 请求下一轮重置模型。

            参数：
                keycode: MuJoCo 查看器传入的按键编码，函数会转成小写字符判断。
            """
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
                            observed = replace(delayed, age_s=age_ms / 1000.0)
                            leg_targets, wheel_targets = self.controller.act(observed)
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
