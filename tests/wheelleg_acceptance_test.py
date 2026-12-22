"""Phase-1 验收器与仿真末步判定的真实 MuJoCo 回归测试。

本文件专门复现审计指出的两个问题：

1. 配置了 80 ms 延迟，但程序错误地始终选最新观测时，旧验收仍会通过。
2. 最后一个物理步发生后不再进入下一轮循环，旧 ``run_headless`` 会漏掉
   该步造成的机身跌落或倾角越界。
"""

from __future__ import annotations

import math
import os
import sys
from collections import deque
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import mujoco
    from hal.sim.wheelleg.control import StanceDriveController  # noqa: E402
    from hal.sim.wheelleg.experiments import (  # noqa: E402
        ExperimentSpec,
        OBSERVATION_AGE_TOLERANCE_MS,
        _acceptance_failures,
        _build_experiment_metrics,
    )
    from hal.sim.wheelleg.model import WheelLegModel  # noqa: E402
    from hal.sim.wheelleg.simulation import (  # noqa: E402
        SimulationConfig,
        WheelLegSimulation,
    )
    from hal.sim.wheelleg.unified_controller import UnifiedCppController  # noqa: E402
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(
            "FAIL wheelleg acceptance tests: required MuJoCo dependency is missing: "
            f"{exc}",
            file=sys.stderr,
        )
        raise SystemExit(2)
    print(f"SKIP wheelleg acceptance tests: {exc}")
    raise SystemExit(0)


def check(condition, message):
    """断言一个测试条件，失败时抛出带定位说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def close(actual, expected, tol=1e-6):
    """判断实际值和期望值的绝对误差是否在容差内。

    参数：
        actual: 实际测得值。
        expected: 期望值。
        tol: 允许的绝对误差，默认 1e-6。
    返回：
        误差不超过容差时返回 True。
    """
    return abs(float(actual) - float(expected)) <= tol


class LatestObservationFaultSimulation(WheelLegSimulation):
    """故障注入：忽略配置的延迟，历史队列永远只保留最新一帧。"""

    def _new_history(self):
        """返回长度为 1 的队列，模拟“延迟参数失效、始终使用最新观测”的回归。"""
        return deque(maxlen=1)


class FinalStepFaultModel(WheelLegModel):
    """故障注入模型：仅在最后一次物理步后改写状态，用来检验末步判定。"""

    def __init__(
        self,
        total_steps: int,
        *,
        final_height_m: float | None = None,
        final_roll_deg: float | None = None,
    ) -> None:
        """保存故障注入条件和目标步数，再加载正常上游模型。

        参数：
            total_steps: 本次仿真预计执行的物理步总数。
            final_height_m: 最后一步后强制写入的机身高度，单位 m；None 表示不改高度。
            final_roll_deg: 最后一步后强制写入的横滚角，单位度；None 表示不改姿态。
        """
        self.total_steps = total_steps
        self.final_height_m = final_height_m
        self.final_roll_deg = final_roll_deg
        self._completed_steps = 0
        super().__init__()

    def reset(self) -> None:
        """重置真实模型，并把已执行物理步计数清零。"""
        super().reset()
        self._completed_steps = 0

    def step(self) -> None:
        """推进一个真实物理步；仅在最后一步之后注入指定末态并刷新运动学。"""
        super().step()
        self._completed_steps += 1
        if self._completed_steps != self.total_steps:
            return

        base = self._base_qpos_adr
        if self.final_height_m is not None:
            self.data.qpos[base + 2] = self.final_height_m
        if self.final_roll_deg is not None:
            half_angle = math.radians(self.final_roll_deg) / 2.0
            self.data.qpos[base + 3:base + 7] = (
                math.cos(half_angle),
                math.sin(half_angle),
                0.0,
                0.0,
            )
        mujoco.mj_forward(self.model, self.data)


def test_delay_acceptance_rejects_latest_observation_fault():
    """用真实 MuJoCo 对比正确 80 ms 延迟与“始终最新帧”故障的验收结果。"""
    spec = ExperimentSpec(
        "injected_latest_frame",
        target_vx_mps=0.2,
        duration_s=2.0,
        delay_ms=80.0,
    )
    expected_age_ms = 80.0

    controller = UnifiedCppController()
    controller.linear_velocity_mps = spec.target_vx_mps
    correct_simulation = WheelLegSimulation(
        model=WheelLegModel(),
        controller=controller,
        config=SimulationConfig(
            duration_s=spec.duration_s,
            observation_delay_s=spec.delay_ms / 1000.0,
        ),
    )
    correct_result = correct_simulation.run_headless()
    correct = _build_experiment_metrics(
        spec, correct_result, 2.0, 2.0, expected_age_ms
    )
    check(correct.acceptance_passed, f"正确延迟工况未通过：{correct.failed_criteria}")
    check(
        close(correct.max_observation_age_ms, expected_age_ms),
        "正确工况应实际用到 80 ms 延迟帧",
    )
    check(
        correct.observation_age_mismatch_updates == 0,
        "正确工况稳态窗口不应出现观测年龄偏差",
    )

    fault_controller = UnifiedCppController()
    fault_controller.linear_velocity_mps = spec.target_vx_mps
    fault_simulation = LatestObservationFaultSimulation(
        model=WheelLegModel(),
        controller=fault_controller,
        config=SimulationConfig(
            duration_s=spec.duration_s,
            observation_delay_s=spec.delay_ms / 1000.0,
        ),
    )
    fault_result = fault_simulation.run_headless()
    faulty = _build_experiment_metrics(
        spec, fault_result, 2.0, 2.0, expected_age_ms
    )
    check(
        close(faulty.max_observation_age_ms, 0.0),
        "故障仿真应实际只使用 0 ms 最新帧",
    )
    check(not faulty.acceptance_passed, "始终使用最新帧的故障必须被验收器拒绝")
    check(
        any("max_observation_age_ms" in item for item in faulty.failed_criteria),
        f"验收失败原因缺少最大观测年龄不一致：{faulty.failed_criteria}",
    )
    check(
        any(
            "observation_age_mismatch_updates" in item
            for item in faulty.failed_criteria
        ),
        f"验收失败原因缺少稳态逐周期年龄偏差：{faulty.failed_criteria}",
    )
    expected_mismatch_updates = sum(
        1
        for record in fault_result.records
        if record.t_ms >= expected_age_ms - 1e-9
    )
    check(
        faulty.observation_age_mismatch_updates == expected_mismatch_updates,
        "达到 80 ms 后每个控制周期都应计入年龄不一致，期望 "
        f"{expected_mismatch_updates} 次",
    )

    # 单独验证“最大年龄碰巧达到 80 ms，但稳态中混入一次 0 ms 帧”也会失败。
    mixed = replace(correct, observation_age_mismatch_updates=1)
    mixed_failures = _acceptance_failures(spec, mixed)
    check(
        any("observation_age_mismatch_updates" in item for item in mixed_failures),
        "单周期年龄偏差必须被拒绝",
    )
    check(
        close(faulty.max_observation_age_ms, 0.0)
        and correct.max_observation_age_ms > faulty.max_observation_age_ms,
        "故障注入应真实降低控制器看到的观测年龄",
    )
    print(
        "PASS delay acceptance / 80 ms -> "
        f"correct_age={correct.max_observation_age_ms:.1f} ms, "
        f"injected_latest_age={faulty.max_observation_age_ms:.1f} ms, "
        f"rejected={not faulty.acceptance_passed}, "
        f"age_mismatches={faulty.observation_age_mismatch_updates}"
    )


def test_final_physics_step_participates_in_fall_decision():
    """真实仿真最后一步注入低高度和倾倒角，确认结果、最低高度和峰值都包含末态。"""
    duration_s = 0.1
    physics_dt_s = 0.002
    total_steps = int(round(duration_s / physics_dt_s))

    model = FinalStepFaultModel(total_steps, final_height_m=0.10)
    result = WheelLegSimulation(
        model=model,
        controller=StanceDriveController(),
        config=SimulationConfig(duration_s=duration_s),
    ).run_headless()
    check(result.result == "FELL", "最后一步高度降至 0.10 m 必须判为 FELL")
    check(close(result.final_z_m, 0.10), "最终高度应为注入的 0.10 m")
    check(result.min_base_z_m <= 0.10 + 1e-9, "最低机身高度必须包含最终状态")
    check(result.peak_tilt_deg >= 0.0, "峰值倾角应为有限值")

    model = FinalStepFaultModel(total_steps, final_roll_deg=45.0)
    result = WheelLegSimulation(
        model=model,
        controller=StanceDriveController(),
        config=SimulationConfig(duration_s=duration_s),
    ).run_headless()
    check(result.result == "FELL", "最后一步横滚 45° 必须判为 FELL")
    check(
        result.peak_tilt_deg >= 45.0 - 1e-6,
        f"峰值倾角必须包含最终状态，得到 {result.peak_tilt_deg}",
    )

    # 未越过跌倒阈值的末态也必须进入最低高度和峰值统计。
    model = FinalStepFaultModel(
        total_steps,
        final_height_m=0.41,
        final_roll_deg=1.5,
    )
    result = WheelLegSimulation(
        model=model,
        controller=StanceDriveController(),
        config=SimulationConfig(duration_s=duration_s),
    ).run_headless()
    check(result.result == "UPRIGHT", "未越过跌倒阈值的末态不应误报 FELL")
    check(result.min_base_z_m <= 0.41 + 1e-9, "最低高度应包含未跌倒的最终状态")
    check(result.peak_tilt_deg >= 1.5 - 1e-6, "峰值倾角应包含未跌倒的最终状态")
    print(
        "PASS final-step fall check / injected_z=0.10 m -> FELL, "
        "injected_roll=45 deg -> FELL, final non-fall extrema included"
    )


def main():
    """依次运行观测延迟验收和物理末步判定两组真实仿真回归。"""
    print(
        f"mujoco={mujoco.__version__} age_tolerance_ms="
        f"{OBSERVATION_AGE_TOLERANCE_MS:g}"
    )
    test_delay_acceptance_rejects_latest_observation_fault()
    test_final_physics_step_participates_in_fall_decision()
    print("PASS wheelleg acceptance and final-step regression")


if __name__ == "__main__":
    try:
        main()
    except ImportError as exc:
        if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
            print(
                "FAIL wheelleg acceptance tests: required dependency is missing: "
                f"{exc}",
                file=sys.stderr,
            )
            raise SystemExit(2)
        print(f"SKIP wheelleg acceptance tests: {exc}")
        raise SystemExit(0)
