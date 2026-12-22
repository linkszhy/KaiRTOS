"""不打开窗口验证可视化测试状态机：分帧推进结果必须与正式无窗口仿真一致。"""

from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import mujoco
    from hal.sim.wheelleg.constants import CONTROL_PERIOD_S
    from hal.sim.wheelleg.experiments import (
        PHASE1_EXPERIMENTS,
        _build_experiment_metrics,
        expected_observation_age_ms,
    )
    from hal.sim.wheelleg.model import WheelLegModel
    from hal.sim.wheelleg.simulation import SimulationConfig, WheelLegSimulation
    from hal.sim.wheelleg.unified_controller import UnifiedCppController
    from hal.sim.wheelleg.visual_tests import (
        VisualTestSession,
        format_console_result,
        format_hud,
    )
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(
            "FAIL wheelleg visual session test: required dependency is missing: "
            f"{exc}",
            file=sys.stderr,
        )
        raise SystemExit(2)
    print(f"SKIP wheelleg visual session test: {exc}")
    raise SystemExit(0)


def check(condition, message):
    """断言测试条件，失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时输出的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def close(actual, expected, tol=1e-9):
    """判断实际值与期望值的绝对误差是否不超过容差。

    参数：
        actual: 实际测得值。
        expected: 期望值。
        tol: 允许的绝对误差，默认 1e-9。
    返回：
        误差在容差内时返回 True。
    """
    return abs(float(actual) - float(expected)) <= tol


def test_visual_session_matches_headless_experiment():
    """让 40 ms 延迟工况分别走无窗口与可视化分帧路径，比较全部关键指标。"""
    spec = next(
        item for item in PHASE1_EXPERIMENTS
        if item.name == "delay_40ms_forward_0p2"
    )

    model = WheelLegModel()
    expected_age_ms = expected_observation_age_ms(spec, model.physics_dt)
    check(close(expected_age_ms, 40.0), "40 ms 延迟应量化为 40.0 ms")
    controller = UnifiedCppController()
    controller.linear_velocity_mps = spec.target_vx_mps
    simulation = WheelLegSimulation(
        model=model,
        controller=controller,
        config=SimulationConfig(
            duration_s=spec.duration_s,
            control_period_s=CONTROL_PERIOD_S,
            observation_delay_s=spec.delay_ms / 1000.0,
        ),
    )
    result = simulation.run_headless()
    config = controller.config_dict
    reference = _build_experiment_metrics(
        spec=spec,
        result=result,
        kp=float(config["kp"]),
        correction_limit_rad_s=float(config["correction_limit_rad_s"]),
        expected_observation_age_ms=expected_age_ms,
    )

    session = VisualTestSession(specs=(spec,), dwell_s=0.0)
    running_hud = format_hud(session, 0.0)
    check("STATUS: RUNNING" in running_hud, "运行中的 HUD 应显示 RUNNING")
    check(spec.name in running_hud, "HUD 应显示当前工况名")
    metrics = session.run_current_case()
    check(session.all_completed, "单工况会话结束后应为全部完成")
    check(metrics.acceptance_passed, f"可视化会话的 40 ms 工况未通过：{metrics.failed_criteria}")
    check(metrics.result == reference.result, "可视化与无窗口仿真结论应一致")
    check(metrics.control_updates == reference.control_updates, "控制更新次数应一致")
    check(close(metrics.peak_tilt_deg, reference.peak_tilt_deg), "峰值倾角应一致")
    check(close(metrics.min_base_z_m, reference.min_base_z_m), "最低机身高度应一致")
    check(close(metrics.mean_forward_vx_last_1s,
                reference.mean_forward_vx_last_1s), "稳态速度应一致")
    check(close(metrics.max_observation_age_ms, 40.0), "应实际使用 40.0 ms 延迟帧")
    check(metrics.observation_age_mismatch_updates == 0, "应无误报年龄偏差")

    final_hud = format_hud(session, 0.0)
    check("RESULT: PASS" in final_hud, "结束 HUD 应显示 PASS")
    check("ALL CASES COMPLETE" in final_hud, "全部完成时 HUD 应给出提示")
    console = format_console_result(metrics, 0, 1)
    check("[1/1 PASS]" in console and spec.name in console, "终端摘要应含序号与 PASS")
    check(not session.next_case(), "最后一组不应再切换到不存在的下一组")
    session.restart()
    check(session.case_index == 0 and not session.results, "R 重播应清空结果并回到第一组")
    check(not session.case_done, "重播后第一组应重新处于运行中")
    print(
        "PASS visual test session / 10 cases configured, 40 ms case matches "
        f"headless ({metrics.control_updates} updates, obs_age="
        f"{metrics.max_observation_age_ms:.1f} ms)"
    )


def main():
    """运行可视化会话的无窗口回归并报告 MuJoCo 版本。"""
    print(f"mujoco={mujoco.__version__} cases={len(PHASE1_EXPERIMENTS)}")
    test_visual_session_matches_headless_experiment()
    print("PASS wheelleg visual session")


if __name__ == "__main__":
    main()
