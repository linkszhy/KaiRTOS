"""12-DOF 统一 C++ 接口的 Python/ctypes 与真实 MuJoCo 集成测试。"""

from __future__ import annotations

import math
import os
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import numpy as np
    from hal.sim.wheelleg.cpp_controller import CppVelocityController
    from hal.sim.wheelleg.model import WheelLegModel
    from hal.sim.wheelleg.simulation import SimulationConfig, WheelLegSimulation
    from hal.sim.wheelleg.unified_controller import UnifiedCppController
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(
            "FAIL unified controller tests: required dependency is missing: "
            f"{exc}",
            file=sys.stderr,
        )
        raise SystemExit(2)
    print(f"SKIP unified controller tests: {exc}")
    raise SystemExit(0)


def check(condition, message):
    """断言测试条件，失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def close(actual, expected, tol=1e-9):
    """判断实际值和期望值的绝对误差是否在容差内。

    参数：
        actual: 实际值。
        expected: 期望值。
        tol: 允许绝对误差，默认 1e-9。
    返回：
        误差在容差内返回 True。
    """
    return abs(float(actual) - float(expected)) <= tol


def test_info_and_equivalence():
    """核对新接口的 12-DOF 配置，并与旧实现在同一真实观测上逐项比对动作。"""
    model = WheelLegModel()
    observation = model.observe()
    info = UnifiedCppController().config_dict
    check(info["dof"] == 12 and info["leg_joint_count"] == 8, "默认统一配置应为 12-DOF")
    check(info["wheel_joint_count"] == 4 and not info["hip_abduction_actuated"],
          "12-DOF 应固定髋外展并保留四个轮")
    check(close(info["kp"], 2.0) and close(info["radius_m"], 0.10), "默认增益/半径")

    unified = UnifiedCppController()
    legacy = CppVelocityController()
    unified.linear_velocity_mps = 0.2
    legacy.linear_velocity_mps = 0.2
    legs_new, wheels_new = unified.act(observation)
    legs_old, wheels_old = legacy.act(observation)
    check(np.allclose(legs_new, legs_old, atol=1e-12), "新旧腿目标输出应一致")
    check(np.allclose(wheels_new, wheels_old, atol=1e-12), "新旧轮目标输出应一致")
    check(np.allclose(legs_new[[0, 3, 6, 9]], 0.0), "固定外展位保持 0 目标")
    check(np.allclose(wheels_new, 2.4, atol=1e-12), "前馈 2.0 + 初始反馈 0.4")
    check(unified.last_diagnostics is not None, "成功调用应有诊断")
    check(close(unified.last_diagnostics.observed_vx_mps, 0.0), "估计器提供的前进速度")
    check(model.observe().wheel_contact_mask == 0b1111, "真实模型四轮接地位图")
    unified.close()
    unified.close()
    print("PASS unified info / old-new same-input equivalence / closed handle")


def test_invalid_state_and_stale_observation():
    """从真实观测构造 NaN、负年龄和过期帧，确认 C++ 状态校验拒绝且不污染输出。"""
    model = WheelLegModel()
    observation = model.observe()
    controller = UnifiedCppController()
    controller.linear_velocity_mps = 0.2
    legs_before, wheels_before = controller.act(observation)
    controller.act(observation)

    nan_velocity = np.array(observation.base_linear_velocity_mps, copy=True)
    nan_velocity[0] = float("nan")
    invalid_cases = (
        (replace(observation, base_linear_velocity_mps=nan_velocity), "invalid_state"),
        (replace(observation, age_s=0.1001), "stale_observation"),
    )
    for invalid_observation, expected_status in invalid_cases:
        try:
            controller.act(invalid_observation)
        except ValueError as exc:
            check(expected_status in str(exc), f"错误信息应包含 {expected_status}: {exc}")
        else:
            raise AssertionError(f"非法输入 {expected_status} 被接受")
        check(controller.last_diagnostics is None, "失败调用不得保留旧诊断")
    legs_after, wheels_after = controller.act(observation)
    check(np.array_equal(legs_before, legs_after) and np.array_equal(wheels_before, wheels_after),
          "失败调用后同一有效观测应恢复完全相同的动作")
    try:
        replace(observation, age_s=-0.001)
        controller.act(replace(observation, age_s=-0.001))
    except ValueError:
        pass
    else:
        raise AssertionError("负观测年龄应被拒绝")

    for overrides in ({"kp": -1.0}, {"correction_limit_rad_s": -0.1},
                      {"wheel_limit_rad_s": 0.0}, {"kp": float("nan")}):
        try:
            UnifiedCppController(**overrides)
        except ValueError:
            pass
        else:
            raise AssertionError(f"非法增益覆盖被接受：{overrides}")
    try:
        UnifiedCppController(dof=13)
    except ValueError:
        pass
    else:
        raise AssertionError("不支持的 DOF 被接受")
    controller.reset()
    check(controller.linear_velocity_mps == 0.0 and controller.last_diagnostics is None,
          "reset 清除指令与诊断")
    controller.close()
    print("PASS unified invalid state / stale observation / action isolation / reset")


def test_real_12dof_closed_loop():
    """真实运行 12-DOF 模型 + 统一反馈 + 40 ms 延迟并检查轮接触和观测年龄。"""
    controller = UnifiedCppController()
    controller.linear_velocity_mps = 0.2
    model = WheelLegModel()
    simulation = WheelLegSimulation(
        model=model,
        controller=controller,
        config=SimulationConfig(duration_s=2.0, observation_delay_s=0.040),
    )
    result = simulation.run_headless()
    check(result.result == "UPRIGHT", "12-DOF 统一控制器闭环应保持直立")
    check(result.control_updates == 100, "控制更新次数")
    check(close(result.max_observation_age_ms, 40.0), "观测年龄应精确为量化延迟")
    check(result.peak_tilt_deg < 2.0 and result.min_base_z_m > 0.40, "姿态/高度验收")
    check(model.observe().wheel_contact_mask == 0b1111, "闭环后四轮保持接地")
    check(controller.last_diagnostics is not None, "闭环诊断")
    check(close(controller.last_diagnostics.target_vx_mps, 0.2), "目标诊断速度")
    controller.close()
    print("PASS unified 12-DOF real MuJoCo / forward, 40 ms age, four-wheel contact")


def test_dll_load_does_not_block_mujoco_model_reload():
    """在独立进程里先加载 DLL 再连续构建两个 MuJoCo 模型，抓住 Windows 导出冲突。

    返回后不会把卡死的子进程留给测试；20 秒超时明确报为原生库兼容回归。
    """
    probe = (
        "import sys; sys.path.insert(0, '.'); "
        "from hal.sim.wheelleg.model import WheelLegModel; "
        "from hal.sim.wheelleg.unified_controller import UnifiedCppController; "
        "first=WheelLegModel(); c=UnifiedCppController(); c.close(); del first, c; "
        "second=WheelLegModel(); print('PASS', second.dof)"
    )
    try:
        completed = subprocess.run(
            [sys.executable, "-u", "-c", probe],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=20,
        )
    except subprocess.TimeoutExpired as exc:
        raise AssertionError(
            "加载动态库后 MuJoCo 模型重建超时：检查 Windows DLL 是否导出受限"
        ) from exc
    check(
        completed.returncode == 0 and "PASS 12" in completed.stdout,
        "加载统一控制器 DLL 后连续加载两个 MuJoCo 模型失败："
        f"exit={completed.returncode} stdout={completed.stdout!r} stderr={completed.stderr[-500:]!r}",
    )
    print("PASS DLL-load + MuJoCo model reload compatibility on this platform")


def main():
    """运行统一 C++ 接口的 Python 适配与真实闭环回归。"""
    test_info_and_equivalence()
    test_invalid_state_and_stale_observation()
    test_real_12dof_closed_loop()
    test_dll_load_does_not_block_mujoco_model_reload()
    print("PASS wheelleg 12-DOF unified controller integration")


if __name__ == "__main__":
    main()
