"""12-DOF 统一 C++ 接口的 Python/ctypes 与真实 MuJoCo 集成测试。"""

from __future__ import annotations

import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import mujoco
    import numpy as np
    from hal.sim.wheelleg.constants import MJCF_12DOF_DIR, WHEEL_JOINT_NAMES
    from hal.sim.wheelleg.cpp_controller import CppVelocityController
    from hal.sim.wheelleg.model import WheelLegModel
    from hal.sim.wheelleg.simulation import (
        CSV_COLUMNS,
        SimulationConfig,
        WheelLegSimulation,
        _body_velocity,
    )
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


def test_contact_mask_on_raised_platform():
    """在独立 10 cm 高平台上，四轮支撑必须被识别，不能只看 geom 名为 floor 的接触。"""
    scene_path = MJCF_12DOF_DIR / "scene.xml"
    original = scene_path.read_text(encoding="utf-8")
    platform = (
        '    <geom name="raised_platform" type="box" pos="0 0 0.05" '
        'size="2 2 0.05" friction="0.8 0.05 0.01"/>\n'
    )
    if "</worldbody>" not in original:
        raise AssertionError("12-DOF scene is missing worldbody close tag")
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", suffix=".xml",
            prefix="_wheelleg_platform_test_", dir=MJCF_12DOF_DIR, delete=False,
        ) as stream:
            temporary_path = Path(stream.name)
            stream.write(original.replace("</worldbody>", platform + "  </worldbody>"))
        model = WheelLegModel(scene_xml=temporary_path, profile="12dof")
        model.reset()
        model.data.qpos[model._base_qpos_adr + 2] += 0.10
        mujoco.mj_forward(model.model, model.data)
        observation = model.observe()
        check(observation.wheel_contact_mask == 0b1111,
              f"10 cm 平台上应检测四轮支撑，实际 mask={observation.wheel_contact_mask:04b}")
        check(all(abs(float(model.data.actuator_force[
            model.actuator_ids[name]])) >= 0.0 for name in WHEEL_JOINT_NAMES),
            "平台接触工况应产生真实执行器力")
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)
    print("PASS raised 10 cm platform / four-wheel support mask=1111")


def test_per_actuator_torque_saturation_mask():
    """把四个轮实际 forcerange 限到 ±2 N·m，饱和位图必须反映这四个执行器。"""
    model = WheelLegModel()
    for name in WHEEL_JOINT_NAMES:
        actuator_id = model.actuator_ids[name]
        model.model.actuator_forcelimited[actuator_id] = 1
        model.model.actuator_forcerange[actuator_id, :] = [-2.0, 2.0]
    model.reset()
    model.set_action([0.0, 0.550, -1.125] * 4, [10.0] * 4)
    model.step()
    observation = model.observe()
    wheel_bits = sum(1 << reference for reference in range(12, 16))
    check((observation.motor_saturated_mask & wheel_bits) == wheel_bits,
          "四轮 2 N·m 上限下应置位 wheel bits 12..15，"
          f"实际 mask=0x{observation.motor_saturated_mask:04x}")
    actual_wheel_torques = [
        abs(float(model.data.actuator_force[model.actuator_ids[name]]))
        for name in WHEEL_JOINT_NAMES
    ]
    check(all(abs(value - 2.0) < 1e-6 for value in actual_wheel_torques),
          f"四轮实际力矩应达到 2 N·m：{actual_wheel_torques}")
    print("PASS per-actuator torque limit / wheel_mask=1111 at 2 N·m")


def test_velocity_log_matches_controller_diagnostic():
    """俯仰 20° 时 CSV observed_vx 必须取 C++ 诊断的机体系速度，而非偏航投影。"""
    model = WheelLegModel()
    observation = model.observe()
    pitch_rad = math.radians(20.0)
    half = pitch_rad / 2.0
    quaternion = np.array([math.cos(half), 0.0, math.sin(half), 0.0])
    world_velocity = np.array([0.2, 0.0, 0.1])
    tilted = replace(
        observation,
        base_quaternion_wxyz=quaternion,
        base_linear_velocity_mps=world_velocity,
        pitch_rad=pitch_rad,
        roll_rad=0.0,
        yaw_rad=0.0,
        age_s=0.04,
    )
    controller = UnifiedCppController()
    controller.linear_velocity_mps = 0.2
    _, wheel_targets = controller.act(tilted)
    diagnostics = controller.last_diagnostics
    body_velocity = _body_velocity(tilted)
    check(diagnostics is not None and close(body_velocity[0], diagnostics.observed_vx_mps),
          "Python 真值投影必须与 C++ 状态估计器的机体系 vx 一致")
    yaw_only = math.cos(0.0) * world_velocity[0] + math.sin(0.0) * world_velocity[1]
    check(abs(yaw_only - diagnostics.observed_vx_mps) > 0.04,
          "20° 俯仰下两种速度定义应有可观察差异")
    simulation = WheelLegSimulation(
        model=model,
        controller=controller,
        config=SimulationConfig(duration_s=0.1),
    )
    record = simulation._record(tilted, tilted, wheel_targets, 40.0)
    check(close(record.observed_vx_mps, diagnostics.observed_vx_mps),
          "CSV observed_vx_mps 应直接等于控制器诊断")
    check(close(record.forward_vx_mps, body_velocity[0]), "真值 forward_vx 应为机体系 x 速度")
    check(close(record.vx_mps, 0.2), "世界系 vx_mps 仍保留")
    check(close(record.body_vx_mps, body_velocity[0]) and
          close(record.body_vy_mps, body_velocity[1]) and
          close(record.body_vz_mps, body_velocity[2]), "CSV 应保留完整体系三分量")
    for column in ("observed_vx_mps", "vx_mps", "body_vx_mps", "body_vy_mps", "body_vz_mps"):
        check(column in CSV_COLUMNS and column in record.as_row(), f"CSV 缺少列 {column}")
    controller.close()
    print(
        "PASS velocity definition / world_vx=0.20000, body_vx="
        f"{diagnostics.observed_vx_mps:.5f}, yaw_only=0.20000, CSV matches diagnostic"
    )


def test_cli_controller_matches_profile_dof():
    """CLI 的 16-DOF profile 必须创建 dof=16 的统一控制器；12-DOF 同理。"""
    import hal.sim.wheelleg.__main__ as cli
    from hal.sim.wheelleg import unified_controller as module

    original = module.UnifiedCppController
    seen_dofs = []

    class SpyController(original):
        """记录 CLI 实际传入的 dof，再执行真实 C++ 控制器。"""

        def __init__(self, *args, **kwargs):
            """保存构造时的 dof 参数并调用真实构造函数。

            参数：
                *args: 透传给 UnifiedCppController 的位置参数。
                **kwargs: 透传给 UnifiedCppController 的关键字参数。
            """
            seen_dofs.append(kwargs.get("dof"))
            super().__init__(*args, **kwargs)

    module.UnifiedCppController = SpyController
    try:
        for profile, expected_dof in (("16dof_reference", 16), ("12dof", 12)):
            with contextlib.redirect_stdout(io.StringIO()):
                code = cli.main([
                    "--controller", "unified", "--profile", profile,
                    "--vx", "0.2", "--seconds", "0.1",
                ])
            check(code == 0, f"{profile} CLI 运行失败")
            check(seen_dofs[-1] == expected_dof,
                  f"{profile} 应由 dof={expected_dof} 控制器驱动，实际 {seen_dofs[-1]}")
    finally:
        module.UnifiedCppController = original
    check(seen_dofs == [16, 12], f"控制器 DOF 序列不正确：{seen_dofs}")
    print("PASS CLI profile-to-controller DOF / 16dof_reference -> 16, 12dof -> 12")


def main():
    """运行统一 C++ 接口的 Python 适配与真实闭环回归。"""
    test_info_and_equivalence()
    test_invalid_state_and_stale_observation()
    test_real_12dof_closed_loop()
    test_dll_load_does_not_block_mujoco_model_reload()
    test_contact_mask_on_raised_platform()
    test_per_actuator_torque_saturation_mask()
    test_velocity_log_matches_controller_diagnostic()
    test_cli_controller_matches_profile_dof()
    print("PASS wheelleg 12-DOF unified controller integration")


if __name__ == "__main__":
    main()
