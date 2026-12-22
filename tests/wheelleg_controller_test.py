"""轮腿 Phase-1 控制器的 Python/ctypes 与 MuJoCo 闭环回归测试。

原生 C++ 测试由 ``build/wheelleg_velocity_test`` 完成；本脚本验证动态库
在 Python 中的实际调用、观察适配、CSV 诊断列以及闭环行驶结果。
没有 NumPy/MuJoCo 时按项目既有约定跳过可选集成部分。
"""

from __future__ import annotations

import csv
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import numpy as np
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(
            "FAIL wheelleg controller tests: required NumPy dependency is missing: "
            f"{exc}",
            file=sys.stderr,
        )
        raise SystemExit(2)
    print(f"SKIP wheelleg controller tests: {exc}")
    raise SystemExit(0)

from hal.sim.wheelleg.constants import (  # noqa: E402
    DEFAULT_LEG_POSITION_RAD,
    MAX_WHEEL_VELOCITY_RAD_S,
    PROFILE_16DOF_REFERENCE,
    WHEEL_RADIUS_M,
)
from hal.sim.wheelleg.cpp_controller import (  # noqa: E402
    CppControllerLibraryError,
    CppVelocityController,
    default_library_path,
)


def check(condition, message):
    """断言一个测试条件；失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的布尔条件。
        message: 失败时附加到 AssertionError 的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def close(actual, expected, tol=1e-9):
    """判断实际值与期望值的绝对误差是否不超过 tol。

    参数：
        actual: 实际测得的数值。
        expected: 期望数值。
        tol: 允许的绝对误差，默认 1e-9。
    返回：
        绝对误差在容差内时返回 True。
    """
    return abs(float(actual) - float(expected)) <= tol


def fake_observation(vx=0.0, vy=0.0, yaw_rad=0.0):
    """构造只含适配层所需字段的假观测，不启动 MuJoCo。

    参数：
        vx: 世界系 x 方向线速度，单位 m/s。
        vy: 世界系 y 方向线速度，单位 m/s。
        yaw_rad: 车身偏航角，单位 rad。
    返回：
        带 base_linear_velocity_mps 和 yaw_rad 属性的轻量对象。
    """

    return SimpleNamespace(
        base_linear_velocity_mps=np.array([vx, vy, 0.0], dtype=np.float64),
        yaw_rad=yaw_rad,
    )


def test_defaults_and_library_errors():
    """核对默认配置与仿真常量一致，并确认缺失动态库会给出加载错误。"""
    check(default_library_path().is_file(), "构建目录缺少控制器动态库")
    controller = CppVelocityController()
    config = controller.config_dict
    check(close(config["radius_m"], WHEEL_RADIUS_M), "默认轮半径应对齐仿真")
    check(
        close(config["wheel_limit_rad_s"], MAX_WHEEL_VELOCITY_RAD_S),
        "默认轮速上限应对齐仿真",
    )
    check(
        tuple(config["stance_rad"]) == tuple(DEFAULT_LEG_POSITION_RAD),
        "默认站姿应对齐训练模型",
    )
    check(close(config["kp"], 2.0), "默认 Kp")
    check(close(config["correction_limit_rad_s"], 2.0), "默认校正上限")

    try:
        CppVelocityController(library_path=ROOT / "build" / "does-not-exist.so")
    except CppControllerLibraryError:
        pass
    else:
        raise AssertionError("缺失动态库应给出可操作的加载错误")
    print("PASS ctypes defaults / library errors / contract alignment")


def test_feedback_limits_and_diagnostics():
    """通过真实 ctypes 调用核对前馈/反馈、两级限幅和诊断量。"""
    controller = CppVelocityController()
    controller.linear_velocity_mps = 0.2
    legs, wheels = controller.act(fake_observation(vx=0.1))
    check(np.allclose(legs, DEFAULT_LEG_POSITION_RAD), "腿目标必须保持默认站姿")
    check(np.allclose(wheels, 2.2), "前馈 2.0 + 反馈 0.2")
    diagnostics = controller.last_diagnostics
    check(diagnostics is not None, "成功调用后应保存诊断量")
    check(close(diagnostics.feedforward_rad_s, 2.0), "诊断前馈")
    check(close(diagnostics.feedback_rad_s, 0.2), "诊断反馈")
    check(close(diagnostics.unsaturated_wheel_rad_s, 2.2), "诊断限幅前轮速")
    check(not diagnostics.wheel_saturated, "正常工况未饱和")
    check(diagnostics.target_vx_mps == 0.2, "诊断目标速度")
    check(close(diagnostics.observed_vx_mps, 0.1), "诊断延迟观测速度")

    saturated_feedback = CppVelocityController(
        kp=100.0, correction_limit_rad_s=0.5
    )
    saturated_feedback.linear_velocity_mps = 0.2
    _, wheels = saturated_feedback.act(fake_observation(vx=0.0))
    check(np.allclose(wheels, 2.5), "反馈先被校正上限限制为 0.5 rad/s")
    check(not saturated_feedback.last_diagnostics.wheel_saturated, "仅反馈限幅")

    wheel_limited = CppVelocityController(kp=0.0, correction_limit_rad_s=0.0)
    wheel_limited.linear_velocity_mps = 2.0
    _, wheels = wheel_limited.act(fake_observation(vx=2.0))
    check(np.allclose(wheels, 13.0), "最终轮速正上限")
    check(wheel_limited.last_diagnostics.wheel_saturated, "最终轮速饱和标志")
    check(close(wheel_limited.last_diagnostics.unsaturated_wheel_rad_s, 20.0),
          "饱和时仍保留限幅前诊断")

    wheel_limited.linear_velocity_mps = -2.0
    _, wheels = wheel_limited.act(fake_observation(vx=-2.0))
    check(np.allclose(wheels, -13.0), "最终轮速负下限")
    check(all(math.isfinite(float(value)) for value in wheels), "输出必须有限")
    print("PASS ctypes control law / correction and wheel limits / diagnostics")


def test_observation_adaptation_and_rejections():
    """核对车身系速度投影、非法观测/目标/配置拒绝以及失败后的状态隔离。"""
    controller = CppVelocityController()
    controller.linear_velocity_mps = 0.2

    # 机身绕 z 轴转了 90 度时，世界 y 的正速度才是车身前进速度。
    _, wheels = controller.act(fake_observation(vx=0.0, vy=0.1, yaw_rad=math.pi / 2))
    check(np.allclose(wheels, 2.2), "车身系投影后的 vx 应进入闭环反馈")
    check(close(controller.last_diagnostics.observed_vx_mps, 0.1), "投影后的诊断 vx")

    # 世界 x 速度在 90 度偏航下沿车身侧向，不应被误当成前进速度。
    _, wheels = controller.act(fake_observation(vx=0.1, vy=0.0, yaw_rad=math.pi / 2))
    check(np.allclose(wheels, 2.4), "侧向速度不应成为前进反馈")
    check(close(controller.last_diagnostics.observed_vx_mps, 0.0), "侧向投影为零")

    for invalid_observation in (
        fake_observation(vx=float("nan")),
        fake_observation(vy=float("inf")),
        fake_observation(yaw_rad=float("inf")),
        SimpleNamespace(base_linear_velocity_mps=np.zeros(2), yaw_rad=0.0),
    ):
        try:
            controller.act(invalid_observation)
        except ValueError:
            pass
        else:
            raise AssertionError("非法观测必须被适配层拒绝")
        check(controller.last_diagnostics is None, "失败调用不得保留旧诊断")

    for invalid_target in (float("nan"), float("inf"), -float("inf")):
        try:
            controller.linear_velocity_mps = invalid_target
        except ValueError:
            pass
        else:
            raise AssertionError("非有限目标速度必须被拒绝")

    # 失败调用不能覆盖上一动作的 ctypes 缓冲区，随后成功调用应重新写入。
    controller.linear_velocity_mps = 0.2
    _, wheels_before = controller.act(fake_observation(vx=0.1))
    try:
        controller.act(fake_observation(vx=float("nan")))
    except ValueError:
        pass
    _, wheels_after = controller.act(fake_observation(vx=0.1))
    check(np.array_equal(wheels_before, wheels_after), "失败调用不得污染控制器输出")

    controller.reset()
    check(controller.linear_velocity_mps == 0.0, "reset 清除速度指令")
    check(controller.last_diagnostics is None, "reset 清除诊断量")

    for overrides in (
        {"radius_m": 0.0},
        {"radius_m": float("nan")},
        {"kp": -0.1},
        {"kp": float("inf")},
        {"correction_limit_rad_s": -0.1},
        {"wheel_limit_rad_s": 0.0},
    ):
        try:
            CppVelocityController(**overrides)
        except ValueError:
            pass
        else:
            raise AssertionError(f"非法构造参数被接受：{overrides}")
    print("PASS ctypes observation projection / input rejection / reset isolation")


def test_simulation_and_csv_diagnostics():
    """运行 C++ 控制器闭环，核对前进、40 ms 延迟和逐周期 CSV 诊断列。"""
    try:
        from hal.sim.wheelleg.model import WheelLegModel
        from hal.sim.wheelleg.simulation import SimulationConfig, WheelLegSimulation
    except ImportError as exc:  # pragma: no cover - optional dependency path
        if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
            print(
                "FAIL wheelleg controller tests: required MuJoCo dependency "
                f"is missing: {exc}",
                file=sys.stderr,
            )
            raise SystemExit(2)
        print(f"SKIP MuJoCo integration checks: {exc}")
        return

    controller = CppVelocityController()
    controller.linear_velocity_mps = 0.2
    simulation = WheelLegSimulation(
        model=WheelLegModel(profile=PROFILE_16DOF_REFERENCE),
        controller=controller,
        config=SimulationConfig(duration_s=3.0),
    )
    result = simulation.run_headless()
    check(result.result == "UPRIGHT", "C++ 控制器前进时不应倾倒")
    check(result.stop_ms >= 2999.9, "完整运行指定时长")
    check(result.control_updates == 150, "50 Hz 控制周期")
    check(result.peak_tilt_deg < 2.0, f"前进峰值倾角 {result.peak_tilt_deg}")
    check(result.min_base_z_m > 0.40, f"前进最低机身高度 {result.min_base_z_m}")
    check(result.final_x_m > 0.45, f"前进位移 {result.final_x_m}")
    check(result.max_observation_age_ms == 0.0, "零延迟年龄")
    check(controller.last_diagnostics is not None, "闭环后应保留最近诊断")
    check(controller.last_diagnostics.target_vx_mps == 0.2, "闭环目标诊断")
    check(close(result.records[-1].target_vx_mps, 0.2), "CSV 记录目标速度")
    check(close(result.records[-1].observed_vx_mps,
                controller.last_diagnostics.observed_vx_mps), "CSV 记录实际观测速度")

    # 40 ms 延迟沿用原有“最新不晚于目标时刻”的历史语义，新控制器同样可用。
    delayed_controller = CppVelocityController()
    delayed_controller.linear_velocity_mps = 0.2
    delayed = WheelLegSimulation(
        model=WheelLegModel(profile=PROFILE_16DOF_REFERENCE),
        controller=delayed_controller,
        config=SimulationConfig(duration_s=2.0, observation_delay_s=0.040),
    ).run_headless()
    check(delayed.result == "UPRIGHT", "40 ms 观测延迟工况不应倾倒")
    check(delayed.max_observation_age_ms <= 40.0 + 1e-6, "延迟年龄上限")
    check(close(delayed.records[2].age_ms, 40.0), "控制使用完整 40 ms 延迟帧")
    check(delayed.records[2].feedforward_rad_s is not None, "延迟工况保留诊断列")

    # 临时文件直接放在项目已忽略的 .tmp 下。这里不创建临时子目录：
    # 受限沙箱可能无法清理 Python 以受限权限新建的目录，固定文件更稳妥。
    scratch = ROOT / ".tmp"
    scratch.mkdir(exist_ok=True)
    path = scratch / "wheelleg_controller_test.csv"
    try:
        simulation.write_csv(path, result.records)
        with path.open(encoding="utf-8", newline="") as stream:
            rows = list(csv.DictReader(stream))
        check(len(rows) == result.control_updates, "CSV 每控制周期一行")
        check(rows[0]["wheel_saturated"] in {"0", "1"}, "CSV 饱和标志为整数")
        check(rows[0]["target_vx_mps"] == "0.200000", "CSV 目标列")
        check(rows[0]["feedback_rad_s"] != "", "C++ CSV 应含反馈诊断")
        check(rows[0]["observed_vx_mps"] != "", "CSV 应含延迟观测速度")
    finally:
        path.unlink(missing_ok=True)
    print("PASS MuJoCo integration / forward, 40 ms delay and per-cycle CSV diagnostics")


def main():
    """依次运行全部 ctypes 与 MuJoCo 集成测试，任一失败即抛出 AssertionError。"""
    test_defaults_and_library_errors()
    test_feedback_limits_and_diagnostics()
    test_observation_adaptation_and_rejections()
    test_simulation_and_csv_diagnostics()
    print("PASS wheelleg C++/Python controller integration")


if __name__ == "__main__":
    main()
