"""Headless MuJoCo checks for the wheelleg simulation.

Skips cleanly when the optional MuJoCo/NumPy dependencies are not installed.
The model provenance and XML structure tests still run with the standard
library alone in wheelleg_model_test.py.
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import mujoco  # noqa: F401
    import numpy as np
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(
            "FAIL wheelleg simulation tests: required MuJoCo/NumPy dependency "
            f"is missing: {exc}",
            file=sys.stderr,
        )
        raise SystemExit(2)
    print(f"SKIP wheelleg simulation tests: {exc}")
    raise SystemExit(0)

from hal.sim.wheelleg.constants import (  # noqa: E402
    ACTUATOR_NAMES,
    ACTUATOR_NAMES_12DOF,
    DEFAULT_LEG_POSITION_RAD,
    LEG_JOINT_NAMES,
    LEG_JOINT_NAMES_12DOF,
    PROFILE_12DOF,
    PROFILE_16DOF_REFERENCE,
    WHEEL_JOINT_NAMES,
)
from hal.sim.wheelleg.control import (  # noqa: E402
    PolicyActionMapper,
    StanceDriveController,
)
from hal.sim.wheelleg.model import WheelLegModel  # noqa: E402
from hal.sim.wheelleg.simulation import (  # noqa: E402
    SimulationConfig,
    WheelLegSimulation,
)


def check(condition, message):
    """断言测试条件，失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时输出的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def close(actual, expected, tol=1e-9):
    """判断实际值和期望值的绝对误差是否不超过 tol。

    参数：
        actual: 实际测得值。
        expected: 期望值。
        tol: 允许的绝对误差，默认 1e-9。
    返回：
        误差在容差内时返回 True。
    """
    return abs(float(actual) - float(expected)) <= tol


def test_model_contract():
    """核对 16-DOF 参考模型与默认 12-DOF 模型的质量、结构、执行器和观测布局。"""
    model = WheelLegModel(profile=PROFILE_16DOF_REFERENCE)
    check(close(model.total_mass_kg, 18.0377, 1e-4), "compiled mass")
    check(close(model.physics_dt, 0.002), "compiled timestep")
    check(model.model.nq == 23 and model.model.nv == 22 and model.model.nu == 16, "sizes")
    check(set(model.actuator_ids) == set(ACTUATOR_NAMES), "actuator names")

    for name in LEG_JOINT_NAMES:
        actuator_id = model.actuator_ids[name]
        check(close(model.model.actuator_gainprm[actuator_id, 0], 50.0), f"{name} kp")
        check(close(model.model.actuator_biasprm[actuator_id, 1], -50.0), f"{name} kp")
        check(close(model.model.actuator_biasprm[actuator_id, 2], -1.5), f"{name} kd")
        check(close(model.model.actuator_forcerange[actuator_id, 0], -17.0), f"{name} lo")
        check(close(model.model.actuator_forcerange[actuator_id, 1], 17.0), f"{name} hi")
    for name in WHEEL_JOINT_NAMES:
        actuator_id = model.actuator_ids[name]
        check(close(model.model.actuator_gainprm[actuator_id, 0], 1.0), f"{name} gain")
        check(close(model.model.actuator_biasprm[actuator_id, 2], -1.0), f"{name} kd")
        check(close(model.model.actuator_forcerange[actuator_id, 0], -17.0), f"{name} lo")
        check(close(model.model.actuator_forcerange[actuator_id, 1], 17.0), f"{name} hi")

    check(close(model.data.qpos[2], 0.42), "default base height")
    check(np.allclose(model.data.qpos[3:7], [1, 0, 0, 0]), "default quaternion")
    state = model.observe()
    check(np.allclose(state.base_quaternion_wxyz, [1, 0, 0, 0]), "observed quaternion")
    check(
        np.allclose(state.leg_joint_positions_rad, DEFAULT_LEG_POSITION_RAD),
        "default stance",
    )
    check(np.allclose(state.leg_joint_velocities_rad_s, 0.0), "initial leg velocity")
    check(np.allclose(state.wheel_velocities_rad_s, 0.0), "initial wheel velocity")

    command = np.array([0.3, -0.2, 0.1], dtype=np.float32)
    last_action = np.linspace(-0.2, 0.2, 16, dtype=np.float32)
    policy_obs = model.policy_observation(command, last_action)
    check(policy_obs.shape == (53,), "policy observation shape")
    check(policy_obs.dtype == np.float32, "policy observation dtype")
    check(np.allclose(policy_obs[0:3], state.base_angular_velocity_rad_s * 0.25), "ang vel")
    check(np.allclose(policy_obs[3:6], [0, 0, -1], atol=1e-6), "projected gravity")
    check(np.allclose(policy_obs[6:9], command), "command")
    check(np.allclose(policy_obs[9:21], 0.0), "relative joint positions")
    check(np.allclose(policy_obs[21:37], 0.0), "leg and wheel velocities")
    check(np.allclose(policy_obs[37:53], last_action), "last action")

    try:
        model.set_action(np.zeros(11), np.zeros(4))
    except ValueError:
        pass
    else:
        raise AssertionError("wrong action shape was accepted")
    try:
        model.set_action([float("nan")] * 12, np.zeros(4))
    except ValueError:
        pass
    else:
        raise AssertionError("NaN leg target was accepted")

    model12 = WheelLegModel()
    check(model12.profile == PROFILE_12DOF and model12.dof == 12, "默认模型应为 12-DOF")
    check(model12.model.nq == 19 and model12.model.nv == 18 and model12.model.nu == 12, "12-DOF sizes")
    check(close(model12.total_mass_kg, 18.0377, 1e-4), "12-DOF 质量必须沿用上游模型")
    check(set(model12.actuator_ids) == set(ACTUATOR_NAMES_12DOF), "12-DOF 活动执行器")
    check(tuple(model12.leg_joint_names) == LEG_JOINT_NAMES_12DOF, "12-DOF 腿关节顺序")
    state12 = model12.observe()
    for fixed_index in (0, 3, 6, 9):
        check(state12.leg_joint_positions_rad[fixed_index] == 0.0, "固定外展位置补零")
        check(state12.leg_joint_velocities_rad_s[fixed_index] == 0.0, "固定外展速度补零")
    check(state12.wheel_contact_mask == 0b1111, "默认四轮均接地")
    check(state12.joint_torques_nm is not None and state12.joint_torques_nm.shape == (16,), "力矩稳定布局")
    model12.set_action([0.0, 0.6, -1.0] * 4, [0.0] * 4)
    check(close(model12.data.ctrl[model12.actuator_ids["fl_hip_pitch_joint"]], 0.6),
          "12-DOF 位置目标按名字映射")
    check("fl_hip_abduction_joint" not in model12.actuator_ids, "外展关节必须固定")
    print("PASS models / 16-DOF reference and default 12-DOF mass, joints, contacts and layout")


def test_action_mapping():
    """核对 16 维动作的默认站姿偏移、缩放和训练低通滤波器。"""
    mapper = PolicyActionMapper()
    legs, wheels = mapper.map(np.zeros(16))
    check(
        np.allclose(legs, DEFAULT_LEG_POSITION_RAD) and np.allclose(wheels, 0.0),
        "zero raw action should keep the stance",
    )

    mapper.reset()
    raw = np.zeros(16)
    raw[0] = 1.0      # FL hip abduction
    raw[12] = 1.0     # FL wheel
    legs, wheels = mapper.map(raw)
    alpha_leg = 1.0 - math.exp(-2.0 * math.pi * 5.0 / 50.0)
    alpha_wheel = 1.0 - math.exp(-2.0 * math.pi * 15.0 / 50.0)
    check(close(legs[0], alpha_leg * 0.125, 1e-12), "leg scale or filter")
    check(close(wheels[0], alpha_wheel * 5.0, 1e-12), "wheel scale or filter")
    check(close(legs[1], 0.550, 1e-12), "leg offset")
    print("PASS action mapper / default offset, scales and training low-pass")


def test_reference_control_and_delay():
    """用真实 MuJoCo 核对参考控制器站立、前进、倒车及 40 ms 观测历史。"""
    controller = StanceDriveController()
    model = WheelLegModel(profile=PROFILE_16DOF_REFERENCE)
    sim = WheelLegSimulation(
        model=model,
        controller=controller,
        config=SimulationConfig(duration_s=2.0),
    )
    result = sim.run_headless()
    check(result.result == "UPRIGHT", "standing run fell")
    check(result.stop_ms >= 1999.9, "standing run duration")
    check(result.peak_tilt_deg < 2.0, f"standing peak tilt {result.peak_tilt_deg}")
    check(result.min_base_z_m > 0.40, f"standing height {result.min_base_z_m}")
    check(abs(result.final_x_m) < 0.1, f"standing drift {result.final_x_m}")
    check(result.control_updates == 100, "control update count")
    check(result.max_observation_age_ms == 0.0, "zero-delay age")

    controller = StanceDriveController()
    controller.linear_velocity_mps = 0.2
    sim = WheelLegSimulation(
        model=WheelLegModel(profile=PROFILE_16DOF_REFERENCE),
        controller=controller,
        config=SimulationConfig(duration_s=3.0),
    )
    result = sim.run_headless()
    check(result.result == "UPRIGHT", "forward run fell")
    check(result.final_x_m > 0.45, f"forward displacement {result.final_x_m}")
    check(result.min_base_z_m > 0.40, "forward height")
    check(result.peak_tilt_deg < 2.0, "forward tilt")

    controller = StanceDriveController()
    controller.linear_velocity_mps = -0.2
    sim = WheelLegSimulation(
        model=WheelLegModel(profile=PROFILE_16DOF_REFERENCE),
        controller=controller,
        config=SimulationConfig(duration_s=1.5),
    )
    result = sim.run_headless()
    check(result.result == "UPRIGHT", "reverse run fell")
    check(result.final_x_m < -0.2, f"reverse displacement {result.final_x_m}")

    controller = StanceDriveController()
    sim = WheelLegSimulation(
        model=WheelLegModel(profile=PROFILE_16DOF_REFERENCE),
        controller=controller,
        config=SimulationConfig(
            duration_s=0.2,
            observation_delay_s=0.040,
            max_observation_age_s=0.100,
        ),
    )
    result = sim.run_headless()
    records = result.records
    check(close(records[0].age_ms, 0.0, 1e-6), "startup age")
    check(close(records[1].age_ms, 20.0, 1e-6), "ramp age at 20 ms")
    check(close(records[2].age_ms, 40.0, 1e-6), "age at 40 ms")
    check(close(records[2].sample_ms, 0.0, 1e-6), "sample selected at 40 ms")
    check(close(records[3].age_ms, 40.0, 1e-6), "steady age")
    check(close(records[3].sample_ms, 20.0, 1e-6), "steady sample time")
    check(result.max_observation_age_ms <= 40.0 + 1e-6, "max age")

    try:
        WheelLegSimulation(
            controller=StanceDriveController(),
            config=SimulationConfig(observation_delay_s=0.11, max_observation_age_s=0.1),
        )
    except ValueError:
        pass
    else:
        raise AssertionError("delay above max age was accepted")
    print("PASS simulation / stance, forward, reverse, delay history and age limits")


def main():
    """依次运行轮腿模型与参考控制器仿真测试，任一断言失败即退出。"""
    test_model_contract()
    test_action_mapping()
    test_reference_control_and_delay()
    print("PASS wheelleg MuJoCo simulation")


if __name__ == "__main__":
    main()
