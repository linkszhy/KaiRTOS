"""用真实 MuJoCo mj_forward/mj_jacGeom 对 C++ 12-DOF FK 与微分运动学做 1000 组交叉验证。"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import mujoco
    import numpy as np
    from hal.sim.wheelleg import kinematics as kinematics_module
    from hal.sim.wheelleg.constants import WHEEL_JOINT_NAMES
    from hal.sim.wheelleg.kinematics import (
        KinematicsAdapter,
        KinematicsLibraryError,
        KinematicsSolveError,
    )
    from hal.sim.wheelleg.model import WheelLegModel
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(
            "FAIL wheelleg kinematics test: required dependency is missing: "
            f"{exc}",
            file=sys.stderr,
        )
        raise SystemExit(2)
    print(f"SKIP wheelleg kinematics test: {exc}")
    raise SystemExit(0)

SEED = 20261223
RANDOM_CONFIGURATIONS = 1000
MAX_ERROR_MM = 0.1
MAX_JACOBIAN_ERROR = 1e-8
MAX_VELOCITY_ERROR_MPS = 1e-7
DEFAULT_ANGLES_RAD = np.array([0.550, -1.125] * 4, dtype=np.float64)
DEFAULT_REFERENCE_M = np.array(
    [
        [0.370451, 0.196290, -0.327529],
        [0.369076, -0.205256, -0.325167],
        [-0.111243, 0.191503, -0.328097],
        [-0.111894, -0.191123, -0.327813],
    ],
    dtype=np.float64,
)


def check(condition, message):
    """断言条件，失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def _wheel_geometry_ids(model: WheelLegModel) -> list[int]:
    """查找四个轮碰撞圆柱 geom 的 MuJoCo id。

    参数：
        model: 真实 12-DOF MuJoCo 模型。
    返回：
        顺序 FL、FR、RL、RR 的碰撞圆柱 geom id 列表。
    """
    geom_ids = []
    leg_names = ("fl", "fr", "rl", "rr")
    for leg in leg_names:
        body_id = mujoco.mj_name2id(
            model.model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_wheel_Link"
        )
        matches = [
            geom_id for geom_id in range(model.model.ngeom)
            if int(model.model.geom_bodyid[geom_id]) == body_id
            and int(model.model.geom_type[geom_id]) == int(mujoco.mjtGeom.mjGEOM_CYLINDER)
        ]
        if len(matches) != 1:
            raise AssertionError(f"{leg} wheel collision cylinder count={len(matches)}")
        geom_ids.append(matches[0])
    return geom_ids


def _wheel_visual_centers(model: WheelLegModel) -> np.ndarray:
    """读取四个轮碰撞圆柱几何中心相对 base_link 的机体系坐标。

    参数：
        model: 已执行 mj_forward 的真实 MuJoCo 12-DOF 模型。
    返回：
        shape=(4,3) 的机体系轮心坐标，单位 m，顺序 FL、FR、RL、RR。
    """
    geom_ids = _wheel_geometry_ids(model)
    world = np.asarray(model.data.geom_xpos[geom_ids], dtype=np.float64)
    base_world = np.asarray(model.data.xpos[model._base_body_id], dtype=np.float64)
    rotation = np.asarray(model.data.xmat[model._base_body_id], dtype=np.float64).reshape(3, 3)
    # 行向量版本：p_body^T = R^T (p_world - p_base)  =>  p_body = Δp @ R。
    return (world - base_world) @ rotation


def _leg_jacobian_dof_columns(model: WheelLegModel) -> list[tuple[int, int]]:
    """取得每条腿髋俯仰与膝自由度在 MuJoCo qvel/Jacobian 中的列号。

    参数：
        model: 真实 12-DOF MuJoCo 模型。
    返回：
        FL、FR、RL、RR 的 (髋 dof 列, 膝 dof 列) 列表；自由基占前 6 列。
    """
    columns = []
    for leg in ("fl", "fr", "rl", "rr"):
        columns.append(tuple(
            int(model.model.jnt_dofadr[model._joint_ids[f"{leg}_{part}_joint"]])
            for part in ("hip_pitch", "knee")
        ))
    return columns


def _mujoco_jacobians(
    model: WheelLegModel,
    geom_ids: list[int],
    dof_columns: list[tuple[int, int]],
) -> np.ndarray:
    """用 MuJoCo mj_jacGeom 取轮心世界雅可比，选腿 DOF 列并旋转到机体系。

    参数：
        model: 已 mj_forward 的真实 12-DOF MuJoCo 模型。
        geom_ids: FL、FR、RL、RR 的轮碰撞圆柱 geom id。
        dof_columns: 每腿对应的 (髋 dof 列, 膝 dof 列)。
    返回：
        shape=(4,3,2) 的机体系几何雅可比，单位 m/rad。
    """
    nv = model.model.nv
    jacobian_world = np.zeros((3, nv), dtype=np.float64)
    angular_world = np.zeros((3, nv), dtype=np.float64)
    rotation = np.asarray(model.data.xmat[model._base_body_id], dtype=np.float64).reshape(3, 3)
    result = np.zeros((4, 3, 2), dtype=np.float64)
    for leg, geom_id in enumerate(geom_ids):
        mujoco.mj_jacGeom(model.model, model.data, jacobian_world, angular_world, geom_id)
        columns = list(dof_columns[leg])
        # v_body = R_base^T v_world，因此机体系雅可比 = R_base^T J_world_selected。
        result[leg] = rotation.T @ jacobian_world[:, columns]
    return result


def _mujoco_wheel_relative_velocities(
    model: WheelLegModel, geom_ids: list[int]
) -> np.ndarray:
    """用 MuJoCo mj_objectVelocity 取轮碰撞圆柱中心的机体系线速度。

    参数：
        model: 已写入零底座速度、随机关节速度并执行 mj_forward 的模型。
        geom_ids: FL、FR、RL、RR 的轮碰撞圆柱 geom id。
    返回：
        shape=(4,3) 的轮心相对 base_link 速度，单位 m/s；底座 qvel 为零。
    """
    rotation = np.asarray(model.data.xmat[model._base_body_id], dtype=np.float64).reshape(3, 3)
    result = np.zeros((4, 3), dtype=np.float64)
    for leg, geom_id in enumerate(geom_ids):
        velocity = np.zeros(6, dtype=np.float64)
        mujoco.mj_objectVelocity(
            model.model, model.data, mujoco.mjtObj.mjOBJ_GEOM, geom_id, velocity, 0
        )
        result[leg] = rotation.T @ velocity[3:6]
    return result


def _position_errors_mm(
    cpp_positions: np.ndarray,
    mujoco_positions: np.ndarray,
    case_index: int,
) -> np.ndarray:
    """检查两组轮心坐标有限且形状正确，再返回逐轮欧氏误差。

    参数：
        cpp_positions: C++ 正运动学输出的 shape=(4,3) 坐标，单位 m。
        mujoco_positions: MuJoCo 真值转换到 base_link 的 shape=(4,3) 坐标，单位 m。
        case_index: 当前随机配置编号，仅用于失败诊断。
    返回：
        shape=(4,) 的欧氏误差，单位 mm；任何输入或误差含 NaN/Inf 都抛出 AssertionError。
    """
    cpp = np.asarray(cpp_positions, dtype=np.float64)
    mujoco = np.asarray(mujoco_positions, dtype=np.float64)
    check(cpp.shape == (4, 3) and mujoco.shape == (4, 3),
          f"FK position shape error at case {case_index}: {cpp.shape}/{mujoco.shape}")
    check(np.isfinite(cpp).all(),
          f"non-finite C++ FK position at case {case_index}")
    check(np.isfinite(mujoco).all(),
          f"non-finite MuJoCo reference at case {case_index}")
    errors_mm = np.linalg.norm(cpp - mujoco, axis=1) * 1000.0
    check(np.isfinite(errors_mm).all(),
          f"non-finite FK error at case {case_index}")
    return errors_mm


def _jacobian_errors(
    cpp_jacobians: np.ndarray,
    mujoco_jacobians: np.ndarray,
    case_index: int,
) -> np.ndarray:
    """检查 C++/MuJoCo 雅可比形状与有限性，返回逐元素绝对误差。

    参数：
        cpp_jacobians: C++ 输出的 shape=(4,3,2) 几何雅可比，单位 m/rad。
        mujoco_jacobians: MuJoCo 机体系雅可比，shape=(4,3,2)，单位 m/rad。
        case_index: 当前随机配置编号，用于失败诊断。
    返回：
        shape=(4,3,2) 的绝对误差，单位 m/rad；含 NaN/Inf 时抛出 AssertionError。
    """
    cpp = np.asarray(cpp_jacobians, dtype=np.float64)
    mujoco = np.asarray(mujoco_jacobians, dtype=np.float64)
    check(cpp.shape == (4, 3, 2) and mujoco.shape == (4, 3, 2),
          f"Jacobian shape error at case {case_index}")
    check(np.isfinite(cpp).all(), f"non-finite C++ Jacobian at case {case_index}")
    check(np.isfinite(mujoco).all(),
          f"non-finite MuJoCo Jacobian at case {case_index}")
    errors = np.abs(cpp - mujoco)
    check(np.isfinite(errors).all(),
          f"non-finite Jacobian error at case {case_index}")
    return errors


def _velocity_errors(
    cpp_velocities: np.ndarray,
    mujoco_velocities: np.ndarray,
    case_index: int,
) -> np.ndarray:
    """检查 C++/MuJoCo 轮心相对速度形状与有限性，返回逐分量绝对误差。

    参数：
        cpp_velocities: C++ 输出的 shape=(4,3) 相对速度，单位 m/s。
        mujoco_velocities: MuJoCo 机体系轮心速度，shape=(4,3)，单位 m/s。
        case_index: 当前随机配置编号，用于失败诊断。
    返回：
        shape=(4,3) 的绝对误差，单位 m/s；含 NaN/Inf 时抛出 AssertionError。
    """
    cpp = np.asarray(cpp_velocities, dtype=np.float64)
    mujoco = np.asarray(mujoco_velocities, dtype=np.float64)
    check(cpp.shape == (4, 3) and mujoco.shape == (4, 3),
          f"wheel velocity shape error at case {case_index}")
    check(np.isfinite(cpp).all(),
          f"non-finite C++ wheel velocity at case {case_index}")
    check(np.isfinite(mujoco).all(),
          f"non-finite MuJoCo wheel velocity at case {case_index}")
    errors = np.abs(cpp - mujoco)
    check(np.isfinite(errors).all(),
          f"non-finite wheel velocity error at case {case_index}")
    return errors


def _set_pose_and_angles(
    model: WheelLegModel,
    angles_rad: np.ndarray,
    base_position_m: np.ndarray,
    base_quaternion_wxyz: np.ndarray,
    wheel_positions_rad: np.ndarray,
    leg_velocities_rad_s: np.ndarray | None = None,
    wheel_velocities_rad_s: np.ndarray | None = None,
) -> None:
    """写入任意浮动基姿态、8 个腿角与 4 个轮角后执行 MuJoCo mj_forward。

    参数：
        model: 真实 12-DOF MuJoCo 模型。
        angles_rad: 8 个髋/膝角，单位 rad。
        base_position_m: 浮动基世界系位置 xyz，单位 m。
        base_quaternion_wxyz: 浮动基世界系姿态四元数 wxyz。
        wheel_positions_rad: 四个轮的任意转动角，用来确认轮心位置不受自转影响。
        leg_velocities_rad_s: 可选 8 个髋/膝角速度，单位 rad/s。
        wheel_velocities_rad_s: 可选 4 个轮自转角速度，单位 rad/s。
    """
    data = model.data
    data.qpos[0:3] = base_position_m
    data.qpos[3:7] = base_quaternion_wxyz
    for name, angle in zip(model.leg_joint_names, angles_rad):
        address = int(model.model.jnt_qposadr[model._joint_ids[name]])
        data.qpos[address] = float(angle)
    data.qpos[model._wheel_qpos_adr] = wheel_positions_rad
    data.qvel[:] = 0.0
    if leg_velocities_rad_s is not None:
        for name, velocity in zip(model.leg_joint_names, leg_velocities_rad_s):
            address = int(model.model.jnt_dofadr[model._joint_ids[name]])
            data.qvel[address] = float(velocity)
    if wheel_velocities_rad_s is not None:
        for name, velocity in zip(WHEEL_JOINT_NAMES, wheel_velocities_rad_s):
            address = int(model.model.jnt_dofadr[model._joint_ids[name]])
            data.qvel[address] = float(velocity)
    mujoco.mj_forward(model.model, data)


def test_default_stance():
    """核对默认站姿 C++ 输出与题目给定 MuJoCo 参考值（<0.1 mm）。"""
    adapter = KinematicsAdapter()
    result = adapter.forward(DEFAULT_ANGLES_RAD)
    error_mm = np.linalg.norm(result - DEFAULT_REFERENCE_M, axis=1) * 1000.0
    check(result.shape == (4, 3), "default stance result shape")
    check(float(error_mm.max()) < MAX_ERROR_MM, f"默认站姿最大误差 {error_mm.max():.9f} mm")
    for leg, name in enumerate(("FL", "FR", "RL", "RR")):
        print(
            f"{name}: ({result[leg,0]*1000:.3f}, {result[leg,1]*1000:.3f}, "
            f"{result[leg,2]*1000:.3f}) mm  err={error_mm[leg]:.9f} mm"
        )
    print(f"PASS kinematics default stance / max error {error_mm.max():.9f} mm")
    return result, float(error_mm.max())


def test_random_mujoco_cross_validation():
    """1000 组随机姿态同时验证 4000 个轮心坐标、4000 个雅可比与轮心速度。"""
    rng = np.random.default_rng(SEED)
    adapter = KinematicsAdapter()
    model = WheelLegModel()
    geom_ids = _wheel_geometry_ids(model)
    dof_columns = _leg_jacobian_dof_columns(model)
    lower = np.array([-2.58, -2.65] * 4, dtype=np.float64)
    upper = np.array([2.58, 2.65] * 4, dtype=np.float64)
    squared_error_sum_mm2 = 0.0
    max_error_mm = 0.0
    max_jacobian_error = 0.0
    max_velocity_error = 0.0
    max_case = -1
    worst_leg = -1
    for case_index in range(RANDOM_CONFIGURATIONS):
        angles = rng.uniform(lower, upper)
        leg_velocities = rng.uniform(-2.0, 2.0, size=8)
        base_position = rng.uniform(-1.0, 1.0, size=3)
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        angle = float(rng.uniform(-math.pi, math.pi))
        quaternion = np.concatenate((
            [math.cos(angle / 2.0)],
            math.sin(angle / 2.0) * axis,
        ))
        wheel_angles = rng.uniform(-5.0, 5.0, size=4)
        wheel_velocities = rng.uniform(-6.0, 6.0, size=4)
        _set_pose_and_angles(
            model, angles, base_position, quaternion, wheel_angles,
            leg_velocities, wheel_velocities,
        )
        mujoco_positions = _wheel_visual_centers(model)
        cpp_positions = adapter.forward(angles)
        errors_mm = _position_errors_mm(cpp_positions, mujoco_positions, case_index)
        cpp_jacobians, cpp_velocities = adapter.differential_kinematics(
            angles, leg_velocities
        )
        mujoco_jacobians = _mujoco_jacobians(model, geom_ids, dof_columns)
        jacobian_errors = _jacobian_errors(
            cpp_jacobians, mujoco_jacobians, case_index
        )
        mujoco_velocities = _mujoco_wheel_relative_velocities(model, geom_ids)
        velocity_errors = _velocity_errors(
            cpp_velocities, mujoco_velocities, case_index
        )
        local_worst = int(np.argmax(errors_mm))
        if float(errors_mm[local_worst]) > max_error_mm:
            max_error_mm = float(errors_mm[local_worst])
            max_case = case_index
            worst_leg = local_worst
        squared_error_sum_mm2 += float(np.sum(errors_mm ** 2))
        max_jacobian_error = max(max_jacobian_error, float(np.max(jacobian_errors)))
        max_velocity_error = max(max_velocity_error, float(np.max(velocity_errors)))
    rms_error_mm = math.sqrt(
        squared_error_sum_mm2 / (RANDOM_CONFIGURATIONS * 4)
    )
    check(math.isfinite(max_error_mm), "final maximum error must be finite")
    check(math.isfinite(rms_error_mm) and rms_error_mm >= 0.0,
          "final RMS error must be finite and non-negative")
    check(math.isfinite(max_jacobian_error), "final Jacobian error must be finite")
    check(math.isfinite(max_velocity_error), "final velocity error must be finite")
    check(max_error_mm < MAX_ERROR_MM,
          f"最大误差 {max_error_mm:.9f} mm 超过 {MAX_ERROR_MM} mm")
    check(max_jacobian_error < MAX_JACOBIAN_ERROR,
          f"最大雅可比元素误差 {max_jacobian_error:.3e} m/rad 超过 {MAX_JACOBIAN_ERROR}")
    check(max_velocity_error < MAX_VELOCITY_ERROR_MPS,
          f"最大轮心速度误差 {max_velocity_error:.3e} m/s 超过 {MAX_VELOCITY_ERROR_MPS}")
    print(
        f"PASS FK MuJoCo cross-validation / {RANDOM_CONFIGURATIONS} configurations / "
        f"{RANDOM_CONFIGURATIONS*4} wheel positions / max={max_error_mm:.3e} mm "
        f"(case={max_case}, leg={worst_leg}) / rms={rms_error_mm:.3e} mm"
    )
    print(
        f"PASS Jacobian mj_jacGeom / {RANDOM_CONFIGURATIONS*4} matrices / "
        f"{RANDOM_CONFIGURATIONS*4*6} elements / "
        f"max={max_jacobian_error:.3e} m/rad (<{MAX_JACOBIAN_ERROR:.0e})"
    )
    print(
        f"PASS wheel relative velocity / {RANDOM_CONFIGURATIONS*4} vectors / "
        f"max={max_velocity_error:.3e} m/s (<{MAX_VELOCITY_ERROR_MPS:.0e})"
    )
    return max_error_mm, rms_error_mm, max_jacobian_error, max_velocity_error


def test_adapter_derivative_methods():
    """验证 Python 适配层单腿雅可比、速度映射与整机微分运动学结果一致。"""
    adapter = KinematicsAdapter()
    leg_velocities = np.array([0.3, -0.4, 0.5, -0.6, 0.7, -0.8, 0.9, -1.0])
    jacobians, velocities = adapter.differential_kinematics(
        DEFAULT_ANGLES_RAD, leg_velocities
    )
    check(jacobians.shape == (4, 3, 2), "adapter Jacobian output shape")
    check(velocities.shape == (4, 3), "adapter velocity output shape")
    for leg in range(4):
        jacobian = adapter.leg_jacobian(
            leg, float(DEFAULT_ANGLES_RAD[2 * leg]),
            float(DEFAULT_ANGLES_RAD[2 * leg + 1]),
        )
        check(np.array_equal(jacobian, jacobians[leg]),
              f"adapter single-leg Jacobian differs at leg {leg}")
        velocity = adapter.wheel_velocity_from_jacobian(
            jacobian, float(leg_velocities[2 * leg]),
            float(leg_velocities[2 * leg + 1]),
        )
        check(np.allclose(velocity, velocities[leg], rtol=0.0, atol=1e-15),
              f"adapter J*qdot differs at leg {leg}")
    print("PASS Python adapter / single-leg Jacobian and J*qdot equal integral differential result")


def test_legacy_v2_library_detection():
    """模拟缺少雅可比或缺少 IK 符号的旧 v2 库，均须给出明确 KinematicsLibraryError。"""
    base_symbols = dict(
        wheelleg_kinematics_abi_version=lambda: 2,
        wheelleg_kinematics_default_config=lambda *args: 0,
        wheelleg_kinematics_forward_leg=lambda *args: 0,
        wheelleg_kinematics_forward=lambda *args: 0,
    )
    derivative_symbols = dict(
        wheelleg_kinematics_leg_jacobian=lambda *args: 0,
        wheelleg_kinematics_wheel_velocity=lambda *args: 0,
        wheelleg_kinematics_differential=lambda *args: 0,
    )
    ik_symbols = (
        "wheelleg_kinematics_default_ik_config",
        "wheelleg_kinematics_inverse_leg",
        "wheelleg_kinematics_inverse",
        "wheelleg_kinematics_default_ik_continuity_config",
        "wheelleg_kinematics_inverse_leg_with_continuity",
        "wheelleg_kinematics_inverse_with_continuity",
        "wheelleg_kinematics_ik_abi_version",
    )
    previous_ik_symbols = dict(
        wheelleg_kinematics_default_ik_config=lambda *args: 0,
        wheelleg_kinematics_inverse_leg=lambda *args: 0,
        wheelleg_kinematics_inverse=lambda *args: 0,
    )
    cases = (
        ("pre-Jacobian", base_symbols,
         tuple(derivative_symbols) + ik_symbols),
        ("day4-without-IK", {**base_symbols, **derivative_symbols}, ik_symbols),
        (
            "previous-IK-without-continuity",
            {**base_symbols, **derivative_symbols, **previous_ik_symbols},
            (
                "wheelleg_kinematics_default_ik_continuity_config",
                "wheelleg_kinematics_inverse_leg_with_continuity",
                "wheelleg_kinematics_inverse_with_continuity",
                "wheelleg_kinematics_ik_abi_version",
            ),
        ),
    )
    for label, symbols, expected_missing in cases:
        legacy_library = SimpleNamespace(**symbols)
        try:
            with patch.object(
                kinematics_module.ctypes, "CDLL", return_value=legacy_library
            ):
                KinematicsAdapter()
        except KinematicsLibraryError as exc:
            message = str(exc)
            for missing_name in expected_missing:
                check(missing_name in message,
                      f"{label} 错误信息未列出缺失符号 {missing_name}: {message}")
            check("旧版 v2" in message and "重建" in message,
                  f"{label} 错误信息未提示重新编译: {message}")
        else:
            raise AssertionError(f"{label} 旧 v2 动态库必须被拒绝")
    print(
        "PASS Python adapter / old v2 libraries missing Jacobian, IK or continuity "
        "capability symbols "
        "raise KinematicsLibraryError"
    )


def _expect_ik_error(action, expected_status, label):
    """断言 IK 调用抛出带指定状态码的 KinematicsSolveError。

    参数：
        action: 无参数 callable，内部执行一次 IK 调用。
        expected_status: 期望的 numeric IK 状态码。
        label: 失败诊断标签。
    """
    try:
        action()
    except KinematicsSolveError as exc:
        check(exc.status == expected_status,
              f"{label}: expected status {expected_status}, got {exc.status} ({exc})")
    else:
        raise AssertionError(f"{label}: expected KinematicsSolveError")


def _expect_value_error(action, label):
    """断言 Python 前置校验对非法输入抛出 ValueError。

    参数：
        action: 无参数 callable，内部执行一次非法输入调用。
        label: 失败诊断标签。
    """
    try:
        action()
    except ValueError:
        pass
    else:
        raise AssertionError(f"{label}: expected ValueError")


def test_ik_mujoco_roundtrip():
    """1000 组随机关节角 × 4 腿 = 4000 次 IK；目标来自已由 MuJoCo 验证的 FK。"""
    rng = np.random.default_rng(20261226)
    adapter = KinematicsAdapter()
    lower = np.array([-2.58, -2.65] * 4, dtype=np.float64)
    upper = np.array([2.58, 2.65] * 4, dtype=np.float64)
    reference_hip = float(DEFAULT_ANGLES_RAD[0])
    reference_knee = float(DEFAULT_ANGLES_RAD[1])
    attempts = 0
    successes = 0
    limit_violations = 0
    max_error_mm = 0.0
    max_iterations = 0
    total_iterations = 0
    for _ in range(1000):
        angles = rng.uniform(lower, upper)
        targets = adapter.forward(angles)
        for leg in range(4):
            attempts += 1
            try:
                solution = adapter.inverse_leg_kinematics(
                    leg, targets[leg], reference_hip, reference_knee,
                    solver_config={"branch_switch_allowed": True},
                )
            except KinematicsSolveError:
                continue
            successes += 1
            hip = solution["hip_angle_rad"]
            knee = solution["knee_angle_rad"]
            if hip < lower[2 * leg] or hip > upper[2 * leg]:
                limit_violations += 1
            if knee < lower[2 * leg + 1] or knee > upper[2 * leg + 1]:
                limit_violations += 1
            roundtrip = adapter.forward_leg(leg, hip, knee)
            error_mm = float(np.linalg.norm(roundtrip - targets[leg]) * 1000.0)
            max_error_mm = max(max_error_mm, error_mm)
            check(error_mm < MAX_ERROR_MM,
                  f"IK FK roundtrip error {error_mm} mm >= {MAX_ERROR_MM} mm")
            check(solution["status"] == 0 and solution["status_name"] == "ok",
                  "IK success must report status ok")
            check(solution["position_error_m"] <= 1e-6,
                  "IK reported error must be within default tolerance")
            check(np.allclose(
                solution["achieved_position_m"], roundtrip, rtol=0.0, atol=1e-12
            ), "IK achieved_position_m must equal independent FK roundtrip")
            max_iterations = max(max_iterations, solution["iterations"])
            total_iterations += solution["iterations"]
    check(attempts == 4000, "must validate 4000 single-leg inverse solves")
    check(successes == attempts, f"reachable IK success {successes}/{attempts} != 100%")
    check(limit_violations == 0, "IK emitted joint-limit violations")
    print(
        f"PASS IK FK round-trip / 1000 random angle sets / {successes}/{attempts} solved / "
        f"max_error={max_error_mm:.3e} mm (<0.1) / limit_violations={limit_violations} / "
        f"max_iterations={max_iterations} / total_iterations={total_iterations}"
    )
    return {
        "attempts": attempts,
        "successes": successes,
        "max_roundtrip_error_mm": max_error_mm,
        "limit_violations": limit_violations,
        "max_iterations": max_iterations,
        "total_iterations": total_iterations,
    }


def test_ik_adapter_errors_and_whole_body():
    """验证 IK 错误状态、整机聚合、过期状态、非法输入和大小写接口一致性。"""
    adapter = KinematicsAdapter()
    far_target = np.array([10.0, 0.0, 0.0])
    _expect_ik_error(
        lambda: adapter.inverse_leg_kinematics(0, far_target, 0.55, -1.125),
        5, "target too far",
    )
    _expect_value_error(
        lambda: adapter.inverse_leg_kinematics(
            0, far_target, 0.55, -1.125, free_axes_mask=7
        ),
        "all-free mask",
    )
    _expect_value_error(
        lambda: adapter.inverse_leg_kinematics(
            0, far_target, 0.55, -1.125, solver_config={"max_iterations": 0}
        ),
        "zero max_iterations",
    )
    hard_target = adapter.forward_leg(0, 0.8, -1.4)
    _expect_ik_error(
        lambda: adapter.inverse_leg_kinematics(
            0, hard_target, 0.55, -1.125,
            solver_config={
                "max_iterations": 1,
                "position_tolerance_m": 1e-12,
                "branch_switch_allowed": True,
            },
        ),
        8, "iteration limit",
    )
    _expect_value_error(
        lambda: adapter.inverse_leg_kinematics(
            0, np.array([np.nan, 0.0, 0.0]), 0.55, -1.125
        ),
        "NaN target",
    )
    _expect_value_error(
        lambda: adapter.inverse_leg_kinematics(4, hard_target, 0.55, -1.125),
        "leg index out of range",
    )
    _expect_value_error(
        lambda: adapter.inverse_leg_kinematics(
            0, hard_target, 0.55, -1.125, solver_config={"unknown": 1}
        ),
        "unknown solver key",
    )

    default_targets = adapter.forward(DEFAULT_ANGLES_RAD)
    whole = adapter.inverse_kinematics(default_targets, DEFAULT_ANGLES_RAD)
    check(whole["status"] == 0 and whole["status_name"] == "ok",
          "whole-body IK at default stance must succeed")
    check(whole["max_position_error_m"] <= 1e-6, "whole-body max error within tolerance")
    for leg in range(4):
        single = adapter.inverse_leg_kinematics(
            leg, default_targets[leg], DEFAULT_ANGLES_RAD[2 * leg],
            DEFAULT_ANGLES_RAD[2 * leg + 1],
        )
        check(whole["legs"][leg]["hip_angle_rad"] == single["hip_angle_rad"] and
              whole["legs"][leg]["knee_angle_rad"] == single["knee_angle_rad"],
              "whole-body IK result must equal per-leg calls")
    bad_targets = default_targets.copy()
    bad_targets[2] = far_target
    _expect_ik_error(
        lambda: adapter.inverse_kinematics(bad_targets, DEFAULT_ANGLES_RAD),
        5, "whole-body one failing leg",
    )
    _expect_ik_error(
        lambda: adapter.inverse_kinematics(
            default_targets, DEFAULT_ANGLES_RAD, state_age_s=0.100001
        ),
        4, "whole-body stale state",
    )
    _expect_value_error(
        lambda: adapter.inverse_kinematics(
            default_targets, DEFAULT_ANGLES_RAD, free_axes_mask=[0, 0, 7, 0]
        ),
        "whole-body all-free leg",
    )
    _expect_value_error(
        lambda: adapter.inverse_kinematics(default_targets[:3], DEFAULT_ANGLES_RAD),
        "whole-body wrong target shape",
    )
    _expect_value_error(
        lambda: adapter.inverse_kinematics(default_targets, DEFAULT_ANGLES_RAD[:7]),
        "whole-body wrong reference shape",
    )
    check(adapter.inverse_kinematics(
        default_targets, DEFAULT_ANGLES_RAD
    )["status"] == 0, "adapter remains usable after failed IK calls")
    # Python 必须在进入 ctypes 前拒绝浮点截断、大整数回绕与 bool 伪装整数。
    for bad_mask in (2.9, 2.0, True, -1, 7, 8, "2"):
        _expect_value_error(
            lambda value=bad_mask: adapter.inverse_leg_kinematics(
                0, hard_target, 0.55, -1.125, free_axes_mask=value
            ),
            f"invalid free_axes_mask {bad_mask!r}",
        )
    for bad_iterations in (2.9, 2.0, 4294967360, 0, 10001, True, -1, "64"):
        _expect_value_error(
            lambda value=bad_iterations: adapter.inverse_leg_kinematics(
                0, hard_target, 0.55, -1.125,
                solver_config={"max_iterations": value},
            ),
            f"invalid max_iterations {bad_iterations!r}",
        )
    _expect_value_error(
        lambda: adapter.inverse_leg_kinematics(
            0, hard_target, 0.55, -1.125,
            solver_config={"branch_switch_allowed": 2},
        ),
        "branch_switch_allowed outside bool/0/1",
    )
    for bad_masks in (
        [0, 0, 2.9, 0],
        [0, 4294967297, 0, 0],
        [0.0, 0.0, 2.0, 0.0],
        [0, 1, 2],
        "2222",
        [0, 1, 2, True],
    ):
        _expect_value_error(
            lambda value=bad_masks: adapter.inverse_kinematics(
                default_targets, DEFAULT_ANGLES_RAD, free_axes_mask=value
            ),
            f"invalid whole-body mask {bad_masks!r}",
        )
    print(
        "PASS Python IK / explicit failure statuses, whole-body atomic errors, "
        "invalid input guards, strict integer type/range checks"
    )


def test_ik_singular_continuity_and_free_axis():
    """FR 跨伸直姿态不得无提示跳分支；自由轴占位值不得改变 IK 结果。"""
    adapter = KinematicsAdapter()
    leg = 1
    hip = 0.55
    reference = np.array([hip, -0.125], dtype=np.float64)
    accepted = 0
    discontinuities = 0
    max_accepted_delta = 0.0
    for step in range(251):
        target_knee = round(-0.125 + 0.001 * step, 10)
        target = adapter.forward_leg(leg, hip, target_knee)
        try:
            solution = adapter.inverse_leg_kinematics(
                leg, target, float(reference[0]), float(reference[1])
            )
        except KinematicsSolveError as exc:
            check(exc.status == 10 and exc.status_name == "discontinuous_solution",
                  f"unexpected crossing status {exc.status} ({exc.status_name})")
            discontinuities += 1
            break
        result_angles = np.array(
            [solution["hip_angle_rad"], solution["knee_angle_rad"]], dtype=np.float64
        )
        delta = float(np.max(np.abs(result_angles - reference)))
        max_accepted_delta = max(max_accepted_delta, delta)
        check(delta <= 0.05 + 1e-12,
              f"accepted crossing solution jumped {delta} rad > 0.05")
        check(float(np.linalg.norm(
            solution["achieved_position_m"] - target
        )) * 1000.0 < 0.1, "accepted crossing solution must reach target")
        reference = result_angles
        accepted += 1
    check(discontinuities == 1 and accepted > 100,
          "strict continuity must reject the branch jump after smooth crossing steps")
    check(max_accepted_delta <= 0.05 + 1e-12,
          "strict crossing output never exceeds max_solution_delta_rad")

    reference = np.array([hip, -0.125], dtype=np.float64)
    max_relaxed_delta = 0.0
    max_error_mm = 0.0
    solved = 0
    for step in range(251):
        target_knee = round(-0.125 + 0.001 * step, 10)
        target = adapter.forward_leg(leg, hip, target_knee)
        solution = adapter.inverse_leg_kinematics(
            leg, target, float(reference[0]), float(reference[1]),
            solver_config={"branch_switch_allowed": True},
        )
        result_angles = np.array(
            [solution["hip_angle_rad"], solution["knee_angle_rad"]], dtype=np.float64
        )
        max_relaxed_delta = max(
            max_relaxed_delta, float(np.max(np.abs(result_angles - reference)))
        )
        max_error_mm = max(max_error_mm, float(np.linalg.norm(
            solution["achieved_position_m"] - target
        )) * 1000.0)
        reference = result_angles
        solved += 1
    check(solved == 251, "relaxed crossing must solve all 251 targets")
    check(max_relaxed_delta > 0.05,
          "branch_switch_allowed crossing should expose the large branch jump")
    check(max_error_mm < 0.1, "relaxed crossing FK error must stay <0.1 mm")

    free_y_results = []
    for placeholder in (0.198917, 0.0, 0.4, -7.5):
        free_y_results.append(adapter.inverse_leg_kinematics(
            leg_index=0,
            target_position_m=np.array([0.066680, placeholder, 0.220587]),
            reference_hip_angle_rad=0.55,
            reference_knee_angle_rad=-1.125,
            free_axes_mask=2,
            solver_config={"branch_switch_allowed": True},
        ))
    baseline = free_y_results[0]
    for solution in free_y_results[1:]:
        check(solution["hip_angle_rad"] == baseline["hip_angle_rad"] and
              solution["knee_angle_rad"] == baseline["knee_angle_rad"] and
              np.array_equal(solution["achieved_position_m"],
                             baseline["achieved_position_m"]) and
              solution["iterations"] == baseline["iterations"],
              "changing only free-Y placeholder must not alter IK result")
    print(
        f"PASS Python IK continuity / FR crossing strict accepted={accepted} then "
        f"discontinuous; max_cont_step={max_accepted_delta:.6f} rad; "
        f"relaxed solved={solved}, max_jump={max_relaxed_delta:.6f} rad, "
        f"max_error={max_error_mm:.3e} mm"
    )
    print(
        "PASS Python IK free-axis invariance / FL XZ fixed with Y placeholders "
        "0.198917/0/0.4/-7.5 -> identical angles, position, iterations"
    )
    return {
        "strict_accepted_before_discontinuity": accepted,
        "strict_max_continuous_step_rad": max_accepted_delta,
        "relaxed_crossing_solved": solved,
        "relaxed_max_jump_rad": max_relaxed_delta,
        "relaxed_max_error_mm": max_error_mm,
    }


def test_invalid_kinematics_inputs():
    """确认错误长度、NaN/Inf 和过期状态被拒绝，且非有限误差不会假通过。"""
    adapter = KinematicsAdapter()
    for bad in (
        np.zeros(7, dtype=np.float64),
        np.full(8, np.nan, dtype=np.float64),
        np.r_[np.zeros(7), np.inf],
    ):
        try:
            adapter.forward(bad)
        except ValueError:
            pass
        else:
            raise AssertionError("非法正运动学输入应被拒绝")
    try:
        adapter.forward_leg(4, 0.0, 0.0)
    except ValueError:
        pass
    else:
        raise AssertionError("非法腿编号应被拒绝")
    for bad_jacobian in (np.zeros((3, 3)), np.full((3, 2), np.nan)):
        try:
            adapter.wheel_velocity_from_jacobian(bad_jacobian, 0.1, 0.2)
        except ValueError:
            pass
        else:
            raise AssertionError("非法雅可比形状/数值应被拒绝")
    try:
        adapter.leg_jacobian(4, 0.0, 0.0)
    except ValueError:
        pass
    else:
        raise AssertionError("非法雅可比腿编号应被拒绝")
    check(np.array_equal(
        adapter.forward(DEFAULT_ANGLES_RAD, state_age_s=0.10),
        adapter.forward(DEFAULT_ANGLES_RAD),
    ), "age equal to 100 ms timeout must be accepted")
    for stale_age in (0.100001, 1.0, math.nan, math.inf, -0.001):
        try:
            adapter.forward(DEFAULT_ANGLES_RAD, state_age_s=stale_age)
        except ValueError:
            pass
        else:
            raise AssertionError(f"过期/非法状态年龄应被拒绝：{stale_age!r} s")
    for bad_velocities in (
        np.zeros(7, dtype=np.float64),
        np.full(8, np.nan, dtype=np.float64),
        np.r_[np.zeros(7), np.inf],
    ):
        try:
            adapter.differential_kinematics(DEFAULT_ANGLES_RAD, bad_velocities)
        except ValueError:
            pass
        else:
            raise AssertionError("非法关节角速度应被拒绝")
    for stale_age in (0.100001, 1.0, math.nan):
        try:
            adapter.differential_kinematics(
                DEFAULT_ANGLES_RAD, np.zeros(8), state_age_s=stale_age
            )
        except ValueError:
            pass
        else:
            raise AssertionError(f"微分运动学应拒绝过期年龄：{stale_age!r} s")

    zeros = np.zeros((4, 3), dtype=np.float64)
    for bad_reference in (math.nan, math.inf):
        injected = zeros.copy()
        injected[2, 1] = bad_reference
        try:
            _position_errors_mm(zeros, injected, 0)
        except AssertionError:
            pass
        else:
            raise AssertionError("非有限参考坐标必须使交叉验证失败，不能假通过")
    zeros_jacobian = np.zeros((4, 3, 2), dtype=np.float64)
    zeros_velocity = np.zeros((4, 3), dtype=np.float64)
    for bad_reference in (math.nan, math.inf):
        injected_jacobian = zeros_jacobian.copy()
        injected_jacobian[1, 2, 0] = bad_reference
        try:
            _jacobian_errors(zeros_jacobian, injected_jacobian, 0)
        except AssertionError:
            pass
        else:
            raise AssertionError("非有限参考雅可比必须使交叉验证失败")
        injected_velocity = zeros_velocity.copy()
        injected_velocity[1, 2] = bad_reference
        try:
            _velocity_errors(zeros_velocity, injected_velocity, 0)
        except AssertionError:
            pass
        else:
            raise AssertionError("非有限参考轮心速度必须使交叉验证失败")
    print(
        "PASS kinematics/Jacobian invalid inputs / wrong shapes, NaN, Inf, expired age; "
        "non-finite error guards reject injected NaN/Inf for positions, Jacobians and velocities"
    )


def main():
    """运行 FK/Jacobian/IK 交叉验证与异常测试，并写三份运行报告。"""
    default_result, default_error = test_default_stance()
    (
        max_error_mm,
        rms_error_mm,
        max_jacobian_error,
        max_velocity_error,
    ) = test_random_mujoco_cross_validation()
    test_adapter_derivative_methods()
    test_legacy_v2_library_detection()
    ik_metrics = test_ik_mujoco_roundtrip()
    test_ik_adapter_errors_and_whole_body()
    continuity_metrics = test_ik_singular_continuity_and_free_axis()
    test_invalid_kinematics_inputs()
    report = {
        "schema": 1,
        "seed": SEED,
        "random_configurations": RANDOM_CONFIGURATIONS,
        "wheel_positions_checked": RANDOM_CONFIGURATIONS * 4,
        "tolerance_mm": MAX_ERROR_MM,
        "default_stance_max_error_mm": default_error,
        "max_position_error_mm": max_error_mm,
        "rms_position_error_mm": rms_error_mm,
        "state_age_guard": "0.10 s accepted; 0.100001/1.0/NaN/Inf/-0.001 rejected",
        "nonfinite_error_guard": "injected NaN/Inf reference rejected",
        "geometric_jacobian_report": "results/wheelleg_jacobian_report.json",
        "default_stance_wheel_positions_m": default_result.tolist(),
        "mujoco_version": mujoco.__version__,
        "numpy_version": np.__version__,
        "passed": max_error_mm < MAX_ERROR_MM,
    }
    results_dir = ROOT / "results"
    results_dir.mkdir(exist_ok=True)
    report_path = results_dir / "wheelleg_kinematics_report.json"
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"report={report_path}")
    jacobian_report = {
        "schema": 1,
        "seed": SEED,
        "random_configurations": RANDOM_CONFIGURATIONS,
        "jacobians_checked": RANDOM_CONFIGURATIONS * 4,
        "matrix_elements_checked": RANDOM_CONFIGURATIONS * 4 * 6,
        "wheel_velocities_checked": RANDOM_CONFIGURATIONS * 4,
        "jacobian_tolerance_m_per_rad": MAX_JACOBIAN_ERROR,
        "wheel_velocity_tolerance_mps": MAX_VELOCITY_ERROR_MPS,
        "max_jacobian_element_error_m_per_rad": max_jacobian_error,
        "max_wheel_velocity_error_mps": max_velocity_error,
        "fk_max_position_error_mm": max_error_mm,
        "mujoco_methods": ["mj_forward", "mj_jacGeom", "mj_objectVelocity"],
        "mujoco_version": mujoco.__version__,
        "numpy_version": np.__version__,
        "passed": (
            max_jacobian_error < MAX_JACOBIAN_ERROR
            and max_velocity_error < MAX_VELOCITY_ERROR_MPS
        ),
    }
    jacobian_report_path = results_dir / "wheelleg_jacobian_report.json"
    jacobian_report_path.write_text(
        json.dumps(jacobian_report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"jacobian_report={jacobian_report_path}")
    ik_report = {
        "schema": 1,
        "seed": 20261226,
        "random_configurations": RANDOM_CONFIGURATIONS,
        "single_leg_ik_validations": ik_metrics["attempts"],
        "reachable_successes": ik_metrics["successes"],
        "success_rate": ik_metrics["successes"] / ik_metrics["attempts"],
        "target_source": (
            "C++ FK of 1000 random legal joint sets; C++ FK independently validated "
            "against MuJoCo; random independent targets use branch_switch_allowed=True"
        ),
        "tolerance_mm": MAX_ERROR_MM,
        "max_roundtrip_error_mm": ik_metrics["max_roundtrip_error_mm"],
        "joint_limit_violations": ik_metrics["limit_violations"],
        "max_iterations_observed": ik_metrics["max_iterations"],
        "total_iterations": ik_metrics["total_iterations"],
        "invalid_input_rejection": "passed by test_ik_adapter_errors_and_whole_body",
        "default_max_solution_delta_rad": 0.05,
        "default_branch_switch_allowed": False,
        "singular_crossing_strict_accepted_steps": continuity_metrics[
            "strict_accepted_before_discontinuity"
        ],
        "singular_crossing_strict_max_continuous_step_rad": continuity_metrics[
            "strict_max_continuous_step_rad"
        ],
        "singular_crossing_relaxed_solved": continuity_metrics[
            "relaxed_crossing_solved"
        ],
        "singular_crossing_relaxed_max_jump_rad": continuity_metrics[
            "relaxed_max_jump_rad"
        ],
        "free_axis_placeholder_invariance": "passed for Y placeholders 0.198917/0/0.4/-7.5",
        "zero_allocation": "verified by C++ native wheelleg_kinematics_test",
        "passed": (
            ik_metrics["successes"] == ik_metrics["attempts"]
            and ik_metrics["limit_violations"] == 0
            and ik_metrics["max_roundtrip_error_mm"] < MAX_ERROR_MM
            and continuity_metrics["relaxed_crossing_solved"] == 251
            and continuity_metrics["relaxed_max_jump_rad"] > 0.05
            and continuity_metrics["strict_max_continuous_step_rad"] <= 0.05
        ),
    }
    ik_report_path = results_dir / "wheelleg_ik_report.json"
    ik_report_path.write_text(
        json.dumps(ik_report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"ik_report={ik_report_path}")
    print("PASS wheelleg 12-DOF forward, differential and inverse kinematics")


if __name__ == "__main__":
    main()
