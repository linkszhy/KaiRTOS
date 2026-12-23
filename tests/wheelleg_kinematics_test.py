"""用真实 MuJoCo mj_forward 对 C++ 12-DOF 正运动学进行 1000 组交叉验证。"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    import mujoco
    import numpy as np
    from hal.sim.wheelleg.kinematics import KinematicsAdapter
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


def _wheel_visual_centers(model: WheelLegModel) -> np.ndarray:
    """读取四个轮碰撞圆柱几何中心相对 base_link 的机体系坐标。

    参数：
        model: 已执行 mj_forward 的真实 MuJoCo 12-DOF 模型。
    返回：
        shape=(4,3) 的机体系轮心坐标，单位 m，顺序 FL、FR、RL、RR。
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
    world = np.asarray(model.data.geom_xpos[geom_ids], dtype=np.float64)
    base_world = np.asarray(model.data.xpos[model._base_body_id], dtype=np.float64)
    rotation = np.asarray(model.data.xmat[model._base_body_id], dtype=np.float64).reshape(3, 3)
    # 行向量版本：p_body^T = R^T (p_world - p_base)  =>  p_body = Δp @ R。
    return (world - base_world) @ rotation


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


def _set_pose_and_angles(
    model: WheelLegModel,
    angles_rad: np.ndarray,
    base_position_m: np.ndarray,
    base_quaternion_wxyz: np.ndarray,
    wheel_positions_rad: np.ndarray,
) -> None:
    """写入任意浮动基姿态、8 个腿角与 4 个轮角后执行 MuJoCo mj_forward。

    参数：
        model: 真实 12-DOF MuJoCo 模型。
        angles_rad: 8 个髋/膝角，单位 rad。
        base_position_m: 浮动基世界系位置 xyz，单位 m。
        base_quaternion_wxyz: 浮动基世界系姿态四元数 wxyz。
        wheel_positions_rad: 四个轮的任意转动角，用来确认轮心位置不受自转影响。
    """
    data = model.data
    data.qpos[0:3] = base_position_m
    data.qpos[3:7] = base_quaternion_wxyz
    for name, angle in zip(model.leg_joint_names, angles_rad):
        address = int(model.model.jnt_qposadr[model._joint_ids[name]])
        data.qpos[address] = float(angle)
    data.qpos[model._wheel_qpos_adr] = wheel_positions_rad
    data.qvel[:] = 0.0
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
    """1000 组合法随机关节角 × 4 轮 = 4000 个位置，与 MuJoCo 独立比较。"""
    rng = np.random.default_rng(SEED)
    adapter = KinematicsAdapter()
    model = WheelLegModel()
    lower = np.array([-2.58, -2.65] * 4, dtype=np.float64)
    upper = np.array([2.58, 2.65] * 4, dtype=np.float64)
    squared_error_sum_mm2 = 0.0
    max_error_mm = 0.0
    max_case = -1
    worst_leg = -1
    for case_index in range(RANDOM_CONFIGURATIONS):
        angles = rng.uniform(lower, upper)
        base_position = rng.uniform(-1.0, 1.0, size=3)
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        angle = float(rng.uniform(-math.pi, math.pi))
        quaternion = np.concatenate((
            [math.cos(angle / 2.0)],
            math.sin(angle / 2.0) * axis,
        ))
        wheel_angles = rng.uniform(-5.0, 5.0, size=4)
        _set_pose_and_angles(
            model, angles, base_position, quaternion, wheel_angles
        )
        mujoco_positions = _wheel_visual_centers(model)
        cpp_positions = adapter.forward(angles)
        errors_mm = _position_errors_mm(cpp_positions, mujoco_positions, case_index)
        local_worst = int(np.argmax(errors_mm))
        if float(errors_mm[local_worst]) > max_error_mm:
            max_error_mm = float(errors_mm[local_worst])
            max_case = case_index
            worst_leg = local_worst
        squared_error_sum_mm2 += float(np.sum(errors_mm ** 2))
    rms_error_mm = math.sqrt(
        squared_error_sum_mm2 / (RANDOM_CONFIGURATIONS * 4)
    )
    check(math.isfinite(max_error_mm), "final maximum error must be finite")
    check(math.isfinite(rms_error_mm) and rms_error_mm >= 0.0,
          "final RMS error must be finite and non-negative")
    check(max_error_mm < MAX_ERROR_MM,
          f"最大误差 {max_error_mm:.9f} mm 超过 {MAX_ERROR_MM} mm")
    print(
        f"PASS MuJoCo cross-validation / {RANDOM_CONFIGURATIONS} configurations / "
        f"{RANDOM_CONFIGURATIONS*4} wheel positions / max={max_error_mm:.3e} mm "
        f"(case={max_case}, leg={worst_leg}) / rms={rms_error_mm:.3e} mm"
    )
    return max_error_mm, rms_error_mm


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
    print(
        "PASS kinematics invalid inputs / wrong length, NaN, Inf, expired age; "
        "non-finite error guard rejects injected NaN/Inf"
    )


def main():
    """运行默认站姿、1000 组随机交叉验证、非法输入并写测试报告。"""
    default_result, default_error = test_default_stance()
    max_error_mm, rms_error_mm = test_random_mujoco_cross_validation()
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
    print("PASS wheelleg 12-DOF forward kinematics against MuJoCo")


if __name__ == "__main__":
    main()
