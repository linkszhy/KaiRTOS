"""Day 6 轨迹规划 Python 回归：五次多项式、实验验收与失败原子性。"""

from __future__ import annotations

import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.trajectory import (
    TrajectoryAdapter,
    TrajectoryError,
    TrajectoryState,
)
from hal.sim.wheelleg.trajectory_experiments import run_trajectory_experiment

ARTIFACT_NAMES = (
    "wheelleg_trajectory.csv",
    "wheelleg_trajectory_report.json",
    "wheelleg_trajectory_positions.svg",
    "wheelleg_trajectory_velocity_acceleration.svg",
    "wheelleg_trajectory_joint_angles.svg",
    "wheelleg_trajectory_joint_velocities.svg",
)


def check(condition: bool, message: str) -> None:
    """断言条件为真，否则抛出带说明的 AssertionError。

    参数：
        condition: 必须为真的布尔条件。
        message: 失败说明。
    """
    if not condition:
        raise AssertionError(message)


def _expect_trajectory_error(action, expected_status: int, label: str) -> TrajectoryError:
    """断言动作抛出指定状态码的 TrajectoryError。

    参数：
        action: 无参数 callable。
        expected_status: 期望的轨迹状态码。
        label: 错误上下文。
    返回：
        捕获的 TrajectoryError。
    """
    try:
        action()
    except TrajectoryError as exc:
        check(exc.status == expected_status,
              f"{label}: expected status {expected_status}, got {exc.status} ({exc})")
        return exc
    raise AssertionError(f"{label}: expected TrajectoryError status {expected_status}")


def test_quintic_sampling_and_errors() -> None:
    """验算五次多项式参考表、时间钳位与 NaN/负时长/过快/非法配置拒绝。"""
    adapter = TrajectoryAdapter()
    start = adapter.kinematics.forward_leg(0, 0.55, -1.125)
    end = start.copy()
    end[2] += 0.1
    segment = {"start_m": start, "end_m": end, "duration_s": 1.0}
    times = [0.0, 0.25, 0.5, 0.75, 1.0]
    heights = [0.0, 10.3515625, 50.0, 89.6484375, 100.0]
    speeds = [0.0, 105.46875, 187.5, 105.46875, 0.0]
    accelerations = [0.0, 0.5625, 0.0, -0.5625, 0.0]
    for time_s, height, speed, accel in zip(times, heights, speeds, accelerations):
        sample = adapter.sample(segment, time_s)
        check(abs((sample["position_m"][2] - start[2]) * 1000.0 - height) < 1e-9,
              f"quintic height at {time_s}")
        check(abs(sample["position_m"][0] - start[0]) < 1e-15 and
              abs(sample["position_m"][1] - start[1]) < 1e-15,
              "quintic X/Y stay fixed")
        check(abs(sample["velocity_mps"][2] * 1000.0 - speed) < 1e-9,
              f"quintic velocity at {time_s}")
        check(abs(sample["acceleration_mps2"][2] - accel) < 1e-12,
              f"quintic acceleration at {time_s}")
        expected_name = "finished" if time_s == 1.0 else "ok"
        check(sample["status_name"] == expected_name,
              f"quintic status at {time_s}")
    beyond = adapter.sample(segment, 1.1)
    check(beyond["status_name"] == "finished" and
          abs(beyond["position_m"][2] - end[2]) < 1e-15 and
          np.linalg.norm(beyond["velocity_mps"]) == 0.0 and
          np.linalg.norm(beyond["acceleration_mps2"]) == 0.0,
          "sample beyond endpoint returns endpoint/zero derivatives")

    for bad_duration in (0.0, -0.1, float("nan"), float("inf")):
        bad = dict(segment, duration_s=bad_duration)
        check(adapter.validate(bad) == 2, f"invalid duration {bad_duration!r} rejected")
        _expect_trajectory_error(
            lambda bad=bad: adapter.sample(bad, 0.0), 2,
            f"sample invalid duration {bad_duration!r}",
        )
    bad_start = start.copy()
    bad_start[0] = float("nan")
    check(adapter.validate(dict(segment, start_m=bad_start)) == 2,
          "NaN start rejected")
    bad_end = end.copy()
    bad_end[2] = float("inf")
    _expect_trajectory_error(
        lambda: adapter.sample(dict(segment, end_m=bad_end), 0.5), 2,
        "Inf target rejected",
    )
    try:
        adapter.validate(segment, {"max_linear_speed_mps": 0.0})
    except ValueError:
        pass
    else:
        raise AssertionError("Python adapter must reject nonpositive linear speed limit")
    check(adapter.validate(segment, {"ik": {"position_tolerance_m": -1.0}}) == 4,
          "invalid embedded IK config rejected by C++")
    try:
        adapter.validate(segment, {"max_joint_speed_rad_s": float("nan")})
    except ValueError:
        pass
    else:
        raise AssertionError("Python adapter must reject NaN scalar config")
    try:
        adapter.validate(segment, {"max_linear_speed_mps": float("nan")})
    except ValueError:
        pass
    else:
        raise AssertionError("Python adapter must reject non-finite config before ctypes")
    try:
        adapter.validate(segment, {"free_axes_mask": 7})
    except ValueError:
        pass
    else:
        raise AssertionError("Python adapter must reject mask 7")
    try:
        adapter.validate(segment, {"ik": {"max_iterations": 2.9}})
    except ValueError:
        pass
    else:
        raise AssertionError("nested IK integer must be strictly validated")
    for bad_time in (-0.01, float("nan"), float("inf")):
        _expect_trajectory_error(
            lambda bad_time=bad_time: adapter.sample(segment, bad_time), 3,
            f"invalid sample time {bad_time!r}",
        )
    too_fast = dict(segment, duration_s=0.1)
    check(adapter.validate(too_fast) == 5,
          "too-fast lift rejected by peak linear speed/acceleration limits")
    _expect_trajectory_error(
        lambda: adapter.sample(too_fast, 0.05), 5, "too-fast sample"
    )
    hold = {"start_m": start, "end_m": start, "duration_s": 0.5}
    hold_sample = adapter.sample(hold, 0.25)
    check(hold_sample["status_name"] == "ok" and
          np.linalg.norm(hold_sample["velocity_mps"]) == 0.0 and
          np.linalg.norm(hold_sample["acceleration_mps2"]) == 0.0,
          "zero-distance hold is stationary")
    print(
        "PASS trajectory quintic / 1 s 100 mm reference table, zero endpoint "
        "velocity/acceleration, clamped finished, strict error guards"
    )


def test_lift_and_return_experiment() -> None:
    """运行两次 176 点实验并验证四组 SVG、CSV、报告、回调与重复一致性。"""
    adapter = TrajectoryAdapter()
    report = run_trajectory_experiment(adapter=adapter)
    results_dir = ROOT / "results"
    check(report["passed"] is True, "FL Lift and Return report must pass")
    check(report["sample_count"] == 176 and report["duration_s"] == 3.5 and
          report["control_period_s"] == 0.02,
          "experiment must have 176 samples over 3.5 s at 50 Hz")
    check(report["initial_constraint_error_m"] < 1e-9 and
          report["final_constraint_error_m"] < 1e-9,
          "initial and final constrained position error must be <1e-9 m")
    check(abs(report["initial_target_speed_mps"]) < 1e-12 and
          abs(report["final_target_speed_mps"]) < 1e-12 and
          abs(report["initial_target_acceleration_mps2"]) < 1e-12 and
          abs(report["final_target_acceleration_mps2"]) < 1e-12,
          "initial and final target velocity/acceleration near zero")
    check(report["max_boundary_speed_mps"] == 0.0 and
          report["max_boundary_acceleration_mps2"] == 0.0,
          "phase boundaries have continuous zero derivatives")
    check(report["max_constrained_error_mm"] < 0.1 and
          report["max_roundtrip_error_m"] < 1e-4,
          "FK roundtrip error within XZ 0.1 mm acceptance")
    check(report["ik_success_count"] == 176 and report["ik_success_rate"] == 1.0,
          "IK success must be 100 percent")
    check(report["hip_position_violations"] == 0 and
          report["knee_position_violations"] == 0 and
          report["joint_speed_violations"] == 0,
          "zero joint position/speed violations")
    check(report["knee_sign_switches"] == 0 and
          report["max_hip_step_rad"] <= 0.05 and
          report["max_knee_step_rad"] <= 0.05,
          "IK solutions continuous without knee branch switch")
    check(report["max_hip_speed_rad_s"] < 12.0 and
          report["max_knee_speed_rad_s"] < 12.0,
          "actual joint speeds below limits")
    csv_path = results_dir / "wheelleg_trajectory.csv"
    with csv_path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    check(len(rows) == 176, "CSV contains 176 rows")
    check(float(rows[0]["time_s"]) == 0.0 and
          abs(float(rows[-1]["time_s"]) - 3.5) < 1e-12,
          "CSV covers t=0..3.5 s inclusive")
    counts = Counter(row["phase"] for row in rows)
    check(counts == {
        "hold_stance": 26, "lift": 50, "hold_lifted": 25,
        "lower": 50, "recover_stance": 25,
    }, f"phase sample counts unexpected: {counts}")
    required_columns = {
        "target_z_m", "achieved_z_m", "desired_vz_mps", "desired_az_mps2",
        "hip_angle_rad", "knee_angle_rad", "hip_velocity_rad_s",
        "knee_velocity_rad_s", "hip_limit_rad_s", "knee_limit_rad_s",
        "roundtrip_error_m", "trajectory_status",
    }
    check(required_columns.issubset(rows[0].keys()),
          "CSV includes target/FK, velocity/acceleration, angles and limits")
    check(all(float(row["hip_limit_rad_s"]) == 12.0 and
              float(row["knee_limit_rad_s"]) == 12.0 for row in rows),
          "CSV carries configured joint speed limits")
    saved = {name: (results_dir / name).read_bytes() for name in ARTIFACT_NAMES}
    for name in ARTIFACT_NAMES:
        check((results_dir / name).is_file() and len(saved[name]) > 100,
              f"artifact must exist and be nonempty: {name}")
    title_expectations = {
        "wheelleg_trajectory_positions.svg": "target vs FK wheel center",
        "wheelleg_trajectory_velocity_acceleration.svg": "wheel-center velocity and acceleration",
        "wheelleg_trajectory_joint_angles.svg": "hip and knee joint angles",
        "wheelleg_trajectory_joint_velocities.svg": "joint speeds and limits",
    }
    for name, expected_title in title_expectations.items():
        root = ET.fromstring(saved[name].decode("utf-8"))
        text = saved[name].decode("utf-8")
        check(root.tag.endswith("svg") and expected_title in text,
              f"SVG title/root check: {name}")
        check(text.count("<polyline") >= 1,
              f"SVG contains plotted curve: {name}")
    check(saved["wheelleg_trajectory_positions.svg"].decode("utf-8").count("<polyline") >= 6,
          "position SVG plots target and FK for X/Y/Z")
    report_disk = json.loads(saved["wheelleg_trajectory_report.json"].decode("utf-8"))
    check(report_disk == report, "written JSON report equals returned report")
    report_again = run_trajectory_experiment(adapter=adapter)
    check(report_again == report, "repeating experiment returns identical report")
    for name, before in saved.items():
        check((results_dir / name).read_bytes() == before,
              f"repeating experiment yields byte-identical artifact: {name}")
    print(
        "PASS FL Wheel Lift and Return / 176 samples / phases 26-50-25-50-25 / "
        f"max constrained error {report['max_constrained_error_mm']:.3e} mm / "
        f"endpoint error {report['final_constraint_error_m']:.3e} m / "
        f"max hip/knee speed {report['max_hip_speed_rad_s']:.4f}/"
        f"{report['max_knee_speed_rad_s']:.4f} rad/s / 4 SVG / repeated identical"
    )


def test_python_atomic_failures() -> None:
    """验证 Python ABI 的关节超速、不可达 IK 与过快轨迹失败不推进参考角。"""
    adapter = TrajectoryAdapter()
    start = adapter.kinematics.forward_leg(0, 0.55, -1.125)
    lifted = start.copy()
    lifted[2] += 0.1
    lift = {"start_m": start, "end_m": lifted, "duration_s": 1.0}
    state = TrajectoryState(0.55, -1.125)
    config = {"free_axes_mask": 2, "max_joint_speed_rad_s": 0.03}
    first = adapter.step(0, lift, 0.0, 0.0, state, config=config)
    check(first["status_name"] == "ok", "initial slow-limit sample succeeds")
    last_good_hip = state.previous_hip_angle_rad
    last_good_knee = state.previous_knee_angle_rad
    last_good_success_time = state.previous_success_time_s
    error = None
    for index in range(1, 51):
        before_hip = state.previous_hip_angle_rad
        before_knee = state.previous_knee_angle_rad
        before_success_time = state.previous_success_time_s
        try:
            adapter.step(0, lift, index * 0.02, index * 0.02, state, config=config)
        except TrajectoryError as exc:
            error = exc
            check(exc.status == 8 and exc.status_name == "joint_velocity_limit",
                  f"slow-limit failure should be joint_velocity_limit, got {exc}")
            check(state.previous_hip_angle_rad == before_hip and
                  state.previous_knee_angle_rad == before_knee,
                  "joint-speed failure leaves Python state reference unchanged")
            check(state.previous_command_time_s == index * 0.02 and
                  state.previous_success_time_s == before_success_time and
                  state.has_success and state.has_command,
                  "joint-speed failure advances actual command time, not success time")
            break
        last_good_hip = state.previous_hip_angle_rad
        last_good_knee = state.previous_knee_angle_rad
        last_good_success_time = state.previous_success_time_s
    check(error is not None, "tightened joint speed limit must reject motion")
    check(state.previous_hip_angle_rad == last_good_hip and
          state.previous_knee_angle_rad == last_good_knee and
          state.previous_success_time_s == last_good_success_time,
          "failed sample never becomes next reference or success time")

    too_fast = {"start_m": start, "end_m": lifted, "duration_s": 0.1}
    fast_state = TrajectoryState(0.55, -1.125)
    exc = _expect_trajectory_error(
        lambda: adapter.step(0, too_fast, 0.0, 0.0, fast_state,
                             config={"free_axes_mask": 2}),
        5, "too-fast Python step",
    )
    check(exc.status_name == "limit_exceeded" and
          not fast_state.has_success and fast_state.has_command and
          fast_state.previous_success_time_s == 0.0 and
          fast_state.previous_command_time_s == 0.0 and
          fast_state.previous_hip_angle_rad == 0.55 and
          fast_state.previous_knee_angle_rad == -1.125,
          "too-fast motion rejected, keeps initial reference and records hold tick")

    far = {"start_m": start, "end_m": np.array([10.0, 0.0, 0.0]),
           "duration_s": 10.0}
    far_state = TrajectoryState(0.55, -1.125)
    far_config = {
        "free_axes_mask": 0, "max_linear_speed_mps": 2.0,
        "max_linear_acceleration_mps2": 10.0,
    }
    adapter.step(0, far, 0.0, 0.0, far_state, config=far_config)
    far_error = None
    far_failure_time = 0.0
    for index in range(1, 501):
        before_hip = far_state.previous_hip_angle_rad
        before_knee = far_state.previous_knee_angle_rad
        before_success_time = far_state.previous_success_time_s
        try:
            adapter.step(0, far, index * 0.02, index * 0.02, far_state,
                         config=far_config)
        except TrajectoryError as exc:
            far_error = exc
            far_failure_time = index * 0.02
            check(exc.status == 6 and exc.status_name == "ik_failed" and
                  exc.ik_status != 0 and
                  far_state.last_ik_status == exc.ik_status,
                  f"unreachable mid-experiment must report ik_failed with IK cause: {exc}")
            check(far_state.previous_hip_angle_rad == before_hip and
                  far_state.previous_knee_angle_rad == before_knee,
                  "IK failure leaves last successful Python reference angles unchanged")
            check(far_state.previous_success_time_s == before_success_time and
                  far_state.previous_command_time_s == far_failure_time,
                  "IK failure keeps success time and advances actual command time")
            break
    check(far_error is not None and
          far_error.ik_status_name in {"target_too_far", "not_converged"},
          "unreachable target should expose an explicit IK failure diagnostic")
    check(far_state.has_success and far_state.has_command and
          far_state.previous_success_time_s > 0.0 and
          far_state.previous_success_time_s < far_failure_time,
          "state keeps last successful time distinct from failing command time")
    print(
        "PASS trajectory Python atomic failures / joint_velocity_limit leaves "
        "reference unchanged / too-fast limit_exceeded / mid-path ik_failed "
        f"({far_error.ik_status_name}) keeps last valid reference and exposes cause"
    )


def test_velocity_retry_pause_and_initial_pose() -> None:
    """审计回归：1 rad/s 失败重试不得累积速度额度；首帧3 mm偏移必须拒绝。"""
    adapter = TrajectoryAdapter()
    start = adapter.kinematics.forward_leg(0, 0.55, -1.125)
    lifted = start.copy()
    lifted[2] += 0.1
    lift = {"start_m": start, "end_m": lifted, "duration_s": 1.0}
    state = TrajectoryState(0.55, -1.125)
    config = {"free_axes_mask": 2, "max_joint_speed_rad_s": 1.0}
    first_error = None
    last_success = None
    failure_index = -1
    for index in range(51):
        try:
            last_success = adapter.step(
                0, lift, index * 0.02, index * 0.02, state, config=config
            )
        except TrajectoryError as exc:
            first_error = exc
            failure_index = index
            break
    check(first_error is not None and failure_index == 16 and
          first_error.status == 8 and first_error.status_name == "joint_velocity_limit",
          "1 rad/s audit case must first reject t=0.32 s as joint_velocity_limit")
    failure_time = failure_index * 0.02
    success_time_before = state.previous_success_time_s
    last_success_hip = state.previous_hip_angle_rad
    last_success_knee = state.previous_knee_angle_rad
    check(last_success is not None and
          abs(success_time_before - 0.30) < 1e-12 and
          state.previous_command_time_s == failure_time and
          state.has_success and state.has_command and
          state.previous_hip_angle_rad == last_success["hip_angle_rad"] and
          state.previous_knee_angle_rad == last_success["knee_angle_rad"],
          "first failure marks hold tick but preserves t=0.30 reference")

    # 旧实现用 t=0.34-0.30=0.04 s 计算，错误地接受同目标；修复后仍须拒绝。
    retry_time = failure_time + 0.02
    retry_error = _expect_trajectory_error(
        lambda: adapter.step(0, lift, failure_time, retry_time, state, config=config),
        8, "same target retry one cycle later",
    )
    check(retry_error.status_name == "joint_velocity_limit" and
          state.previous_command_time_s == retry_time and
          state.previous_success_time_s == success_time_before and
          state.previous_hip_angle_rad == last_success_hip and
          state.previous_knee_angle_rad == last_success_knee,
          "retry advances actual command time while preserving reference/success time")
    last_failure_time = retry_time
    for retry in range(1, 5):
        tick = failure_time + 0.02 * (retry + 1)
        _expect_trajectory_error(
            lambda tick=tick: adapter.step(
                0, lift, failure_time, tick, state, config=config
            ),
            8, f"continuous failure retry {retry}",
        )
        check(state.previous_command_time_s == tick and
              state.previous_success_time_s == success_time_before and
              state.previous_knee_angle_rad == last_success_knee,
              "continuous failures only advance actual command time")
        last_failure_time = tick
    pause_time = last_failure_time + 0.5
    _expect_trajectory_error(
        lambda: adapter.step(0, lift, failure_time, pause_time, state, config=config),
        8, "pause retry after 0.5 s",
    )
    check(state.previous_command_time_s == pause_time and
          state.previous_success_time_s == success_time_before and
          state.previous_knee_angle_rad == last_success_knee,
          "0.5 s pause does not accumulate extra one-period displacement allowance")

    offset = start.copy()
    offset[2] += 0.003
    offset_segment = {"start_m": offset, "end_m": offset, "duration_s": 0.5}
    pose_config = {"free_axes_mask": 2}
    pose_state = TrajectoryState(0.55, -1.125)
    pose_error = _expect_trajectory_error(
        lambda: adapter.step(0, offset_segment, 0.0, 0.0, pose_state,
                             config=pose_config),
        11, "first-frame 3 mm offset",
    )
    check(pose_error.status_name == "initial_pose_mismatch" and
          not pose_state.has_success and pose_state.has_command and
          pose_state.previous_success_time_s == 0.0 and
          pose_state.previous_command_time_s == 0.0 and
          pose_state.previous_hip_angle_rad == 0.55 and
          pose_state.previous_knee_angle_rad == -1.125,
          "initial mismatch rejected without success/zero-velocity acceptance")
    _expect_trajectory_error(
        lambda: adapter.step(0, offset_segment, 0.02, 0.02, pose_state,
                             config=pose_config),
        11, "first-frame offset retry before success",
    )
    check(pose_state.previous_command_time_s == 0.02 and
          not pose_state.has_success and
          pose_state.previous_hip_angle_rad == 0.55,
          "offset retries before first success stay rejected and advance hold tick")
    initial_hold = {"start_m": start, "end_m": start, "duration_s": 0.5}
    initialized = adapter.step(
        0, initial_hold, 0.0, 0.04, pose_state, config=pose_config
    )
    check(initialized["status_name"] == "ok" and pose_state.has_success and
          pose_state.previous_success_time_s == 0.04 and
          pose_state.previous_command_time_s == 0.04 and
          abs(pose_state.previous_hip_angle_rad - 0.55) < 1e-9 and
          abs(pose_state.previous_knee_angle_rad + 1.125) < 1e-9,
          "matching initial target succeeds and initializes both state times")
    free_offset = start.copy()
    free_offset[1] += 0.003
    free_segment = {"start_m": free_offset, "end_m": free_offset, "duration_s": 0.5}
    free_state = TrajectoryState(0.55, -1.125)
    free_result = adapter.step(
        0, free_segment, 0.0, 0.0, free_state, config=pose_config
    )
    check(free_result["status_name"] == "ok" and free_state.has_success,
          "3 mm offset only on free Y axis remains valid at initialization")
    print(
        "PASS trajectory Python audit regression / limit 1 rad/s first reject "
        "t=0.32 s; retry+continuous+pause rejected; reference/success time preserved; "
        "command time advances; first-frame 3 mm offset initial_pose_mismatch; "
        "free-Y offset accepted"
    )


def main() -> int:
    """运行全部轨迹 Python 回归并返回退出码。

    返回：
        全部通过返回0，否则抛出 AssertionError。
    """
    test_quintic_sampling_and_errors()
    test_lift_and_return_experiment()
    test_python_atomic_failures()
    test_velocity_retry_pause_and_initial_pose()
    print("PASS wheelleg trajectory planning / quintic, tracking constraints, 176-point experiment")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
