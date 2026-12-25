"""Day 7 关节跟踪/真实动力学实验 Python 回归。"""

from __future__ import annotations

import csv
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.joint_tracking import (  # noqa: E402
    DEFAULT_ACTIVE_LEG_POSITION_RAD,
    JointTrackingAdapter,
)
from hal.sim.wheelleg.constants import ACTIVE_16DOF_REFERENCE_INDICES  # noqa: E402
from hal.sim.wheelleg.tracking_experiments import (  # noqa: E402
    LIFT_DURATION_S,
    LIFT_SAMPLES,
    STATIC_DURATION_S,
    STATIC_SAMPLES,
    run_tracking_experiments,
)


def check(condition: bool, message: str) -> None:
    """断言条件为真，否则抛出带说明的 AssertionError。

    参数：
        condition: 必须为真的条件。
        message: 失败说明。
    """
    if not condition:
        raise AssertionError(message)


def _artifact_hashes(directory: Path, names: tuple[str, ...]) -> dict[str, str]:
    """计算若干实验产物的 SHA-256，用于重复运行字节一致性比较。

    参数：
        directory: 产物目录。
        names: 文件名序列。
    返回：
        文件名到十六进制 SHA-256 的字典。
    """
    result = {}
    for name in names:
        path = directory / name
        check(path.is_file(), f"missing artifact: {name}")
        result[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    return result


def test_joint_tracking_adapter_statuses() -> None:
    """验证Python跟踪适配正常成功、急停保持、参考失效、观测超时与reset。"""
    # 使用轻量编码器等价观测，不在父进程加载约0.9GB的MuJoCo模型；
    # 真实模型只在三个隔离子进程中各自加载一次。
    leg_positions = np.zeros(12, dtype=np.float64)
    for active_index, reference_index in enumerate(
        ACTIVE_16DOF_REFERENCE_INDICES[:8]
    ):
        leg_positions[reference_index] = DEFAULT_ACTIVE_LEG_POSITION_RAD[active_index]
    observation = SimpleNamespace(
        time_s=0.0,
        base_position_m=np.array([0.0, 0.0, 0.42]),
        base_quaternion_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
        base_linear_velocity_mps=np.zeros(3),
        base_angular_velocity_rad_s=np.zeros(3),
        leg_joint_positions_rad=leg_positions,
        leg_joint_velocities_rad_s=np.zeros(12),
        wheel_positions_rad=np.zeros(4),
        wheel_velocities_rad_s=np.zeros(4),
        joint_torques_nm=np.zeros(16),
        wheel_contact_mask=15,
        motor_saturated_mask=0,
        age_s=0.0,
    )
    tracker = JointTrackingAdapter()
    positions = np.zeros(12, dtype=np.float64)
    positions[:8] = DEFAULT_ACTIVE_LEG_POSITION_RAD
    velocities = np.zeros(12, dtype=np.float64)
    reference = tracker.make_reference(positions, velocities)
    result = tracker.update(observation, reference, now_s=observation.time_s)
    check(result["status"] == 0 and result["status_name"] == "ok" and
          result["action_written"] and
          np.allclose(result["action"]["position_rad"][:8], positions[:8]) and
          np.allclose(result["action"]["velocity_rad_s"][8:12], 0.0) and
          result["diagnostics"]["update_count"] == 1 and
          result["diagnostics"]["max_position_error_rad"] == 0.0,
          "matching default reference succeeds and writes positions/zero wheels")
    check(result["action"]["joint_count"] == 12 and
          result["action"]["command_sequence"] == 1,
          "C ABI action count and sequence mapped")

    # 急停：安全保持当前位置和零轮速；锁存持续到reset。
    emergency = tracker.update(
        observation, reference, now_s=observation.time_s,
        config={"emergency_stop_requested": True},
    )
    check(emergency["status"] == 11 and
          emergency["status_name"] == "emergency_stop" and
          emergency["action_written"] and
          emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(emergency["action"]["position_rad"][:8],
                      result["action"]["position_rad"][:8]) and
          np.allclose(emergency["action"]["velocity_rad_s"][8:12], 0.0),
          "emergency stop latches and emits hold-position/zero-wheel action")
    latched = tracker.update(observation, reference, now_s=observation.time_s)
    check(latched["status"] == 11 and latched["diagnostics"]["emergency_stop_latched"],
          "emergency latch persists without explicit request")
    tracker.reset()
    recovered = tracker.update(observation, reference, now_s=observation.time_s)
    check(recovered["status"] == 0 and not recovered["diagnostics"]["emergency_stop_latched"],
          "reset clears emergency latch")

    # 观测超时应返回明确状态且不覆盖上一动作。
    previous_action = recovered["action"]
    stale = tracker.update(
        observation, reference, now_s=observation.time_s + 0.2
    )
    check(stale["status"] == 3 and stale["status_name"] == "stale_observation" and
          not stale["action_written"] and
          np.array_equal(stale["action"]["position_rad"],
                         previous_action["position_rad"]) and
          stale["diagnostics"]["last_status"] == 3,
          "stale observation rejected without modifying last action")

    # 上游参考标记无效：返回 reference_unavailable 并写当前位置保持动作。
    invalid_reference = tracker.make_reference(
        positions, velocities, valid=False
    )
    unavailable = tracker.update(
        observation, invalid_reference, now_s=observation.time_s
    )
    actual_hold = np.array(
        [observation.leg_joint_positions_rad[i]
         for i in (1, 2, 4, 5, 7, 8, 10, 11)], dtype=np.float64
    )
    check(unavailable["status"] == 5 and
          unavailable["status_name"] == "reference_unavailable" and
          unavailable["action_written"] and
          np.allclose(unavailable["action"]["position_rad"][:8], actual_hold) and
          np.allclose(unavailable["action"]["velocity_rad_s"][8:12], 0.0),
          "invalid/IK-failed reference outputs measure-position hold action")
    for bad_config in (
        {"max_command_rate_rad_s": float("nan")},
        {"max_tracking_error_cycles": 2.9},
        {"emergency_stop_requested": 2},
    ):
        try:
            tracker._make_config(bad_config)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid tracking config accepted: {bad_config}")
    print(
        "PASS Python tracking adapter / ok + emergency hold/latch/reset + "
        "stale keeps action + reference_unavailable hold + strict config"
    )
    tracker.close()


def test_three_dynamics_experiments() -> None:
    """运行三项实验并验证指标、失败捕获、科研CSV、SVG、provenance和重复性。"""
    report = run_tracking_experiments()
    results_dir = ROOT / "results"
    check(report["passed"] is True, "tracking experiment report must pass")
    check(report["experiment_order"] == ["static_stance", "fixed_lift", "free_lift"],
          "three experiments present in required order")
    model = report["model"]
    check(model["leg_actuator_mode"] == "position" and
          model["wheel_actuator_mode"] == "velocity" and
          model["leg_kp"] == 50.0 and model["leg_kd"] == 1.5 and
          model["wheel_kd"] == 1.0 and model["max_torque_nm"] == 17.0 and
          model["physics_dt_s"] == 0.002 and
          model["control_period_s"] == 0.02 and
          model["physics_steps_per_control"] == 10 and
          model["gravity_on"] and model["ground_contact_on"],
          "original MuJoCo actuator parameters/timebases preserved")
    static = report["experiments"]["static_stance"]
    fixed = report["experiments"]["fixed_lift"]
    free = report["experiments"]["free_lift"]
    check(static["sample_count"] == STATIC_SAMPLES == 251 and
          static["duration_s"] == STATIC_DURATION_S and
          fixed["sample_count"] == LIFT_SAMPLES == 176 and
          free["sample_count"] == LIFT_SAMPLES == 176 and
          fixed["duration_s"] == free["duration_s"] == LIFT_DURATION_S,
          "static 5 s/251 and both lift 3.5 s/176 sample counts")
    check(all(experiment["outcome"] != "tracking_failure"
              for experiment in (static, fixed, free)) and
          all(experiment["first_failure"] is None
              for experiment in (static, fixed, free)),
          "all 603 control cycles execute tracking with ok status")
    check(static["outcome"] == "completed" and fixed["outcome"] == "completed" and
          free["outcome"] == "goal_not_achieved" and
          free["failure_reason"] is not None and
          free["failure_reason"]["fl_wheel_airborne_samples"] <= 5 and
          free["failure_reason"]["wheel_airborne_samples"][3] > 50,
          "static/fixed completed; free-body lift captured non-fall goal failure")
    check(static["max_joint_tracking_error_rad"] < 0.2 and
          fixed["max_joint_tracking_error_rad"] < 0.2 and
          static["joint_position_rmse_rad"] < 0.1 and
          fixed["joint_position_rmse_rad"] < 0.1 and
          0.0 < static["steady_state_max_abs_mean_error_rad"] < 0.2,
          "static/fixed tracking errors remain bounded with honest magnitudes")
    check(fixed["max_base_tilt_deg"] < 0.05 and
          abs(fixed["end_base_height_m"] - 0.42) < 1e-3 and
          fixed["wheel_airborne_samples"][0] > 50 and
          fixed["wheel_contact_samples"][0] < fixed["sample_count"] and
          fixed["fl_wheel_longest_airborne_run"] > 20,
          "fixed base is level and FL wheel sustains airborne lift")
    check(static["wheel_airborne_samples"] == [0, 0, 0, 0] and
          static["max_wheel_contact_count"] == 4 and
          static["min_wheel_contact_count"] == 4 and
          static["max_base_tilt_deg"] < 2.0 and
          static["torque_saturation_samples"] == 0,
          "static ground contact/no fall/no saturation")
    check(free["max_base_tilt_deg"] > 10.0 and
          free["max_base_tilt_deg"] < 30.0 and
          free["max_abs_contact_wheel_velocity_rad_s"] < 2.0 and
          free["torque_saturation_samples"] == 0 and
          free["wheel_airborne_samples"][0] <= 5 and
          free["wheel_airborne_samples"][3] > 50,
          "free body tilt/unloading and wheel contact ground truth captured")
    check(all(experiment["torque_saturation_samples"] == 0 and
              experiment["torque_saturation_sample_ratio"] == 0.0 and
              experiment["max_joint_torque_nm"] < 17.0
              for experiment in (static, fixed, free)),
          "no torque saturation in any experiment under original limits")
    acceptance = report["acceptance"]
    check(acceptance["joint_command_position_violations"] == 0 and
          acceptance["joint_command_velocity_violations"] == 0 and
          acceptance["nonfinite_outputs"] == 0 and
          acceptance["control_period_s"] == 0.02 and
          acceptance["static_stance_completed"] and
          acceptance["fixed_body_lift_completed"] and
          acceptance["free_body_lift_completed_or_failure_captured"],
          "acceptance: zero command violations/nonfinite and all experiments handled")
    provenance = report["data_provenance"]
    check("base_height" in provenance["simulation_truth_only_not_directly_measurable"] and
          "wheel_contact_mask" in
          provenance["simulation_truth_only_not_directly_measurable"] and
          "actual_joint_position" in
          provenance["future_hardware_controller_observable_or_encoder_derived"] and
          "joint_torque" in
          provenance["future_hardware_can_estimate_from_motor_current_or_torque_sensor"],
          "simulation truth vs future-measurable provenance explicitly separated")

    csv_path = results_dir / "wheelleg_tracking.csv"
    with csv_path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        fieldnames = list(reader.fieldnames or [])
        rows = list(reader)
    required_columns = {
        "time_s", "base_height", "roll", "pitch", "wheel_contact_mask",
        "torque_saturation", "experiment", "tracking_status",
        "max_position_error_rad", "max_velocity_error_rad_s",
    }
    check(required_columns.issubset(fieldnames),
          "CSV has scalar research fields")
    for prefix in (
        "target_joint_position_", "actual_joint_position_",
        "joint_position_error_", "joint_velocity_", "joint_torque_",
        "wheel_velocity_", "target_wheel_position_x_",
        "actual_wheel_position_z_",
    ):
        check(sum(name.startswith(prefix) for name in fieldnames) >= 4,
              f"CSV has per-joint/wheel vector columns: {prefix}")
    check(len(rows) == 603, "CSV contains 603 control-cycle rows across experiments")
    counts = Counter(row["experiment"] for row in rows)
    check(counts == {"static_stance": 251, "fixed_lift": 176, "free_lift": 176},
          "CSV experiment row counts match durations")
    check(abs(float(rows[0]["time_s"])) < 1e-12 and
          abs(float(rows[250]["time_s"]) - 5.0) < 1e-9 and
          abs(float(rows[-1]["time_s"]) - 3.5) < 1e-9,
          "CSV time columns include initial and endpoint at 50 Hz")
    for row in rows:
        for index in range(8):
            for prefix in (
                "target_joint_position_", "actual_joint_position_",
                "joint_position_error_", "joint_velocity_", "joint_torque_",
            ):
                check(math.isfinite(float(row[f"{prefix}{index}"])),
                      f"CSV finite {prefix}{index}")
        check(all(math.isfinite(float(row[f"wheel_velocity_{i}"])) for i in range(4)),
              "CSV finite wheel velocities")
        check(int(row["wheel_contact_mask"]) in range(16) and
              int(row["torque_saturation"]) in (0, 1),
              "CSV contact mask/saturation valid")

    names = (
        "wheelleg_tracking.csv", "wheelleg_tracking_report.json",
        "wheelleg_tracking_positions.svg", "wheelleg_tracking_errors.svg",
        "wheelleg_tracking_torques.svg", "wheelleg_tracking_base_attitude.svg",
    )
    before = _artifact_hashes(results_dir, names)
    title_expectations = {
        "wheelleg_tracking_positions.svg": "FL wheel center target vs FK actual",
        "wheelleg_tracking_errors.svg": "joint position tracking errors",
        "wheelleg_tracking_torques.svg": "FL hip/knee actuator torque",
        "wheelleg_tracking_base_attitude.svg": "base tilt and height",
    }
    for name, expected in title_expectations.items():
        text = (results_dir / name).read_text(encoding="utf-8")
        root = ET.fromstring(text)
        check(root.tag.endswith("svg") and expected in text and
              text.count("<polyline") >= 6,
              f"SVG parses and has curves: {name}")
    report_disk = json.loads(
        (results_dir / "wheelleg_tracking_report.json").read_text(encoding="utf-8")
    )
    check(report_disk == report, "written JSON report equals returned report")

    # 相同初始条件重复运行：全部实验产物逐字节一致。
    report_again = run_tracking_experiments()
    after = _artifact_hashes(results_dir, names)
    check(report_again == report and before == after,
          "same initial conditions reproduce identical report and byte artifacts")
    print(
        "PASS dynamics experiments / static251 + fixed176 + free176 all tracking ok / "
        f"static RMSE {static['joint_position_rmse_rad']:.4f} rad max torque "
        f"{static['max_joint_torque_nm']:.3f} Nm / fixed max joint error "
        f"{fixed['max_joint_tracking_error_rad']:.4f} rad FL airborne "
        f"{fixed['wheel_airborne_samples'][0]} samples / free tilt "
        f"{free['max_base_tilt_deg']:.2f} deg FL airborne "
        f"{free['wheel_airborne_samples'][0]} RR airborne "
        f"{free['wheel_airborne_samples'][3]} samples / outcome captured / "
        "zero command position/speed violations/nonfinite/saturation"
    )
    print(
        "PASS research data / 603-row CSV + report + 4 SVGs / finite fields + "
        "provenance separated / repeated run byte-identical"
    )


def main() -> int:
    """运行全部Day7跟踪Python回归。

    返回：
        通过返回0，否则AssertionError。
    """
    test_joint_tracking_adapter_statuses()
    test_three_dynamics_experiments()
    print(
        "PASS wheelleg joint tracking and dynamics validation / "
        "C++ core, real MuJoCo, research data"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
