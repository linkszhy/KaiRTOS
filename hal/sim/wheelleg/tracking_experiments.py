"""Day 7 动力学执行链路与三项真实 MuJoCo 实验。

链路：Trajectory → IK → JointTrackingController（C++）→ MuJoCo low-level
position/velocity actuators → mj_step → WheelLegObservation → RobotState → 跟踪。
所有控制周期都只通过 WheelLegModel.set_action/step 推进真实物理，不直接改 qpos。
"""

from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys
import tempfile
from collections import Counter
from dataclasses import replace
from pathlib import Path

import numpy as np

from .constants import (
    ACTIVE_16DOF_REFERENCE_INDICES,
    CONTROL_PERIOD_S,
    DEFAULT_BASE_POSITION_M,
    EFFORT_LIMIT_NM,
    FALL_HEIGHT_M,
    FALL_TILT_DEG,
    LEG_POSITION_KD,
    LEG_POSITION_KP,
    SCENE_12DOF_XML,
    WHEEL_VELOCITY_KD,
)
from .joint_tracking import (
    DEFAULT_ACTIVE_LEG_POSITION_RAD,
    JointTrackingAdapter,
)
from .kinematics import KinematicsAdapter
from .model import (
    SUPPORT_FORCE_THRESHOLD_N,
    SUPPORT_NORMAL_MIN_UPWARD_Z,
    WheelLegModel,
)
from .support_geometry import SupportGeometryAdapter
from .trajectory import TrajectoryAdapter, TrajectoryError, TrajectoryState
from .trajectory_experiments import (
    INITIAL_HIP_RAD,
    INITIAL_KNEE_RAD,
    LIFT_HEIGHT_M,
    PHASES,
    _nice_range,
)

ROOT = Path(__file__).resolve().parents[3]
TRACKING_PERIOD_S = float(CONTROL_PERIOD_S)
STATIC_DURATION_S = 5.0
LIFT_DURATION_S = 3.5
HIP_LIMIT_RAD = 2.58
KNEE_LIMIT_RAD = 2.65
JOINT_VELOCITY_LIMIT_RAD_S = 12.0
STATIC_SAMPLES = int(round(STATIC_DURATION_S / TRACKING_PERIOD_S)) + 1
LIFT_SAMPLES = int(round(LIFT_DURATION_S / TRACKING_PERIOD_S)) + 1
SUPPORT_CONTACT_FORCE_THRESHOLD_N = SUPPORT_FORCE_THRESHOLD_N

PROTECTION_SCENARIOS = (
    {
        "name": "emergency_hold",
        "duration_s": 4.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 0.0,
        "description": "normal stance 1 s, then latched emergency stop hold 3 s",
    },
    {
        "name": "persistent_ik_failure_hold",
        "duration_s": 4.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 0.0,
        "description": "normal stance 1 s, then continuous invalid IK reference 3 s",
    },
    {
        "name": "short_reference_loss_recovery",
        "duration_s": 2.5,
        "trigger_s": 1.0,
        "recovery_s": 1.04,
        "pre_wheel_speed_rad_s": 0.0,
        "description": "invalid IK reference for 2 cycles, then valid reference recovery",
    },
    {
        "name": "observation_timeout_hold",
        "duration_s": 3.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 0.0,
        "description": "normal stance 1 s, then persistent stale observation 2 s without emergency -> automatic stop/fault protection",
    },
    {
        "name": "moving_observation_timeout",
        "duration_s": 4.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 3.0,
        "collect_stop_metrics": True,
        "description": "drive at 3 rad/s for 1 s, then stale observation 3 s without emergency -> wheel stop protection",
    },
    {
        "name": "moving_nan_observation",
        "duration_s": 4.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 3.0,
        "collect_stop_metrics": True,
        "description": "drive at 3 rad/s for 1 s, then inject NaN into one leg encoder observation for 3 s without emergency -> wheel stop protection",
    },
    {
        "name": "observation_timeout_recovery",
        "duration_s": 2.5,
        "trigger_s": 1.0,
        "recovery_s": 1.04,
        "pre_wheel_speed_rad_s": 3.0,
        "description": "drive at 3 rad/s, stale observation for 2 cycles, then fresh valid observation recovery",
    },
    {
        "name": "post_fault_rearm_flow",
        "duration_s": 4.5,
        "trigger_s": 1.0,
        "recovery_s": None,
        "fault_clear_s": 2.0,
        "pre_wheel_speed_rad_s": 0.0,
        "description": "stale observation triggers persistent fault; explicit reset at 2 s then smooth rate-limited rearm and re-enable 3 rad/s drive",
    },
    {
        "name": "emergency_with_stale_observation",
        "duration_s": 3.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 3.0,
        "collect_stop_metrics": True,
        "description": "wheel speed target 3 rad/s for 1 s, then stale observation + emergency",
    },
    {
        "name": "moving_emergency_stop",
        "duration_s": 4.0,
        "trigger_s": 1.0,
        "recovery_s": None,
        "pre_wheel_speed_rad_s": 3.0,
        "collect_stop_metrics": True,
        "description": "drive at 3 rad/s for 1 s with valid observations, then independent emergency request and 3 s stop window",
    },
)

STOP_BODY_SETTLE_SPEED_MPS = 0.01
STOP_WHEEL_SETTLE_SPEED_RAD_S = 0.05


def _make_fixed_base_model() -> WheelLegModel:
    """在临时场景副本中加入强力world→base_link weld，仅用于固定机身抬轮实验。

    返回：
        12-DOF WheelLegModel；原始场景/执行器增益/力矩限幅不修改。
    """
    original = Path(SCENE_12DOF_XML).read_text(encoding="utf-8")
    insert = (
        '  <equality>\n'
        '    <weld body1="world" body2="base_link" '
        'relpose="0 0 0.42 1 0 0 0" solref="0.002 1" '
        'solimp="0.99 0.9999 0.0001"/>\n'
        '  </equality>\n'
    )
    fixed = original.replace("</mujoco>", insert + "</mujoco>")
    temporary = Path(SCENE_12DOF_XML).with_name(
        f"_tracking_fixed_scene_{os.getpid()}.xml"
    )
    temporary.write_text(fixed, encoding="utf-8")
    try:
        return WheelLegModel(scene_xml=temporary)
    finally:
        temporary.unlink(missing_ok=True)


def _active_leg_positions(observation) -> np.ndarray:
    """从旧16槽观测取活动8个腿部位置。

    参数：
        observation: WheelLegObservation。
    返回：
        shape (8,) 的活动腿位置，单位 rad，顺序 FL/FR/RL/RR 各 hip,knee。
    """
    return np.array(
        [observation.leg_joint_positions_rad[index]
         for index in ACTIVE_16DOF_REFERENCE_INDICES[:8]],
        dtype=np.float64,
    )


def _active_leg_velocities(observation) -> np.ndarray:
    """从旧16槽观测取活动8个腿部角速度。

    参数：
        observation: WheelLegObservation。
    返回：
        shape (8,) 的活动腿速度，单位 rad/s。
    """
    return np.array(
        [observation.leg_joint_velocities_rad_s[index]
         for index in ACTIVE_16DOF_REFERENCE_INDICES[:8]],
        dtype=np.float64,
    )


def _active_leg_torques(observation) -> np.ndarray:
    """从旧16槽观测取活动8个腿部执行器实际力矩。

    参数：
        observation: WheelLegObservation。
    返回：
        shape (8,) 的腿部力矩，单位 N·m；这是 MuJoCo actuator_force。
    """
    return np.array(
        [observation.joint_torques_nm[index]
         for index in ACTIVE_16DOF_REFERENCE_INDICES[:8]],
        dtype=np.float64,
    )


def _active_wheel_torques(observation) -> np.ndarray:
    """从旧16槽观测取4个轮执行器实际力矩。

    参数：
        observation: WheelLegObservation。
    返回：
        shape (4,) 的轮力矩，单位 N·m。
    """
    return np.array(
        [observation.joint_torques_nm[index]
         for index in ACTIVE_16DOF_REFERENCE_INDICES[8:]],
        dtype=np.float64,
    )


def _active_saturation_mask(reference_mask: int) -> int:
    """把旧16槽电机饱和位图转换为12主动槽位图。

    参数：
        reference_mask: observation.motor_saturated_mask（旧16位布局）。
    返回：
        bit i 对应活动关节i的12位饱和位图。
    """
    active = 0
    for active_index, reference_index in enumerate(ACTIVE_16DOF_REFERENCE_INDICES):
        if int(reference_mask) & (1 << reference_index):
            active |= 1 << active_index
    return active


def _tilt_rad(observation) -> float:
    """由MuJoCo机身四元数计算机身z轴相对世界z轴的倾角。

    参数：
        observation: WheelLegObservation。
    返回：
        倾角，单位 rad。
    """
    qw, qx, qy, qz = observation.base_quaternion_wxyz
    del qw, qz
    cosine = max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))
    return float(math.acos(cosine))


def _stop_performance_metrics(
    samples: list[dict],
    trigger_time_s: float,
) -> dict:
    """由2 ms物理步长遥测计算停车前冲与稳定时间指标。

    参数：
        samples: 触发时刻起的物理步长样本，每项含time_s/base_x_m/
            base_vx_mps/max_abs_wheel_rad_s。
        trigger_time_s: 停车动作触发控制时刻，单位s。
    返回：
        max_forward_displacement_mm、time_to_peak_displacement_s、
        body_settling_time_s、wheel_settling_time_s；无遥测时为None。
    """
    empty = {
        "max_forward_displacement_mm": None,
        "time_to_peak_displacement_s": None,
        "body_settling_time_s": None,
        "wheel_settling_time_s": None,
    }
    if not samples:
        return empty
    anchor_x_m = float(samples[0]["base_x_m"])
    displacements_mm = [
        (float(sample["base_x_m"]) - anchor_x_m) * 1000.0
        for sample in samples
    ]
    max_displacement_mm = max(displacements_mm)
    peak_index = displacements_mm.index(max_displacement_mm)
    peak_time_s = float(samples[peak_index]["time_s"]) - trigger_time_s

    def settled_time(values: list[float], threshold: float):
        """返回从某样本起持续低于阈值直到窗口结束的最早时刻。

        参数：
            values: 按时间排序的速度绝对值序列。
            threshold: 严格低于该阈值的稳定判据。
        返回：
            最早稳定样本相对触发时刻的时间；窗口末尾仍未稳定返回None。
        """
        last_bad_index = len(values) - 1
        while last_bad_index >= 0 and abs(values[last_bad_index]) < threshold:
            last_bad_index -= 1
        first_settled_index = last_bad_index + 1
        if first_settled_index >= len(values):
            return None
        return float(samples[first_settled_index]["time_s"]) - trigger_time_s

    return {
        "max_forward_displacement_mm": max_displacement_mm,
        "time_to_peak_displacement_s": peak_time_s,
        "body_settling_time_s": settled_time(
            [float(sample["base_vx_mps"]) for sample in samples],
            STOP_BODY_SETTLE_SPEED_MPS,
        ),
        "wheel_settling_time_s": settled_time(
            [float(sample["max_abs_wheel_rad_s"]) for sample in samples],
            STOP_WHEEL_SETTLE_SPEED_RAD_S,
        ),
    }


def _run_protection_scenarios(
    model: WheelLegModel,
    names: tuple[str, ...] | None = None,
) -> list[dict]:
    """在同一个MuJoCo实例上重置并运行全部保护降级长时动力学场景。

    参数：
        model: 默认浮动基 WheelLegModel；每个场景前 reset 回相同初始条件。
        names: 可选场景名子集；None运行全部。每个独立场景新建 JointTrackingAdapter，
            不让另一个故障场景的reset/重使能状态残留影响本场景。
    返回：
        所有场景逐控制周期的保护记录行（含机身高度、实际关节变化、力矩和状态）。
    """
    kinematic = KinematicsAdapter()
    physics_dt = float(model.physics_dt)
    substeps = int(round(TRACKING_PERIOD_S / physics_dt))
    if abs(substeps * physics_dt - TRACKING_PERIOD_S) > 1e-12:
        raise RuntimeError("physics dt is not an integer divisor of control period")
    default_positions = np.array(DEFAULT_ACTIVE_LEG_POSITION_RAD, dtype=np.float64)
    all_rows: list[dict] = []
    for scenario in PROTECTION_SCENARIOS:
        name = scenario["name"]
        if names is not None and name not in names:
            continue
        # 实验排列顺序无关：每个独立场景使用全新跟踪控制器，不在场景间复用。
        # 故障恢复实验内部需要重使能时才显式调用同一个实例的 reset()。
        tracker = JointTrackingAdapter()
        collect_stop_metrics = bool(scenario.get("collect_stop_metrics", False))
        stop_samples: list[dict] = []
        scenario_row_start = len(all_rows)
        duration_s = float(scenario["duration_s"])
        trigger_s = float(scenario["trigger_s"])
        recovery_s = scenario["recovery_s"]
        pre_wheel_speed = float(scenario["pre_wheel_speed_rad_s"])
        model.reset()
        samples = int(round(duration_s / TRACKING_PERIOD_S)) + 1
        last_action = None
        emergency_sent = False
        fault_clear_s = scenario.get("fault_clear_s")
        reset_done = False
        rearm_completed = False
        for sample in range(samples):
            time_s = sample * TRACKING_PERIOD_S
            observation = model.observe()
            model_observation = observation
            nan_observation_injected = False
            if (
                name == "moving_nan_observation"
                and time_s >= trigger_s - 1e-9
            ):
                corrupted_positions = np.array(
                    observation.leg_joint_positions_rad, dtype=np.float64
                ).copy()
                corrupted_positions[1] = np.nan
                observation = replace(
                    observation, leg_joint_positions_rad=corrupted_positions
                )
                nan_observation_injected = True
            if (
                collect_stop_metrics and
                time_s >= trigger_s - 1e-9 and
                (not stop_samples or abs(
                    stop_samples[-1]["time_s"] - float(model_observation.time_s)
                ) > 1e-12)
            ):
                stop_samples.append({
                    "time_s": float(model_observation.time_s),
                    "base_x_m": float(model_observation.base_position_m[0]),
                    "base_vx_mps": float(
                        model_observation.base_linear_velocity_mps[0]
                    ),
                    "max_abs_wheel_rad_s": float(np.max(np.abs(
                        model_observation.wheel_velocities_rad_s
                    ))),
                })
            if time_s < trigger_s - 1e-9:
                phase = "pre_trigger"
            elif recovery_s is not None and time_s >= float(recovery_s) - 1e-9:
                phase = "recovery"
            elif (
                fault_clear_s is not None
                and time_s >= float(fault_clear_s) - 1e-9
            ):
                phase = "rearmed" if rearm_completed else "rearm"
            else:
                phase = "hold"
            positions = np.zeros(12, dtype=np.float64)
            positions[:8] = default_positions
            velocities = np.zeros(12, dtype=np.float64)
            velocities[8:12] = pre_wheel_speed
            if (
                name == "post_fault_rearm_flow"
                and fault_clear_s is not None
                and time_s >= float(fault_clear_s) - 1e-9
                and rearm_completed
            ):
                velocities[8:12] = 3.0
            reference_valid = True
            if name == "persistent_ik_failure_hold" and time_s >= trigger_s - 1e-9:
                reference_valid = False
            if (
                name == "short_reference_loss_recovery"
                and trigger_s - 1e-9 <= time_s < float(recovery_s) - 1e-9
            ):
                reference_valid = False
            reference = tracker.make_reference(
                positions, velocities, valid=reference_valid
            )
            now_s = float(observation.time_s)
            stale_injected = False
            if name in (
                "observation_timeout_hold", "moving_observation_timeout",
                "emergency_with_stale_observation",
            ) and time_s >= trigger_s - 1e-9:
                now_s += 0.10 + 0.05
                stale_injected = True
            elif (
                name == "observation_timeout_recovery"
                and trigger_s - 1e-9 <= time_s < float(recovery_s) - 1e-9
            ):
                now_s += 0.10 + 0.05
                stale_injected = True
            elif (
                name == "post_fault_rearm_flow"
                and fault_clear_s is not None
                and trigger_s - 1e-9 <= time_s < float(fault_clear_s) - 1e-9
            ):
                now_s += 0.10 + 0.05
                stale_injected = True
            config = None
            if (
                name in ("emergency_hold", "emergency_with_stale_observation")
                and time_s >= trigger_s - 1e-9 and not emergency_sent
            ):
                config = {"emergency_stop_requested": True}
                emergency_sent = True
            if (
                name == "moving_emergency_stop"
                and time_s >= trigger_s - 1e-9 and not emergency_sent
            ):
                tracker.request_emergency_stop()
                emergency_sent = True
            if (
                name == "post_fault_rearm_flow"
                and fault_clear_s is not None
                and time_s >= float(fault_clear_s) - 1e-9
                and not reset_done
            ):
                tracker.reset()
                reset_done = True
            result = tracker.update(
                observation, reference, now_s=now_s, config=config
            )
            if (
                name == "post_fault_rearm_flow"
                and reset_done and result["status"] == 0
            ):
                rearm_completed = True
            diagnostics = result["diagnostics"]
            if result["action_written"]:
                last_action = result["action"]
            if last_action is None:
                raise RuntimeError("protection scenario produced no initial action")
            action = last_action
            action_positions = np.asarray(action["position_rad"], dtype=np.float64)
            action_velocities = np.asarray(action["velocity_rad_s"], dtype=np.float64)
            actual_positions = _active_leg_positions(observation)
            actual_velocities = _active_leg_velocities(observation)
            actual_torques = _active_leg_torques(observation)
            wheel_velocities = np.asarray(
                observation.wheel_velocities_rad_s, dtype=np.float64
            ).copy()
            wheel_torques = _active_wheel_torques(observation)
            row: dict = {
                "experiment": name,
                "sample": sample,
                "time_s": float(observation.time_s),
                "phase": phase,
                "tracking_status": result["status_name"],
                "action_written": int(bool(result["action_written"])),
                "reference_valid": int(reference_valid),
                "stale_injected": int(stale_injected),
                "nan_observation_injected": int(nan_observation_injected),
                "base_position_x_m": float(observation.base_position_m[0]),
                "base_position_y_m": float(observation.base_position_m[1]),
                "base_height": float(observation.base_position_m[2]),
                "base_tilt_rad": _tilt_rad(observation),
                "roll": float(observation.roll_rad),
                "pitch": float(observation.pitch_rad),
                "wheel_contact_mask": int(observation.wheel_contact_mask),
                "torque_saturation": int(
                    _active_saturation_mask(
                        int(getattr(observation, "motor_saturated_mask", 0))
                    ) != 0
                ),
                "max_position_error_rad": float(
                    diagnostics["max_position_error_rad"]
                ),
                "max_velocity_error_rad_s": float(
                    diagnostics["max_velocity_error_rad_s"]
                ),
                "max_command_rate_rad_s": float(
                    diagnostics["max_command_rate_rad_s"]
                ),
                "max_command_step_rad": float(
                    diagnostics["max_command_step_rad"]
                ),
                "consecutive_reference_loss_cycles": int(
                    diagnostics["consecutive_reference_loss_cycles"]
                ),
                "tracking_error_cycles": int(
                    diagnostics["consecutive_tracking_error_cycles"]
                ),
                "hold_target_latched": int(diagnostics["hold_target_latched"]),
                "reference_loss_latched": int(diagnostics["reference_loss_latched"]),
                "observation_loss_latched": int(
                    diagnostics["observation_loss_latched"]
                ),
                "consecutive_observation_loss_cycles": int(
                    diagnostics["consecutive_observation_loss_cycles"]
                ),
                "tracking_error_latched": int(diagnostics["tracking_error_latched"]),
                "emergency_stop_latched": int(
                    diagnostics["emergency_stop_latched"]
                ),
            }
            for index in range(8):
                row[f"actual_joint_position_{index}"] = float(actual_positions[index])
                row[f"joint_velocity_{index}"] = float(actual_velocities[index])
                row[f"joint_torque_{index}"] = float(actual_torques[index])
                row[f"commanded_joint_position_{index}"] = float(
                    action_positions[index]
                )
            for index in range(4):
                row[f"wheel_velocity_{index}"] = float(wheel_velocities[index])
                row[f"wheel_torque_{index}"] = float(wheel_torques[index])
                row[f"target_wheel_velocity_{index}"] = float(
                    action_velocities[8 + index]
                )
            all_rows.append(row)
            if result["action_written"]:
                leg_targets = np.zeros(12, dtype=np.float64)
                for active_index, reference_index in enumerate(
                    ACTIVE_16DOF_REFERENCE_INDICES[:8]
                ):
                    leg_targets[reference_index] = float(
                        action_positions[active_index]
                    )
                model.set_action(
                    leg_targets, action_velocities[8:12].copy()
                )
            if sample < samples - 1:
                for _ in range(substeps):
                    model.step()
                    if collect_stop_metrics:
                        post_observation = model.observe()
                        if float(post_observation.time_s) >= trigger_s - 1e-9:
                            stop_samples.append({
                                "time_s": float(post_observation.time_s),
                                "base_x_m": float(
                                    post_observation.base_position_m[0]
                                ),
                                "base_vx_mps": float(
                                    post_observation.base_linear_velocity_mps[0]
                                ),
                                "max_abs_wheel_rad_s": float(np.max(np.abs(
                                    post_observation.wheel_velocities_rad_s
                                ))),
                            })
        stop_metrics = _stop_performance_metrics(stop_samples, trigger_s)
        for row in all_rows[scenario_row_start:]:
            row.update(stop_metrics)
        tracker.close()
    return all_rows


def _summarize_protection(rows: list[dict], spec: dict) -> dict:
    """计算单个保护场景在锁存后的高度、关节变化量、力矩与状态摘要。

    参数：
        rows: 该场景逐周期保护记录行。
        spec: PROTECTION_SCENARIOS中的场景配置。
    返回：
        保持期间最小/最大/末尾高度、关节变化、力矩、状态计数与通过状态。
    """
    name = spec["name"]
    trigger_s = float(spec["trigger_s"])
    scenario_rows = [row for row in rows if row["experiment"] == name]
    hold_rows = [row for row in scenario_rows if row["time_s"] >= trigger_s - 1e-9]
    pre_rows = [row for row in scenario_rows if row["time_s"] < trigger_s - 1e-9]
    trigger_row = hold_rows[0]
    trigger_q = np.array(
        [trigger_row[f"actual_joint_position_{i}"] for i in range(8)],
        dtype=np.float64,
    )
    joint_change_max = 0.0
    joint_span_max = 0.0
    for index in range(8):
        values = np.array(
            [row[f"actual_joint_position_{index}"] for row in hold_rows],
            dtype=np.float64,
        )
        joint_change_max = max(
            joint_change_max, float(np.max(np.abs(values - trigger_q[index])))
        )
        joint_span_max = max(
            joint_span_max, float(np.max(values) - np.min(values))
        )
    torque_matrix = np.array(
        [[row[f"joint_torque_{index}"] for index in range(8)] for row in hold_rows],
        dtype=np.float64,
    )
    wheel_torque_matrix = np.array(
        [[row[f"wheel_torque_{index}"] for index in range(4)] for row in hold_rows],
        dtype=np.float64,
    )
    heights = np.array([row["base_height"] for row in hold_rows], dtype=np.float64)
    status_counts = Counter(row["tracking_status"] for row in hold_rows)
    timeline_offsets = (0.0, 0.1, 0.2, 0.5, 1.0, 2.0)
    height_timeline = {}
    for offset in timeline_offsets:
        target_time = trigger_s + offset
        if target_time > float(spec["duration_s"]) + 1e-9:
            continue
        nearest = min(
            hold_rows, key=lambda row: abs(row["time_s"] - target_time)
        )
        height_timeline[f"{offset:g}s"] = float(nearest["base_height"]) * 1000.0
    first_target_wheel_speed = max(
        abs(trigger_row[f"target_wheel_velocity_{index}"]) for index in range(4)
    )
    first_frame_target_wheel_speed = max(
        abs(scenario_rows[0][f"target_wheel_velocity_{index}"])
        for index in range(4)
    )
    pre_target_wheel_speed = max(
        (abs(row[f"target_wheel_velocity_{index}"] )
         for row in pre_rows for index in range(4)),
        default=0.0,
    )
    last_status = hold_rows[-1]["tracking_status"]
    first_status = hold_rows[0]["tracking_status"]
    fault_clear_s = spec.get("fault_clear_s")
    post_clear_rows = [
        row for row in scenario_rows
        if fault_clear_s is not None
        and row["time_s"] >= float(fault_clear_s) - 1e-9
    ]
    rearm_completed_at = next(
        (row["time_s"] for row in post_clear_rows if row["tracking_status"] == "ok"),
        None,
    )
    rearm_completed = rearm_completed_at is not None
    rearm_in_progress_cycles = sum(
        row["tracking_status"] == "rearm_in_progress" for row in post_clear_rows
    )
    max_rearm_command_rate = max(
        (float(row["max_command_rate_rad_s"]) for row in post_clear_rows),
        default=0.0,
    )
    status_ok = {
        "emergency_hold": (
            first_status == "emergency_stop" and
            status_counts.get("emergency_stop", 0) == len(hold_rows)
        ),
        "persistent_ik_failure_hold": (
            status_counts.get("reference_unavailable", 0) >= 1 and
            status_counts.get("persistent_reference_loss", 0) >= len(hold_rows) - 5 and
            last_status == "persistent_reference_loss" and
            bool(hold_rows[-1]["reference_loss_latched"])
        ),
        "short_reference_loss_recovery": (
            status_counts.get("reference_unavailable", 0) >= 1 and
            status_counts.get("ok", 0) >= 1 and
            not any(row["reference_loss_latched"] for row in scenario_rows)
        ),
        "observation_timeout_hold": (
            status_counts.get("stale_observation", 0) >= 1 and
            last_status == "persistent_observation_loss" and
            bool(hold_rows[-1]["observation_loss_latched"]) and
            all(row["action_written"] == 1 for row in hold_rows)
        ),
        "moving_observation_timeout": (
            status_counts.get("stale_observation", 0) >= 1 and
            last_status == "persistent_observation_loss" and
            bool(hold_rows[-1]["observation_loss_latched"]) and
            all(row["action_written"] == 1 for row in hold_rows) and
            first_target_wheel_speed == 0.0 and
            abs(pre_target_wheel_speed - 3.0) < 1e-12
        ),
        "moving_nan_observation": (
            status_counts.get("invalid_state", 0) >= 1 and
            last_status == "persistent_observation_loss" and
            bool(hold_rows[-1]["observation_loss_latched"]) and
            all(row["action_written"] == 1 for row in hold_rows) and
            first_target_wheel_speed == 0.0 and
            abs(pre_target_wheel_speed - 3.0) < 1e-12
        ),
        "observation_timeout_recovery": (
            status_counts.get("stale_observation", 0) >= 1 and
            status_counts.get("ok", 0) >= 1 and
            not any(row["observation_loss_latched"] for row in scenario_rows) and
            all(row["action_written"] == 1 for row in hold_rows)
        ),
        "post_fault_rearm_flow": (
            status_counts.get("stale_observation", 0) >= 1 and
            status_counts.get("persistent_observation_loss", 0) >= 1 and
            rearm_in_progress_cycles >= 1 and
            rearm_completed and
            status_counts.get("command_rate_exceeded", 0) == 0 and
            not bool(hold_rows[-1]["observation_loss_latched"]) and
            bool(hold_rows[-1]["emergency_stop_latched"]) is False
        ),
        "emergency_with_stale_observation": (
            first_status == "emergency_stop" and
            status_counts.get("emergency_stop", 0) == len(hold_rows) and
            first_target_wheel_speed == 0.0 and
            abs(pre_target_wheel_speed - 3.0) < 1e-12
        ),
        "moving_emergency_stop": (
            first_status == "emergency_stop" and
            status_counts.get("emergency_stop", 0) == len(hold_rows) and
            all(row["action_written"] == 1 for row in hold_rows) and
            first_target_wheel_speed == 0.0 and
            abs(pre_target_wheel_speed - 3.0) < 1e-12
        ),
    }[name]
    height_drop_mm = (float(heights[0]) - float(np.min(heights))) * 1000.0
    max_tilt_deg = math.degrees(
        max(float(row["base_tilt_rad"]) for row in hold_rows)
    )
    passed = (
        status_ok and
        height_drop_mm < 30.0 and
        float(np.min(heights)) > FALL_HEIGHT_M and
        max_tilt_deg < FALL_TILT_DEG and
        int(sum(row["torque_saturation"] for row in hold_rows)) == 0
    )
    return {
        "description": spec["description"],
        "duration_s": float(spec["duration_s"]),
        "trigger_time_s": trigger_s,
        "hold_duration_s": float(spec["duration_s"]) - trigger_s,
        "recovery_time_s": spec["recovery_s"],
        "hold_sample_count": len(hold_rows),
        "hold_status_counts": dict(sorted(status_counts.items())),
        "first_hold_status": first_status,
        "last_hold_status": last_status,
        "action_written_hold_samples": int(sum(row["action_written"] for row in hold_rows)),
        "action_not_written_hold_samples": int(
            sum(not bool(row["action_written"]) for row in hold_rows)
        ),
        "hold_target_latched_ever": any(row["hold_target_latched"] for row in hold_rows),
        "reference_loss_latched_at_end": bool(hold_rows[-1]["reference_loss_latched"]),
        "observation_loss_latched_at_end": bool(
            hold_rows[-1]["observation_loss_latched"]
        ),
        "tracking_error_latched_at_end": bool(hold_rows[-1]["tracking_error_latched"]),
        "emergency_stop_latched_at_end": bool(
            hold_rows[-1]["emergency_stop_latched"]
        ),
        "height_at_trigger_m": float(heights[0]),
        "height_at_end_m": float(heights[-1]),
        "min_height_during_hold_m": float(np.min(heights)),
        "max_height_during_hold_m": float(np.max(heights)),
        "height_drop_during_hold_mm": height_drop_mm,
        "height_end_drop_mm": (float(heights[0]) - float(heights[-1])) * 1000.0,
        "height_timeline_mm": height_timeline,
        "max_abs_joint_change_from_trigger_rad": joint_change_max,
        "max_abs_joint_span_during_hold_rad": joint_span_max,
        "max_joint_torque_nm_during_hold": float(np.max(np.abs(torque_matrix))),
        "max_wheel_torque_nm_during_hold": float(np.max(np.abs(wheel_torque_matrix))),
        "max_base_tilt_deg_during_hold": max_tilt_deg,
        "max_abs_wheel_target_before_trigger_rad_s": pre_target_wheel_speed,
        "first_frame_wheel_target_rad_s": first_frame_target_wheel_speed,
        "first_hold_wheel_target_rad_s": first_target_wheel_speed,
        "forward_displacement_during_hold_mm": (
            float(hold_rows[-1]["base_position_x_m"]) -
            float(trigger_row["base_position_x_m"])
        ) * 1000.0,
        "fl_wheel_velocity_at_end_rad_s": float(
            hold_rows[-1]["wheel_velocity_0"]
        ),
        "fault_clear_time_s": spec.get("fault_clear_s"),
        "rearm_completed": rearm_completed,
        "rearm_completed_time_s": rearm_completed_at,
        "rearm_in_progress_cycles": int(rearm_in_progress_cycles),
        "max_command_rate_during_rearm_rad_s": max_rearm_command_rate,
        "command_rate_exceeded_cycles": int(
            status_counts.get("command_rate_exceeded", 0)
        ),
        "nan_observation_injected_samples": int(
            sum(row["nan_observation_injected"] for row in hold_rows)
        ),
        "max_forward_displacement_mm": hold_rows[-1].get(
            "max_forward_displacement_mm"
        ),
        "time_to_peak_displacement_s": hold_rows[-1].get(
            "time_to_peak_displacement_s"
        ),
        "body_settling_time_s": hold_rows[-1].get("body_settling_time_s"),
        "wheel_settling_time_s": hold_rows[-1].get("wheel_settling_time_s"),
        "status_behavior_ok": bool(status_ok),
        "passed": bool(passed),
    }


def _optional_margin_mm(value: object) -> float | None:
    """把可缺失的米制稳定裕度转成毫米，保留退化/非有限为None。

    参数：
        value: 米制裕度，或None/空字符串等缺失标记。
    返回：
        有限的毫米数值；无效裕度返回None（绝不代替为0mm）。
    """
    if value is None or value == "":
        return None
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(numeric):
        return None
    return numeric * 1000.0


def _write_dashboard_svg(
    path: Path,
    title: str,
    panels: list[dict],
    *,
    subtitle: str | None = None,
    phase_bands: list[dict] | None = None,
) -> None:
    """绘制每面板独立时间轴的多面板SVG曲线报告。

        参数：
            path: 输出SVG路径。
            title: 总标题。
            panels: 每项含 title、ylabel、times、series(label/color/values/dash)，可选 hlines。
            subtitle: 可选副标题，用于标注关键事件时刻。
            phase_bands: 可选轨迹阶段色带（start/end/label/color），在四子图上方共享标记。
    """
    width = 1180
    panel_height = 235
    top_margin = 58 + (10 if subtitle else 0) + (26 if phase_bands else 0)
    bottom_margin = 38
    left, right = 92, 34
    plot_width = width - left - right
    height = top_margin + panel_height * len(panels) + bottom_margin
    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width/2}" y="30" text-anchor="middle" '
        f'font-family="sans-serif" font-size="21" fill="#111">{title}</text>',
    ]
    if subtitle:
        elements.append(
            f'<text x="{width/2}" y="49" text-anchor="middle" '
            f'font-family="sans-serif" font-size="12" fill="#475569">{subtitle}</text>'
        )
    if phase_bands:
        band_times = np.asarray(panels[0]["times"], dtype=np.float64)
        band_x_min = float(np.min(band_times))
        band_x_max = float(np.max(band_times))
        band_y = top_margin - 22
        for band_index, band in enumerate(phase_bands):
            band_x0 = left + (float(band["start"]) - band_x_min) / (
                band_x_max - band_x_min
            ) * plot_width
            band_x1 = left + (float(band["end"]) - band_x_min) / (
                band_x_max - band_x_min
            ) * plot_width
            band_color = band.get("color", "#e2e8f0" if band_index % 2 == 0 else "#f1f5f9")
            elements.append(
                f'<rect x="{band_x0:.2f}" y="{band_y}" width="{band_x1 - band_x0:.2f}" '
                f'height="16" fill="{band_color}" stroke="#94a3b8" stroke-width="0.6"/>'
            )
            elements.append(
                f'<text x="{(band_x0 + band_x1) / 2:.2f}" y="{band_y + 12}" '
                'text-anchor="middle" font-family="sans-serif" font-size="9" '
                f'fill="#334155">{band["label"]}</text>'
            )
    for panel_index, panel in enumerate(panels):
        panel_top = top_margin + panel_index * panel_height
        plot_height = panel_height - 72
        times = np.asarray(panel["times"], dtype=np.float64)
        x_min, x_max = float(np.min(times)), float(np.max(times))

        def x_coord(value: float) -> float:
            """把当前面板时间转换为SVG横坐标。

            参数：
                value: 时间，单位 s。
            返回：
                SVG像素横坐标。
            """
            return left + (value - x_min) / (x_max - x_min) * plot_width

        values = []
        for series in panel["series"]:
            for value in series["values"]:
                if value is None:
                    continue
                numeric = float(value)
                if math.isfinite(numeric):
                    values.append(numeric)
        for hline in panel.get("hlines", []):
            values.append(float(hline["value"]))
        if not values:
            values = [0.0]
        lower, upper, step = _nice_range(values, include_zero=True)

        def y_coord(value: float) -> float:
            """把当前面板数据值转换为SVG纵坐标。

            参数：
                value: 数据值。
            返回：
                SVG像素纵坐标。
            """
            return panel_top + 26 + (upper - value) / (upper - lower) * plot_height

        elements.append(
            f'<text x="{left}" y="{panel_top + 16}" font-family="sans-serif" '
            f'font-size="15" fill="#111">{panel["title"]}</text>'
        )
        tick = lower
        while tick <= upper + step * 1e-9:
            y_pixel = y_coord(tick)
            elements.append(
                f'<line x1="{left}" y1="{y_pixel:.2f}" x2="{left + plot_width}" '
                f'y2="{y_pixel:.2f}" stroke="#e2e8f0" stroke-width="1"/>'
            )
            elements.append(
                f'<text x="{left - 9}" y="{y_pixel + 4:.2f}" text-anchor="end" '
                f'font-family="sans-serif" font-size="12" fill="#334155">'
                f'{tick:.4g}</text>'
            )
            tick += step
        for time in np.linspace(x_min, x_max, 8):
            x_pixel = x_coord(float(time))
            elements.append(
                f'<line x1="{x_pixel:.2f}" y1="{panel_top + 26}" '
                f'x2="{x_pixel:.2f}" y2="{panel_top + 26 + plot_height}" '
                'stroke="#eef2f7" stroke-width="1"/>'
            )
        if phase_bands:
            boundaries = sorted({
                float(band[key]) for band in phase_bands for key in ("start", "end")
            })
            for boundary in boundaries:
                if boundary < x_min - 1e-12 or boundary > x_max + 1e-12:
                    continue
                x_pixel = x_coord(boundary)
                elements.append(
                    f'<line x1="{x_pixel:.2f}" y1="{panel_top + 26}" '
                    f'x2="{x_pixel:.2f}" y2="{panel_top + 26 + plot_height}" '
                    'stroke="#64748b" stroke-width="1" stroke-dasharray="3 3"/>'
                )
        for series in panel["series"]:
            series_times = np.asarray(times, dtype=np.float64)
            series_values = np.asarray([
                np.nan if value is None else float(value)
                for value in series["values"]
            ], dtype=np.float64)
            dash = f' stroke-dasharray="{series["dash"]}"' if series.get("dash") else ""
            # None/NaN代表无效区间：拆成多个polyline，在无效采样处断开，
            # 不连接前后有效点、不用0替代边界值。
            finite_mask = np.isfinite(series_values)
            index = 0
            while index < len(series_times):
                if not finite_mask[index]:
                    index += 1
                    continue
                end = index
                while end + 1 < len(series_times) and finite_mask[end + 1]:
                    end += 1
                segment_times = series_times[index:end + 1]
                segment_values = series_values[index:end + 1]
                if len(segment_times) == 0:
                    index = end + 1
                    continue
                if series.get("step"):
                    points_list = [
                        f'{x_coord(float(segment_times[0])):.2f},'
                        f'{y_coord(float(segment_values[0])):.2f}'
                    ]
                    for segment_index in range(1, len(segment_times)):
                        points_list.append(
                            f'{x_coord(float(segment_times[segment_index])):.2f},'
                            f'{y_coord(float(segment_values[segment_index - 1])):.2f}'
                        )
                        points_list.append(
                            f'{x_coord(float(segment_times[segment_index])):.2f},'
                            f'{y_coord(float(segment_values[segment_index])):.2f}'
                        )
                    points = " ".join(points_list)
                else:
                    points = " ".join(
                        f'{x_coord(float(time_value)):.2f},'
                        f'{y_coord(float(value)):.2f}'
                        for time_value, value in zip(segment_times, segment_values)
                    )
                elements.append(
                    f'<polyline points="{points}" fill="none" stroke="{series["color"]}" '
                    f'stroke-width="2.2" stroke-linejoin="round"{dash}/>'
                )
                index = end + 1
        for hline in panel.get("hlines", []):
            y_pixel = y_coord(float(hline["value"]))
            elements.append(
                f'<line x1="{left}" y1="{y_pixel:.2f}" x2="{left + plot_width}" '
                f'y2="{y_pixel:.2f}" stroke="{hline["color"]}" stroke-width="1.4" '
                'stroke-dasharray="6 5"/>'
            )
            elements.append(
                f'<text x="{left + plot_width - 4}" y="{y_pixel - 5:.2f}" '
                f'text-anchor="end" font-family="sans-serif" font-size="12" '
                f'fill="{hline["color"]}">{hline["label"]}</text>'
            )
        legend_x = left + 15
        legend_y = panel_top + 36
        for series in panel["series"]:
            dash = f' stroke-dasharray="{series["dash"]}"' if series.get("dash") else ""
            elements.append(
                f'<line x1="{legend_x}" y1="{legend_y}" x2="{legend_x + 22}" '
                f'y2="{legend_y}" stroke="{series["color"]}" stroke-width="3"{dash}/>'
            )
            elements.append(
                f'<text x="{legend_x + 27}" y="{legend_y + 4}" font-family="sans-serif" '
                f'font-size="12" fill="#334155">{series["label"]}</text>'
            )
            legend_x += 30 + 7.1 * len(series["label"])
        elements.append(
            f'<text x="22" y="{panel_top + 26 + plot_height / 2}" text-anchor="middle" '
            f'font-family="sans-serif" font-size="13" fill="#334155" '
            f'transform="rotate(-90 22 {panel_top + 26 + plot_height / 2})">'
            f'{panel["ylabel"]}</text>'
        )
        for time in np.linspace(x_min, x_max, 8):
            elements.append(
                f'<text x="{x_coord(float(time)):.2f}" '
                f'y="{panel_top + 26 + plot_height + 19}" text-anchor="middle" '
                f'font-family="sans-serif" font-size="11" fill="#334155">'
                f'{time:.2f}</text>'
            )
    elements.append(
        f'<text x="{left + plot_width / 2}" y="{height - 10}" text-anchor="middle" '
        f'font-family="sans-serif" font-size="14" fill="#334155">Time (s)</text>'
    )
    elements.append("</svg>")
    path.write_text("\n".join(elements) + "\n", encoding="utf-8")


def _run_experiment(
    name: str,
    duration_s: float,
    lift: bool,
    fixed_base: bool,
    model: WheelLegModel | None = None,
) -> list[dict]:
    """运行一个真实MuJoCo实验并返回逐控制周期科研数据行。

    参数：
        name: "static_stance"/"fixed_lift"/"free_lift"。
        duration_s: 实验时长，单位 s（含 t=0 初值）。
        lift: True 时用 Day6 轨迹/IK 驱动 FL，否则恒定站姿。
        fixed_base: True 时使用临时world→base weld固定浮动基。
        model: 可选已构建模型；通常None由本函数按fixed_base创建。
    返回：
        每个控制周期的平铺字典列表。
    """
    if model is None:
        model = _make_fixed_base_model() if fixed_base else WheelLegModel()
    if lift:
        kinematic = KinematicsAdapter()
        trajectory = TrajectoryAdapter(kinematics=kinematic)
    else:
        kinematic = KinematicsAdapter()
        trajectory = None
    tracker = JointTrackingAdapter()
    support_geometry = SupportGeometryAdapter()
    physics_dt = float(model.physics_dt)
    substeps_float = TRACKING_PERIOD_S / physics_dt
    substeps = int(round(substeps_float))
    if abs(substeps * physics_dt - TRACKING_PERIOD_S) > 1e-12:
        raise RuntimeError(
            f"physics dt {physics_dt} is not an integer divisor of control period"
        )
    samples = int(round(duration_s / TRACKING_PERIOD_S)) + 1
    default_positions = np.array(DEFAULT_ACTIVE_LEG_POSITION_RAD, dtype=np.float64)
    active_positions = np.zeros(12, dtype=np.float64)
    active_positions[:8] = default_positions
    active_velocities = np.zeros(12, dtype=np.float64)
    default_reference = tracker.make_reference(active_positions, active_velocities)
    default_wheel_positions = np.array(
        [
            kinematic.forward_leg(leg, default_positions[2 * leg],
                                  default_positions[2 * leg + 1])
            for leg in range(4)
        ],
        dtype=np.float64,
    )
    trajectory_state = TrajectoryState(INITIAL_HIP_RAD, INITIAL_KNEE_RAD)
    lift_start = kinematic.forward_leg(0, INITIAL_HIP_RAD, INITIAL_KNEE_RAD)
    trajectory_options = {
        "free_axes_mask": 2,
        "ik": {"position_tolerance_m": 1e-10},
    }
    previous_action_positions = None
    last_action = None
    rows: list[dict] = []
    for sample in range(samples):
        nominal_time = sample * TRACKING_PERIOD_S
        observation = model.observe()
        phase_name = "static_hold"
        if lift:
            selected = PHASES[-1]
            for candidate in PHASES:
                if nominal_time <= candidate[1] + candidate[2] + 1e-12:
                    selected = candidate
                    break
            phase_name, phase_start, phase_duration, from_h, to_h = selected
            local_time = max(0.0, nominal_time - phase_start)
            start_point = np.array(lift_start, dtype=np.float64, copy=True)
            start_point[2] += from_h
            end_point = np.array(lift_start, dtype=np.float64, copy=True)
            end_point[2] += to_h
            segment = {
                "start_m": start_point, "end_m": end_point,
                "duration_s": phase_duration,
            }
            trajectory_result = None
            try:
                trajectory_result = trajectory.step(
                    0, segment, local_time, float(observation.time_s),
                    trajectory_state, config=trajectory_options,
                )
                reference = tracker.reference_from_trajectory_result(
                    trajectory_result, leg_index=0
                )
                target_wheel_positions = default_wheel_positions.copy()
                target_wheel_positions[0] = trajectory_result["desired_position_m"]
            except TrajectoryError:
                reference = tracker.make_reference(
                    np.zeros(12), np.zeros(12), valid=False
                )
                target_wheel_positions = default_wheel_positions.copy()
        else:
            reference = default_reference
            target_wheel_positions = default_wheel_positions.copy()
            trajectory_result = None
        result = tracker.update(
            observation, reference, now_s=float(observation.time_s)
        )
        diagnostics = result["diagnostics"]
        status_name = result["status_name"]
        if result["action_written"]:
            last_action = result["action"]
        if last_action is None:
            raise RuntimeError("tracker did not generate an initial action")
        action = last_action
        action_positions = np.asarray(action["position_rad"], dtype=np.float64)
        action_velocities = np.asarray(action["velocity_rad_s"], dtype=np.float64)
        action_torques = np.asarray(action["torque_nm"], dtype=np.float64)
        nonfinite_output = int(not (
            np.isfinite(action_positions[:8]).all() and
            np.isfinite(action_velocities[8:12]).all() and
            np.isfinite(action_torques).all()
        ))
        command_position_violations = 0
        for leg in range(4):
            hip = float(action_positions[2 * leg])
            knee = float(action_positions[2 * leg + 1])
            if abs(hip) > HIP_LIMIT_RAD + 1e-12 or abs(knee) > KNEE_LIMIT_RAD + 1e-12:
                command_position_violations += 1
        if previous_action_positions is None:
            command_step = np.zeros(8, dtype=np.float64)
        else:
            command_step = np.abs(action_positions[:8] - previous_action_positions)
        command_rate = command_step / TRACKING_PERIOD_S
        command_velocity_violation = int(
            np.any(command_rate > JOINT_VELOCITY_LIMIT_RAD_S + 1e-12)
        )
        previous_action_positions = action_positions[:8].copy()
        actual_positions = _active_leg_positions(observation)
        actual_velocities = _active_leg_velocities(observation)
        actual_torques = _active_leg_torques(observation)
        actual_wheel_velocities = np.asarray(
            observation.wheel_velocities_rad_s, dtype=np.float64
        ).copy()
        actual_wheel_torques = _active_wheel_torques(observation)
        active_saturated = _active_saturation_mask(
            int(getattr(observation, "motor_saturated_mask", 0))
        )
        actual_wheel_positions = np.array(
            [
                kinematic.forward_leg(
                    leg, actual_positions[2 * leg], actual_positions[2 * leg + 1]
                )
                for leg in range(4)
            ],
            dtype=np.float64,
        )
        # D11接触观测：路径A(FK+机身位姿)、路径B(MuJoCo geom_xpos)、
        # 实际碰撞圆柱朝向轮地间隙与独立接触标志全部来自同一已同步时刻。
        wheel_world_a = np.asarray(
            observation.wheel_center_world_m, dtype=np.float64
        ).copy()
        wheel_geom_world_b = np.asarray(
            observation.wheel_geom_center_world_m, dtype=np.float64
        ).copy()
        wheel_gap_a_m = np.asarray(
            observation.wheel_ground_gap_m, dtype=np.float64
        ).copy()
        wheel_gap_b_m = np.asarray(
            observation.wheel_geom_ground_gap_m, dtype=np.float64
        ).copy()
        wheel_model_residual_mm = np.asarray(
            observation.wheel_center_model_residual_m, dtype=np.float64
        ).copy() * 1000.0
        wheel_contact_flags = np.asarray(
            observation.wheel_contact_flags, dtype=np.int64
        ).copy()
        independent_contact_mask = sum(
            int(flag) << index
            for index, flag in enumerate(wheel_contact_flags)
        )
        if independent_contact_mask != int(observation.wheel_contact_mask):
            raise RuntimeError(
                "wheel_contact_flags are inconsistent with wheel_contact_mask"
            )
        # D12支撑多边形：仅采用向上法线且正竖直支撑分力>=1N的轮，
        # 轮心取这些候选接触点按正竖直分力加权的XY中心；墙面法线不算。
        wheel_normal_forces = np.asarray(
            observation.wheel_normal_force_n, dtype=np.float64
        ).copy()
        wheel_vertical_support_forces = np.asarray(
            observation.wheel_vertical_support_force_n, dtype=np.float64
        ).copy()
        wheel_ground_support_forces = np.asarray(
            observation.wheel_ground_support_force_n, dtype=np.float64
        ).copy()
        wheel_contact_counts = np.asarray(
            observation.wheel_contact_count, dtype=np.int64
        ).copy()
        contact_centers = np.asarray(
            observation.wheel_contact_center_world_m, dtype=np.float64
        ).copy()
        support_contact_centers = np.asarray(
            observation.wheel_support_contact_center_world_m, dtype=np.float64
        ).copy()
        support_mask = int(observation.wheel_support_mask)
        ground_qualifying_mask = sum(
            1 << wheel for wheel in range(4)
            if wheel_contact_counts[wheel] > 0 and
            wheel_ground_support_forces[wheel] >=
            SUPPORT_CONTACT_FORCE_THRESHOLD_N
        )
        # ground_support只累计向上法线接触的正竖直分量；墙面摩擦不计入。
        if support_mask != ground_qualifying_mask:
            raise RuntimeError("wheel_support_mask disagrees with upward ground support force")
        support_wheels = [
            wheel for wheel in range(4) if support_mask & (1 << wheel)
        ]
        support_points = np.array(
            [support_contact_centers[wheel, :2] for wheel in support_wheels],
            dtype=np.float64,
        ).reshape((-1, 2))
        support_polygon = support_geometry.compute_polygon(
            support_points, support_mask
        )
        support_state = support_geometry.compute_static_stability_margin(
            support_polygon, observation.com_projection_xy_m
        )
        wheel_errors_mm = np.linalg.norm(
            actual_wheel_positions - target_wheel_positions, axis=1
        ) * 1000.0
        fl_xz_error_mm = float(
            math.hypot(
                actual_wheel_positions[0, 0] - target_wheel_positions[0, 0],
                actual_wheel_positions[0, 2] - target_wheel_positions[0, 2],
            ) * 1000.0
        )
        target_positions = np.array(
            [reference.position_rad[index] for index in range(8)], dtype=np.float64
        )
        target_velocities = np.array(
            [reference.velocity_rad_s[index] for index in range(8)], dtype=np.float64
        )
        wheel_targets = np.array(
            [reference.velocity_rad_s[8 + index] for index in range(4)],
            dtype=np.float64,
        )
        row: dict = {
            "experiment": name,
            "sample": sample,
            "time_s": float(observation.time_s),
            "phase": phase_name,
            "tracking_status": status_name,
            "action_written": int(bool(result["action_written"])),
            "ik_iterations": int(
                0 if trajectory_result is None else trajectory_result["ik_iterations"]
            ),
            "trajectory_status": (
                "constant" if trajectory_result is None
                else trajectory_result["status_name"]
            ),
            "base_height": float(observation.base_position_m[2]),
            "roll": float(observation.roll_rad),
            "pitch": float(observation.pitch_rad),
            "base_tilt_rad": _tilt_rad(observation),
            "wheel_contact_mask": int(observation.wheel_contact_mask),
            "torque_saturation": int(active_saturated != 0),
            "motor_saturated_mask": active_saturated,
            "tracking_error_cycles": int(
                diagnostics["consecutive_tracking_error_cycles"]
            ),
            "max_position_error_rad": float(diagnostics["max_position_error_rad"]),
            "max_velocity_error_rad_s": float(
                diagnostics["max_velocity_error_rad_s"]
            ),
            "max_reference_velocity_rad_s": float(
                diagnostics["max_reference_velocity_rad_s"]
            ),
            "max_command_rate_rad_s": float(command_rate.max()),
            "max_command_step_rad": float(command_step.max()),
            "command_position_violation_count": int(command_position_violations),
            "command_velocity_violation_count": int(command_velocity_violation),
            "nonfinite_output_count": int(nonfinite_output),
            "fl_constrained_wheel_error_mm": fl_xz_error_mm,
            "max_wheel_center_error_mm": float(wheel_errors_mm.max()),
            "max_wheel_ground_gap_mm": float(wheel_gap_a_m.max() * 1000.0),
            "min_wheel_ground_gap_mm": float(wheel_gap_a_m.min() * 1000.0),
            "max_wheel_model_residual_mm": float(wheel_model_residual_mm.max()),
            "robot_mass_kg": float(observation.robot_mass_kg),
            "com_world_x_m": float(observation.com_world_m[0]),
            "com_world_y_m": float(observation.com_world_m[1]),
            "com_world_z_m": float(observation.com_world_m[2]),
            "com_subtree_world_x_m": float(observation.com_subtree_world_m[0]),
            "com_subtree_world_y_m": float(observation.com_subtree_world_m[1]),
            "com_subtree_world_z_m": float(observation.com_subtree_world_m[2]),
            "com_body_x_m": float(observation.com_body_m[0]),
            "com_body_y_m": float(observation.com_body_m[1]),
            "com_body_z_m": float(observation.com_body_m[2]),
            "com_projection_x_m": float(observation.com_projection_xy_m[0]),
            "com_projection_y_m": float(observation.com_projection_xy_m[1]),
            "com_path_residual_m": float(observation.com_path_residual_m),
            "total_normal_force_n": float(observation.total_normal_force_n),
            "total_vertical_support_force_n": float(
                observation.total_vertical_support_force_n
            ),
            "total_ground_support_force_n": float(
                observation.total_ground_support_force_n
            ),
            "wheel_support_mask": int(observation.wheel_support_mask),
        }
        for index in range(8):
            row[f"target_joint_position_{index}"] = float(target_positions[index])
            row[f"actual_joint_position_{index}"] = float(actual_positions[index])
            row[f"joint_position_error_{index}"] = float(
                diagnostics["position_error_rad"][index]
            )
            row[f"joint_velocity_{index}"] = float(actual_velocities[index])
            row[f"target_joint_velocity_{index}"] = float(target_velocities[index])
            row[f"joint_torque_{index}"] = float(actual_torques[index])
        for index in range(4):
            row[f"wheel_velocity_{index}"] = float(actual_wheel_velocities[index])
            row[f"target_wheel_velocity_{index}"] = float(wheel_targets[index])
            row[f"wheel_torque_{index}"] = float(actual_wheel_torques[index])
            row[f"wheel_center_error_mm_{index}"] = float(wheel_errors_mm[index])
            for axis_index, axis in enumerate(("x", "y", "z")):
                row[f"target_wheel_position_{axis}_{index}"] = float(
                    target_wheel_positions[index, axis_index]
                )
                row[f"actual_wheel_position_{axis}_{index}"] = float(
                    actual_wheel_positions[index, axis_index]
                )
                # D11强制CSV字段：路径A(FK+机身位姿)世界系轮心坐标，单位m。
                row[f"wheel_world_{axis}_m_{index}"] = float(
                    wheel_world_a[index, axis_index]
                )
                # 独立MuJoCo碰撞几何真值路径B及A-B残差，同样平铺便于审计。
                row[f"wheel_geom_world_{axis}_m_{index}"] = float(
                    wheel_geom_world_b[index, axis_index]
                )
            row[f"wheel_ground_gap_mm_{index}"] = float(
                wheel_gap_a_m[index] * 1000.0
            )
            row[f"wheel_geom_ground_gap_mm_{index}"] = float(
                wheel_gap_b_m[index] * 1000.0
            )
            row[f"wheel_model_residual_mm_{index}"] = float(
                wheel_model_residual_mm[index]
            )
            row[f"wheel_contact_{index}"] = int(wheel_contact_flags[index])
            row[f"wheel_normal_force_n_{index}"] = float(
                wheel_normal_forces[index]
            )
            row[f"wheel_vertical_support_force_n_{index}"] = float(
                wheel_vertical_support_forces[index]
            )
            row[f"wheel_ground_support_force_n_{index}"] = float(
                wheel_ground_support_forces[index]
            )
            row[f"wheel_contact_count_{index}"] = int(
                wheel_contact_counts[index]
            )
            for axis_index, axis in enumerate(("x", "y", "z")):
                row[f"wheel_contact_center_world_{axis}_m_{index}"] = float(
                    contact_centers[index, axis_index]
                )
                row[f"wheel_support_contact_center_world_{axis}_m_{index}"] = float(
                    support_contact_centers[index, axis_index]
                )
        row["support_mask"] = int(support_mask)
        row["support_count"] = int(support_state["support_count"])
        row["support_area_m2"] = float(support_state["support_area_m2"])
        row["support_valid"] = int(bool(support_state["valid"]))
        row["support_degenerate"] = int(bool(support_polygon["degenerate"]))
        row["support_polygon_vertex_count"] = int(
            support_polygon["vertex_count"]
        )
        row["stability_margin_m"] = support_state["stability_margin_m"]
        row["support_force_threshold_n"] = float(
            SUPPORT_CONTACT_FORCE_THRESHOLD_N
        )
        rows.append(row)
        if result["action_written"]:
            # 旧12腿位置槽位：固定髋外展0占位，8个活动腿按参考索引填充。
            leg_targets = np.zeros(12, dtype=np.float64)
            for active_index, reference_index in enumerate(
                ACTIVE_16DOF_REFERENCE_INDICES[:8]
            ):
                leg_targets[reference_index] = float(action_positions[active_index])
            model.set_action(
                leg_targets, action_velocities[8:12].copy()
            )
        if sample < samples - 1:
            for _ in range(substeps):
                model.step()
    return rows


def _summarize_experiment(rows: list[dict], duration_s: float) -> dict:
    """从逐周期数据行计算性能指标、接触/力矩饱和统计和失败原因。

    参数：
        rows: _run_experiment 返回的完整数据行。
        duration_s: 本实验标称时长，用于稳态窗口定义。
    返回：
        该实验的结构化报告字典。
    """
    count = len(rows)
    error_matrix = np.array(
        [[row[f"joint_position_error_{index}"] for index in range(8)]
         for row in rows],
        dtype=np.float64,
    )
    times = np.array([row["time_s"] for row in rows], dtype=np.float64)
    joint_rmse = float(np.sqrt(np.mean(error_matrix ** 2)))
    if rows[0]["experiment"] == "static_stance":
        steady_window = [float(duration_s - 1.0), float(duration_s)]
        steady_phase = "static_hold"
        steady_mask = (times >= steady_window[0] - 1e-9) & (
            times <= steady_window[1] + 1e-9
        )
    else:
        # 抬轮实验按实际轨迹阶段 hold_lifted 严格筛选25帧；不能仅用闭区间
        # [1.5,2.0]时间筛选，因为t=1.5仍属于lift阶段，会多算1帧。
        steady_window = [1.5, 2.0]
        steady_phase = "hold_lifted"
        steady_mask = np.array(
            [row["phase"] == steady_phase for row in rows], dtype=bool
        )
    steady_errors = error_matrix[steady_mask]
    if not np.any(steady_mask):
        raise RuntimeError(f"experiment has no steady-state samples: {steady_phase}")
    steady_times = times[steady_mask]
    steady_rmse = float(np.sqrt(np.mean(steady_errors ** 2)))
    steady_mean = np.mean(steady_errors, axis=0)
    torque_matrix = np.array(
        [[row[f"joint_torque_{index}"] for index in range(8)] for row in rows],
        dtype=np.float64,
    )
    wheel_torque_matrix = np.array(
        [[row[f"wheel_torque_{index}"] for index in range(4)] for row in rows],
        dtype=np.float64,
    )
    tilt_values = np.array([row["base_tilt_rad"] for row in rows])
    saturation_flags = np.array([row["torque_saturation"] for row in rows], dtype=bool)
    saturated_slots = sum(
        int(row["motor_saturated_mask"]).bit_count() for row in rows
    )
    contact_masks = np.array([row["wheel_contact_mask"] for row in rows], dtype=np.int64)
    contact_counts = np.array([int(mask).bit_count() for mask in contact_masks])
    contact_samples = [
        int(sum(bool(int(mask) & (1 << wheel)) for mask in contact_masks))
        for wheel in range(4)
    ]
    airborne_samples = [count - value for value in contact_samples]
    wheel_contact_flags_match_mask = all(
        sum(
            int(row[f"wheel_contact_{wheel}"]) << wheel
            for wheel in range(4)
        ) == int(row["wheel_contact_mask"])
        for row in rows
    )
    wheel_world_finite = all(
        math.isfinite(float(row[f"wheel_world_{axis}_m_{wheel}"]))
        for row in rows
        for wheel in range(4)
        for axis in ("x", "y", "z")
    ) and all(
        math.isfinite(float(row[f"wheel_ground_gap_mm_{wheel}"]))
        for row in rows
        for wheel in range(4)
    )
    wheel_model_residual_values = np.array(
        [
            row[f"wheel_model_residual_mm_{wheel}"]
            for row in rows for wheel in range(4)
        ],
        dtype=np.float64,
    )
    wheel_gap_values_mm = np.array(
        [row[f"wheel_ground_gap_mm_{wheel}"] for row in rows for wheel in range(4)],
        dtype=np.float64,
    )
    total_normal_values = np.array(
        [row["total_normal_force_n"] for row in rows], dtype=np.float64
    )
    total_vertical_support_values = np.array(
        [row["total_vertical_support_force_n"] for row in rows],
        dtype=np.float64,
    )
    total_ground_support_values = np.array(
        [row["total_ground_support_force_n"] for row in rows],
        dtype=np.float64,
    )
    com_residual_values = np.array(
        [row["com_path_residual_m"] for row in rows], dtype=np.float64
    )
    com_world_positions = np.array(
        [[row["com_world_x_m"], row["com_world_y_m"], row["com_world_z_m"]]
         for row in rows],
        dtype=np.float64,
    )
    com_step_values = np.linalg.norm(np.diff(com_world_positions, axis=0), axis=1)
    max_com_step_m = float(com_step_values.max()) if len(com_step_values) else 0.0
    valid_margin_values = np.array(
        [
            row["stability_margin_m"] for row in rows
            if int(row["support_valid"]) == 1
        ],
        dtype=np.float64,
    )
    support_mask_counts = Counter(
        str(int(row["support_mask"])) for row in rows
    )
    wheel_support_mask_counts = Counter(
        str(int(row["wheel_support_mask"])) for row in rows
    )
    fl_contacts = [bool(int(mask) & 1) for mask in contact_masks]
    longest_fl_airborne_run = 0
    current_airborne_run = 0
    for is_contact in fl_contacts:
        if is_contact:
            current_airborne_run = 0
        else:
            current_airborne_run += 1
            longest_fl_airborne_run = max(
                longest_fl_airborne_run, current_airborne_run
            )
    contact_wheel_speed = 0.0
    for row in rows:
        mask = int(row["wheel_contact_mask"])
        for wheel_index in range(4):
            if mask & (1 << wheel_index):
                contact_wheel_speed = max(
                    contact_wheel_speed,
                    abs(float(row[f"wheel_velocity_{wheel_index}"])),
                )
    first_failure = None
    status_counts = Counter(row["tracking_status"] for row in rows)
    for row in rows:
        if row["tracking_status"] != "ok":
            first_failure = {
                "sample": int(row["sample"]), "time_s": float(row["time_s"]),
                "status": row["tracking_status"],
                "max_position_error_rad": float(row["max_position_error_rad"]),
                "max_velocity_error_rad_s": float(row["max_velocity_error_rad_s"]),
            }
            break
    max_tilt = float(tilt_values.max())
    min_height = float(min(row["base_height"] for row in rows))
    fell = bool(
        max_tilt > math.radians(FALL_TILT_DEG) or min_height < FALL_HEIGHT_M
    )
    lift_required = rows[0]["experiment"] in ("fixed_lift", "free_lift")
    sustained_airborne = bool(longest_fl_airborne_run >= 20)
    if first_failure is not None:
        outcome = "tracking_failure"
        failure_reason = first_failure
    elif fell:
        outcome = "fell"
        failure_reason = {
            "reason": "base tilt or height crossed existing fall thresholds",
            "max_tilt_deg": math.degrees(max_tilt),
            "min_base_height_m": min_height,
        }
    elif lift_required and not sustained_airborne:
        outcome = "goal_not_achieved"
        failure_reason = {
            "reason": (
                "FL wheel did not achieve sustained airborne lift; body motion "
                "transferred unloading to another wheel instead"
            ),
            "fl_wheel_airborne_samples": airborne_samples[0],
            "fl_wheel_longest_airborne_run": longest_fl_airborne_run,
            "required_sustained_airborne_run": 20,
            "wheel_airborne_samples": airborne_samples,
        }
    else:
        outcome = "completed"
        failure_reason = None
    return {
        "sample_count": count,
        "duration_s": float(duration_s),
        "control_period_s": TRACKING_PERIOD_S,
        "steady_state_phase": steady_phase,
        "steady_state_window_s": steady_window,
        "steady_state_sample_count": int(np.count_nonzero(steady_mask)),
        "steady_state_start_time_s": float(steady_times[0]),
        "steady_state_end_time_s": float(steady_times[-1]),
        "joint_position_rmse_rad": joint_rmse,
        "max_joint_tracking_error_rad": float(np.max(np.abs(error_matrix))),
        "steady_state_rmse_rad": steady_rmse,
        "steady_state_max_abs_mean_error_rad": float(np.max(np.abs(steady_mean))),
        "max_wheel_center_tracking_error_mm": float(
            max(row["max_wheel_center_error_mm"] for row in rows)
        ),
        "max_wheel_model_residual_mm": float(
            wheel_model_residual_values.max()
        ),
        "mean_wheel_model_residual_mm": float(
            wheel_model_residual_values.mean()
        ),
        "min_wheel_ground_gap_mm": float(wheel_gap_values_mm.min()),
        "max_wheel_ground_gap_mm": float(wheel_gap_values_mm.max()),
        "wheel_contact_flags_match_mask": bool(wheel_contact_flags_match_mask),
        "wheel_world_coordinates_finite": bool(wheel_world_finite),
        "robot_mass_kg": float(rows[0]["robot_mass_kg"]),
        "steady_mean_total_normal_force_n": float(
            total_normal_values[steady_mask].mean()
        ),
        "min_total_normal_force_n": float(total_normal_values.min()),
        "max_total_normal_force_n": float(total_normal_values.max()),
        "steady_mean_total_vertical_support_force_n": float(
            total_vertical_support_values[steady_mask].mean()
        ),
        "min_total_vertical_support_force_n": float(
            total_vertical_support_values.min()
        ),
        "max_total_vertical_support_force_n": float(
            total_vertical_support_values.max()
        ),
        "steady_mean_total_ground_support_force_n": float(
            total_ground_support_values[steady_mask].mean()
        ),
        "min_total_ground_support_force_n": float(
            total_ground_support_values.min()
        ),
        "max_total_ground_support_force_n": float(
            total_ground_support_values.max()
        ),
        "max_com_path_residual_m": float(com_residual_values.max()),
        "max_com_step_m": max_com_step_m,
        "com_trajectory_continuous": bool(
            np.isfinite(com_world_positions).all() and max_com_step_m < 0.01
        ),
        "support_valid_samples": int(sum(
            int(row["support_valid"]) for row in rows
        )),
        "support_degenerate_samples": int(sum(
            1 for row in rows if int(row["support_valid"]) == 0
        )),
        "support_mask_counts": dict(sorted(support_mask_counts.items())),
        "wheel_support_mask_counts": dict(
            sorted(wheel_support_mask_counts.items())
        ),
        "min_stability_margin_m": (
            float(valid_margin_values.min()) if len(valid_margin_values) else None
        ),
        "max_stability_margin_m": (
            float(valid_margin_values.max()) if len(valid_margin_values) else None
        ),
        "max_fl_wheel_center_tracking_error_mm": float(
            max(row["wheel_center_error_mm_0"] for row in rows)
        ),
        "max_fl_constrained_wheel_error_mm": float(
            max(row["fl_constrained_wheel_error_mm"] for row in rows)
        ),
        "max_base_tilt_rad": max_tilt,
        "max_base_tilt_deg": math.degrees(max_tilt),
        "max_abs_roll_rad": float(max(abs(row["roll"]) for row in rows)),
        "max_abs_pitch_rad": float(max(abs(row["pitch"]) for row in rows)),
        "start_base_height_m": float(rows[0]["base_height"]),
        "end_base_height_m": float(rows[-1]["base_height"]),
        "min_base_height_m": min_height,
        "max_base_height_m": float(max(row["base_height"] for row in rows)),
        "max_joint_torque_nm": float(np.max(np.abs(torque_matrix))),
        "max_wheel_torque_nm": float(np.max(np.abs(wheel_torque_matrix))),
        "torque_saturation_samples": int(saturation_flags.sum()),
        "torque_saturation_sample_ratio": float(np.mean(saturation_flags)),
        "torque_saturation_joint_cycle_ratio": float(
            saturated_slots / (count * 12)
        ),
        "max_joint_command_rate_rad_s": float(
            max(row["max_command_rate_rad_s"] for row in rows)
        ),
        "max_joint_command_step_rad": float(
            max(row["max_command_step_rad"] for row in rows)
        ),
        "max_reference_joint_speed_rad_s": float(
            max(row["max_reference_velocity_rad_s"] for row in rows)
        ),
        "joint_command_position_violations": int(
            sum(row["command_position_violation_count"] for row in rows)
        ),
        "joint_command_velocity_violations": int(
            sum(row["command_velocity_violation_count"] for row in rows)
        ),
        "nonfinite_outputs": int(sum(row["nonfinite_output_count"] for row in rows)),
        "ik_required": lift_required,
        "ik_success_cycles": int(
            sum(row["trajectory_status"] in ("ok", "finished") for row in rows)
        ),
        "tracking_status_counts": dict(sorted(status_counts.items())),
        "tracking_ok_cycles": int(status_counts.get("ok", 0)),
        "first_failure": first_failure,
        "fl_wheel_contact_samples": int(
            sum(bool(mask & 1) for mask in contact_masks)
        ),
        "fl_wheel_airborne_samples": int(
            count - sum(bool(mask & 1) for mask in contact_masks)
        ),
        "fl_wheel_longest_airborne_run": int(longest_fl_airborne_run),
        "fl_wheel_sustained_airborne": sustained_airborne,
        "wheel_contact_samples": contact_samples,
        "wheel_airborne_samples": airborne_samples,
        "min_wheel_contact_count": int(contact_counts.min()),
        "max_wheel_contact_count": int(contact_counts.max()),
        "wheel_contact_mask_counts": dict(
            sorted(Counter(str(int(mask)) for mask in contact_masks).items())
        ),
        "max_abs_contact_wheel_velocity_rad_s": contact_wheel_speed,
        "any_wheel_airborne": bool(any(value > 0 for value in airborne_samples)),
        "outcome": outcome,
        "fell": fell,
        "failure_reason": failure_reason,
    }


def _build_contact_analysis(rows: list[dict]) -> dict:
    """从自由机身逐周期数据动态检测接触事件并生成D11分析。

    与D12共用_detect_free_body_events；不强制RR离地或重接，未发生事件返回None。
    参数：
        rows: free_lift实验的完整逐周期行（含接触flags、轮地间隙等）。
    返回：
        含五阶段、可空事件、实际四轮离地计数、动态说明及SVG路径的报告字典。
    """
    if not rows or rows[0]["experiment"] != "free_lift":
        raise ValueError("contact analysis requires free_lift rows")
    phase_bands = []
    for name, start, duration, _from_m, _to_m in PHASES:
        phase_rows = [row for row in rows if row["phase"] == name]
        if not phase_rows:
            raise RuntimeError(f"trajectory phase has no samples: {name}")
        phase_bands.append({
            "name": name,
            "nominal_start_s": float(start),
            "nominal_end_s": float(start + duration),
            "first_sample_time_s": float(phase_rows[0]["time_s"]),
            "last_sample_time_s": float(phase_rows[-1]["time_s"]),
            "sample_count": len(phase_rows),
        })

    detected = _detect_free_body_events(rows)
    names = ("FL", "FR", "RL", "RR")
    retract = detected["fl_retraction_start"]
    if retract is not None:
        retract_event = dict(retract)
        retract_event["target_z_change_mm"] = (
            float(retract["target_z_change_m"]) * 1000.0
        )
        retract_event["description"] = "FL目标轮心高度首次高于初始站姿（开始收腿）"
    else:
        retract_event = None
    first_liftoff = detected["first_liftoff"]
    if first_liftoff is not None:
        liftoff_row = rows[int(first_liftoff["index"])]
        liftoff_event = dict(first_liftoff)
        liftoff_event["ground_gap_mm"] = float(
            liftoff_row[f"wheel_ground_gap_mm_{int(first_liftoff['wheel'])}"]
        )
        liftoff_event["description"] = (
            f"{first_liftoff['wheel_name']}轮首次由接触1变为0"
            "（检测到的首个MuJoCo离地事件）"
        )
    else:
        liftoff_event = None
    first_recontact = detected["first_recontact"]
    if first_recontact is not None:
        recontact_row = rows[int(first_recontact["index"])]
        recontact_event = dict(first_recontact)
        recontact_event["ground_gap_mm"] = float(
            recontact_row[f"wheel_ground_gap_mm_{int(first_recontact['wheel'])}"]
        )
        recontact_event["description"] = (
            f"{first_recontact['wheel_name']}轮在首次离地后由接触0变为1"
            "（检测到的首次重新接触事件）"
        )
    else:
        recontact_event = None
    tilt_event = dict(detected["max_body_tilt"])
    tilt_event["description"] = "自由机身最大系综倾角时刻（实际数据argmax）"
    first_wheel = int(first_liftoff["wheel"]) if first_liftoff is not None else None
    events = {
        "fl_retraction_start": retract_event,
        "first_liftoff": liftoff_event,
        "first_recontact": recontact_event,
        "max_body_tilt": tilt_event,
        # 兼容D11既有字段：只有RR确实是首个离地/重接轮时才非None。
        "rr_first_liftoff": (
            liftoff_event if first_wheel == 3 else None
        ),
        "rr_recontact": (
            recontact_event
            if first_wheel == 3 and recontact_event is not None else None
        ),
    }
    airborne_samples = [int(value) for value in detected["airborne_samples"]]
    max_tilt_deg = float(detected["max_body_tilt"]["tilt_deg"])
    narrative_parts = []
    if retract_event is not None:
        narrative_parts.append(
            f"FL目标在 t={retract_event['time_s']:.2f}s 首次开始上移。"
        )
    else:
        narrative_parts.append("未检测到FL目标高度首次升高事件（fl_retraction_start=None）。")
    narrative_parts.append(
        "实际四轮离地样本数 FL/FR/RL/RR=" + "/".join(
            str(value) for value in airborne_samples
        ) + f"（共{len(rows)}周期）。"
    )
    if liftoff_event is None:
        narrative_parts.append(
            "未检测到任何轮由接触1变为0的离地事件（first_liftoff=None）；"
            "不能声称RR先离地或发生卸载。"
        )
    else:
        lift_name = liftoff_event["wheel_name"]
        narrative_parts.append(
            f"首个检测到的离地事件是{lift_name}在 t={liftoff_event['time_s']:.2f}s"
            f"（该轮离地样本数{airborne_samples[first_wheel]}）；"
            f"此时FL接触flag={int(liftoff_event['contact_flags'][0])}、"
            f"法向力{float(liftoff_event['normal_forces_n'][0]):.3f}N。"
        )
        if recontact_event is not None:
            narrative_parts.append(
                f"{recontact_event['wheel_name']}在 t={recontact_event['time_s']:.2f}s"
                "首次重新接触（0→1）。"
            )
        else:
            narrative_parts.append(
                f"未检测到{lift_name}重新接触事件（first_recontact=None）。"
            )
        if first_wheel == 3 and airborne_samples[0] == 0:
            narrative_parts.append(
                "因此当前数据中指令目标为FL，但实际卸载到RR；"
                "不能把FL轮心目标误差当作离地成功。"
            )
        elif first_wheel == 0:
            narrative_parts.append(
                "实际首个离地轮是FL而不是RR；当前数据不支持“RR先离地”假设。"
            )
        else:
            narrative_parts.append(
                f"实际首个离地轮是{lift_name}而不是RR；"
                "不能套用RR先离地的固定结论。"
            )
    narrative_parts.append(
        f"最大机身倾角在 t={detected['max_body_tilt']['time_s']:.2f}s"
        f"达到{max_tilt_deg:.2f}°。"
    )
    narrative = "".join(narrative_parts)
    return {
        "schema": 2,
        "experiment": "free_lift",
        "question": "Which wheel contact events are actually observed when commanding FL lift?",
        "phase_bands": phase_bands,
        "events": events,
        "event_detection": detected,
        "event_semantics": {
            "missing_event": None,
            "first_liftoff": "first actual wheel_contact_i 1->0 transition in time; wheel is recorded",
            "first_recontact": "first 0->1 transition of the same wheel that had the first liftoff",
            "rr_first_liftoff": "alias of first liftoff only if that actual first wheel is RR; else None",
            "rr_recontact": "alias of first recontact only if the first liftoff wheel is RR; else None",
            "no_RR_requirement": "RR is not required to lift or recontact; absence is represented by None",
        },
        "metrics": {
            "fl_airborne_samples": airborne_samples[0],
            "fr_airborne_samples": airborne_samples[1],
            "rl_airborne_samples": airborne_samples[2],
            "rr_airborne_samples": airborne_samples[3],
            "airborne_samples_by_wheel": airborne_samples,
            "first_liftoff_wheel": (
                names[first_wheel] if first_wheel is not None else None
            ),
            "first_liftoff_time_s": (
                float(first_liftoff["time_s"]) if first_liftoff is not None else None
            ),
            "first_recontact_time_s": (
                float(first_recontact["time_s"])
                if first_recontact is not None else None
            ),
            "max_base_tilt_deg": max_tilt_deg,
            "sample_count": len(rows),
        },
        "definitions": {
            "wheel_world": "路径A: FK(actual joints,含中心偏移)+机身位姿的世界系轮心",
            "wheel_geom_world": "路径B: MuJoCo编译碰撞圆柱geom_xpos世界系真值",
            "wheel_ground_gap_mm": (
                "轮胎圆柱最低点z减地面z；含圆柱实际世界朝向与半长，非仅中心高度减半径"
            ),
            "wheel_contact": (
                "独立于几何间隙的MuJoCo碰撞标志；mask bit0..3=FL/FR/RL/RR"
            ),
            "wheel_center_error": "目标轮心与FK实际轮心的运动学偏差，不等于离地高度或接触",
        },
        "narrative": narrative,
        "source_csv": "results/wheelleg_tracking.csv",
        "artifacts": {
            "svg": "results/wheelleg_contact_analysis.svg",
            "report": "results/wheelleg_contact_report.json",
        },
    }

def run_observation_sync_probe() -> dict:
    """在独立子进程中复核observe不推进时间、重复读取一致及数据同刻来源。

    返回：
        含时间/状态是否被observe改变、重复观察逐字段一致、新几何字段有限性、
        FK与几何真值残差及接触标志一致性的探针字典。
    """
    model = WheelLegModel()
    compared_fields = (
        "base_position_m", "base_quaternion_wxyz",
        "base_linear_velocity_mps", "base_angular_velocity_rad_s",
        "leg_joint_positions_rad", "leg_joint_velocities_rad_s",
        "wheel_positions_rad", "wheel_velocities_rad_s", "joint_torques_nm",
        "wheel_center_body_m", "wheel_center_world_m", "wheel_ground_gap_m",
        "wheel_geom_center_world_m", "wheel_geom_ground_gap_m",
        "wheel_center_model_residual_m", "wheel_contact_flags",
    )
    scalar_fields = (
        "time_s", "roll_rad", "pitch_rad", "yaw_rad", "wheel_contact_mask",
        "motor_saturated_mask", "ground_z_m",
    )

    def snapshot(observation) -> dict:
        """复制一次观测用于严格重复性比较。

        参数：
            observation: model.observe返回的WheelLegObservation。
        返回：
            数组与标量的独立副本字典。
        """
        return {
            **{
                name: np.asarray(getattr(observation, name)).copy()
                for name in compared_fields
            },
            **{name: getattr(observation, name) for name in scalar_fields},
        }

    time_before = float(model.data.time)
    qpos_before = model.data.qpos.copy()
    qvel_before = model.data.qvel.copy()
    first = model.observe()
    first_snapshot = snapshot(first)
    time_after_observe = float(model.data.time)
    state_time_unchanged = bool(np.array_equal(qpos_before, model.data.qpos) and
                                np.array_equal(qvel_before, model.data.qvel))
    second = model.observe()
    second_snapshot = snapshot(second)
    repeated_equal = all(
        np.array_equal(first_snapshot[name], second_snapshot[name])
        for name in compared_fields
    ) and all(first_snapshot[name] == second_snapshot[name] for name in scalar_fields)

    for _ in range(10):
        model.step()
    stepped_time_before = float(model.data.time)
    stepped_qpos_before = model.data.qpos.copy()
    stepped_qvel_before = model.data.qvel.copy()
    stepped_first = model.observe()
    stepped_first_snapshot = snapshot(stepped_first)
    stepped_time_after = float(model.data.time)
    stepped_state_unchanged = bool(
        np.array_equal(stepped_qpos_before, model.data.qpos) and
        np.array_equal(stepped_qvel_before, model.data.qvel)
    )
    stepped_second = model.observe()
    stepped_second_snapshot = snapshot(stepped_second)
    stepped_repeated_equal = all(
        np.array_equal(stepped_first_snapshot[name], stepped_second_snapshot[name])
        for name in compared_fields
    ) and all(
        stepped_first_snapshot[name] == stepped_second_snapshot[name]
        for name in scalar_fields
    )
    new_fields = (
        stepped_first.wheel_center_body_m,
        stepped_first.wheel_center_world_m,
        stepped_first.wheel_ground_gap_m,
        stepped_first.wheel_geom_center_world_m,
        stepped_first.wheel_geom_ground_gap_m,
        stepped_first.wheel_center_model_residual_m,
    )
    physics_same_time = bool(
        abs(float(stepped_first.time_s) - float(model.data.time)) < 1e-12 and
        np.array_equal(
            np.asarray(stepped_first.base_position_m),
            model.data.qpos[model._base_qpos_adr:model._base_qpos_adr + 3],
        ) and np.array_equal(
            np.asarray(stepped_first.wheel_geom_center_world_m),
            model.data.geom_xpos[model._wheel_collision_geom_ids],
        )
    )
    base_qpos = model.data.qpos[
        model._base_qpos_adr:model._base_qpos_adr + 7
    ]
    active_leg_mask = model._leg_qpos_adr >= 0
    active_leg_dof_mask = model._leg_dof_adr >= 0
    leg_state_same_time = bool(
        np.array_equal(
            np.asarray(stepped_first.base_quaternion_wxyz),
            base_qpos[3:7],
        ) and
        np.array_equal(
            np.asarray(stepped_first.leg_joint_positions_rad)[active_leg_mask],
            model.data.qpos[model._leg_qpos_adr[active_leg_mask]],
        ) and
        np.array_equal(
            np.asarray(stepped_first.leg_joint_velocities_rad_s)[
                active_leg_dof_mask
            ],
            model.data.qvel[model._leg_dof_adr[active_leg_dof_mask]],
        )
    )
    expected_torques = np.zeros(len(stepped_first.joint_torques_nm), dtype=np.float64)
    for active_order, reference_index in enumerate(model.reference_actuator_indices):
        actuator_id = model._actuator_ids[model.actuator_names[active_order]]
        expected_torques[reference_index] = float(
            model.data.actuator_force[actuator_id]
        )
    torques_same_time = bool(np.array_equal(
        np.asarray(stepped_first.joint_torques_nm), expected_torques
    ))
    return {
        "time_before_observe_s": time_before,
        "time_after_observe_s": time_after_observe,
        "observe_does_not_advance_time": bool(
            time_before == time_after_observe and
            stepped_time_before == stepped_time_after
        ),
        "observe_does_not_modify_qpos_qvel": bool(
            state_time_unchanged and stepped_state_unchanged
        ),
        "repeat_observation_identical_at_rest": bool(repeated_equal),
        "repeat_observation_identical_after_steps": bool(stepped_repeated_equal),
        "observed_time_matches_physics_time": physics_same_time,
        "base_pose_joint_state_same_time": leg_state_same_time,
        "actuator_torques_same_time": torques_same_time,
        "new_wheel_fields_all_finite": bool(
            all(np.isfinite(np.asarray(field)).all() for field in new_fields)
        ),
        "wheel_world_shape": list(np.asarray(
            stepped_first.wheel_center_world_m
        ).shape),
        "wheel_ground_gap_shape": list(np.asarray(
            stepped_first.wheel_ground_gap_m
        ).shape),
        "contact_mask": int(stepped_first.wheel_contact_mask),
        "contact_flags": [int(value) for value in stepped_first.wheel_contact_flags],
        "contact_flags_match_mask": bool(
            sum(int(value) << index for index, value in enumerate(
                stepped_first.wheel_contact_flags
            )) == int(stepped_first.wheel_contact_mask)
        ),
        "wheel_fk_available": bool(stepped_first.wheel_fk_available),
        "wheel_fk_profile": stepped_first.wheel_fk_profile,
        "max_fk_geom_center_residual_mm": float(
            np.max(stepped_first.wheel_center_model_residual_m) * 1000.0
        ),
        "max_ground_gap_path_residual_mm": float(
            np.max(np.abs(
                np.asarray(stepped_first.wheel_ground_gap_m) -
                np.asarray(stepped_first.wheel_geom_ground_gap_m)
            )) * 1000.0
        ),
        "stepped_time_s": float(stepped_first.time_s),
        "stepped_wheel_ground_gap_mm": [
            float(value) * 1000.0 for value in stepped_first.wheel_ground_gap_m
        ],
    }


def run_16dof_observation_probe() -> dict:
    """验证16DOF参考模型不误用12DOF FK，并仍提供其MuJoCo几何真值。

    返回：
        设置FL髋外展0.2rad后的profile、FK可用性、路径A空值状态、
        路径B轮心/轮地间隙/接触真值的探针字典。
    """
    model = WheelLegModel(profile="16dof_reference")
    joint_id = model._joint_ids["fl_hip_abduction_joint"]
    qpos_adr = int(model.model.jnt_qposadr[joint_id])
    model.data.qpos[qpos_adr] = 0.2
    observation = model.observe()
    return {
        "profile": model.profile,
        "dof": model.dof,
        "fl_hip_abduction_rad": float(model.data.qpos[qpos_adr]),
        "wheel_fk_available": bool(observation.wheel_fk_available),
        "wheel_fk_profile": observation.wheel_fk_profile,
        "path_a_is_null": bool(
            observation.wheel_center_body_m is None and
            observation.wheel_center_world_m is None and
            observation.wheel_ground_gap_m is None and
            observation.wheel_center_model_residual_m is None
        ),
        "truth_centers_finite": bool(np.isfinite(
            observation.wheel_geom_center_world_m
        ).all()),
        "truth_gaps_finite": bool(np.isfinite(
            observation.wheel_geom_ground_gap_m
        ).all()),
        "truth_ground_gap_mm": [
            float(value) * 1000.0 for value in observation.wheel_geom_ground_gap_m
        ],
        "contact_mask": int(observation.wheel_contact_mask),
        "contact_flags": [int(value) for value in observation.wheel_contact_flags],
    }


def _support_polygon_for_row(row: dict, support_geometry) -> tuple:
    """从实验行重建有效支撑点、C++凸包和稳定状态。

    参数：
        row: 含轮地法向力、接触中心、CoM投影与阈值的平铺实验行。
        support_geometry: SupportGeometryAdapter实例。
    返回：
        (polygon字典, state字典, 有效轮索引列表, 有效支撑点Nx2)。
    """
    mask = int(row.get("wheel_support_mask", row["support_mask"]))
    wheels = [wheel for wheel in range(4) if mask & (1 << wheel)]
    points = [
        [
            float(row[f"wheel_support_contact_center_world_x_m_{wheel}"]),
            float(row[f"wheel_support_contact_center_world_y_m_{wheel}"]),
        ]
        for wheel in wheels
    ]
    point_array = np.asarray(points, dtype=np.float64).reshape((-1, 2))
    polygon = support_geometry.compute_polygon(point_array, mask)
    state = support_geometry.compute_static_stability_margin(
        polygon, [
            float(row["com_projection_x_m"]),
            float(row["com_projection_y_m"]),
        ]
    )
    return polygon, state, wheels, point_array


def _critical_edge_inward_normal(polygon: dict, projection_xy: list[float]) -> list[float]:
    """返回CCW支撑凸包上离CoM投影最近的边指向多边形内部的单位法向。

    参数：
        polygon: compute_polygon结果，需为有效面积凸包。
        projection_xy: CoM世界XY投影。
    返回：
        单位内法向[nx,ny]；退化凸包返回空列表。
    """
    vertices = polygon["vertices"]
    if not polygon["valid"] or len(vertices) < 3:
        return []
    best_distance = math.inf
    best_normal: list[float] = []
    for index, start in enumerate(vertices):
        end = vertices[(index + 1) % len(vertices)]
        dx = float(end[0]) - float(start[0])
        dy = float(end[1]) - float(start[1])
        length = math.hypot(dx, dy)
        if length <= 1e-15:
            continue
        distance = (
            dx * (float(projection_xy[1]) - float(start[1])) -
            dy * (float(projection_xy[0]) - float(start[0]))
        ) / length
        if distance < best_distance:
            best_distance = distance
            # CCW边左侧为内部；左法向=(-dy,dx)/length。
            best_normal = [-dy / length, dx / length]
    return best_normal


def _detect_free_body_events(rows: list[dict]) -> dict:
    """从逐周期数据动态检测收腿、首次离地、最大倾角和重新接触事件。

    参数：
        rows: free_lift完整逐周期实验行。
    返回：
        含事件索引/时刻/轮名、四轮离地样本数的字典；未检出的离地/重接为None。
    """
    names = ("FL", "FR", "RL", "RR")
    first_liftoff = None
    for index in range(1, len(rows)):
        previous = rows[index - 1]
        current = rows[index]
        for wheel in range(4):
            field = f"wheel_contact_{wheel}"
            if int(previous[field]) == 1 and int(current[field]) == 0:
                first_liftoff = {
                    "index": index,
                    "wheel": wheel,
                    "wheel_name": names[wheel],
                    "time_s": float(current["time_s"]),
                    "sample": int(current["sample"]),
                    "phase": current["phase"],
                    "normal_forces_n": [
                        float(current[f"wheel_normal_force_n_{item}"])
                        for item in range(4)
                    ],
                    "vertical_support_forces_n": [
                        float(current[f"wheel_vertical_support_force_n_{item}"])
                        for item in range(4)
                    ],
                    "ground_support_forces_n": [
                        float(current[f"wheel_ground_support_force_n_{item}"])
                        for item in range(4)
                    ],
                    "contact_flags": [
                        int(current[f"wheel_contact_{item}"]) for item in range(4)
                    ],
                    "previous_support_mask": int(previous["wheel_support_mask"]),
                    "support_mask": int(current["wheel_support_mask"]),
                }
                break
        if first_liftoff is not None:
            break
    first_recontact = None
    if first_liftoff is not None:
        wheel = int(first_liftoff["wheel"])
        field = f"wheel_contact_{wheel}"
        for index in range(int(first_liftoff["index"]) + 1, len(rows)):
            if int(rows[index][field]) == 1:
                row = rows[index]
                first_recontact = {
                    "index": index,
                    "wheel": wheel,
                    "wheel_name": names[wheel],
                    "time_s": float(row["time_s"]),
                    "sample": int(row["sample"]),
                    "phase": row["phase"],
                    "normal_forces_n": [
                        float(row[f"wheel_normal_force_n_{item}"])
                        for item in range(4)
                    ],
                    "vertical_support_forces_n": [
                        float(row[f"wheel_vertical_support_force_n_{item}"])
                        for item in range(4)
                    ],
                    "ground_support_forces_n": [
                        float(row[f"wheel_ground_support_force_n_{item}"])
                        for item in range(4)
                    ],
                    "contact_flags": [
                        int(row[f"wheel_contact_{item}"]) for item in range(4)
                    ],
                    "support_mask": int(row["wheel_support_mask"]),
                }
                break
    initial_target_z = float(rows[0]["target_wheel_position_z_0"])
    fl_retraction_start = None
    for index, row in enumerate(rows):
        if float(row["target_wheel_position_z_0"]) > initial_target_z + 1e-9:
            fl_retraction_start = {
                "index": index,
                "time_s": float(row["time_s"]),
                "sample": int(row["sample"]),
                "phase": row["phase"],
                "target_z_change_m": (
                    float(row["target_wheel_position_z_0"]) - initial_target_z
                ),
            }
            break
    max_tilt_index = max(
        range(len(rows)), key=lambda index: float(rows[index]["base_tilt_rad"])
    )
    max_tilt_row = rows[max_tilt_index]
    max_body_tilt = {
        "index": max_tilt_index,
        "time_s": float(max_tilt_row["time_s"]),
        "sample": int(max_tilt_row["sample"]),
        "phase": max_tilt_row["phase"],
        "tilt_deg": math.degrees(float(max_tilt_row["base_tilt_rad"])),
        "roll_deg": math.degrees(float(max_tilt_row["roll"])),
        "pitch_deg": math.degrees(float(max_tilt_row["pitch"])),
    }
    airborne_samples = [
        sum(1 - int(row[f"wheel_contact_{wheel}"]) for row in rows)
        for wheel in range(4)
    ]
    return {
        "fl_retraction_start": fl_retraction_start,
        "first_liftoff": first_liftoff,
        "first_recontact": first_recontact,
        "max_body_tilt": max_body_tilt,
        "airborne_samples": airborne_samples,
    }


def _format_support_margin_mm(value: float | None) -> str:
    """把可缺失米制裕度格式化为带符号毫米文本。

    参数：
        value: 有符号稳定裕度，单位m；None表示退化/无定义。
    返回：
        "invalid (degenerate)"或带符号两位小数mm文本；None绝不被格式化为0。
    """
    if value is None or not math.isfinite(float(value)):
        return "invalid (degenerate)"
    return f"{float(value) * 1000.0:+.2f} mm"


def _build_steady_com_sensitivity(
    rows_by_name: dict[str, list[dict]],
    support_geometry,
    target_margin_m: float = 0.005,
) -> dict:
    """分析排除FL时不同初始站姿取值下FR/RL/RR剩余支撑裕度与所需CoM移动。

    参数：
        rows_by_name: 三实验逐周期行；灵敏度使用free_lift初始窗口与static稳态窗口。
        support_geometry: SupportGeometryAdapter实例。
        target_margin_m: 目标正稳定裕度，单位m；默认5mm。
    返回：
        含四个初始状态聚合的灵敏度报告；若所选样本缺少任一所需支撑则显式无效。
    """
    free_rows = rows_by_name["free_lift"]
    static_rows = rows_by_name["static_stance"]
    names = ("FL", "FR", "RL", "RR")

    def one_point(rows: list[dict], target: float) -> list[dict]:
        """返回最接近指定目标时刻的单个样本列表。

        参数：
            rows: 候选逐周期行。
            target: 目标时间，单位s。
        返回：
            含最近时刻单个样本的列表。
        """
        return [min(rows, key=lambda row: abs(float(row["time_s"]) - target))]

    specifications = (
        ("free_lift_0.20s", "transient free-lift snapshot at 0.20s",
         one_point(free_rows, 0.20)),
        ("free_lift_0.50s", "free-lift snapshot at 0.50s (current geometry baseline)",
         one_point(free_rows, 0.50)),
        ("free_lift_0.20_0.50s_mean", "mean over free-lift 0.20-0.50s",
         [row for row in free_rows
          if 0.20 - 1e-9 <= float(row["time_s"]) <= 0.50 + 1e-9]),
        ("static_stance_4.00_5.00s_mean", "mean over settled static stance 4-5s",
         [row for row in static_rows
          if 4.0 - 1e-9 <= float(row["time_s"]) <= 5.0 + 1e-9]),
    )
    states = []
    for state_id, description, selected in specifications:
        required_mask = 0b1110
        all_three_supported = bool(selected) and all(
            (int(row["wheel_support_mask"]) & required_mask) == required_mask and
            int(row["support_valid"]) == 1
            for row in selected
        )
        coordinate_values = [
            float(row[f"wheel_support_contact_center_world_{axis}_m_{wheel}"])
            for row in selected for wheel in (1, 2, 3) for axis in ("x", "y")
        ]
        finite_coordinates = bool(coordinate_values) and all(
            math.isfinite(value) for value in coordinate_values
        )
        support_input_valid = bool(all_three_supported and finite_coordinates)
        state = {
            "id": state_id,
            "description": description,
            "sample_count": len(selected),
            "first_sample_time_s": (
                float(selected[0]["time_s"]) if selected else None
            ),
            "last_sample_time_s": (
                float(selected[-1]["time_s"]) if selected else None
            ),
            "required_mask_bits": required_mask,
            "all_samples_confirm_FR_RL_RR_ground_support": bool(all_three_supported),
            "mean_com_projection_xy_m": (
                [
                    float(np.mean([row["com_projection_x_m"] for row in selected])),
                    float(np.mean([row["com_projection_y_m"] for row in selected])),
                ]
                if selected else None
            ),
            "mean_support_points": (
                [
                    {
                        "wheel": wheel,
                        "name": names[wheel],
                        "xy_m": [
                            float(np.mean([
                                row[f"wheel_support_contact_center_world_x_m_{wheel}"]
                                for row in selected
                            ])),
                            float(np.mean([
                                row[f"wheel_support_contact_center_world_y_m_{wheel}"]
                                for row in selected
                            ])),
                        ],
                    }
                    for wheel in (1, 2, 3)
                ]
                if support_input_valid else None
            ),
            "hypothetical_remaining_triangle_valid": False,
            "remaining_triangle_area_m2": None,
            "remaining_triangle_vertices_xy_m": None,
            "stability_margin_m": None,
            "stability_margin_mm": None,
            "inward_unit_normal_xy": None,
            "minimum_inward_shift_to_boundary_m": None,
            "required_shift_for_target_margin_m": None,
            "required_shift_for_target_margin_mm": None,
            "required_shift_for_5mm_margin_m": None,
            "required_shift_for_5mm_margin_mm": None,
            "suggested_com_projection_xy_m": None,
            "valid": False,
            "invalid_reason": None,
        }
        if not selected:
            state["invalid_reason"] = "selection window has no samples"
            states.append(state)
            continue
        if not all_three_supported:
            state["invalid_reason"] = (
                "not every selected sample confirms valid FR, RL and RR ground "
                "support; hypothetical remaining triangle not constructed"
            )
            states.append(state)
            continue
        if not finite_coordinates:
            state["invalid_reason"] = "required support coordinates are non-finite"
            states.append(state)
            continue
        mean_com = state["mean_com_projection_xy_m"]
        support_points = [
            item["xy_m"] for item in state["mean_support_points"]
        ]
        polygon = support_geometry.compute_polygon(support_points, required_mask)
        support_state = support_geometry.compute_static_stability_margin(
            polygon, mean_com
        )
        margin = support_state["stability_margin_m"]
        inward = _critical_edge_inward_normal(polygon, mean_com)
        if not polygon["valid"] or margin is None or not inward:
            state["invalid_reason"] = (
                "mean FR/RL/RR support geometry is degenerate or has no finite margin"
            )
            states.append(state)
            continue
        required_shift = max(0.0, target_margin_m - float(margin))
        state.update({
            "hypothetical_remaining_triangle_valid": True,
            "remaining_triangle_area_m2": float(polygon["area_m2"]),
            "remaining_triangle_vertices_xy_m": polygon["vertices"],
            "stability_margin_m": float(margin),
            "stability_margin_mm": float(margin) * 1000.0,
            "inward_unit_normal_xy": inward,
            "minimum_inward_shift_to_boundary_m": max(0.0, -float(margin)),
            "required_shift_for_target_margin_m": required_shift,
            "required_shift_for_target_margin_mm": required_shift * 1000.0,
            "required_shift_for_5mm_margin_m": required_shift,
            "required_shift_for_5mm_margin_mm": required_shift * 1000.0,
            "suggested_com_projection_xy_m": [
                float(mean_com[0]) + inward[0] * required_shift,
                float(mean_com[1]) + inward[1] * required_shift,
            ],
            "valid": True,
        })
        states.append(state)
    return {
        "analysis_kind": "quasi_static_mean_state_hypothetical_FL_removed",
        "excluded_wheel": "FL",
        "remaining_wheel_mask": 0b1110,
        "remaining_wheels": ["FR", "RL", "RR"],
        "target_positive_margin_m": target_margin_m,
        "inputs_validation": (
            "Every selected sample must have FR/RL/RR bits present in "
            "wheel_support_mask, a valid actual support polygon and finite "
            "ground support centers; otherwise no hypothetical triangle or "
            "shift is constructed."
        ),
        "all_states_valid": all(state["valid"] for state in states),
        "states": states,
        "notes": [
            "0.20s is transient; 0.50s is the previous single-snapshot baseline; "
            "the mean windows reduce single-frame sensitivity.",
            "Required shifts are along the critical edge inward unit normal for "
            "the mean-state quasi-static triangle; they are not controller commands.",
            "Inclined surfaces, stairs and dynamic inertia are outside this planar "
            "mean-state sensitivity model.",
        ],
    }


def _build_support_analysis(
    experiments: dict,
    rows_by_name: dict[str, list[dict]],
    gravity_magnitude: float,
    contact_report: dict,
) -> dict:
    """由实际逐周期数据构造D12报告；结论、事件、数值和退化处理均动态生成。

    参数：
        experiments: 三项实验的摘要映射；静态平衡等从该摘要及行数据读取。
        rows_by_name: 三项实验逐周期数据映射，D12结论只使用当前传入数据。
        gravity_magnitude: MuJoCo重力向量模，单位m/s²。
        contact_report: D11报告，仅为调用接口兼容保留；D12事件/结论不读取它，全部独立从rows检测。
    返回：
        可严格JSON序列化（无效裕度null）的D12分析报告。
    """
    support_geometry = SupportGeometryAdapter()
    free_rows = rows_by_name["free_lift"]
    names = ("FL", "FR", "RL", "RR")
    mass_kg = float(experiments["static_stance"]["robot_mass_kg"])
    weight_n = mass_kg * gravity_magnitude
    static_mean_force = float(
        experiments["static_stance"][
            "steady_mean_total_ground_support_force_n"
        ]
    )
    static_all_vertical_mean = float(
        experiments["static_stance"][
            "steady_mean_total_vertical_support_force_n"
        ]
    )
    static_normal_mean = float(
        experiments["static_stance"]["steady_mean_total_normal_force_n"]
    )
    static_relative_error = (
        abs(static_mean_force - weight_n) / weight_n if weight_n > 0.0 else None
    )
    static_vertical_relative_error = (
        abs(static_all_vertical_mean - weight_n) / weight_n
        if weight_n > 0.0 else None
    )
    static_normal_relative_error = (
        abs(static_normal_mean - weight_n) / weight_n
        if weight_n > 0.0 else None
    )
    events = contact_report.get("event_detection") or _detect_free_body_events(free_rows)
    max_tilt_index = int(events["max_body_tilt"]["index"])
    max_tilt_row = free_rows[max_tilt_index]
    initial_index = min(
        range(len(free_rows)),
        key=lambda index: abs(float(free_rows[index]["time_s"]) - 0.50),
    )
    baseline_row = free_rows[initial_index]
    hold_rows = [row for row in free_rows if row["phase"] == "hold_lifted"]
    initial_window = [
        row for row in free_rows
        if 0.20 - 1e-9 <= float(row["time_s"]) <= 0.50 + 1e-9
    ]

    def mean_fl(selected_rows: list[dict]) -> float | None:
        """计算给定行集合的FL法向力均值，空集合返回None。

        参数：
            selected_rows: 要统计的自由抬轮逐周期行。
        返回：
            FL法向力均值N；没有行时None。
        """
        if not selected_rows:
            return None
        return float(np.mean([
            float(row["wheel_normal_force_n_0"]) for row in selected_rows
        ]))

    initial_fl_mean = mean_fl(initial_window)
    hold_fl_mean = mean_fl(hold_rows)
    increase_ratio = (
        hold_fl_mean / initial_fl_mean
        if initial_fl_mean not in (None, 0.0) and hold_fl_mean is not None
        else None
    )
    percent_change = (
        (increase_ratio - 1.0) * 100.0 if increase_ratio is not None else None
    )
    load_increased = bool(
        initial_fl_mean is not None and hold_fl_mean is not None and
        increase_ratio is not None and increase_ratio > 1.01
    )
    load_decreased = bool(
        initial_fl_mean is not None and hold_fl_mean is not None and
        increase_ratio is not None and increase_ratio < 0.99
    )
    if load_increased:
        load_change_word = "rises"
    elif load_decreased:
        load_change_word = "falls"
    else:
        load_change_word = "is approximately unchanged"

    baseline_com = [
        float(baseline_row["com_projection_x_m"]),
        float(baseline_row["com_projection_y_m"]),
    ]
    max_tilt_com = [
        float(max_tilt_row["com_projection_x_m"]),
        float(max_tilt_row["com_projection_y_m"]),
    ]
    com_dx = max_tilt_com[0] - baseline_com[0]
    com_dy = max_tilt_com[1] - baseline_com[1]
    fl_xy = [
        float(baseline_row["wheel_support_contact_center_world_x_m_0"]),
        float(baseline_row["wheel_support_contact_center_world_y_m_0"]),
    ]
    distance_to_fl_initial = math.hypot(
        baseline_com[0] - fl_xy[0], baseline_com[1] - fl_xy[1]
    )
    distance_to_fl_max_tilt = math.hypot(
        max_tilt_com[0] - fl_xy[0], max_tilt_com[1] - fl_xy[1]
    )
    com_moved_toward_fl = bool(
        distance_to_fl_max_tilt < distance_to_fl_initial - 1e-6
    )
    observed_fl_hypothesis_supported = bool(
        load_increased and com_moved_toward_fl
    )

    snapshot_targets: list[tuple[float, str, bool]] = [
        (float(baseline_row["time_s"]), "initial stance", True),
    ]
    if events["first_liftoff"] is not None:
        snapshot_targets.append((
            float(events["first_liftoff"]["time_s"]),
            f"{events['first_liftoff']['wheel_name']} first liftoff",
            True,
        ))
    else:
        snapshot_targets.append((1.04, "nominal mid-lift (no liftoff detected)", False))
    snapshot_targets.append((
        float(events["max_body_tilt"]["time_s"]),
        "maximum body tilt",
        True,
    ))
    hold_end_time = float(hold_rows[-1]["time_s"]) if hold_rows else 2.0
    snapshot_targets.append((hold_end_time, "hold-lifted end", True))
    if events["first_recontact"] is not None:
        snapshot_targets.append((
            float(events["first_recontact"]["time_s"]),
            f"{events['first_recontact']['wheel_name']} recontact",
            True,
        ))
    else:
        snapshot_targets.append((float(free_rows[-1]["time_s"]),
                                 "end of run (no recontact detected)", False))
    snapshots = []
    for target_time, label, event_detected in snapshot_targets:
        row = min(
            free_rows, key=lambda item: abs(float(item["time_s"]) - target_time)
        )
        polygon, state, support_wheels, support_points = _support_polygon_for_row(
            row, support_geometry
        )
        snapshots.append({
            "target_time_s": target_time,
            "actual_time_s": float(row["time_s"]),
            "label": label,
            "event_detected": bool(event_detected),
            "phase": row["phase"],
            "wheel_normal_force_n": [
                float(row[f"wheel_normal_force_n_{wheel}"])
                for wheel in range(4)
            ],
            "wheel_vertical_support_force_n": [
                float(row[f"wheel_vertical_support_force_n_{wheel}"])
                for wheel in range(4)
            ],
            "wheel_ground_support_force_n": [
                float(row[f"wheel_ground_support_force_n_{wheel}"])
                for wheel in range(4)
            ],
            "total_normal_force_n": float(row["total_normal_force_n"]),
            "total_vertical_support_force_n": float(
                row["total_vertical_support_force_n"]
            ),
            "total_ground_support_force_n": float(
                row["total_ground_support_force_n"]
            ),
            "contact_mask": int(row["wheel_contact_mask"]),
            "contact_flags": [
                int(row[f"wheel_contact_{wheel}"]) for wheel in range(4)
            ],
            "support_mask": int(row["wheel_support_mask"]),
            "support_count": int(state["support_count"]),
            "support_area_m2": float(polygon["area_m2"]),
            "support_polygon_valid": bool(polygon["valid"]),
            "support_degenerate": bool(polygon["degenerate"]),
            "support_polygon_vertices_xy_m": polygon["vertices"],
            "support_points": [
                {
                    "wheel": wheel,
                    "name": names[wheel],
                    "xy_m": [
                        float(support_points[index, 0]),
                        float(support_points[index, 1]),
                    ],
                }
                for index, wheel in enumerate(support_wheels)
            ],
            "com_world_m": [
                float(row["com_world_x_m"]),
                float(row["com_world_y_m"]),
                float(row["com_world_z_m"]),
            ],
            "com_projection_xy_m": [
                float(row["com_projection_x_m"]),
                float(row["com_projection_y_m"]),
            ],
            "stability_margin_m": state["stability_margin_m"],
            "roll_deg": math.degrees(float(row["roll"])),
            "pitch_deg": math.degrees(float(row["pitch"])),
            "base_tilt_deg": math.degrees(float(row["base_tilt_rad"])),
        })
    # 仅用于按检测到的当前时刻查找可视化的快照，不将固定事件时刻当测量值。
    snapshot_at_max_tilt = min(
        snapshots,
        key=lambda snapshot: abs(
            snapshot["actual_time_s"] - events["max_body_tilt"]["time_s"]
        ),
    )
    snapshot_at_first_liftoff = (
        min(
            snapshots,
            key=lambda snapshot: abs(
                snapshot["actual_time_s"] - events["first_liftoff"]["time_s"]
            ),
        )
        if events["first_liftoff"] is not None else None
    )

    remaining_points = [
        [
            float(baseline_row[f"wheel_support_contact_center_world_x_m_{wheel}"]),
            float(baseline_row[f"wheel_support_contact_center_world_y_m_{wheel}"]),
        ]
        for wheel in (1, 2, 3)
    ]
    target_margin = 0.005
    com_sensitivity = _build_steady_com_sensitivity(
        rows_by_name, support_geometry, target_margin_m=target_margin
    )
    # P2：原fl_lift_com_geometry与敏感性分析共用同一0.50s有效性状态。
    # FR/RL/RR任一缺有效支撑时，不再直接拿可能为(0,0)的占位坐标构造三角形。
    baseline_geometry_state = com_sensitivity["states"][1]
    remaining_margin = baseline_geometry_state["stability_margin_m"]
    geometry_inward_normal = baseline_geometry_state["inward_unit_normal_xy"]
    inward_normal = geometry_inward_normal or []
    required_shift = baseline_geometry_state["minimum_inward_shift_to_boundary_m"]
    shift_for_target = baseline_geometry_state[
        "required_shift_for_target_margin_m"
    ]
    suggested_projection = baseline_geometry_state[
        "suggested_com_projection_xy_m"
    ]
    actual_inward_projection = (
        com_dx * inward_normal[0] + com_dy * inward_normal[1]
        if inward_normal else None
    )
    if actual_inward_projection is None:
        observed_direction = "unclassified_degenerate_geometry"
    elif actual_inward_projection > 1e-6:
        observed_direction = "toward_remaining_support_interior"
    elif actual_inward_projection < -1e-6:
        observed_direction = "away_from_remaining_support_interior"
    else:
        observed_direction = "negligible_along_inward_normal"

    experiment_keys = (
        "robot_mass_kg", "steady_mean_total_normal_force_n",
        "steady_mean_total_vertical_support_force_n",
        "steady_mean_total_ground_support_force_n",
        "min_total_normal_force_n", "max_total_normal_force_n",
        "max_com_path_residual_m", "max_com_step_m",
        "com_trajectory_continuous", "support_valid_samples",
        "support_degenerate_samples", "support_mask_counts",
        "min_stability_margin_m", "max_stability_margin_m",
    )
    experiment_summary = {
        name: {
            key: experiments[name].get(key) for key in experiment_keys
        }
        for name in ("static_stance", "fixed_lift", "free_lift")
    }
    if initial_fl_mean is None or hold_fl_mean is None:
        observed_load_text = (
            "FL mean normal force could not be computed because an expected "
            "stance or hold_lifted window is empty."
        )
    else:
        observed_load_text = (
            f"FL mean normal force {load_change_word} from "
            f"{initial_fl_mean:.3f}N at 0.20-0.50s to {hold_fl_mean:.3f}N "
            f"in hold_lifted"
            + (
                f" ({percent_change:+.2f}%, ratio {increase_ratio:.3f})."
                if percent_change is not None else " (baseline mean is zero)."
            )
        )
    max_tilt_margin = snapshot_at_max_tilt["stability_margin_m"]
    first_liftoff_margin = (
        snapshot_at_first_liftoff["stability_margin_m"]
        if snapshot_at_first_liftoff is not None else None
    )
    load_evidence = [
        f"CoM projection displacement from initial stance to maximum tilt: "
        f"dx={com_dx:+.6f}m, dy={com_dy:+.6f}m; distance to FL support center "
        f"{distance_to_fl_initial:.6f}m -> {distance_to_fl_max_tilt:.6f}m "
        f"({'closer' if com_moved_toward_fl else 'not closer'} to FL).",
        "At maximum tilt "
        f"t={events['max_body_tilt']['time_s']:.3f}s: FL normal force "
        f"{snapshot_at_max_tilt['wheel_normal_force_n'][0]:.3f}N, "
        f"RR normal force {snapshot_at_max_tilt['wheel_normal_force_n'][3]:.3f}N, "
        f"support mask {snapshot_at_max_tilt['support_mask']}, S="
        f"{_format_support_margin_mm(max_tilt_margin)}"
        + (
            f"; at first liftoff t={events['first_liftoff']['time_s']:.3f}s S="
            f"{_format_support_margin_mm(first_liftoff_margin)}."
            if events["first_liftoff"] is not None else "."
        ),
        (
            "Observed load increase and CoM movement toward FL are jointly "
            "consistent with quasi-static load redistribution toward FL; "
            "torque-level causality is not proven."
            if observed_fl_hypothesis_supported else
            "The hypothesized 'FL load increases while CoM moves toward FL' "
            f"pattern is not supported: load_increased={load_increased}, "
            f"com_moved_toward_fl={com_moved_toward_fl}."
        ),
    ]
    answer_fl = {
        "observed": observed_load_text,
        "evidence": load_evidence,
        "status": (
            "supported_by_force_com_support_data"
            if observed_fl_hypothesis_supported else
            "hypothesis_not_supported_by_observed_force_and_com_direction"
        ),
    }

    liftoff_event = events["first_liftoff"]
    if liftoff_event is None:
        answer_liftoff = {
            "observed": "No wheel contact 1->0 liftoff transition was detected.",
            "evidence": [
                "airborne_samples by wheel: "
                + ", ".join(
                    f"{names[index]}={events['airborne_samples'][index]}"
                    for index in range(4)
                )
            ],
            "status": "no_liftoff_event_detected",
        }
    else:
        wheel = int(liftoff_event["wheel"])
        event_row = free_rows[int(liftoff_event["index"])]
        before_row = free_rows[int(liftoff_event["index"]) - 1]
        event_polygon, event_state, _, _ = _support_polygon_for_row(
            event_row, support_geometry
        )
        recontact = events["first_recontact"]
        liftoff_evidence = [
            "At detected first liftoff "
            f"t={liftoff_event['time_s']:.3f}s normal forces FL/FR/RL/RR="
            + "/".join(f"{value:.3f}" for value in liftoff_event["normal_forces_n"])
            + f"N, vertical support forces="
            + "/".join(
                f"{value:.3f}"
                for value in liftoff_event["vertical_support_forces_n"]
            )
            + f"N; support mask {liftoff_event['previous_support_mask']}->"
            f"{liftoff_event['support_mask']}.",
            f"FL force at first liftoff is "
            f"{liftoff_event['normal_forces_n'][0]:.3f}N; the first-liftoff "
            f"wheel is {liftoff_event['wheel_name']} (wheel index {wheel}).",
            "At first liftoff support polygon valid="
            f"{event_polygon['valid']}, area={event_state['support_area_m2']:.9f} m^2, "
            f"S={_format_support_margin_mm(event_state['stability_margin_m'])}.",
            (
                f"{liftoff_event['wheel_name']} recontact detected at "
                f"t={recontact['time_s']:.3f}s; that wheel's normal force is "
                f"{recontact['normal_forces_n'][wheel]:.3f}N; FL airborne count="
                f"{events['airborne_samples'][0]}/{len(free_rows)}."
                if recontact is not None else
                f"No recontact of {liftoff_event['wheel_name']} detected; "
                f"FL airborne count={events['airborne_samples'][0]}/{len(free_rows)}."
            ),
        ]
        answer_liftoff = {
            "observed": (
                f"First liftoff is {liftoff_event['wheel_name']} at "
                f"{liftoff_event['time_s']:.3f}s with normal force "
                f"{liftoff_event['normal_forces_n'][wheel]:.3f}N; FL force at "
                f"that time is {liftoff_event['normal_forces_n'][0]:.3f}N and "
                f"FL is airborne {events['airborne_samples'][0]} samples."
            ),
            "first_liftoff_wheel": liftoff_event["wheel_name"],
            "first_liftoff_time_s": liftoff_event["time_s"],
            "first_recontact_time_s": (
                events["first_recontact"]["time_s"]
                if events["first_recontact"] is not None else None
            ),
            "evidence": liftoff_evidence,
            "status": "directly_observed_force_and_contact_sequence",
        }

    if remaining_margin is None:
        quasi_requirement = (
            "Removing FL leaves a degenerate FR/RL/RR point or collinear set "
            "(area zero): no finite stability margin or inward-shift recommendation is defined."
        )
        com_status = "undefined_degenerate_remaining_support_geometry"
    elif remaining_margin < 0.0:
        quasi_requirement = (
            "Move CoM projection into the remaining FR/RL/RR triangle, away "
            f"from FL; initial projection is outside that triangle by "
            f"{abs(float(remaining_margin)) * 1000.0:.3f}mm."
        )
        com_status = "quasi_static_geometric_necessary_condition_not_dynamic_guarantee"
    else:
        quasi_requirement = (
            "Initial CoM projection is already inside the remaining FR/RL/RR "
            f"triangle with S={_format_support_margin_mm(remaining_margin)}; "
            "no minimum inward shift is required to enter it."
        )
        com_status = "quasi_static_geometric_necessary_condition_not_dynamic_guarantee"
    answer_com = {
        "quasi_static_requirement": quasi_requirement,
        "minimum_inward_shift_m": required_shift,
        "inward_unit_normal_xy": geometry_inward_normal,
        "suggested_5mm_margin_shift_m": shift_for_target,
        "suggested_com_projection_xy_at_5mm_margin_m": suggested_projection,
        "observed_com_displacement_xy_m": [com_dx, com_dy],
        "observed_projection_along_inward_normal_m": actual_inward_projection,
        "observed_experiment_direction": {
            "toward_FL_report": com_moved_toward_fl,
            "classification": observed_direction,
        },
        "sensitivity_report_key": "steady_state_com_sensitivity",
        "fully_settled_static_5mm_shift_mm": (
            com_sensitivity["states"][3]["required_shift_for_5mm_margin_mm"]
            if len(com_sensitivity["states"]) > 3 else None
        ),
        "status": com_status,
    }

    verified: list[str] = []
    if weight_n > 0.0 and static_relative_error is not None:
        if static_relative_error < 0.01:
            verified.append(
                "Static free standing steady mean ground support force "
                f"{static_mean_force:.6f}N vs Mg {weight_n:.6f}N: relative error "
                f"{static_relative_error:.3e} (<1%)."
            )
        else:
            verified.append(
                "Static free standing steady mean ground support force "
                f"{static_mean_force:.6f}N vs Mg {weight_n:.6f}N: relative error "
                f"{static_relative_error:.3e} does NOT meet the 1% balance criterion."
            )
    else:
        verified.append("Static free standing Mg/mean-force balance could not be evaluated (non-positive weight).")
    com_max_residual = max(
        float(experiments[name]["max_com_path_residual_m"])
        for name in ("static_stance", "fixed_lift", "free_lift")
    )
    verified.append(
        "Measured maximum dual-path CoM residual across three experiments is "
        f"{com_max_residual:.3e}m "
        + ("(<1e-8m threshold)." if com_max_residual < 1e-8 else "and does NOT meet <1e-8m.")
    )
    if initial_fl_mean is not None and hold_fl_mean is not None:
        verified.append(
            "FL mean normal force measured "
            f"{initial_fl_mean:.3f}N in 0.20-0.50s and {hold_fl_mean:.3f}N in "
            f"hold_lifted: {load_change_word}"
            + (
                f" by {percent_change:+.2f}%."
                if percent_change is not None else "."
            )
        )
    verified.append(
        "CoM projection measured displacement to maximum tilt "
        f"dx={com_dx:+.6f}m, dy={com_dy:+.6f}m; distance to FL support center "
        f"{distance_to_fl_initial:.6f}m -> {distance_to_fl_max_tilt:.6f}m."
    )
    if observed_fl_hypothesis_supported:
        verified.append(
            "FL load increase and CoM proximity to FL co-occur; this supports "
            "quasi-static load redistribution toward FL, not torque-level causality."
        )
    else:
        verified.append(
            "The original FL-load/CoM-toward-FL hypothesis is not supported by "
            f"the current measurements (load_increased={load_increased}, "
            f"com_moved_toward_fl={com_moved_toward_fl})."
        )
    if liftoff_event is None:
        verified.append(
            "No wheel contact 1->0 liftoff transition was detected in free_lift; "
            f"airborne sample counts are {events['airborne_samples']}."
        )
    else:
        verified.append(
            "Dynamic contact-transition detection finds first liftoff wheel "
            f"{liftoff_event['wheel_name']} at {liftoff_event['time_s']:.3f}s; "
            f"FL airborne samples={events['airborne_samples'][0]}/{len(free_rows)}."
        )
        if liftoff_event["wheel"] == 3:
            verified.append(
                f"RR is the detected first-liftoff wheel at {liftoff_event['time_s']:.3f}s; "
                f"at that sample FL normal force is "
                f"{liftoff_event['normal_forces_n'][0]:.3f}N."
            )
        else:
            verified.append(
                f"{liftoff_event['wheel_name']}, not RR, is the detected first-liftoff wheel; "
                "the claim that RR lifts first is refuted by the current data."
            )
    if remaining_margin is None:
        verified.append(
            "With FL removed from initial support, the remaining FR/RL/RR "
            "geometry is degenerate; no finite S or required inward shift exists."
        )
    else:
        side = "outside" if remaining_margin < 0.0 else "inside"
        verified.append(
            "With FL removed at initial stance, CoM projection is "
            f"{abs(float(remaining_margin)) * 1000.0:.3f}mm {side} the FR/RL/RR "
            f"triangle (S={_format_support_margin_mm(remaining_margin)}); "
            f"minimum inward shift to enter={required_shift * 1000.0:.3f}mm."
        )
    verified.append(
        "Current experiment CoM movement relative to the inward normal of that "
        f"remaining triangle is {observed_direction}."
    )
    if com_sensitivity["all_states_valid"]:
        verified.append(
            "Steady-state CoM sensitivity (FL removed, FR/RL/RR confirmed at every "
            "selected sample): "
            + "; ".join(
                f"{state['id']} S={state['stability_margin_mm']:.3f}mm, "
                f"shift for +{target_margin * 1000.0:.0f}mm margin="
                f"{state['required_shift_for_5mm_margin_mm']:.3f}mm"
                for state in com_sensitivity["states"]
            )
            + "."
        )
    else:
        invalid_ids = [
            state["id"] for state in com_sensitivity["states"]
            if not state["valid"]
        ]
        verified.append(
            "Steady-state CoM sensitivity is not defined for states "
            f"{invalid_ids}: required FR/RL/RR ground support was not confirmed; "
            "no hypothetical remaining triangle or shift was fabricated."
        )
    hypotheses = [
        "The exact torque/kinematic causal chain from leg retraction to body "
        "pitch/roll, CoM shift and load redistribution requires controlled "
        "perturbation or joint-torque attribution beyond these replays.",
        "Signed support margin is quasi-static geometry only; acceleration, "
        "inertia, rolling and friction can change actual tipping despite positive S.",
        "Any suggested CoM shift is a geometric necessary condition, not proof "
        "that the current 12-DOF structure/controller can execute it dynamically "
        "or that FL will successfully lift 100mm.",
        "The fixed-base replay includes an external weld constraint, so its wheel "
        "force sum is not expected to equal Mg and its margin is not a free-body fall prediction.",
        "A contact with positive vertical force but non-upward normal (e.g. wall "
        "friction) is excluded from the grounded support polygon; inclined/stair "
        "surfaces need model-applicability analysis beyond the horizontal XY hull.",
    ]
    return {
        "schema": 1,
        "force_threshold_n": SUPPORT_CONTACT_FORCE_THRESHOLD_N,
        "normal_min_upward_z": SUPPORT_NORMAL_MIN_UPWARD_Z,
        "robot_mass_kg": mass_kg,
        "gravity_magnitude_mps2": gravity_magnitude,
        "weight_n": weight_n,
        "definitions": {
            "wheel_normal_force_n": "per-wheel sum of MuJoCo mj_contactForce normal magnitudes over wheel-cylinder/external-environment contacts; direction-agnostic",
            "wheel_vertical_support_force_n": "per-wheel world +z component of contact force acting ON the robot; upward positive; includes tangential friction so positive value alone is not ground-support eligibility",
            "wheel_ground_support_force_n": "per-wheel sum of max(0, world +z contact-force component) ONLY over contacts whose normal on robot has world z > normal_min_upward_z",
            "wheel_support_mask": "wheel bits with wheel_ground_support_force_n >= force_threshold_n and at least one upward-normal ground contact; all-environment vertical sum is not used here",
            "support_mask": "alias of wheel_support_mask for support-polygon construction",
            "support_force_threshold_n": "threshold recorded in every CSV row",
            "com_world_m": "pathA mass-weighted xipos over robot bodies only",
            "com_subtree_world_m": "pathB MuJoCo root subtree_com truth",
            "stability_margin_m": "signed min edge distance from CoM XY projection to CCW support polygon; inward positive, outside negative; invalid degenerate is null",
        },
        "experiment_summary": experiment_summary,
        "event_detection": events,
        "static_free_balance": {
            "mean_total_ground_support_force_n": static_mean_force,
            "mean_total_vertical_support_force_n": static_all_vertical_mean,
            "mean_total_normal_force_n": static_normal_mean,
            "weight_n": weight_n,
            "relative_error": static_relative_error,
            "vertical_support_relative_error": static_vertical_relative_error,
            "normal_force_relative_error": static_normal_relative_error,
            "within_1_percent": bool(
                static_relative_error is not None and static_relative_error < 0.01
            ),
        },
        "fixed_base_balance_not_enforced": {
            "mean_total_ground_support_force_n": float(
                experiments["fixed_lift"][
                    "steady_mean_total_ground_support_force_n"
                ]
            ),
            "mean_total_vertical_support_force_n": float(
                experiments["fixed_lift"][
                    "steady_mean_total_vertical_support_force_n"
                ]
            ),
            "reason": "external weld/clamp constraint supplies additional load path; sum of wheel support forces is not required to equal Mg",
        },
        "com_validation": {
            "max_path_residual_m": com_max_residual,
            "threshold_m": 1e-8,
            "passed": bool(com_max_residual < 1e-8),
            "max_control_step_displacement_m": max(
                float(experiments[name]["max_com_step_m"])
                for name in ("static_stance", "fixed_lift", "free_lift")
            ),
            "continuity_threshold_m_per_20ms": 0.01,
            "continuity_passed": all(
                bool(experiments[name]["com_trajectory_continuous"])
                for name in ("static_stance", "fixed_lift", "free_lift")
            ),
        },
        "fl_normal_force_phases": {
            "initial_stance_window_s": [0.20, 0.50],
            "initial_stance_sample_count": len(initial_window),
            "initial_stance_mean_n": initial_fl_mean,
            "hold_lifted_phase": "hold_lifted",
            "hold_lifted_sample_count": len(hold_rows),
            "hold_lifted_mean_n": hold_fl_mean,
            "increase_ratio": increase_ratio,
            "load_increased": load_increased,
            "com_moved_toward_FL": com_moved_toward_fl,
        },
        "fl_lift_com_geometry": {
            "excluded_wheel": "FL",
            "remaining_wheel_mask": 14,
            "remaining_wheels": ["FR", "RL", "RR"],
            "initial_stance_time_s": float(baseline_row["time_s"]),
            "initial_com_projection_xy_m": baseline_com,
            "remaining_triangle_vertices_xy_m": baseline_geometry_state[
                "remaining_triangle_vertices_xy_m"
            ],
            "remaining_triangle_area_m2": baseline_geometry_state[
                "remaining_triangle_area_m2"
            ],
            "remaining_triangle_valid": baseline_geometry_state[
                "hypothetical_remaining_triangle_valid"
            ],
            "initial_com_margin_m": remaining_margin,
            "minimum_inward_shift_m": required_shift,
            "inward_unit_normal_xy": geometry_inward_normal,
            "suggested_margin_target_m": target_margin,
            "suggested_shift_m": shift_for_target,
            "suggested_com_projection_xy_m": suggested_projection,
            "validity_source": (
                "shared _build_steady_com_sensitivity state free_lift_0.50s; "
                "invalid when any required FR/RL/RR ground support is absent"
            ),
        },
        "steady_state_com_sensitivity": com_sensitivity,
        "snapshots": snapshots,
        "answers": {
            "why_FL_load_increases": answer_fl,
            "why_first_liftoff_wheel": answer_liftoff,
            "how_should_CoM_adjust_for_FL_lift": answer_com,
        },
        "verified_conclusions": verified,
        "still_hypotheses_or_limits": hypotheses,
        "artifacts": {
            "csv": "results/wheelleg_tracking.csv",
            "report": "results/wheelleg_support_report.json",
            "normal_forces_svg": "results/wheelleg_support_normal_forces.svg",
            "com_svg": "results/wheelleg_support_com.svg",
            "support_polygons_svg": "results/wheelleg_support_polygons.svg",
            "stability_margin_svg": "results/wheelleg_support_margin.svg",
            "synchronized_svg": "results/wheelleg_support_sync.svg",
        },
    }

def _write_support_polygon_svg(path: Path, snapshots: list[dict]) -> None:
    """绘制五个关键时刻的CoM投影、支撑点与支撑凸包世界XY俯视图。

    参数：
        path: 输出SVG路径。
        snapshots: D12分析报告中的五个快照，含凸包顶点/支撑点与CoM投影。
    """
    width, height = 1500, 640
    panel_width = 292
    left_margin = 24
    top = 96
    plot_width, plot_height = 238, 286
    all_x = []
    all_y = []
    for snapshot in snapshots:
        for vertex in snapshot["support_polygon_vertices_xy_m"]:
            all_x.append(float(vertex[0]))
            all_y.append(float(vertex[1]))
        all_x.append(float(snapshot["com_projection_xy_m"][0]))
        all_y.append(float(snapshot["com_projection_xy_m"][1]))
    x_min, x_max = min(all_x) - 0.035, max(all_x) + 0.035
    y_min, y_max = min(all_y) - 0.035, max(all_y) + 0.035
    scale = min(plot_width / (x_max - x_min), plot_height / (y_max - y_min))
    center_x = 0.5 * (x_min + x_max)
    center_y = 0.5 * (y_min + y_max)
    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width/2}" y="30" text-anchor="middle" font-family="sans-serif" '
        'font-size="22" fill="#111">D12 CoM projection and force-weighted support polygon at five key times</text>',
        f'<text x="{width/2}" y="52" text-anchor="middle" font-family="sans-serif" '
        'font-size="12" fill="#475569">World XY top view (m); blue hull = active wheel contact centers above 1 N; '
        'red dot = free-body CoM projection; S = signed minimum edge margin (inside +)</text>',
    ]
    for index, snapshot in enumerate(snapshots):
        panel_left = left_margin + index * panel_width
        center_pixel_x = panel_left + panel_width * 0.5
        center_pixel_y = top + 62 + plot_height * 0.5

        def map_x(value: float) -> float:
            """把世界x坐标映射到当前快照小图SVG像素x。

            参数：
                value: 世界系x，单位m。
            返回：
                SVG像素x。
            """
            return center_pixel_x + (value - center_x) * scale

        def map_y(value: float) -> float:
            """把世界y坐标映射到当前快照小图SVG像素y（向上为正）。

            参数：
                value: 世界系y，单位m。
            返回：
                SVG像素y。
            """
            return center_pixel_y - (value - center_y) * scale

        elements.append(
            f'<rect x="{panel_left + 8}" y="{top}" width="{panel_width - 16}" '
            f'height="480" rx="10" fill="#f8fafc" stroke="#cbd5e1"/>'
        )
        elements.append(
            f'<text x="{center_pixel_x}" y="{top + 27}" text-anchor="middle" '
            f'font-family="sans-serif" font-size="16" font-weight="bold" fill="#0f172a">'
            f't = {snapshot["actual_time_s"]:.2f} s ... {snapshot["label"]}</text>'
        )
        # 小图坐标轴框与零线，保证五个时刻使用相同世界比例尺。
        frame_left, frame_top = center_pixel_x - plot_width * 0.5, top + 62
        elements.append(
            f'<rect x="{frame_left}" y="{frame_top}" width="{plot_width}" height="{plot_height}" '
            'fill="#ffffff" stroke="#94a3b8"/>'
        )
        for value, color in ((0.0, "#cbd5e1"),):
            elements.append(
                f'<line x1="{map_x(value)}" y1="{frame_top}" x2="{map_x(value)}" '
                f'y2="{frame_top + plot_height}" stroke="{color}" stroke-dasharray="3 3"/>'
            )
            elements.append(
                f'<line x1="{frame_left}" y1="{map_y(value)}" x2="{frame_left + plot_width}" '
                f'y2="{map_y(value)}" stroke="{color}" stroke-dasharray="3 3"/>'
            )
        polygon_vertices = snapshot["support_polygon_vertices_xy_m"]
        polygon_points = " ".join(
            f'{map_x(float(vertex[0])):.2f},{map_y(float(vertex[1])):.2f}'
            for vertex in polygon_vertices
        )
        if len(polygon_vertices) >= 3:
            elements.append(
                f'<polygon points="{polygon_points}" fill="#60a5fa" fill-opacity="0.28" '
                'stroke="#2563eb" stroke-width="2.4"/>'
            )
        elif len(polygon_vertices) == 2:
            elements.append(
                f'<polyline points="{polygon_points}" fill="none" '
                'stroke="#2563eb" stroke-width="2.4" stroke-dasharray="5 4"/>'
            )
        elif len(polygon_vertices) == 1:
            elements.append(
                f'<circle cx="{map_x(float(polygon_vertices[0][0])):.2f}" '
                f'cy="{map_y(float(polygon_vertices[0][1])):.2f}" r="5" '
                'fill="none" stroke="#2563eb" stroke-width="2"/>'
            )
        for point in snapshot["support_points"]:
            px = map_x(float(point["xy_m"][0]))
            py = map_y(float(point["xy_m"][1]))
            elements.append(
                f'<circle cx="{px:.2f}" cy="{py:.2f}" r="5" fill="#16a34a" stroke="#fff" stroke-width="1"/>'
            )
            elements.append(
                f'<text x="{px + 7:.2f}" y="{py - 5:.2f}" font-family="sans-serif" '
                f'font-size="11" fill="#166534">{point["name"]}</text>'
            )
        com_x = map_x(float(snapshot["com_projection_xy_m"][0]))
        com_y = map_y(float(snapshot["com_projection_xy_m"][1]))
        elements.append(
            f'<circle cx="{com_x:.2f}" cy="{com_y:.2f}" r="7" fill="#dc2626" stroke="#fff" stroke-width="1.5"/>'
        )
        elements.append(
            f'<text x="{com_x + 9:.2f}" y="{com_y + 16:.2f}" font-family="sans-serif" '
            'font-size="11" fill="#991b1b">CoM</text>'
        )
        margin = snapshot["stability_margin_m"]
        margin_text = "invalid" if margin is None else f'{margin * 1000.0:+.2f} mm'
        support_names = ",".join(
            point["name"] for point in snapshot["support_points"]
        )
        elements.append(
            f'<text x="{center_pixel_x}" y="{top + 370}" text-anchor="middle" '
            f'font-family="monospace" font-size="12" fill="#1e293b">mask {snapshot["support_mask"]} '
            f'({support_names}) / {snapshot["support_count"]} supports'
            f'{" / DEGENERATE" if not snapshot["support_polygon_valid"] else ""}</text>'
        )
        elements.append(
            f'<text x="{center_pixel_x}" y="{top + 390}" text-anchor="middle" '
            f'font-family="monospace" font-size="12" fill="#1e293b">area {snapshot["support_area_m2"] * 10000.0:.2f} cm²</text>'
        )
        elements.append(
            f'<text x="{center_pixel_x}" y="{top + 410}" text-anchor="middle" '
            f'font-family="monospace" font-size="13" fill="#1d4ed8">S = {margin_text}</text>'
        )
        elements.append(
            f'<text x="{center_pixel_x}" y="{top + 435}" text-anchor="middle" '
            f'font-family="sans-serif" font-size="11" fill="#475569">'
            f'tilt {snapshot["base_tilt_deg"]:.2f}° / RR {snapshot["wheel_normal_force_n"][3]:.2f} N / '
            f'FL {snapshot["wheel_normal_force_n"][0]:.2f} N</text>'
        )
    elements.append(
        f'<text x="{width/2}" y="610" text-anchor="middle" font-family="sans-serif" '
        'font-size="12" fill="#64748b">Quasi-static geometric margin only; not a dynamic tipping prediction.</text>'
    )
    elements.append("</svg>")
    path.write_text("\n".join(elements) + "\n", encoding="utf-8")


def run_tracking_experiments(
    output_dir: Path | str | None = None,
) -> dict:
    """运行静态站立、固定机身抬轮、自由机身抬轮三项真实动力学实验并写产物。

    参数：
        output_dir: 可选输出目录；None 写 results/。
    返回：
        含实验指标、验收、数据来源和产物路径的总报告。
    """
    directory = Path(output_dir) if output_dir is not None else ROOT / "results"
    directory.mkdir(parents=True, exist_ok=True)
    # 每个实验使用独立子进程：单个带网格的 WheelLegModel 已占约0.9GB工作集，
    # 同进程反复加载会逼近2GB限制并导致Windows thrash。子进程隔离让每个物理
    # 实验从干净内存/干净初始条件运行，结果和单进程计算完全相同。
    rows_by_name: dict[str, list[dict]] = {}
    physics_dt = 0.0
    gravity_on = False
    gravity_magnitude = 0.0
    experiment_specs = (
        ("static_stance", STATIC_DURATION_S, False, False),
        ("fixed_lift", LIFT_DURATION_S, True, True),
        ("free_lift", LIFT_DURATION_S, True, False),
    )
    build_dir = ROOT / "build"
    build_dir.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(
        prefix="wheelleg_tracking_", dir=str(build_dir)
    ) as temp_name:
        temp_dir = Path(temp_name)
        for name, _duration_s, _lift, _fixed_base in experiment_specs:
            completed = subprocess.run(
                [sys.executable, "-m", "hal.sim.wheelleg.tracking_experiments",
                 "--worker", name, str(temp_dir)],
                cwd=str(ROOT), text=True, capture_output=True, check=False,
            )
            if completed.returncode != 0:
                raise RuntimeError(
                    f"tracking worker {name} failed ({completed.returncode}): "
                    f"{completed.stdout}\n{completed.stderr}"
                )
            rows_by_name[name] = json.loads(
                (temp_dir / f"{name}_rows.json").read_text(encoding="utf-8")
            )
            metadata = json.loads(
                (temp_dir / f"{name}_meta.json").read_text(encoding="utf-8")
            )
            if name == "static_stance":
                physics_dt = float(metadata["physics_dt_s"])
                gravity_on = bool(metadata["gravity_on"])
                gravity_magnitude = float(metadata["gravity_magnitude_mps2"])
        completed = subprocess.run(
            [sys.executable, "-m", "hal.sim.wheelleg.tracking_experiments",
             "--worker", "protection", str(temp_dir)],
            cwd=str(ROOT), text=True, capture_output=True, check=False,
        )
        if completed.returncode != 0:
            raise RuntimeError(
                f"tracking protection worker failed ({completed.returncode}): "
                f"{completed.stdout}\n{completed.stderr}"
            )
        protection_rows = json.loads(
            (temp_dir / "protection_rows.json").read_text(encoding="utf-8")
        )
    protection_experiments = {
        spec["name"]: _summarize_protection(protection_rows, spec)
        for spec in PROTECTION_SCENARIOS
    }
    protection_csv_path = directory / "wheelleg_tracking_protection.csv"
    with protection_csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(protection_rows[0].keys())
        )
        writer.writeheader()
        writer.writerows(protection_rows)
    experiments = {
        name: _summarize_experiment(
            rows, STATIC_DURATION_S if name == "static_stance" else LIFT_DURATION_S
        )
        for name, rows in rows_by_name.items()
    }
    all_rows = [
        row for name in ("static_stance", "fixed_lift", "free_lift")
        for row in rows_by_name[name]
    ]
    csv_path = directory / "wheelleg_tracking.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(all_rows[0].keys()))
        writer.writeheader()
        writer.writerows(all_rows)
    times_by_name = {
        name: [float(row["time_s"]) for row in rows]
        for name, rows in rows_by_name.items()
    }
    positions_path = directory / "wheelleg_tracking_positions.svg"
    _write_dashboard_svg(
        positions_path,
        "Wheel-leg dynamics: FL wheel center target vs FK actual (relative height)",
        [
            {
                "title": f"{name}: FL wheel center Z",
                "ylabel": "mm",
                "times": times_by_name[name],
                "series": [
                    {
                        "label": "target Z", "color": "#1d4ed8",
                        "values": [
                            (row["target_wheel_position_z_0"] -
                             rows_by_name[name][0]["target_wheel_position_z_0"]) * 1000.0
                            for row in rows_by_name[name]
                        ],
                    },
                    {
                        "label": "actual FK Z", "color": "#dc2626", "dash": "6 5",
                        "values": [
                            (row["actual_wheel_position_z_0"] -
                             rows_by_name[name][0]["actual_wheel_position_z_0"]) * 1000.0
                            for row in rows_by_name[name]
                        ],
                    },
                ],
            }
            for name in ("static_stance", "fixed_lift", "free_lift")
        ],
    )
    errors_path = directory / "wheelleg_tracking_errors.svg"
    _write_dashboard_svg(
        errors_path,
        "Wheel-leg dynamics: joint position tracking errors",
        [
            {
                "title": f"{name}: max and FL joint errors",
                "ylabel": "rad",
                "times": times_by_name[name],
                "series": [
                    {
                        "label": "max |e_q| (8 legs)", "color": "#111827",
                        "values": [row["max_position_error_rad"]
                                   for row in rows_by_name[name]],
                    },
                    {
                        "label": "FL hip e_q", "color": "#1d4ed8",
                        "values": [row["joint_position_error_0"]
                                   for row in rows_by_name[name]],
                    },
                    {
                        "label": "FL knee e_q", "color": "#dc2626", "dash": "6 5",
                        "values": [row["joint_position_error_1"]
                                   for row in rows_by_name[name]],
                    },
                ],
            }
            for name in ("static_stance", "fixed_lift", "free_lift")
        ],
    )
    torques_path = directory / "wheelleg_tracking_torques.svg"
    _write_dashboard_svg(
        torques_path,
        "Wheel-leg dynamics: FL hip/knee actuator torque",
        [
            {
                "title": f"{name}: FL leg torques",
                "ylabel": "N·m",
                "times": times_by_name[name],
                "series": [
                    {
                        "label": "FL hip torque", "color": "#1d4ed8",
                        "values": [row["joint_torque_0"]
                                   for row in rows_by_name[name]],
                    },
                    {
                        "label": "FL knee torque", "color": "#dc2626", "dash": "6 5",
                        "values": [row["joint_torque_1"]
                                   for row in rows_by_name[name]],
                    },
                ],
            }
            for name in ("static_stance", "fixed_lift", "free_lift")
        ],
    )
    attitude_path = directory / "wheelleg_tracking_base_attitude.svg"
    attitude_panels = []
    for name in ("static_stance", "fixed_lift", "free_lift"):
        attitude_panels.append({
            "title": f"{name}: body tilt (deg)",
            "ylabel": "deg",
            "times": times_by_name[name],
            "series": [{
                "label": "tilt", "color": "#7c3aed",
                "values": [math.degrees(row["base_tilt_rad"])
                           for row in rows_by_name[name]],
            }],
        })
        attitude_panels.append({
            "title": f"{name}: base height",
            "ylabel": "m",
            "times": times_by_name[name],
            "series": [{
                "label": "base z", "color": "#047857",
                "values": [row["base_height"]
                           for row in rows_by_name[name]],
            }],
        })
    _write_dashboard_svg(
        attitude_path,
        "Wheel-leg dynamics: base tilt and height (simulation truth)",
        attitude_panels,
    )
    contact_report = _build_contact_analysis(rows_by_name["free_lift"])
    contact_events = contact_report["events"]
    contact_subtitle_parts = ["Events (free lift, detected from data)"]
    if contact_events["fl_retraction_start"] is not None:
        contact_subtitle_parts.append(
            "FL retract start "
            f"{contact_events['fl_retraction_start']['time_s']:.2f}s"
        )
    else:
        contact_subtitle_parts.append("no FL retract event detected")
    if contact_events["first_liftoff"] is not None:
        contact_subtitle_parts.append(
            f"{contact_events['first_liftoff']['wheel_name']} liftoff "
            f"{contact_events['first_liftoff']['time_s']:.2f}s"
        )
    else:
        contact_subtitle_parts.append("no wheel liftoff detected")
    contact_subtitle_parts.append(
        f"max tilt {contact_events['max_body_tilt']['tilt_deg']:.2f}deg @ "
        f"{contact_events['max_body_tilt']['time_s']:.2f}s"
    )
    if contact_events["first_recontact"] is not None:
        contact_subtitle_parts.append(
            f"{contact_events['first_recontact']['wheel_name']} recontact "
            f"{contact_events['first_recontact']['time_s']:.2f}s"
        )
    elif contact_events["first_liftoff"] is not None:
        contact_subtitle_parts.append(
            f"no {contact_events['first_liftoff']['wheel_name']} recontact detected"
        )
    contact_subtitle = " | ".join(contact_subtitle_parts)
    contact_phase_bands = [
        {
            "label": band["name"],
            "start": band["nominal_start_s"],
            "end": band["nominal_end_s"],
        }
        for band in contact_report["phase_bands"]
    ]
    contact_rows = rows_by_name["free_lift"]
    contact_times = times_by_name["free_lift"]
    contact_panels = [
        {
            "title": "A: FL target vs actual body-frame wheel-center height",
            "ylabel": "mm",
            "times": contact_times,
            "series": [
                {
                    "label": "FL target z (base frame)",
                    "color": "#1d4ed8",
                    "values": [
                        float(row["target_wheel_position_z_0"]) * 1000.0
                        for row in contact_rows
                    ],
                },
                {
                    "label": "FL actual FK z (base frame)",
                    "color": "#dc2626",
                    "dash": "6 5",
                    "values": [
                        float(row["actual_wheel_position_z_0"]) * 1000.0
                        for row in contact_rows
                    ],
                },
            ],
        },
        {
            "title": "B: four-wheel world ground clearance (cylinder lowest point)",
            "ylabel": "gap (mm)",
            "times": contact_times,
            "series": [
                {
                    "label": label,
                    "color": color,
                    "dash": dash,
                    "values": [
                        float(row[f"wheel_ground_gap_mm_{wheel}"])
                        for row in contact_rows
                    ],
                }
                for wheel, (label, color, dash) in enumerate((
                    ("FL", "#1d4ed8", None),
                    ("FR", "#dc2626", "6 4"),
                    ("RL", "#047857", "2 3"),
                    ("RR", "#d97706", None),
                ))
            ],
            "hlines": [{
                "value": 0.0, "label": "ground z", "color": "#64748b",
            }],
        },
        {
            "title": "C: four-wheel independent contact flags (FL/FR/RL/RR lanes 3/2/1/0)",
            "ylabel": "lane + 0.8*contact",
            "times": contact_times,
            "series": [
                {
                    "label": label,
                    "color": color,
                    "dash": dash,
                    "step": True,
                    "values": [
                        3.0 - wheel + 0.8 * int(row[f"wheel_contact_{wheel}"])
                        for row in contact_rows
                    ],
                }
                for wheel, (label, color, dash) in enumerate((
                    ("FL", "#1d4ed8", None),
                    ("FR", "#dc2626", "6 4"),
                    ("RL", "#047857", "2 3"),
                    ("RR", "#d97706", None),
                ))
            ],
        },
        {
            "title": "D: base attitude roll and pitch (simulation truth)",
            "ylabel": "deg",
            "times": contact_times,
            "series": [
                {
                    "label": "roll",
                    "color": "#7c3aed",
                    "values": [math.degrees(row["roll"]) for row in contact_rows],
                },
                {
                    "label": "pitch",
                    "color": "#059669",
                    "dash": "6 5",
                    "values": [math.degrees(row["pitch"]) for row in contact_rows],
                },
            ],
        },
    ]
    _write_dashboard_svg(
        directory / "wheelleg_contact_analysis.svg",
        "D11 wheel-leg contact observation and free-body lift failure analysis",
        contact_panels,
        subtitle=contact_subtitle,
        phase_bands=contact_phase_bands,
    )
    contact_report_path = directory / "wheelleg_contact_report.json"
    contact_report_path.write_text(
        json.dumps(contact_report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    # D12：五项图复用的法向力/CoM/支撑指标。图1、2、4并列三项实验；
    # 图3在图5的自由机身失败过程上做接触力→CoM→支撑多时刻对照。
    support_analysis = _build_support_analysis(
        experiments, rows_by_name, gravity_magnitude, contact_report
    )
    support_report_path = directory / "wheelleg_support_report.json"
    support_report_path.write_text(
        json.dumps(
            support_analysis, ensure_ascii=False, indent=2, allow_nan=False
        ) + "\n",
        encoding="utf-8",
    )
    wheel_style = (
        ("FL", "#1d4ed8", None),
        ("FR", "#dc2626", "6 4"),
        ("RL", "#047857", "2 3"),
        ("RR", "#d97706", None),
    )
    _write_dashboard_svg(
        directory / "wheelleg_support_normal_forces.svg",
        "D12 four-wheel ground normal force vs time",
        [
            {
                "title": f"{name}: wheel-ground normal force",
                "ylabel": "N",
                "times": times_by_name[name],
                "series": [
                    {
                        "label": label, "color": color, "dash": dash,
                        "values": [
                            float(row[f"wheel_normal_force_n_{wheel}"])
                            for row in rows_by_name[name]
                        ],
                    }
                    for wheel, (label, color, dash) in enumerate(wheel_style)
                ],
            }
            for name in ("static_stance", "fixed_lift", "free_lift")
        ],
    )
    _write_dashboard_svg(
        directory / "wheelleg_support_com.svg",
        "D12 whole-body center of mass XYZ vs time (path A: robot body_mass*xipos)",
        [
            {
                "title": f"{name}: CoM world coordinates",
                "ylabel": "mm",
                "times": times_by_name[name],
                "series": [
                    {
                        "label": f"CoM {axis.upper()}", "color": color,
                        "dash": dash,
                        "values": [
                            float(row[f"com_world_{axis}_m"]) * 1000.0
                            for row in rows_by_name[name]
                        ],
                    }
                    for axis, color, dash in (
                        ("x", "#1d4ed8", None),
                        ("y", "#dc2626", "6 4"),
                        ("z", "#047857", "2 3"),
                    )
                ],
            }
            for name in ("static_stance", "fixed_lift", "free_lift")
        ],
    )
    _write_support_polygon_svg(
        directory / "wheelleg_support_polygons.svg",
        support_analysis["snapshots"],
    )
    _write_dashboard_svg(
        directory / "wheelleg_support_margin.svg",
        "D12 signed static stability margin vs time (inward positive, quasi-static geometry only)",
        [
            {
                "title": f"{name}: CoM projection to support-boundary margin",
                "ylabel": "S (mm)",
                "times": times_by_name[name],
                "series": [{
                    "label": "signed min margin", "color": "#7c3aed",
                    "values": [
                        _optional_margin_mm(row["stability_margin_m"])
                        for row in rows_by_name[name]
                    ],
                }],
                "hlines": [{
                    "value": 0.0, "label": "support boundary", "color": "#64748b",
                }],
            }
            for name in ("static_stance", "fixed_lift", "free_lift")
        ],
    )
    support_sync_panels = [
        {
            "title": "A: base attitude (roll, pitch, total tilt)",
            "ylabel": "deg",
            "times": contact_times,
            "series": [
                {
                    "label": "tilt", "color": "#111827",
                    "values": [math.degrees(row["base_tilt_rad"]) for row in contact_rows],
                },
                {
                    "label": "roll", "color": "#7c3aed",
                    "values": [math.degrees(row["roll"]) for row in contact_rows],
                },
                {
                    "label": "pitch", "color": "#059669", "dash": "6 5",
                    "values": [math.degrees(row["pitch"]) for row in contact_rows],
                },
            ],
        },
        {
            "title": "B: four-wheel ground normal force",
            "ylabel": "N",
            "times": contact_times,
            "series": [
                {
                    "label": label, "color": color, "dash": dash,
                    "values": [
                        float(row[f"wheel_normal_force_n_{wheel}"])
                        for row in contact_rows
                    ],
                }
                for wheel, (label, color, dash) in enumerate(wheel_style)
            ],
        },
        {
            "title": "C: four-wheel independent contact flags (FL/FR/RL/RR lanes 3/2/1/0)",
            "ylabel": "lane + 0.8*contact",
            "times": contact_times,
            "series": [
                {
                    "label": label, "color": color, "dash": dash,
                    "step": True,
                    "values": [
                        3.0 - wheel + 0.8 * int(row[f"wheel_contact_{wheel}"])
                        for row in contact_rows
                    ],
                }
                for wheel, (label, color, dash) in enumerate(wheel_style)
            ],
        },
        {
            "title": "D: signed support stability margin (quasi-static geometry)",
            "ylabel": "S (mm)",
            "times": contact_times,
            "series": [{
                "label": "signed margin", "color": "#7c3aed",
                "values": [
                    _optional_margin_mm(row["stability_margin_m"])
                    for row in contact_rows
                ],
            }],
            "hlines": [{
                "value": 0.0, "label": "boundary", "color": "#64748b",
            }],
        },
    ]
    detected_events = support_analysis["event_detection"]
    support_subtitle_parts = []
    if detected_events["fl_retraction_start"] is not None:
        support_subtitle_parts.append(
            "FL retraction start "
            f"{detected_events['fl_retraction_start']['time_s']:.2f}s"
        )
    else:
        support_subtitle_parts.append("no FL retraction event detected")
    if detected_events["first_liftoff"] is not None:
        support_subtitle_parts.append(
            f"{detected_events['first_liftoff']['wheel_name']} first liftoff "
            f"{detected_events['first_liftoff']['time_s']:.2f}s"
        )
    else:
        support_subtitle_parts.append("no wheel liftoff detected")
    support_subtitle_parts.append(
        f"max tilt {detected_events['max_body_tilt']['tilt_deg']:.2f}deg @ "
        f"{detected_events['max_body_tilt']['time_s']:.2f}s"
    )
    if detected_events["first_recontact"] is not None:
        support_subtitle_parts.append(
            f"{detected_events['first_recontact']['wheel_name']} recontact "
            f"{detected_events['first_recontact']['time_s']:.2f}s"
        )
    elif detected_events["first_liftoff"] is not None:
        support_subtitle_parts.append(
            f"no {detected_events['first_liftoff']['wheel_name']} recontact detected"
        )
    support_subtitle = "Data-detected events: " + " | ".join(support_subtitle_parts)
    _write_dashboard_svg(
        directory / "wheelleg_support_sync.svg",
        "D12 free-body synchronization: attitude, ground normal forces and contact flags",
        support_sync_panels,
        subtitle=support_subtitle,
        phase_bands=contact_phase_bands,
    )
    support_svg_names = (
        "wheelleg_support_normal_forces.svg",
        "wheelleg_support_com.svg",
        "wheelleg_support_polygons.svg",
        "wheelleg_support_margin.svg",
        "wheelleg_support_sync.svg",
    )
    support_svg_artifacts = {
        "normal_forces_svg": "results/wheelleg_support_normal_forces.svg",
        "com_svg": "results/wheelleg_support_com.svg",
        "support_polygons_svg": "results/wheelleg_support_polygons.svg",
        "stability_margin_svg": "results/wheelleg_support_margin.svg",
        "synchronized_svg": "results/wheelleg_support_sync.svg",
    }
    support_svg_all_written = all(
        (directory / svg_name).is_file() for svg_name in support_svg_names
    )
    total_position_violations = sum(
        item["joint_command_position_violations"] for item in experiments.values()
    )
    total_speed_violations = sum(
        item["joint_command_velocity_violations"] for item in experiments.values()
    )
    total_nonfinite = sum(item["nonfinite_outputs"] for item in experiments.values())
    model_metadata = {
        "profile": "12dof",
        "physics_dt_s": physics_dt,
        "control_period_s": TRACKING_PERIOD_S,
        "physics_steps_per_control": int(round(TRACKING_PERIOD_S / physics_dt)),
        "leg_actuator_mode": "position",
        "wheel_actuator_mode": "velocity",
        "leg_kp": LEG_POSITION_KP,
        "leg_kd": LEG_POSITION_KD,
        "wheel_kd": WHEEL_VELOCITY_KD,
        "max_torque_nm": EFFORT_LIMIT_NM,
        "max_joint_speed_rad_s": JOINT_VELOCITY_LIMIT_RAD_S,
        "gravity_on": gravity_on,
        "gravity_magnitude_mps2": gravity_magnitude,
        "robot_mass_kg": support_analysis["robot_mass_kg"],
        "ground_contact_on": True,
        "fixed_base_mechanism": (
            "temporary strong MuJoCo equality weld world->base_link at "
            "relpose z=0.42, solref='0.002 1', solimp='0.99 0.9999 0.0001'"
        ),
    }
    data_provenance = {
        "future_hardware_controller_observable_or_encoder_derived": [
            "time_s", "target_joint_position", "actual_joint_position",
            "joint_position_error", "joint_velocity", "target_joint_velocity",
            "wheel_velocity", "target_wheel_velocity", "target_wheel_position",
            "actual_wheel_position", "wheel_center_error_mm",
            "wheel_center_body_m", "wheel_center_world_m", "wheel_ground_gap_m",
            "robot_mass_kg", "com_body_m", "com_world_m",
            "com_projection_xy_m",
            "fl_constrained_wheel_error_mm", "tracking_status",
        ],
        "future_hardware_can_estimate_from_motor_current_or_torque_sensor": [
            "joint_torque", "wheel_torque", "torque_saturation",
            "motor_saturated_mask", "wheel_normal_force_n",
            "wheel_vertical_support_force_n", "wheel_ground_support_force_n",
            "total_normal_force_n", "total_vertical_support_force_n",
            "total_ground_support_force_n",
        ],
        "simulation_truth_only_not_directly_measurable": [
            "base_height", "roll", "pitch", "base_tilt_rad", "wheel_contact_mask",
            "wheel_contact_i", "wheel_geom_center_world_m",
            "wheel_geom_ground_gap_m", "wheel_model_residual_mm_i",
            "com_subtree_world_m", "com_path_residual_m",
        ],
        "future_hardware_contact_or_tactile_sensor_or_sim_truth": [
            "wheel_contact_count", "wheel_contact_center_world_m",
        ],
        "reusable_geometry_algorithm_from_force_and_com_estimates": [
            "wheel_support_mask", "support_mask", "wheel_support_contact_center_world_m",
            "wheel_ground_support_force_n",
            "support_count", "support_area_m2", "support_valid",
            "support_degenerate", "support_polygon_vertex_count",
            "stability_margin_m", "support_force_threshold_n",
        ],
        "notes": (
            "actual_joint_position/velocity are simulated encoder equivalents; "
            "wheel_center_body_m is FK from actual joint angles with the 40.7mm "
            "collision-cylinder center offsets; wheel_center_world_m transforms it with base pose; "
            "wheel_geom_center_world_m from MuJoCo geom_xpos is an independent truth path; "
            "ground gap uses actual cylinder axis/half-length; contact flag is independent sim truth; "
            "joint_torque here is MuJoCo actuator_force; base attitude/contact are sim truth; "
            "wheel_normal_force_n here is MuJoCo mj_contactForce truth proxy (future hardware may estimate from current/tactile sensors), "
            "not an existing direct measurement; wheel_vertical_support_force_n is the world +z component of contact force ON the robot, upward positive, and may include tangential friction; "
            "wheel_ground_support_force_n only sums max(0, vertical component) of contacts whose normal on the robot is upward; "
            "wheel_support_mask is selected from wheel_ground_support_force_n, so opposing wall friction can reduce total vertical force without hiding a real ground support contact; "
            "com_world_m is body_mass*xipos pathA, com_subtree_world_m is MuJoCo subtree_com pathB truth; "
            "support polygon/stability margin are reusable C++ geometry from estimated force/CoM inputs, not MuJoCo-dependent controller code."
        ),
    }
    acceptance = {
        "joint_command_position_violations": total_position_violations,
        "joint_command_velocity_violations": total_speed_violations,
        "nonfinite_outputs": total_nonfinite,
        "control_period_s": TRACKING_PERIOD_S,
        "core_dynamic_allocation": 0,
        "static_stance_completed": experiments["static_stance"]["outcome"] == "completed",
        "fixed_body_lift_completed": experiments["fixed_lift"]["outcome"] == "completed",
        "free_body_lift_completed_or_failure_captured": (
            experiments["free_lift"]["outcome"] == "completed" or
            experiments["free_lift"]["failure_reason"] is not None
        ),
        "protection_regression_passed": all(
            item["passed"] for item in protection_experiments.values()
        ),
        "steady_state_hold_lifted_sample_counts": {
            "fixed_lift": experiments["fixed_lift"]["steady_state_sample_count"],
            "free_lift": experiments["free_lift"]["steady_state_sample_count"],
        },
        "steady_state_hold_lifted_exactly_25": (
            experiments["fixed_lift"]["steady_state_sample_count"] == 25 and
            experiments["free_lift"]["steady_state_sample_count"] == 25
        ),
        "wheel_world_coordinates_all_finite": all(
            item["wheel_world_coordinates_finite"]
            for item in experiments.values()
        ),
        "wheel_contact_flags_consistent_with_mask": all(
            item["wheel_contact_flags_match_mask"]
            for item in experiments.values()
        ),
        "fk_geom_wheel_center_max_residual_mm": max(
            item["max_wheel_model_residual_mm"]
            for item in experiments.values()
        ),
        "wheel_ground_gap_range_mm": [
            min(item["min_wheel_ground_gap_mm"] for item in experiments.values()),
            max(item["max_wheel_ground_gap_mm"] for item in experiments.values()),
        ],
        "contact_analysis_events_complete": all(
            key in contact_report["events"] for key in (
                "fl_retraction_start", "rr_first_liftoff",
                "max_body_tilt", "rr_recontact",
            )
        ),
        "robot_mass_kg": support_analysis["robot_mass_kg"],
        "gravity_magnitude_mps2": gravity_magnitude,
        "static_free_steady_mean_total_normal_force_n": support_analysis[
            "static_free_balance"
        ]["mean_total_normal_force_n"],
        "static_free_steady_mean_total_vertical_support_force_n": support_analysis[
            "static_free_balance"
        ]["mean_total_vertical_support_force_n"],
        "static_free_steady_mean_total_ground_support_force_n": support_analysis[
            "static_free_balance"
        ]["mean_total_ground_support_force_n"],
        "static_free_gravity_force_n": support_analysis[
            "static_free_balance"
        ]["weight_n"],
        "static_free_normal_force_relative_error": support_analysis[
            "static_free_balance"
        ]["normal_force_relative_error"],
        "static_free_vertical_support_relative_error": support_analysis[
            "static_free_balance"
        ]["vertical_support_relative_error"],
        "static_free_ground_support_relative_error": support_analysis[
            "static_free_balance"
        ]["relative_error"],
        "static_free_vertical_support_balance_within_1_percent": (
            support_analysis["static_free_balance"][
                "vertical_support_relative_error"
            ] is not None and
            support_analysis["static_free_balance"][
                "vertical_support_relative_error"
            ] < 0.01
        ),
        "static_free_ground_support_balance_within_1_percent": support_analysis[
            "static_free_balance"
        ]["within_1_percent"],
        "com_path_max_residual_m": support_analysis[
            "com_validation"
        ]["max_path_residual_m"],
        "com_path_residual_all_below_1e-8_m": support_analysis[
            "com_validation"
        ]["passed"],
        "d12_com_max_control_step_m": {
            name: experiments[name]["max_com_step_m"]
            for name in ("static_stance", "fixed_lift", "free_lift")
        },
        "d12_com_trajectory_continuous_all": all(
            experiments[name]["com_trajectory_continuous"]
            for name in ("static_stance", "fixed_lift", "free_lift")
        ),
        "d12_support_valid_samples": {
            name: experiments[name]["support_valid_samples"]
            for name in ("static_stance", "fixed_lift", "free_lift")
        },
        "d12_support_degenerate_samples": {
            name: experiments[name]["support_degenerate_samples"]
            for name in ("static_stance", "fixed_lift", "free_lift")
        },
        "d12_support_geometry_all_main_samples_valid": all(
            experiments[name]["support_degenerate_samples"] == 0
            for name in ("static_stance", "fixed_lift", "free_lift")
        ),
        "d12_five_svg_generated": support_svg_all_written,
        "history_regression": (
            "external: run_wheelleg_simulation_tests.ps1 -Headless / make check"
        ),
    }
    report = {
        "schema": 1,
        "experiments": experiments,
        "experiment_order": ["static_stance", "fixed_lift", "free_lift"],
        "protection_experiments": protection_experiments,
        "protection_order": [spec["name"] for spec in PROTECTION_SCENARIOS],
        "contact_analysis": contact_report,
        "support_analysis": support_analysis,
        "model": model_metadata,
        "acceptance": acceptance,
        "data_provenance": data_provenance,
        "field_catalog": {
            "time_s": "s", "target_joint_position_i": "rad (i=0..7)",
            "actual_joint_position_i": "rad (i=0..7)",
            "joint_position_error_i": "rad (i=0..7)",
            "joint_velocity_i": "rad/s actual leg (i=0..7)",
            "target_joint_velocity_i": "rad/s reference leg (i=0..7)",
            "joint_torque_i": "N·m simulated actuator force (i=0..7)",
            "wheel_velocity_i": "rad/s actual (i=0..3)",
            "target_wheel_velocity_i": "rad/s target (i=0..3)",
            "target_wheel_position_{x,y,z}_i": "m base_link-relative i=0..3",
            "actual_wheel_position_{x,y,z}_i": "m FK(base_link) i=0..3",
            "base_height": "m sim truth base_link z",
            "roll": "rad sim truth", "pitch": "rad sim truth",
            "base_tilt_rad": "rad sim truth z-axis tilt",
            "wheel_contact_mask": "bit0..3 FL/FR/RL/RR sim truth",
            "wheel_world_{x,y,z}_m_i": "m pathA FK+base pose world wheel-cylinder center i=0..3",
            "wheel_geom_world_{x,y,z}_m_i": "m pathB MuJoCo geom_xpos truth center i=0..3",
            "wheel_ground_gap_mm_i": "mm pathA center with actual cylinder orientation lowest z-ground",
            "wheel_geom_ground_gap_mm_i": "mm pathB MuJoCo geometry truth ground gap",
            "wheel_model_residual_mm_i": "mm ||pathA-pathB|| center residual",
            "wheel_contact_i": "0/1 independent contact flag bit i; equals wheel_contact_mask",
            "wheel_normal_force_n_i": "N MuJoCo mj_contactForce normal magnitude sum over wheel-cylinder/external-environment contacts; direction-agnostic i=0..3",
            "wheel_vertical_support_force_n_i": "N world +z component of contact force acting ON robot from wheel-environment contacts; upward positive, includes tangential friction i=0..3",
            "wheel_ground_support_force_n_i": "N sum of max(0, world +z component) only for upward-normal ground contacts i=0..3; excludes wall friction from support eligibility",
            "total_vertical_support_force_n": "N sign-aware sum of four wheel vertical support force components",
            "total_ground_support_force_n": "N sum of four upward-normal ground support force components",
            "wheel_support_mask": "bit0..3 ground support eligibility from wheel_ground_support_force_n>=threshold with an upward-normal contact; total all-environment vertical force is not used",
            "wheel_support_contact_center_world_{x,y,z}_m_i": "m upward-facing contact points weighted by positive vertical support component i=0..3",
            "wheel_contact_count_i": "per-wheel wheel-cylinder/external-ground active contact point count i=0..3",
            "total_normal_force_n": "N sum of four wheel normal forces",
            "wheel_contact_center_world_{x,y,z}_m_i": "m normal-force-weighted wheel-ground contact center i=0..3",
            "robot_mass_kg": "kg sum of robot-owned body masses, excludes floor/external fixtures",
            "com_world_{x,y,z}_m": "m pathA robot body_mass*xipos weighted CoM world",
            "com_subtree_world_{x,y,z}_m": "m pathB MuJoCo root subtree_com truth",
            "com_body_{x,y,z}_m": "m pathA CoM in base_link frame",
            "com_projection_{x,y}_m": "m pathA CoM projection onto horizontal world XY ground",
            "com_path_residual_m": "m ||pathA CoM-pathB subtree_com||",
            "support_mask": "alias of wheel_support_mask used for ground support polygon",
            "support_count": "unique active wheel support points (0..4)",
            "support_area_m2": "m2 CCW convex hull area; 0 for degenerate support",
            "support_valid": "0/1 valid non-degenerate area polygon and finite CoM projection",
            "support_degenerate": "0/1 input/area degenerate (no fake stability margin)",
            "support_polygon_vertex_count": "CCW hull vertex count",
            "stability_margin_m": "m signed min CoM projection distance to CCW hull edges, inward positive; empty CSV cell if invalid",
            "support_force_threshold_n": "N vertical-support-force threshold used to select ground support wheels (D12 default 1.0N)",
            "torque_saturation": "0/1 sim truth actuator limit proxy",
        },
        "artifacts": {
            "csv": "results/wheelleg_tracking.csv",
            "report": "results/wheelleg_tracking_report.json",
            "positions_svg": "results/wheelleg_tracking_positions.svg",
            "errors_svg": "results/wheelleg_tracking_errors.svg",
            "torques_svg": "results/wheelleg_tracking_torques.svg",
            "base_attitude_svg": "results/wheelleg_tracking_base_attitude.svg",
            "protection_csv": "results/wheelleg_tracking_protection.csv",
            "contact_analysis_svg": "results/wheelleg_contact_analysis.svg",
            "contact_report": "results/wheelleg_contact_report.json",
            "support_report": "results/wheelleg_support_report.json",
            "support_normal_forces_svg": "results/wheelleg_support_normal_forces.svg",
            "support_com_svg": "results/wheelleg_support_com.svg",
            "support_polygons_svg": "results/wheelleg_support_polygons.svg",
            "support_stability_margin_svg": "results/wheelleg_support_margin.svg",
            "support_synchronized_svg": "results/wheelleg_support_sync.svg",
        },
        "passed": bool(
            total_position_violations == 0 and total_speed_violations == 0 and
            total_nonfinite == 0 and
            acceptance["static_stance_completed"] and
            acceptance["fixed_body_lift_completed"] and
            acceptance["free_body_lift_completed_or_failure_captured"] and
            acceptance["protection_regression_passed"] and
            acceptance["steady_state_hold_lifted_exactly_25"] and
            acceptance["wheel_world_coordinates_all_finite"] and
            acceptance["wheel_contact_flags_consistent_with_mask"] and
            acceptance["contact_analysis_events_complete"] and
            acceptance["static_free_ground_support_balance_within_1_percent"] and
            acceptance["com_path_residual_all_below_1e-8_m"] and
            acceptance["d12_support_geometry_all_main_samples_valid"] and
            acceptance["d12_five_svg_generated"] and
            acceptance["d12_com_trajectory_continuous_all"]
        ),
    }
    report_path = directory / "wheelleg_tracking_report.json"
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    return report


def main() -> int:
    """运行三项真实动力学实验并打印报告。

    返回：
        通过返回0，否则返回1。
    """
    if len(sys.argv) >= 4 and sys.argv[1] == "--worker":
        name = sys.argv[2]
        directory = Path(sys.argv[3])
        if name == "contact_probe":
            probe = run_observation_sync_probe()
            (directory / "contact_probe.json").write_text(
                json.dumps(probe, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            return 0
        if name == "abduction_probe":
            probe = run_16dof_observation_probe()
            (directory / "abduction_probe.json").write_text(
                json.dumps(probe, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            return 0
        if name == "protection":
            model = WheelLegModel()
            selected_names = tuple(sys.argv[4:]) or None
            rows = _run_protection_scenarios(model, selected_names)
            (directory / "protection_rows.json").write_text(
                json.dumps(rows, ensure_ascii=False) + "\n", encoding="utf-8"
            )
            return 0
        specs = {
            "static_stance": (STATIC_DURATION_S, False, False),
            "fixed_lift": (LIFT_DURATION_S, True, True),
            "free_lift": (LIFT_DURATION_S, True, False),
        }
        if name not in specs:
            raise ValueError(f"unknown tracking worker experiment: {name}")
        duration_s, lift, fixed_base = specs[name]
        model = _make_fixed_base_model() if fixed_base else WheelLegModel()
        metadata = {
            "physics_dt_s": float(model.physics_dt),
            "gravity_on": bool(np.linalg.norm(model.model.opt.gravity) > 0.0),
            "gravity_vector_mps2": [
                float(value) for value in model.model.opt.gravity
            ],
            "gravity_magnitude_mps2": float(np.linalg.norm(model.model.opt.gravity)),
        }
        rows = _run_experiment(name, duration_s, lift, fixed_base, model)
        (directory / f"{name}_rows.json").write_text(
            json.dumps(rows, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        (directory / f"{name}_meta.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        return 0
    report = run_tracking_experiments()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
