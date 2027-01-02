"""D15 五组自由机身高度实验与 P01–P05 故障回归。

运行链路全部通过新增 C ABI：Python 只负责 MuJoCo 步进、观测整理、动作写回、
逐帧 CSV/JSON/SVG 记录与统计，不实现第二套 IK、轨迹或高度控制器。
正式实验每组 401 行，H01–H05 合计 2005 行。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
import time
import uuid
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from .body_height import (
    BODY_HEIGHT_STATUS_NAMES,
    BodyHeightAdapter,
    Config,
    default_config,
)
from .constants import (
    ACTIVE_16DOF_REFERENCE_INDICES,
    CONTROL_PERIOD_S,
    DEFAULT_LEG_POSITION_RAD,
    EFFORT_LIMIT_NM,
    LEG_POSITION_KD,
    LEG_POSITION_KP,
    WHEEL_VELOCITY_KD,
)
from .model import SUPPORT_FORCE_THRESHOLD_N, WheelLegModel
from .support_geometry import SupportGeometryAdapter

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_OUTPUT = ROOT / "results" / "wheelleg_body_height"
TRIALS = (("H01", 0.0), ("H02", 0.010), ("H03", -0.010), ("H04", 0.020), ("H05", -0.020))
EXPECTED_TRIAL_IDS = tuple(name for name, _ in TRIALS)
EXPECTED_PROTECTION_IDS = ("P01", "P02", "P03", "P04", "P05")
LEG_NAMES = ("FL", "FR", "RL", "RR")
REFERENCE_TARGET_TOLERANCE_M = 1e-9
CURRENT_EXPERIMENT_RUN_ID: str | None = None
PHYSICS_STEPS_PER_CONTROL = 10
SETTLE_FRAMES = 150
HOLD_START_FRAME = 225
FINAL_START_FRAME = 376
END_FRAME = 400
WINDOWS = {
    "settle": [0, 149],
    "rise": [150, 199],
    "hold": [200, 249],
    "return": [250, 299],
    "recovery": [300, 400],
    "baseline_height": [125, 149],
    "steady_error": [225, 249],
    "final_return": [376, 400],
    "action_error": [[150, 199], [250, 299]],
}
THRESHOLDS = {
    "steady_abs_mean_error_mm": {
        "H01": 1.0, "H02": 2.5, "H03": 2.5, "H04": 4.0, "H05": 4.0,
    },
    "final_return_abs_mm": 1.0,
    "peak_tilt_deg": 1.0,
    "static_margin_m": 0.0,
    "fk_xz_error_m": 1e-4,
    "support_force_n": SUPPORT_FORCE_THRESHOLD_N,
    "steady_reference_target_m": REFERENCE_TARGET_TOLERANCE_M,
}
UNITS = {
    "height": "m",
    "error": "m",
    "summary_height": "mm",
    "tilt": "rad",
    "summary_tilt": "deg",
    "joint_position": "rad",
    "joint_velocity": "rad/s",
    "joint_torque": "N*m",
    "wheel_speed": "rad/s",
    "support_force": "N",
    "static_margin": "m",
    "summary_static_margin": "mm",
    "fk_xz_error": "m",
    "time": "s",
}


def _phase_name(k: int) -> str:
    if k < 150:
        return "settle"
    if k < 200:
        return "rise"
    if k < 250:
        return "hold"
    if k < 300:
        return "return"
    return "recovery"


def _new_experiment_run_id() -> str:
    """生成一次实验/回归运行的唯一标识，用于拒绝旧结果混用。"""
    return uuid.uuid4().hex


def _set_experiment_run_id(run_id: str | None) -> str:
    global CURRENT_EXPERIMENT_RUN_ID
    if run_id is None or str(run_id).strip() == "":
        run_id = _new_experiment_run_id()
    CURRENT_EXPERIMENT_RUN_ID = str(run_id).strip()
    return CURRENT_EXPERIMENT_RUN_ID


def _ensure_experiment_run_id() -> str:
    if CURRENT_EXPERIMENT_RUN_ID is None:
        return _set_experiment_run_id(None)
    return CURRENT_EXPERIMENT_RUN_ID


def _leg_names_from_mask(mask) -> list[str]:
    """把 failed_leg_mask 的 bit0..3 映射为真实 FL/FR/RL/RR 列表。"""
    try:
        value = int(mask)
    except (TypeError, ValueError):
        return []
    return [LEG_NAMES[leg] for leg in range(4) if value & (1 << leg)]


def _finite(value) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _mean(values) -> float:
    data = [float(value) for value in values]
    return float(np.mean(data)) if data else float("nan")


def _rmse(values) -> float:
    data = np.asarray([float(value) for value in values], dtype=np.float64)
    return float(np.sqrt(np.mean(data * data))) if data.size else float("nan")


def _as_float_or_none(row: dict, key: str):
    value = row.get(key)
    if value is None or value == "":
        return None
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def _set_if_finite(target: dict, key: str, value, digits: int | None = None) -> None:
    number = float(value)
    if digits is None:
        target[key] = number
    else:
        target[key] = round(number, digits)


def quaternion_to_rotation(quaternion) -> np.ndarray:
    """wxyz → 世界系旋转矩阵（与 StateEstimator 同一约定）。"""
    q = np.asarray(quaternion, dtype=np.float64)
    norm = float(np.linalg.norm(q))
    if norm < 1e-12:
        raise ValueError("zero quaternion")
    w, x, y, z = q / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def apply_action_to_model(model: WheelLegModel, output: dict) -> None:
    """把已确认写出的 C ABI 动作写回 MuJoCo；仅 position 腿与 velocity 轮生效。"""
    if not output["action_written"]:
        return
    action = output["action"]
    if int(action["joint_count"]) != 12:
        raise ValueError(f"unexpected action joint_count={action['joint_count']}")
    leg_targets = np.asarray(DEFAULT_LEG_POSITION_RAD, dtype=np.float64).copy()
    for active_index, reference_index in enumerate(
        ACTIVE_16DOF_REFERENCE_INDICES[:8]
    ):
        leg_targets[reference_index] = float(action["position_rad"][active_index])
    wheel_velocities = np.asarray(
        action["velocity_rad_s"][8:12], dtype=np.float64
    )
    model.set_action(leg_targets, wheel_velocities)


class _SupportEvaluator:
    def __init__(self) -> None:
        self.adapter = SupportGeometryAdapter()

    def evaluate(self, observation) -> dict:
        mask = int(getattr(observation, "wheel_support_mask", 0))
        result = {
            "support_mask": mask,
            "support_polygon_valid": 0,
            "support_area_m2": 0.0,
            "static_margin_m": None,
            "com_projection_x_m": None,
            "com_projection_y_m": None,
        }
        com = getattr(observation, "com_projection_xy_m", None)
        if com is not None:
            com_array = np.asarray(com, dtype=np.float64).reshape(-1)
            if com_array.shape == (2,) and np.isfinite(com_array).all():
                result["com_projection_x_m"] = float(com_array[0])
                result["com_projection_y_m"] = float(com_array[1])
        centers = getattr(observation, "wheel_support_contact_center_world_m", None)
        indices = [index for index in range(4) if mask & (1 << index)]
        if centers is None or not indices:
            return result
        centers_array = np.asarray(centers, dtype=np.float64)
        if centers_array.shape != (4, 3) or not np.isfinite(centers_array).all():
            return result
        polygon = self.adapter.compute_polygon(
            centers_array[indices, :2], mask
        )
        result["support_polygon_valid"] = 1 if polygon["valid"] else 0
        result["support_area_m2"] = float(polygon["area_m2"])
        if (
            polygon["valid"]
            and result["com_projection_x_m"] is not None
            and result["com_projection_y_m"] is not None
        ):
            stability = self.adapter.compute_static_stability_margin(
                polygon,
                np.array(
                    [result["com_projection_x_m"], result["com_projection_y_m"]],
                    dtype=np.float64,
                ),
            )
            margin = stability["stability_margin_m"]
            if margin is not None and math.isfinite(float(margin)):
                result["static_margin_m"] = float(margin)
        return result


def make_row(
    run_id: str,
    k: int,
    observation,
    output: dict,
    support: _SupportEvaluator,
    *,
    support_result: dict,
    command_sequence: int,
    previous_command_sequence: int,
    observation_sequence: int,
    observation_valid: bool = True,
    phase: str | None = None,
    time_s: float | None = None,
) -> dict:
    """构造一个与任务书最小字段对齐的逐帧行；所有数组顺序写进列名。"""
    now = k * CONTROL_PERIOD_S if time_s is None else float(time_s)
    base = np.asarray(observation.base_position_m, dtype=np.float64)
    base_quaternion = np.asarray(observation.base_quaternion_wxyz, dtype=np.float64)
    rotation = quaternion_to_rotation(base_quaternion)
    torques = np.asarray(observation.joint_torques_nm, dtype=np.float64)
    row = {
        "run_id": run_id,
        "experiment_run_id": _ensure_experiment_run_id(),
        "k": int(k),
        "time_s": now,
        "phase": phase if phase is not None else _phase_name(k),
        "command_sequence": int(command_sequence),
        "observation_sequence": int(observation_sequence),
        "previous_command_sequence": int(previous_command_sequence),
        "observation_valid": 1 if observation_valid else 0,
        "action_written": 1 if output["action_written"] else 0,
        "planning_status": int(output["status"]),
        "planning_status_name": output["status_name"],
        "tracking_status": int(output["tracking_status"]),
        "tracking_status_name": output["tracking_status_name"],
        "reference_valid": 1 if output["reference_valid"] else 0,
        "failed_leg_mask": int(output["failed_leg_mask"]),
        "accepted_sequence": int(output["accepted_sequence"]),
        "active": 1 if output["active"] else 0,
        "finished": 1 if output["finished"] else 0,
        "segment_faulted": 1 if output["segment_faulted"] else 0,
        "base_height_m": float(base[2]),
        "baseline_height_m": None,
        "desired_height_offset_m": float(output["desired_height_offset_m"]),
        "actual_offset_m": None,
        "error_m": None,
        "base_vertical_speed_mps": float(observation.base_linear_velocity_mps[2]),
        "desired_vertical_speed_mps": float(output["desired_vertical_speed_mps"]),
        "desired_vertical_acceleration_mps2": float(
            output["desired_vertical_acceleration_mps2"]
        ),
        "roll_rad": float(observation.roll_rad),
        "pitch_rad": float(observation.pitch_rad),
        "yaw_rad": float(observation.yaw_rad),
        "tilt_rad": float(getattr(observation, "tilt_rad")),
        "base_x_m": float(base[0]),
        "base_y_m": float(base[1]),
        "horizontal_displacement_m": None,
        "wheel_contact_mask": int(getattr(observation, "wheel_contact_mask", 0)),
        "support_mask": int(support_result["support_mask"]),
        "support_polygon_valid": int(support_result["support_polygon_valid"]),
        "support_area_m2": float(support_result["support_area_m2"]),
        "static_margin_m": support_result["static_margin_m"],
        "com_projection_x_m": support_result["com_projection_x_m"],
        "com_projection_y_m": support_result["com_projection_y_m"],
        "ik_status": int(output["ik_status"]),
        "ik_status_name": output["ik_status_name"],
        "max_fk_error_m": float(output["max_fk_error_m"]),
        "max_y_offset_m": float(output["max_y_offset_m"]),
        "max_reference_joint_speed_rad_s": float(
            np.max(np.abs(np.asarray(output["target_joint_velocity_rad_s"], dtype=np.float64)))
        ),
        "tracking_update_count": int(output["tracking"]["update_count"]),
        "tracking_max_position_error_rad": float(
            output["tracking"]["max_position_error_rad"]
        ),
        "tracking_max_velocity_error_rad_s": float(
            output["tracking"]["max_velocity_error_rad_s"]
        ),
        "tracking_max_reference_velocity_rad_s": float(
            output["tracking"]["max_reference_velocity_rad_s"]
        ),
        "tracking_max_command_rate_rad_s": float(
            output["tracking"]["max_command_rate_rad_s"]
        ),
        "tracking_max_command_step_rad": float(
            output["tracking"]["max_command_step_rad"]
        ),
        "tracking_emergency_latched": int(
            output["tracking"]["emergency_stop_latched"]
        ),
        "tracking_observation_latched": int(
            output["tracking"]["observation_loss_latched"]
        ),
        "tracking_reference_latched": int(
            output["tracking"]["reference_loss_latched"]
        ),
        "tracking_error_latched": int(output["tracking"]["tracking_error_latched"]),
        "tracking_hold_target_latched": int(
            output["tracking"]["hold_target_latched"]
        ),
        "tracking_consecutive_observation_loss_cycles": int(
            output["tracking"]["consecutive_observation_loss_cycles"]
        ),
        "action_command_sequence": int(output["action"]["command_sequence"]),
        "action_joint_count": int(output["action"]["joint_count"]),
    }
    for leg in range(4):
        row[f"action_wheel_target{leg}_rad_s"] = float(
            output["action"]["velocity_rad_s"][8 + leg]
        )
        row[f"action_hip{leg}_target_rad"] = float(
            output["action"]["position_rad"][2 * leg]
        )
        row[f"action_knee{leg}_target_rad"] = float(
            output["action"]["position_rad"][2 * leg + 1]
        )

    target_body = np.asarray(output["target_wheel_body_m"], dtype=np.float64)
    fk_body = np.asarray(output["achieved_wheel_body_m"], dtype=np.float64)
    initial_body = np.asarray(output["initial_wheel_body_m"], dtype=np.float64)
    target_world = base + target_body @ rotation.T
    fk_world = base + fk_body @ rotation.T
    actual_body = getattr(observation, "wheel_center_body_m", None)
    actual_world = getattr(observation, "wheel_center_world_m", None)
    if actual_body is None:
        actual_body = np.zeros((4, 3), dtype=np.float64)
    else:
        actual_body = np.asarray(actual_body, dtype=np.float64)
    if actual_world is None:
        actual_world = base + actual_body @ rotation.T
    else:
        actual_world = np.asarray(actual_world, dtype=np.float64)

    ground_forces = getattr(observation, "wheel_ground_support_force_n", None)
    ground_forces = (
        np.zeros(4, dtype=np.float64)
        if ground_forces is None
        else np.asarray(ground_forces, dtype=np.float64).reshape(4)
    )
    wheel_gap = getattr(observation, "wheel_ground_gap_m", None)
    wheel_gap = (
        [None] * 4
        if wheel_gap is None
        else list(np.asarray(wheel_gap, dtype=np.float64).reshape(4))
    )
    leg_positions = np.asarray(observation.leg_joint_positions_rad, dtype=np.float64)
    leg_velocities = np.asarray(observation.leg_joint_velocities_rad_s, dtype=np.float64)
    position_errors = np.asarray(
        output["tracking"]["position_error_rad"], dtype=np.float64
    )
    velocity_errors = np.asarray(
        output["tracking"]["velocity_error_rad_s"], dtype=np.float64
    )
    for leg in range(4):
        hip_reference = ACTIVE_16DOF_REFERENCE_INDICES[2 * leg]
        knee_reference = ACTIVE_16DOF_REFERENCE_INDICES[2 * leg + 1]
        for axis in ("x", "y", "z"):
            axis_index = "xyz".index(axis)
            row[f"target_wheel_body_{axis}_m_{leg}"] = float(
                target_body[leg, axis_index]
            )
            row[f"fk_wheel_body_{axis}_m_{leg}"] = float(fk_body[leg, axis_index])
            row[f"initial_wheel_body_{axis}_m_{leg}"] = float(
                initial_body[leg, axis_index]
            )
            row[f"target_wheel_world_{axis}_m_{leg}"] = float(
                target_world[leg, axis_index]
            )
            row[f"fk_wheel_world_{axis}_m_{leg}"] = float(fk_world[leg, axis_index])
            row[f"actual_wheel_world_{axis}_m_{leg}"] = float(
                actual_world[leg, axis_index]
            )
        row[f"ik_leg_status_{leg}"] = int(output["ik_leg_status"][leg])
        row[f"ik_iterations_{leg}"] = int(output["ik_iterations"][leg])
        row[f"fk_xz_error_m_{leg}"] = float(output["leg_fk_error_m"][leg])
        row[f"y_offset_m_{leg}"] = float(output["leg_y_offset_m"][leg])
        row[f"target_hip{leg}_rad"] = float(output["target_joint_rad"][2 * leg])
        row[f"target_knee{leg}_rad"] = float(output["target_joint_rad"][2 * leg + 1])
        row[f"target_hip{leg}_vel_rad_s"] = float(
            output["target_joint_velocity_rad_s"][2 * leg]
        )
        row[f"target_knee{leg}_vel_rad_s"] = float(
            output["target_joint_velocity_rad_s"][2 * leg + 1]
        )
        row[f"target_wheel{leg}_rad_s"] = float(
            output["reference_velocity_rad_s"][8 + leg]
        )
        row[f"actual_hip{leg}_rad"] = float(leg_positions[hip_reference])
        row[f"actual_knee{leg}_rad"] = float(leg_positions[knee_reference])
        row[f"actual_hip{leg}_vel_rad_s"] = float(leg_velocities[hip_reference])
        row[f"actual_knee{leg}_vel_rad_s"] = float(leg_velocities[knee_reference])
        row[f"torque_hip{leg}_nm"] = float(torques[hip_reference])
        row[f"torque_knee{leg}_nm"] = float(torques[knee_reference])
        row[f"tracking_error_hip{leg}_rad"] = float(position_errors[2 * leg])
        row[f"tracking_error_knee{leg}_rad"] = float(position_errors[2 * leg + 1])
        row[f"tracking_velocity_error_hip{leg}_rad_s"] = float(
            velocity_errors[2 * leg]
        )
        row[f"tracking_velocity_error_knee{leg}_rad_s"] = float(
            velocity_errors[2 * leg + 1]
        )
        row[f"ground_support_force{leg}_n"] = float(ground_forces[leg])
        row[f"wheel_gap{leg}_m"] = (
            None if wheel_gap[leg] is None else float(wheel_gap[leg])
        )
    return row


def _make_row_inputs(run_id: str, k: int, observation, output, support, *,
                     command_sequence, previous_command_sequence,
                     observation_valid=True, phase=None) -> dict:
    support_result = support.evaluate(observation)
    return make_row(
        run_id,
        k,
        observation,
        output,
        support,
        support_result=support_result,
        command_sequence=command_sequence,
        previous_command_sequence=previous_command_sequence,
        observation_sequence=k + 1,
        observation_valid=observation_valid,
        phase=phase,
    )


def finalize_rows(rows: list[dict]) -> None:
    """按整数帧窗口填测量基准 h0、实际偏移、误差与水平位移。"""
    baseline_rows = [row for row in rows if 125 <= int(row["k"]) <= 149]
    if not baseline_rows:
        raise ValueError("run does not contain settle frames 125..149")
    h0 = _mean(row["base_height_m"] for row in baseline_rows)
    first = rows[0]
    x0 = float(first["base_x_m"])
    y0 = float(first["base_y_m"])
    for row in rows:
        row["baseline_height_m"] = h0
        actual_offset = float(row["base_height_m"]) - h0
        row["actual_offset_m"] = actual_offset
        row["error_m"] = actual_offset - float(row["desired_height_offset_m"])
        row["horizontal_displacement_m"] = float(
            math.hypot(float(row["base_x_m"]) - x0, float(row["base_y_m"]) - y0)
        )


def _write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _read_csv(path: Path) -> list[dict]:
    with path.open("r", newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _direction_and_reference_checks(
    commanded_offset_m: float,
    actual_steady_mm: float,
    reference_steady_m: float,
) -> tuple[list[dict], list[dict]]:
    """校验实际位移方向与稳态参考达到绝对指令，二者均独立判定。"""
    checks: list[dict] = []
    failures: list[dict] = []
    reference_error_m = reference_steady_m - commanded_offset_m
    reference_ok = (
        math.isfinite(reference_error_m)
        and abs(reference_error_m) <= REFERENCE_TARGET_TOLERANCE_M
    )
    checks.append({
        "name": "steady_reference_matches_command",
        "threshold": f"abs <= {REFERENCE_TARGET_TOLERANCE_M} m",
        "actual": reference_error_m,
        "actual_reference_m": reference_steady_m,
        "commanded_offset_m": commanded_offset_m,
        "pass": reference_ok,
        "unit": "m",
    })
    if not reference_ok:
        failures.append({
            "check": "steady_reference_matches_command",
            "k": 225, "time_s": 4.5,
            "expected": commanded_offset_m,
            "actual": reference_steady_m,
            "unit": "m",
        })
    if abs(commanded_offset_m) > 1e-12:
        commanded_mm = commanded_offset_m * 1000.0
        direction_ok = (
            math.isfinite(actual_steady_mm)
            and np.sign(actual_steady_mm) == np.sign(commanded_mm)
        )
        checks.append({
            "name": "nonzero_direction",
            "threshold": "sign(actual displacement) == sign(commanded target)",
            "actual": actual_steady_mm,
            "commanded_offset_mm": commanded_mm,
            "pass": bool(direction_ok),
            "unit": "mm",
        })
        if not direction_ok:
            failures.append({
                "check": "nonzero_direction", "k": 225, "time_s": 4.5,
                "expected": f"same sign as {commanded_mm:+.3f} mm command",
                "actual": actual_steady_mm, "unit": "mm",
            })
    return checks, failures


def _row_checks_for_trial(run_id: str, rows: list[dict]) -> tuple[list[dict], list[dict]]:
    failures = []
    checks = []
    evaluated = [row for row in rows if 150 <= int(row["k"]) <= 400]
    if len(evaluated) != 251:
        failures.append({
            "check": "frame_count_150_400", "k": None, "time_s": None,
            "expected": 251, "actual": len(evaluated),
        })
    steady = [row for row in rows if 225 <= int(row["k"]) <= 249]
    final = [row for row in rows if 376 <= int(row["k"]) <= 400]
    action = [row for row in rows if 150 <= int(row["k"]) <= 199]
    action += [row for row in rows if 250 <= int(row["k"]) <= 299]
    if len(steady) != 25 or len(final) != 25 or len(action) != 100:
        failures.append({
            "check": "window_frame_counts", "k": None, "time_s": None,
            "expected": {"steady": 25, "final": 25, "action": 100},
            "actual": {"steady": len(steady), "final": len(final), "action": len(action)},
        })

    steady_error_mm = _mean(row["error_m"] for row in steady) * 1000.0
    threshold = THRESHOLDS["steady_abs_mean_error_mm"][run_id]
    checks.append({
        "name": "steady_abs_mean_error_mm", "threshold": threshold,
        "actual": abs(steady_error_mm), "pass": abs(steady_error_mm) <= threshold,
        "window_k": [225, 249], "unit": "mm",
    })
    if abs(steady_error_mm) > threshold:
        worst = max(steady, key=lambda row: abs(float(row["error_m"])))
        failures.append({
            "check": "steady_abs_mean_error_mm", "k": int(worst["k"]),
            "time_s": float(worst["time_s"]), "expected": f"<= {threshold} mm",
            "actual": steady_error_mm, "worst_frame_after": "window mean",
        })

    final_offset_mm = _mean(row["actual_offset_m"] for row in final) * 1000.0
    checks.append({
        "name": "final_return_abs_mm", "threshold": THRESHOLDS["final_return_abs_mm"],
        "actual": abs(final_offset_mm), "pass": abs(final_offset_mm) <= 1.0,
        "window_k": [376, 400], "unit": "mm",
    })
    if abs(final_offset_mm) > 1.0:
        worst = max(final, key=lambda row: abs(float(row["actual_offset_m"])))
        failures.append({
            "check": "final_return_abs_mm", "k": int(worst["k"]),
            "time_s": float(worst["time_s"]), "expected": "<= 1 mm",
            "actual": final_offset_mm,
        })

    commanded = {name: offset for name, offset in TRIALS}[run_id]
    actual_steady_mm = _mean(row["actual_offset_m"] for row in steady) * 1000.0
    reference_steady_m = _mean(row["desired_height_offset_m"] for row in steady)
    direction_checks, direction_failures = _direction_and_reference_checks(
        commanded, actual_steady_mm, reference_steady_m
    )
    checks.extend(direction_checks)
    failures.extend(direction_failures)

    check_defs = [
        ("support_mask_15", lambda row: int(row["support_mask"]) == 15, "0xF", "mask"),
        ("support_polygon_valid", lambda row: int(row["support_polygon_valid"]) == 1, "1", "bool"),
        ("static_margin_positive", lambda row: _finite(row["static_margin_m"]) and float(row["static_margin_m"]) > 0.0, "> 0", "m"),
        ("tilt_le_1deg", lambda row: float(row["tilt_rad"]) <= math.radians(1.0) + 1e-12, math.radians(1.0), "rad"),
        ("ik_ok", lambda row: int(row["ik_status"]) == 0, 0, "IKStatus"),
        ("fk_xz_le_0_1mm", lambda row: float(row["max_fk_error_m"]) <= 1e-4 + 1e-12, 1e-4, "m"),
        ("reference_valid", lambda row: int(row["reference_valid"]) == 1, 1, "bool"),
        ("action_written", lambda row: int(row["action_written"]) == 1, 1, "bool"),
        ("tracking_ok", lambda row: int(row["tracking_status"]) == 0, 0, "JointTrackingStatus"),
        ("no_unexpected_planning_protection", lambda row: int(row["planning_status"]) in (0, 1), [0, 1], "BodyHeightStatus"),
        ("no_emergency_latch", lambda row: int(row["tracking_emergency_latched"]) == 0, 0, "bool"),
        ("no_observation_latch", lambda row: int(row["tracking_observation_latched"]) == 0, 0, "bool"),
        ("no_reference_latch", lambda row: int(row["tracking_reference_latched"]) == 0, 0, "bool"),
        ("wheel_targets_zero", lambda row: all(float(row[f"target_wheel{leg}_rad_s"]) == 0.0 for leg in range(4)), 0.0, "rad/s"),
    ]
    required_finite = [
        "desired_height_offset_m", "actual_offset_m", "error_m", "tilt_rad",
        "support_area_m2", "max_fk_error_m", "max_y_offset_m",
    ]
    required_finite += [f"target_hip{leg}_rad" for leg in range(4)]
    required_finite += [f"target_knee{leg}_rad" for leg in range(4)]
    required_finite += [f"actual_hip{leg}_rad" for leg in range(4)]
    required_finite += [f"actual_knee{leg}_rad" for leg in range(4)]
    required_finite += [f"ground_support_force{leg}_n" for leg in range(4)]
    required_finite += [f"target_wheel_body_z_m_{leg}" for leg in range(4)]
    required_finite += [f"fk_wheel_body_z_m_{leg}" for leg in range(4)]
    for row in evaluated:
        for name, predicate, expected, unit in check_defs:
            if not predicate(row):
                failed_leg_mask = int(row.get("failed_leg_mask", 0) or 0)
                failures.append({
                    "check": name, "k": int(row["k"]), "time_s": float(row["time_s"]),
                    "expected": expected, "actual": row.get({
                        "support_mask_15": "support_mask",
                        "support_polygon_valid": "support_polygon_valid",
                        "static_margin_positive": "static_margin_m",
                        "tilt_le_1deg": "tilt_rad",
                        "ik_ok": "ik_status",
                        "fk_xz_le_0_1mm": "max_fk_error_m",
                        "reference_valid": "reference_valid",
                        "action_written": "action_written",
                        "tracking_ok": "tracking_status",
                        "no_unexpected_planning_protection": "planning_status",
                        "no_emergency_latch": "tracking_emergency_latched",
                        "no_observation_latch": "tracking_observation_latched",
                        "no_reference_latch": "tracking_reference_latched",
                        "wheel_targets_zero": "target_wheel0_rad_s",
                    }[name]),
                    "unit": unit,
                    "failed_leg_mask": failed_leg_mask,
                    "failed_legs": _leg_names_from_mask(failed_leg_mask),
                })
        for key in required_finite:
            if not _finite(row.get(key)):
                failures.append({
                    "check": "required_finite", "k": int(row["k"]),
                    "time_s": float(row["time_s"]), "expected": "finite",
                    "actual": row.get(key), "field": key,
                })
        for leg in range(4):
            hip = float(row[f"target_hip{leg}_rad"])
            knee = float(row[f"target_knee{leg}_rad"])
            if abs(hip) > 2.58 + 1e-9 or abs(knee) > 2.65 + 1e-9:
                failures.append({
                    "check": "joint_limit", "k": int(row["k"]),
                    "time_s": float(row["time_s"]),
                    "expected": "hip |q|<=2.58, knee |q|<=2.65",
                    "actual": {"hip": hip, "knee": knee}, "leg": leg,
                    "failed_leg_mask": 1 << leg,
                    "failed_legs": [LEG_NAMES[leg]],
                    "unit": "rad",
                })
        for leg in range(4):
            if int(row[f"target_wheel{leg}_rad_s"]) != 0:
                failures.append({
                    "check": "wheel_targets_zero", "k": int(row["k"]),
                    "time_s": float(row["time_s"]), "expected": 0.0,
                    "actual": row[f"target_wheel{leg}_rad_s"], "leg": leg,
                    "failed_legs": [LEG_NAMES[leg]],
                })
    for row in rows:
        if int(row["action_written"]) != 1:
            failures.append({
                "check": "action_written_all_frames", "k": int(row["k"]),
                "time_s": float(row["time_s"]), "expected": 1,
                "actual": row["action_written"],
            })
    # 对逐帧检查合并为一条 PASS/FAIL 摘要，避免报告只给单帧。
    for name, _predicate, expected, unit in check_defs:
        present = [failure for failure in failures if failure["check"] == name]
        checks.append({
            "name": name, "threshold": expected, "pass": not present,
            "failed_frames": len(present),
            "first_failed_k": present[0]["k"] if present else None,
            "unit": unit,
        })
    return checks, failures


def summarize_height_trial(run_id: str, commanded_offset_m: float, rows: list[dict]) -> dict:
    steady = [row for row in rows if 225 <= int(row["k"]) <= 249]
    final = [row for row in rows if 376 <= int(row["k"]) <= 400]
    evaluated = [row for row in rows if 150 <= int(row["k"]) <= 400]
    action_rows = [row for row in rows if 150 <= int(row["k"]) <= 199]
    action_rows += [row for row in rows if 250 <= int(row["k"]) <= 299]
    checks, failures = _row_checks_for_trial(run_id, rows)
    actual_steady_mm = _mean(row["actual_offset_m"] for row in steady) * 1000.0
    steady_error_mm = _mean(row["error_m"] for row in steady) * 1000.0
    final_offset_mm = _mean(row["actual_offset_m"] for row in final) * 1000.0
    margins = [float(row["static_margin_m"]) for row in evaluated if _finite(row["static_margin_m"])]
    gain = None
    gain_reason = None
    if abs(commanded_offset_m) > 1e-12:
        gain = actual_steady_mm / (commanded_offset_m * 1000.0)
    else:
        gain_reason = "commanded_offset_m=0; gain undefined (no division)"
    status_counter = Counter(int(row["planning_status"]) for row in rows)
    target_velocity_peak = max(
        float(row["max_reference_joint_speed_rad_s"]) for row in evaluated
    ) if evaluated else float("nan")
    actual_velocity_peak = max(
        max(abs(float(row[f"actual_hip{leg}_vel_rad_s"])),
            abs(float(row[f"actual_knee{leg}_vel_rad_s"])))
        for row in evaluated for leg in range(4)
    ) if evaluated else float("nan")
    stat = {
        "run_id": run_id,
        "rows": len(rows),
        "commanded_offset_mm": commanded_offset_m * 1000.0,
        "actual_steady_offset_mm": actual_steady_mm,
        "steady_error_mm": steady_error_mm,
        "final_offset_mm": final_offset_mm,
        "final_abs_mm": abs(final_offset_mm),
        "action_rmse_mm": _rmse(row["error_m"] for row in action_rows) * 1000.0,
        "full_rmse_mm": _rmse(row["error_m"] for row in rows) * 1000.0,
        "peak_tilt_deg": float(np.degrees(max(float(row["tilt_rad"]) for row in evaluated))),
        "peak_roll_deg": float(np.degrees(max(abs(float(row["roll_rad"])) for row in evaluated))),
        "peak_pitch_deg": float(np.degrees(max(abs(float(row["pitch_rad"])) for row in evaluated))),
        "min_static_margin_m": min(margins) if margins else None,
        "min_static_margin_mm": min(margins) * 1000.0 if margins else None,
        "support_rate_150_400": float(
            np.mean([int(row["support_mask"]) == 15 for row in evaluated])
        ),
        "contact_rate_150_400": float(
            np.mean([int(row["wheel_contact_mask"]) == 15 for row in evaluated])
        ),
        "all_action_written": all(int(row["action_written"]) != 0 for row in rows),
        "all_reference_valid_150_400": all(
            int(row["reference_valid"]) != 0 for row in evaluated
        ),
        "max_fk_error_m": max(float(row["max_fk_error_m"]) for row in evaluated),
        "max_fk_error_mm": max(float(row["max_fk_error_m"]) for row in evaluated) * 1000.0,
        "max_y_offset_m": max(float(row["max_y_offset_m"]) for row in evaluated),
        "max_y_offset_mm": max(float(row["max_y_offset_m"]) for row in evaluated) * 1000.0,
        "peak_reference_joint_speed_rad_s": target_velocity_peak,
        "peak_actual_joint_speed_rad_s": actual_velocity_peak,
        "gain": gain,
        "gain_reason": gain_reason,
        "planning_status_counts": {
            BODY_HEIGHT_STATUS_NAMES.get(status, str(status)): count
            for status, count in sorted(status_counter.items())
        },
        "checks": checks,
        "failures": failures,
    }
    stat["PASS"] = not failures
    return stat


def run_height_trial(
    run_id: str,
    offset_m: float,
    output_dir: Path | None = None,
    *,
    save: bool = True,
) -> tuple[list[dict], dict]:
    """从全新模型与控制器运行一组 H 工况；k=400 保留观测但不积分。"""
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    previous_command_sequence = 0
    command_sequence = 0
    try:
        for k in range(END_FRAME + 1):
            observation = model.observe()
            now_s = k * CONTROL_PERIOD_S
            if k == 0:
                code = adapter.initialize(
                    observation, now_s, config, float(observation.base_position_m[2])
                )
                if code != 0:
                    raise RuntimeError(f"{run_id}: initialize failed: {code}")
            if k == 150:
                command_sequence = 1
                code = adapter.start(command_sequence, offset_m, 1.0, now_s, config)
                if code != 0:
                    raise RuntimeError(f"{run_id}: rise start failed: {code}")
            if k == 250:
                command_sequence = 2
                code = adapter.start(command_sequence, 0.0, 1.0, now_s, config)
                if code != 0:
                    raise RuntimeError(f"{run_id}: return start failed: {code}")
            status, output = adapter.update(observation, now_s, config)
            row = _make_row_inputs(
                run_id, k, observation, output, support,
                command_sequence=command_sequence,
                previous_command_sequence=previous_command_sequence,
            )
            rows.append(row)
            previous_command_sequence = command_sequence
            if output["action_written"]:
                apply_action_to_model(model, output)
            if k < END_FRAME:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
        finalize_rows(rows)
        stat = summarize_height_trial(run_id, offset_m, rows)
        stat["experiment_run_id"] = _ensure_experiment_run_id()
        stat["git_commit"] = _git_metadata()["actual_head"]
    finally:
        adapter.close()
    if save:
        directory = Path(output_dir or DEFAULT_OUTPUT)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / f"_{run_id}_part.csv", rows)
        (directory / f"_{run_id}_stat.json").write_text(
            json.dumps(stat, ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return rows, stat


def _dependency_metadata() -> dict:
    import mujoco
    import platform

    return {
        "python": platform.python_version(),
        "numpy": np.__version__,
        "mujoco": mujoco.__version__,
        "platform": platform.platform(),
    }


def _git_metadata() -> dict:
    def run_git(args):
        try:
            result = subprocess.run(
                ["git", *args], cwd=ROOT, check=True,
                capture_output=True, text=True, timeout=10,
            )
            return result.stdout.strip()
        except Exception:
            return None

    return {
        "actual_head": run_git(["rev-parse", "HEAD"]),
        "working_tree_status": run_git(["status", "--short"]),
        "baseline": "5efd41feb0e7de93c7e072c146968155305774ca",
    }


def _config_document(row_count_hint: int | None = None) -> dict:
    return {
        "schema": "wheelleg_body_height_config_v1",
        "experiment_run_id": _ensure_experiment_run_id(),
        "git": _git_metadata(),
        "dependencies": _dependency_metadata(),
        "scope": "12-DOF free-base flat-ground simulation only",
        "trials": [{"run_id": name, "commanded_offset_m": offset} for name, offset in TRIALS],
        "control": {
            "control_hz": 50.0,
            "control_period_s": CONTROL_PERIOD_S,
            "physics_dt_s": 0.002,
            "physics_steps_per_control": PHYSICS_STEPS_PER_CONTROL,
            "wheel_target_speed_rad_s": 0.0,
            "leg_position_kp": LEG_POSITION_KP,
            "leg_position_kd": LEG_POSITION_KD,
            "wheel_velocity_kd": WHEEL_VELOCITY_KD,
            "effort_limit_nm": EFFORT_LIMIT_NM,
            "observation_noise": "disabled",
            "base": "free",
            "terrain": "default flat",
        },
        "body_height_config": {
            "max_up_offset_m": 0.020,
            "max_down_offset_m": 0.020,
            "max_vertical_speed_mps": 0.05,
            "max_vertical_acceleration_mps2": 0.20,
            "control_period_s": 0.020,
            "max_fk_error_m": 1e-4,
        },
        "joint_tracking_config": {
            "max_joint_speed_rad_s": 12.0,
            "max_wheel_speed_rad_s": 13.0,
            "max_command_rate_rad_s": 3.0,
            "max_tracking_position_error_rad": 0.35,
            "max_tracking_velocity_error_rad_s": 20.0,
            "max_tracking_error_cycles": 10,
            "max_reference_loss_cycles": 5,
            "max_observation_loss_cycles": 5,
        },
        "windows_k": WINDOWS,
        "units": UNITS,
        "thresholds": THRESHOLDS,
        "support_force_threshold_n": SUPPORT_FORCE_THRESHOLD_N,
        "row_count_hint": row_count_hint,
        "expected_frames": {"per_trial": END_FRAME + 1, "five_trials": 2005},
    }


def _phase_bands():
    return [
        {"start": 0.0, "end": 3.0, "label": "静站", "color": "#e2e8f0"},
        {"start": 3.0, "end": 4.0, "label": "上升", "color": "#dbeafe"},
        {"start": 4.0, "end": 5.0, "label": "保持", "color": "#dcfce7"},
        {"start": 5.0, "end": 6.0, "label": "回零", "color": "#fef3c7"},
        {"start": 6.0, "end": 8.0, "label": "恢复", "color": "#f1f5f9"},
    ]


def _protection_events(rows: list[dict]) -> list[dict]:
    events = []
    for row in rows:
        if (
            int(row["planning_status"]) not in (0, 1)
            or int(row["tracking_status"]) != 0
            or int(row["tracking_emergency_latched"]) != 0
            or int(row["tracking_observation_latched"]) != 0
            or int(row["tracking_reference_latched"]) != 0
            or int(row["tracking_error_latched"]) != 0
        ):
            events.append({
                "k": int(row["k"]), "time_s": float(row["time_s"]),
                "planning_status": int(row["planning_status"]),
                "tracking_status": int(row["tracking_status"]),
            })
    return events


def _protection_event_text(events: list[dict]) -> str:
    if not events:
        return "无"
    shown = events[:6]
    text = "; ".join(
        f"k={event['k']} (planner={event['planning_status']}, "
        f"tracking={event['tracking_status']})"
        for event in shown
    )
    if len(events) > len(shown):
        text += f"; 另有 {len(events) - len(shown)} 帧，见 CSV"
    return text


def _numeric_series(rows: list[dict], column: str, scale: float = 1.0):
    values = []
    for row in rows:
        value = _as_float_or_none(row, column)
        values.append(None if value is None else value * scale)
    return values


def generate_figures_from_csv(csv_path: Path, figures_dir: Path) -> list[Path]:
    """严格从导出的 height_trials.csv 重新生成六张 SVG。"""
    from .tracking_experiments import _write_dashboard_svg

    rows = _read_csv(csv_path)
    grouped = defaultdict(list)
    for row in rows:
        grouped[row["run_id"]].append(row)
    for name in grouped:
        grouped[name].sort(key=lambda item: int(item["k"]))
    figures_dir.mkdir(parents=True, exist_ok=True)
    colors = {
        "H01": "#64748b", "H02": "#2563eb", "H03": "#7c3aed",
        "H04": "#dc2626", "H05": "#059669",
    }
    leg_colors = ["#2563eb", "#dc2626", "#059669", "#d97706"]
    bands = _phase_bands()
    artifacts: list[Path] = []
    all_events = [
        event
        for run_id, _ in TRIALS
        for event in _protection_events(grouped[run_id])
    ]
    all_event_text = _protection_event_text(all_events)

    # 1. tracking: 每组期望/实测，保留原始逐帧折线。
    panels = []
    for run_id, commanded_offset_m in TRIALS:
        trial = grouped[run_id]
        times = [float(row["time_s"]) for row in trial]
        panels.append({
            "title": f"{run_id} 期望与实测（指令 {commanded_offset_m * 1000.0:+.0f} mm）",
            "ylabel": "高度变化 (mm)",
            "times": times,
            "series": [
                {"label": "期望", "color": "#111827",
                 "values": _numeric_series(trial, "desired_height_offset_m", 1000.0)},
                {"label": "实测", "color": colors[run_id], "dash": "5 4",
                 "values": _numeric_series(trial, "actual_offset_m", 1000.0)},
            ],
        })
    path = figures_dir / "body_height_tracking.svg"
    h04_events = _protection_events(grouped["H04"])
    h04_event_text = _protection_event_text(h04_events)
    _write_dashboard_svg(
        path, "D15 四腿协调升降：期望与实测机身高度偏移",
        panels,
        subtitle="原始逐帧数据；阶段色带：静站/上升/保持/回零/恢复；保护事件："
                 + all_event_text,
        phase_bands=bands,
    )
    artifacts.append(path)

    # 2. error: 五组误差同图，零线标出。
    base_rows = grouped["H04"]
    times = [float(row["time_s"]) for row in base_rows]
    error_panels = [{
        "title": "五组跟踪误差（实测偏移 − 指令偏移）",
        "ylabel": "误差 (mm)",
        "times": times,
        "series": [
            {"label": run_id, "color": colors[run_id],
             "values": _numeric_series(grouped[run_id], "error_m", 1000.0)}
            for run_id, _ in TRIALS
        ],
        "hlines": [{"value": 0.0, "color": "#111827", "label": "零误差"}],
    }]
    path = figures_dir / "body_height_error.svg"
    _write_dashboard_svg(
        path, "D15 机身高度跟踪误差",
        error_panels,
        subtitle="单位 mm；保持窗 k225–249、末窗 k376–400 直接取原始帧均值；保护事件："
                 + all_event_text,
        phase_bands=bands,
    )
    artifacts.append(path)

    # 3. joint tracking: 八腿最大位置跟踪误差（rad）。
    joint_panels = [{
        "title": "八腿最大绝对位置跟踪误差（每帧）",
        "ylabel": "最大位置误差 (rad)",
        "times": times,
        "series": [
            {"label": run_id, "color": colors[run_id],
             "values": _numeric_series(
                 grouped[run_id], "tracking_max_position_error_rad")}
            for run_id, _ in TRIALS
        ],
        "hlines": [],
    }]
    path = figures_dir / "body_height_joint_tracking.svg"
    _write_dashboard_svg(
        path, "D15 关节跟踪：目标与实际角度差（max over 8 legs）",
        joint_panels,
        subtitle="腿位置伺服保持现有 Kp=50、Kd=1.5；轮 Kd=1.0；四轮目标速度恒为 0 rad/s；"
                 "保护事件：" + all_event_text,
        phase_bands=bands,
    )
    artifacts.append(path)

    # 4. support: H04 四轮地面支撑力与 contact/support 位图。
    h04 = grouped["H04"]
    support_panels = [
        {
            "title": "H04 四轮向上地表支撑力（N）",
            "ylabel": "支撑力 (N)",
            "times": times,
            "series": [
                {"label": f"{leg}轮", "color": leg_colors[leg],
                 "values": _numeric_series(h04, f"ground_support_force{leg}_n")}
                for leg in range(4)
            ],
            "hlines": [{
                "value": SUPPORT_FORCE_THRESHOLD_N, "color": "#64748b",
                "label": "支撑阈值 1 N",
            }],
        },
        {
            "title": "H04 位图：contact 与 support（bit0..3 = FL,FR,RL,RR）",
            "ylabel": "4-bit 位图",
            "times": times,
            "series": [
                {"label": "contact", "color": "#2563eb",
                 "values": _numeric_series(h04, "wheel_contact_mask"), "step": True},
                {"label": "support", "color": "#dc2626", "dash": "5 4",
                 "values": _numeric_series(h04, "support_mask"), "step": True},
            ],
            "hlines": [],
        },
    ]
    path = figures_dir / "body_height_support.svg"
    _write_dashboard_svg(
        path, "D15 支撑：四轮接触与向上地表支撑（H04）",
        support_panels,
        subtitle="支撑位图只累计向上地表接触且竖直支撑力≥1 N；原始逐帧折线不做平滑；"
                 "保护事件：" + h04_event_text,
        phase_bands=bands,
    )
    artifacts.append(path)

    # 5. stability: 静态支撑裕度与倾角。
    stability_panels = [
        {
            "title": "五组静态支撑裕度（几何CoM投影，mm）",
            "ylabel": "静态裕度 (mm)",
            "times": times,
            "series": [
                {"label": run_id, "color": colors[run_id],
                 "values": _numeric_series(grouped[run_id], "static_margin_m", 1000.0)}
                for run_id, _ in TRIALS
            ],
            "hlines": [{"value": 0.0, "color": "#111827", "label": "边界 0"}],
        },
        {
            "title": "H04 机身 Roll / Pitch / 合成倾角（deg）",
            "ylabel": "角度 (deg)",
            "times": times,
            "series": [
                {"label": "roll", "color": "#2563eb",
                 "values": _numeric_series(h04, "roll_rad", 180.0 / math.pi)},
                {"label": "pitch", "color": "#dc2626",
                 "values": _numeric_series(h04, "pitch_rad", 180.0 / math.pi)},
                {"label": "tilt", "color": "#111827", "dash": "5 4",
                 "values": _numeric_series(h04, "tilt_rad", 180.0 / math.pi)},
            ],
            "hlines": [{"value": 1.0, "color": "#059669", "label": "验收 1°"}],
        },
    ]
    path = figures_dir / "body_height_stability.svg"
    _write_dashboard_svg(
        path, "D15 稳定性观察：静态支撑裕度与机身倾角",
        stability_panels,
        subtitle="静态裕度仅评价支撑几何，不是动态稳定性证明；倾角=hypot(roll,pitch)；"
                 "保护事件：" + h04_event_text,
        phase_bands=bands,
    )
    artifacts.append(path)

    # 6. kinematics: H04 XZ 回代误差、Y 偏移、IK 迭代。
    kinematics_panels = [
        {
            "title": "H04 四腿独立 FK 回代 XZ 误差（mm）",
            "ylabel": "XZ 误差 (mm)",
            "times": times,
            "series": [
                {"label": f"{leg}腿", "color": leg_colors[leg],
                 "values": _numeric_series(h04, f"fk_xz_error_m_{leg}", 1000.0)}
                for leg in range(4)
            ],
            "hlines": [{"value": 0.1, "color": "#dc2626", "label": "阈值 0.1 mm"}],
        },
        {
            "title": "H04 四腿自由 Y 偏移（mm，只记录不约束）",
            "ylabel": "Y 偏移 (mm)",
            "times": times,
            "series": [
                {"label": f"{leg}腿", "color": leg_colors[leg],
                 "values": _numeric_series(h04, f"y_offset_m_{leg}", 1000.0)}
                for leg in range(4)
            ],
            "hlines": [],
        },
        {
            "title": "H04 四腿 IK 迭代次数",
            "ylabel": "迭代次数",
            "times": times,
            "series": [
                {"label": f"{leg}腿", "color": leg_colors[leg],
                 "values": _numeric_series(h04, f"ik_iterations_{leg}"), "step": True}
                for leg in range(4)
            ],
            "hlines": [],
        },
    ]
    path = figures_dir / "body_height_kinematics.svg"
    _write_dashboard_svg(
        path, "D15 运动学：机体系目标、FK 回代与 IK 诊断（H04）",
        kinematics_panels,
        subtitle="四腿独立机体系 p_ref=p0−[0,0,h_d]；XZ受约束，Y自由；全组成功才提交；"
                 "保护事件：" + h04_event_text,
        phase_bands=bands,
    )
    artifacts.append(path)
    return artifacts


def _write_metadata(output_dir: Path, row_count: int | None = None) -> dict:
    document = _config_document(row_count)
    (output_dir / "config.json").write_text(
        json.dumps(document, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return document


def merge_height_parts(output_dir: Path) -> list[dict]:
    rows: list[dict] = []
    stats = []
    for run_id, _offset in TRIALS:
        part_csv = output_dir / f"_{run_id}_part.csv"
        part_stat = output_dir / f"_{run_id}_stat.json"
        if not part_csv.is_file() or not part_stat.is_file():
            raise RuntimeError(f"missing part output for {run_id}")
        rows.extend(_read_csv(part_csv))
        stats.append(json.loads(part_stat.read_text(encoding="utf-8")))
    if len(rows) != 2005:
        raise RuntimeError(f"expected 2005 height rows, got {len(rows)}")
    _write_csv(output_dir / "height_trials.csv", rows)
    return stats


def _run_height_subprocess(
    run_id: str,
    offset: float,
    output_dir: Path,
    experiment_run_id: str,
) -> dict:
    command = [
        sys.executable, "-m", "hal.sim.wheelleg.body_height_experiments",
        "--trial", run_id, "--offset", repr(offset), "--output", str(output_dir),
        "--run-id", experiment_run_id,
    ]
    log_path = output_dir / "logs" / f"{run_id}.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    duration = time.perf_counter() - started
    log_path.write_text(
        f"$ {' '.join(command)}\nreturncode={result.returncode}\n"
        f"elapsed_s={duration:.6f}\n--- stdout ---\n{result.stdout}\n"
        f"--- stderr ---\n{result.stderr}\n",
        encoding="utf-8",
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"{run_id} subprocess failed ({result.returncode}); see {log_path}\n"
            f"{result.stderr}"
        )
    return json.loads((output_dir / f"_{run_id}_stat.json").read_text(encoding="utf-8"))


def _height_trial_set_report(
    stats: list[dict],
    expected_run_id: str | None = None,
) -> dict:
    """严格核对 H 工况集合、唯一性、PASS 布尔值和本次运行标识。"""
    counts = Counter(str(stat.get("run_id")) for stat in stats)
    missing = [name for name in EXPECTED_TRIAL_IDS if name not in counts]
    duplicates = sorted(name for name, count in counts.items() if count > 1)
    unexpected = sorted(name for name in counts if name not in EXPECTED_TRIAL_IDS)
    failed = [
        stat.get("run_id") for stat in stats if stat.get("PASS") is not True
    ]
    identity_mismatch = []
    if expected_run_id is not None:
        identity_mismatch = [
            stat.get("run_id")
            for stat in stats
            if stat.get("experiment_run_id") != expected_run_id
        ]
    passed = (
        len(stats) == len(EXPECTED_TRIAL_IDS)
        and not missing
        and not duplicates
        and not unexpected
        and not failed
        and not identity_mismatch
        and all(stat.get("PASS") is True for stat in stats)
    )
    return {
        "pass": bool(passed),
        "expected": list(EXPECTED_TRIAL_IDS),
        "actual": [stat.get("run_id") for stat in stats],
        "missing": missing,
        "duplicates": duplicates,
        "unexpected": unexpected,
        "failed": failed,
        "experiment_run_id_mismatch": identity_mismatch,
    }


def _protection_scenario_set_report(
    protection_summary: dict | None,
    expected_run_id: str | None = None,
) -> dict:
    """严格核对 P 场景集合及布尔值，避免缺项/重复项被其它场景替代。"""
    raw_scenarios = (
        protection_summary.get("scenarios", {})
        if isinstance(protection_summary, dict)
        else {}
    )
    if not isinstance(raw_scenarios, dict):
        raw_scenarios = {}
    names = list(raw_scenarios.keys())
    counts = Counter(names)
    missing = [name for name in EXPECTED_PROTECTION_IDS if name not in counts]
    duplicates = sorted(name for name, count in counts.items() if count > 1)
    unexpected = sorted(
        name for name in counts if name not in EXPECTED_PROTECTION_IDS
    )
    failed = []
    for name in EXPECTED_PROTECTION_IDS:
        scenario = raw_scenarios.get(name)
        if not isinstance(scenario, dict) or scenario.get("PASS") is not True:
            failed.append(name)
    identity_ok = True
    if expected_run_id is not None:
        identity_ok = (
            isinstance(protection_summary, dict)
            and protection_summary.get("experiment_run_id") == expected_run_id
        )
    passed = (
        len(names) == len(EXPECTED_PROTECTION_IDS)
        and not missing
        and not duplicates
        and not unexpected
        and not failed
        and identity_ok
    )
    return {
        "pass": bool(passed),
        "expected": list(EXPECTED_PROTECTION_IDS),
        "actual": names,
        "missing": missing,
        "duplicates": duplicates,
        "unexpected": unexpected,
        "failed": failed,
        "experiment_run_id_matches": bool(identity_ok),
    }


def _native_report_trusted(
    native,
    expected_run_id: str | None,
    git_commit: str | None,
) -> bool:
    return (
        isinstance(native, dict)
        and native.get("status") == "PASS"
        and isinstance(native.get("groups"), dict)
        and expected_run_id is not None
        and native.get("experiment_run_id") == expected_run_id
        and native.get("git_commit") == git_commit
    )


def _validate_protection_child_summary(
    case_id: str,
    report,
    expected_run_id: str,
) -> None:
    """子报告先校验自身运行编号，再允许进入本次 P 场景汇总。"""
    if not isinstance(report, dict):
        raise RuntimeError(f"{case_id} protection child report is not an object")
    reported_run_id = report.get("experiment_run_id")
    if reported_run_id != expected_run_id:
        raise RuntimeError(
            f"{case_id} protection child report run id mismatch: "
            f"expected {expected_run_id}, got {reported_run_id!r}"
        )


def build_acceptance_summary(
    stats: list[dict],
    protection_summary: dict | None,
    output_dir: Path,
    *,
    experiment_run_id: str | None = None,
    git_commit: str | None = None,
) -> dict:
    stats = list(stats)
    height_report = _height_trial_set_report(stats, experiment_run_id)
    protection_report = _protection_scenario_set_report(
        protection_summary, experiment_run_id
    )
    raw_scenarios = (
        protection_summary.get("scenarios", {})
        if isinstance(protection_summary, dict)
        else {}
    )
    scenarios = {}
    for name in EXPECTED_PROTECTION_IDS:
        scenario = raw_scenarios.get(name) if isinstance(raw_scenarios, dict) else None
        scenarios[name] = (
            isinstance(scenario, dict) and scenario.get("PASS") is True
        )
    native_report = (output_dir / "native_summary.json").resolve()
    native = None
    if native_report.is_file():
        try:
            native = json.loads(native_report.read_text(encoding="utf-8"))
        except Exception:
            native = {"status": "unreadable"}
    native_trusted = _native_report_trusted(
        native, experiment_run_id, git_commit
    )
    native_groups = None
    if native_trusted:
        native_groups = native.get("groups")
    acceptance = {
        "schema": "d15_acceptance_evidence_v1",
        "experiment_run_id": experiment_run_id,
        "git_commit": git_commit,
        "evidence_source": "actual D15 C ABI runs and CSV/JSON/native logs; no preexperiment numbers used",
        "H01_H05": [
            {
                "run": stat.get("run_id"), "PASS": stat.get("PASS") is True,
                "commanded_offset_mm": stat.get("commanded_offset_mm"),
                "actual_steady_offset_mm": stat.get("actual_steady_offset_mm"),
                "steady_error_mm": stat.get("steady_error_mm"),
                "final_abs_mm": stat.get("final_abs_mm"),
                "peak_tilt_deg": stat.get("peak_tilt_deg"),
                "min_margin_mm": stat.get("min_static_margin_mm"),
                "support_rate": stat.get("support_rate_150_400"),
                "experiment_run_id": stat.get("experiment_run_id"),
                "failed_checks": [c for c in stat.get("checks", []) if not c.get("pass")],
                "failure_frames": stat.get("failures", [])[:20],
            }
            for stat in stats
        ],
        "P01_P05": scenarios,
        "G01_G16": native_groups if native_groups is not None
            else "not present/trusted for this experiment run; see native test output",
        "native_summary_path": str(native_report.relative_to(ROOT.resolve()))
            if native_report.is_file() else None,
        "native_summary_trusted": bool(native_trusted),
        "height_trial_set": height_report,
        "protection_scenario_set": protection_report,
    }
    unverified = []
    if protection_summary is None:
        unverified.append("P01-P05 not run in this experiment invocation")
    elif not protection_report["pass"]:
        unverified.append("P01-P05 scenario set is incomplete, failed or from another run")
    if not native_trusted:
        unverified.append(
            "G01-G16 native report absent, unreadable, or not matching this run/commit"
        )
    acceptance["unverified"] = unverified
    acceptance["all_experiment_checks_pass"] = bool(
        height_report["pass"] and protection_report["pass"]
    )
    return acceptance


def _clean_owned_artifacts(directory: Path) -> None:
    """只删除 D15 自己生成的文件，确保本次失败时不会残留旧 PASS 报告。"""
    for name in ("config.json", "height_trials.csv", "height_summary.json",
                 "acceptance_summary.json", "execution.log", "native_summary.json"):
        path = directory / name
        if path.is_file():
            path.unlink()
    for run_id, _offset in TRIALS:
        for suffix in ("part.csv", "stat.json"):
            path = directory / f"_{run_id}_{suffix}"
            if path.is_file():
                path.unlink()
    for path in directory.glob("protection_*.csv"):
        path.unlink()
    for path in directory.glob("protection_*.json"):
        path.unlink()
    figures = directory / "figures"
    if figures.is_dir():
        for path in figures.glob("body_height_*.svg"):
            path.unlink()
    logs = directory / "logs"
    if logs.is_dir():
        for path in logs.glob("*.log"):
            path.unlink()


def _clean_protection_artifacts(directory: Path) -> None:
    for path in directory.glob("protection_*.csv"):
        path.unlink()
    for path in directory.glob("protection_*.json"):
        path.unlink()
    logs = directory / "logs"
    if logs.is_dir():
        for path in logs.glob("protection_*.log"):
            path.unlink()


def _native_test_executable() -> Path:
    filename = "wheelleg_body_height_test.exe" if sys.platform == "win32" else "wheelleg_body_height_test"
    return ROOT / "build" / filename


def _run_native_test_for_run(
    directory: Path,
    experiment_run_id: str,
    git_commit: str | None,
) -> dict:
    """为本次实验重跑原生回归并写入绑定 run_id/commit 的报告。"""
    executable = _native_test_executable()
    report_path = directory / "native_summary.json"
    log_path = directory / "logs" / "native.log"
    if not executable.is_file():
        log_path.write_text(
            f"native test executable not found: {executable}\n", encoding="utf-8"
        )
        return {"ran": False, "returncode": None, "reason": "executable missing"}
    command = [
        str(executable), str(report_path), experiment_run_id, git_commit or ""
    ]
    started = time.perf_counter()
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    log_path.write_text(
        f"$ {' '.join(command)}\nreturncode={result.returncode}\n"
        f"elapsed_s={time.perf_counter() - started:.6f}\n"
        f"--- stdout ---\n{result.stdout}\n--- stderr ---\n{result.stderr}\n",
        encoding="utf-8",
    )
    return {"ran": True, "returncode": result.returncode, "command": command}


def _log_line(handle, message: str) -> None:
    print(message)
    handle.write(message + "\n")
    handle.flush()


def run_all(
    output_dir: Path | None = None,
    *,
    run_protection: bool = True,
    experiment_run_id: str | None = None,
) -> dict:
    directory = Path(output_dir or DEFAULT_OUTPUT)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "figures").mkdir(exist_ok=True)
    (directory / "logs").mkdir(exist_ok=True)
    # 每次 run_all 调用代表一次新的实验运行；只有显式传入同一标识才复用。
    experiment_run_id = _set_experiment_run_id(experiment_run_id)
    # 本次运行开始即移除所有 D15 自有旧产物，失败时不会留下旧 PASS 报告。
    _clean_owned_artifacts(directory)

    with (directory / "execution.log").open("w", encoding="utf-8") as log:
        _log_line(log, "D15 body-height experiment: start")
        _log_line(log, f"experiment_run_id={experiment_run_id}")
        _log_line(log, f"output_dir={directory}")
        config = _write_metadata(directory, 2005)
        _log_line(log, f"git_head={config['git']['actual_head']}")
        _log_line(
            log,
            "dependencies=" + json.dumps(config["dependencies"], ensure_ascii=False),
        )
        native_result = _run_native_test_for_run(
            directory, experiment_run_id, config["git"]["actual_head"]
        )
        _log_line(
            log,
            "native G01-G16 run=" + json.dumps(
                native_result, ensure_ascii=False
            ),
        )
        stats = []
        for run_id, offset in TRIALS:
            started = time.perf_counter()
            _log_line(log, f"running {run_id} offset={offset:.6f} m ...")
            stat = _run_height_subprocess(
                run_id, offset, directory, experiment_run_id
            )
            stats.append(stat)
            _log_line(
                log,
                f"{run_id} PASS={stat['PASS']} rows={stat['rows']} "
                f"steady_error_mm={stat['steady_error_mm']:.6f} "
                f"final_abs_mm={stat['final_abs_mm']:.6f} "
                f"elapsed_s={time.perf_counter() - started:.3f}",
            )
            if not stat["PASS"]:
                for failure in stat["failures"][:10]:
                    _log_line(log, f"  FAIL {json.dumps(failure, ensure_ascii=False)}")

        merge_height_parts(directory)
        _log_line(log, "merged height_trials.csv rows=2005")
        figures = generate_figures_from_csv(
            directory / "height_trials.csv", directory / "figures"
        )
        _log_line(log, "figures=" + ",".join(path.name for path in figures))

        protection_summary = None
        if run_protection:
            _log_line(log, "running P01-P05 protection scenarios ...")
            protection_summary = run_protection_scenarios(directory)
            _log_line(
                log,
                "protection PASS=" + json.dumps(
                    {name: bool(item.get("PASS")) for name, item in protection_summary["scenarios"].items()}
                ),
            )

        trial_set_report = _height_trial_set_report(stats, experiment_run_id)
        height_summary = {
            "schema": "wheelleg_body_height_experiment_v1",
            "experiment_run_id": experiment_run_id,
            "git": config["git"],
            "dependencies": config["dependencies"],
            "control": config["control"],
            "windows_k": WINDOWS,
            "units": UNITS,
            "thresholds": THRESHOLDS,
            "trials": stats,
            "overall": {
                "H01_H05_PASS": trial_set_report["pass"],
                "trial_set": trial_set_report,
                "total_rows": sum(stat["rows"] for stat in stats),
                "figures": [path.name for path in figures],
            },
        }
        (directory / "height_summary.json").write_text(
            json.dumps(height_summary, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        acceptance = build_acceptance_summary(
            stats, protection_summary, directory,
            experiment_run_id=experiment_run_id,
            git_commit=config["git"]["actual_head"],
        )
        (directory / "acceptance_summary.json").write_text(
            json.dumps(acceptance, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        _log_line(
            log,
            "D15 body-height experiment: done; experiment_run_id="
            f"{experiment_run_id}; H01_H05_PASS="
            f"{height_summary['overall']['H01_H05_PASS']}; "
            f"all_experiment_checks_pass={acceptance['all_experiment_checks_pass']}",
        )
    return {"height_summary": height_summary, "acceptance": acceptance}


# ---------------------------------------------------------------------------
# P01–P05 真实 MuJoCo 故障回归
# ---------------------------------------------------------------------------

def _run_settle_and_start(
    model, adapter, support, rows, run_id, *,
    offset_m: float, config: Config, command_sequence: int,
) -> tuple[int, int]:
    """k=0..149 静站，k=150 下发指令并执行一帧；返回 (k, command_sequence)。"""
    previous_command_sequence = 0
    command_sequence = 0
    for k in range(SETTLE_FRAMES + 1):
        observation = model.observe()
        now_s = k * CONTROL_PERIOD_S
        if k == 0:
            code = adapter.initialize(
                observation, now_s, config, float(observation.base_position_m[2])
            )
            if code != 0:
                raise RuntimeError(f"{run_id}: initialize failed: {code}")
        if k == SETTLE_FRAMES:
            command_sequence = 1
            code = adapter.start(command_sequence, offset_m, 1.0, now_s, config)
            if code != 0:
                raise RuntimeError(f"{run_id}: start failed: {code}")
        status, output = adapter.update(observation, now_s, config)
        row = _make_row_inputs(
            run_id, k, observation, output, support,
            command_sequence=command_sequence,
            previous_command_sequence=previous_command_sequence,
        )
        rows.append(row)
        previous_command_sequence = command_sequence
        if output["action_written"]:
            apply_action_to_model(model, output)
        if k <= SETTLE_FRAMES:
            for _ in range(PHYSICS_STEPS_PER_CONTROL):
                model.step()
    return SETTLE_FRAMES + 1, command_sequence


def _record_valid_frame(
    model, adapter, support, rows, run_id, k, previous_command_sequence,
    command_sequence, config, *, valid=True, now_s=None, update_config=None,
) -> tuple[int, dict, dict]:
    observation = model.observe()
    now = k * CONTROL_PERIOD_S if now_s is None else float(now_s)
    status, output = adapter.update(
        observation, now, update_config or config, valid=valid
    )
    row = _make_row_inputs(
        run_id, k, observation, output, support,
        command_sequence=command_sequence,
        previous_command_sequence=previous_command_sequence,
        observation_valid=valid,
    )
    rows.append(row)
    if output["action_written"]:
        apply_action_to_model(model, output)
    return status, output, row


def run_p01(output_dir: Path | None = None) -> dict:
    run_id = "P01"
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    try:
        k, command_sequence = 0, 0
        previous_command_sequence = 0
        for k in range(201):
            observation = model.observe()
            now_s = k * CONTROL_PERIOD_S
            if k == 0:
                if adapter.initialize(observation, now_s, config, 0.42) != 0:
                    raise RuntimeError("P01 initialize")
            if k == 150:
                command_sequence = 1
                if adapter.start(1, 0.02, 1.0, now_s, config) != 0:
                    raise RuntimeError("P01 start rise")
            if k == 160:
                invalid_code = adapter.start(2, float("nan"), 1.0, now_s, config)
                emergency_code = adapter.request_emergency_stop()
                invalid_config = Config(
                    float("nan"), 0.020, 0.05, 0.20, 0.020, 1e-4
                )
                # 非法普通配置 + 非有限外部时刻叠加急停：仍必须写保护动作。
                status, output = adapter.update(
                    observation, float("nan"), invalid_config
                )
                row = _make_row_inputs(
                    run_id, k, observation, output, support,
                    command_sequence=command_sequence,
                    previous_command_sequence=previous_command_sequence,
                )
                rows.append(row)
                previous_command_sequence = command_sequence
                if output["action_written"]:
                    apply_action_to_model(model, output)
                if k < 200:
                    for _ in range(PHYSICS_STEPS_PER_CONTROL):
                        model.step()
                continue
            status, output, row = _record_valid_frame(
                model, adapter, support, rows, run_id, k,
                previous_command_sequence, command_sequence, config,
            )
            previous_command_sequence = command_sequence
            if k < 200:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
        finalize_rows(rows)
    finally:
        adapter.close()
    emergency_rows = [row for row in rows if int(row["k"]) >= 160]
    checks = [{
        "name": "emergency_same_cycle_and_latched",
        "pass": bool(emergency_rows) and all(
            int(row["planning_status"]) == 15 and int(row["tracking_emergency_latched"]) == 1
            for row in emergency_rows
        ),
    }, {
        "name": "safe_action_written_every_emergency_frame",
        "pass": all(
            int(row["action_written"]) == 1
            and all(float(row[f"action_wheel_target{leg}_rad_s"]) == 0.0 for leg in range(4))
            for row in emergency_rows
        ),
    }, {
        "name": "invalid_request_rejected",
        "pass": invalid_code == 5 and emergency_code == 0,
        "invalid_start_status": invalid_code,
        "emergency_request_status": emergency_code,
    }]
    result = {
        "run_id": run_id, "rows": rows, "checks": checks,
        "experiment_run_id": _ensure_experiment_run_id(),
        "PASS": all(check["pass"] for check in checks),
        "row_count": len(rows),
        "emergency_start_k": 160,
    }
    if output_dir is not None:
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / "protection_P01.csv", rows)
        (directory / "protection_P01_summary.json").write_text(
            json.dumps({k: v for k, v in result.items() if k != "rows"},
                       ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return result


def run_p02_short(output_dir: Path | None = None) -> dict:
    run_id = "P02_short"
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    try:
        k, command_sequence = _run_settle_and_start(
            model, adapter, support, rows, run_id,
            offset_m=-0.02, config=config, command_sequence=0,
        )
        previous_command_sequence = 1
        outage_k = 162
        short_out = None
        restored_out = None
        for frame in range(k, 181):
            valid = frame != outage_k
            before = len(rows)
            status, output, row = _record_valid_frame(
                model, adapter, support, rows, run_id, frame,
                previous_command_sequence, command_sequence, config, valid=valid,
            )
            if frame == outage_k:
                short_out = output
            if frame == outage_k + 1:
                restored_out = output
            if frame < 180:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
        finalize_rows(rows)
    finally:
        adapter.close()
    first_outage = rows[outage_k]
    checks = [{
        "name": "short_outage_first_frame_stops",
        "pass": short_out is not None
            and int(rows[outage_k]["planning_status"]) == 14
            and int(rows[outage_k]["tracking_status"]) == 2
            and int(rows[outage_k]["action_written"]) == 1
            and not bool(short_out["tracking"]["observation_loss_latched"]),
    }, {
        "name": "short_outage_wheel_zero",
        "pass": all(
            float(rows[outage_k][f"action_wheel_target{leg}_rad_s"]) == 0.0
            for leg in range(4)
        ),
    }, {
        "name": "valid_observation_restores_tracking",
        "pass": restored_out is not None
            and int(restored_out["tracking_status"]) == 0
            and int(rows[outage_k + 1]["action_written"]) == 1,
    }]
    result = {
        "run_id": run_id, "rows": rows, "checks": checks,
        "experiment_run_id": _ensure_experiment_run_id(),
        "PASS": all(check["pass"] for check in checks),
        "row_count": len(rows), "outage_k": outage_k,
    }
    if output_dir is not None:
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / "protection_P02_short.csv", rows)
        (directory / "protection_P02_short_summary.json").write_text(
            json.dumps({k: v for k, v in result.items() if k != "rows"},
                       ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return result


def run_p02_long(output_dir: Path | None = None) -> dict:
    run_id = "P02_long"
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    rearm_seen = False
    recovered = False
    latched_at = None
    planning_reset_preserved = False
    new_command_applied = False
    max_rate_after_recovery = 0.0
    try:
        k, command_sequence = _run_settle_and_start(
            model, adapter, support, rows, run_id,
            offset_m=-0.02, config=config, command_sequence=0,
        )
        previous_command_sequence = 1
        # 下降运行至 k=189，然后注入 5 帧失效观测（默认 max_observation_loss_cycles=5）。
        # 选较晚时刻是为了让重使能具有非零关节距离，便于验证限速恢复路径。
        outage_start = 190
        while k < outage_start + 5:
            valid = not (outage_start <= k <= outage_start + 4)
            _, output, row = _record_valid_frame(
                model, adapter, support, rows, run_id, k,
                previous_command_sequence, command_sequence, config, valid=valid,
            )
            if k == outage_start + 4 and output["tracking"]["observation_loss_latched"]:
                latched_at = k
            if k < outage_start + 5:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
            k += 1
        # 恢复有效观测但未 reset：锁存必须持续。
        for frame in range(k, k + 3):
            _, output, _ = _record_valid_frame(
                model, adapter, support, rows, run_id, frame,
                previous_command_sequence, command_sequence, config,
            )
            for _ in range(PHYSICS_STEPS_PER_CONTROL):
                model.step()
        k += 3
        # 仅规划 reset，不解除跟踪器观测锁存。
        observation = model.observe()
        now_s = k * CONTROL_PERIOD_S
        adapter.reset()
        code = adapter.initialize(
            observation, now_s, config, float(observation.base_position_m[2])
        )
        if code != 0:
            raise RuntimeError("P02 long planning reset initialize failed")
        previous_command_sequence = command_sequence
        command_sequence = 0
        _, output, _ = _record_valid_frame(
            model, adapter, support, rows, run_id, k,
            previous_command_sequence, command_sequence, config,
        )
        planning_reset_preserved = bool(
            output["tracking"]["observation_loss_latched"]
            and output["tracking"]["last_status"] == 15
        )
        for _ in range(PHYSICS_STEPS_PER_CONTROL):
            model.step()
        k += 1
        # 显式恢复：规划+跟踪 reset；之后必须重新 initialize。
        observation = model.observe()
        now_s = k * CONTROL_PERIOD_S
        adapter.reset_for_recovery()
        code = adapter.initialize(
            observation, now_s, config, float(observation.base_position_m[2])
        )
        if code != 0:
            raise RuntimeError("P02 long recovery initialize failed")
        command_sequence = 0
        _, output, _ = _record_valid_frame(
            model, adapter, support, rows, run_id, k,
            previous_command_sequence, command_sequence, config,
        )
        rearm_seen = output["tracking_status"] == 16
        for _ in range(PHYSICS_STEPS_PER_CONTROL):
            model.step()
        k += 1
        # 运行到 rearm→ok；每周期记录限速。
        while k < 420:
            _, output, _ = _record_valid_frame(
                model, adapter, support, rows, run_id, k,
                previous_command_sequence, command_sequence, config,
            )
            max_rate_after_recovery = max(
                max_rate_after_recovery,
                float(output["tracking"]["max_command_rate_rad_s"]),
            )
            if output["tracking_status"] == 0 and output["status"] in (0, 1):
                recovered = True
                break
            for _ in range(PHYSICS_STEPS_PER_CONTROL):
                model.step()
            k += 1
        if recovered:
            # 明确新起一段普通下降，验证限速恢复后仍能通过新 C ABI 指令运行。
            k += 1
            observation = model.observe()
            now_s = k * CONTROL_PERIOD_S
            command_sequence = 10
            code = adapter.start(10, -0.01, 1.0, now_s, config)
            if code != 0:
                raise RuntimeError(f"P02 long post-recovery start failed: {code}")
            for frame in range(k, k + 12):
                _, output, row = _record_valid_frame(
                    model, adapter, support, rows, run_id, frame,
                    previous_command_sequence, command_sequence, config,
                )
                previous_command_sequence = command_sequence
                max_rate_after_recovery = max(
                    max_rate_after_recovery,
                    float(output["tracking"]["max_command_rate_rad_s"]),
                )
                if output["status"] == 0 and output["tracking_status"] == 0:
                    new_command_applied = True
                if frame < k + 11:
                    for _ in range(PHYSICS_STEPS_PER_CONTROL):
                        model.step()
        finalize_rows(rows)
    finally:
        adapter.close()
    checks = [{
        "name": "persistent_outage_latches_on_fifth_frame",
        "pass": latched_at == 194,
    }, {
        "name": "latch_persists_with_valid_observations",
        "pass": rows[194].get("tracking_observation_latched") == 1
            and rows[196]["tracking_observation_latched"] == 1,
    }, {
        "name": "planning_reset_preserves_tracking_latch",
        "pass": planning_reset_preserved,
    }, {
        "name": "explicit_recovery_rearm_observed",
        "pass": rearm_seen and recovered,
    }, {
        "name": "rearmed_command_rate_bounded",
        "pass": recovered and max_rate_after_recovery <= 3.0 + 1e-9,
        "max_command_rate_rad_s": max_rate_after_recovery,
    }, {
        "name": "post_recovery_new_command_applied",
        "pass": new_command_applied,
    }]
    result = {
        "run_id": run_id, "rows": rows, "checks": checks,
        "experiment_run_id": _ensure_experiment_run_id(),
        "PASS": all(check["pass"] for check in checks),
        "row_count": len(rows), "latched_at_k": latched_at,
        "recovered": recovered, "rearm_seen": rearm_seen,
    }
    if output_dir is not None:
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / "protection_P02_long.csv", rows)
        (directory / "protection_P02_long_summary.json").write_text(
            json.dumps({k: v for k, v in result.items() if k != "rows"},
                       ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return result


def run_p03(output_dir: Path | None = None) -> dict:
    run_id = "P03"
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    rejections = {}
    try:
        k, command_sequence = _run_settle_and_start(
            model, adapter, support, rows, run_id,
            offset_m=0.02, config=config, command_sequence=0,
        )
        previous_command_sequence = 1
        for frame in range(k, 221):
            if frame == 160:
                now_s = frame * CONTROL_PERIOD_S
                rejections["height_limit_code"] = adapter.start(
                    2, 0.030, 1.0, now_s, config)
                rejections["new_normal_busy_code"] = adapter.start(
                    3, 0.010, 1.0, now_s, config)
                rejections["nan_code"] = adapter.start(
                    4, float("nan"), 1.0, now_s, config)
            _, output, row = _record_valid_frame(
                model, adapter, support, rows, run_id, frame,
                previous_command_sequence, command_sequence, config,
            )
            if frame < 220:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
        finalize_rows(rows)
    finally:
        adapter.close()
    finish_rows = rows[200:221]
    checks = [{
        "name": "invalid_target_rejected_height_limit",
        "pass": rejections.get("height_limit_code") == 8,
    }, {
        "name": "new_normal_target_busy",
        "pass": rejections.get("new_normal_busy_code") == 2,
    }, {
        "name": "invalid_busy_and_nan_codes",
        "pass": rejections.get("height_limit_code") == 8
            and rejections.get("new_normal_busy_code") == 2
            and rejections.get("nan_code") == 5,
        "rejections": rejections,
    }, {
        "name": "original_segment_not_overwritten",
        "pass": all(int(row["accepted_sequence"]) == 1 for row in rows[160:])
            and all(abs(float(row["desired_height_offset_m"]) - 0.02) < 1e-12
                    for row in finish_rows),
    }, {
        "name": "original_segment_finishes",
        "pass": int(finish_rows[-1]["planning_status"]) == 1,
    }]
    result = {
        "run_id": run_id, "rows": rows, "checks": checks,
        "experiment_run_id": _ensure_experiment_run_id(),
        "PASS": all(check["pass"] for check in checks),
        "row_count": len(rows), "rejections": rejections,
    }
    if output_dir is not None:
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / "protection_P03.csv", rows)
        (directory / "protection_P03_summary.json").write_text(
            json.dumps({k: v for k, v in result.items() if k != "rows"},
                       ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return result


def run_p04(output_dir: Path | None = None) -> dict:
    run_id = "P04"
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    reject_code = None
    try:
        k = 0
        previous_command_sequence = 0
        command_sequence = 0
        for frame in range(0, 181):
            observation = model.observe()
            now_s = frame * CONTROL_PERIOD_S
            if frame == 0:
                if adapter.initialize(observation, now_s, config, 0.42) != 0:
                    raise RuntimeError("P04 initialize")
            if frame == 150:
                reject_code = adapter.start(1, 0.02, 0.2, now_s, config)
            _, output, row = _record_valid_frame(
                model, adapter, support, rows, run_id, frame,
                previous_command_sequence, command_sequence, config,
            )
            if frame < 180:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
        finalize_rows(rows)
    finally:
        adapter.close()
    after = [row for row in rows if int(row["k"]) >= 150]
    checks = [{
        "name": "fast_command_rejected_before_motion",
        "pass": reject_code == 9,
        "reject_code": reject_code,
    }, {
        "name": "no_accepted_target",
        "pass": all(int(row["accepted_sequence"]) == 0 for row in rows),
    }, {
        "name": "desired_reference_does_not_jump",
        "pass": all(abs(float(row["desired_height_offset_m"])) < 1e-12 for row in rows),
    }, {
        "name": "target_joint_constant_default",
        "pass": all(
            all(abs(float(row[f"target_hip{leg}_rad"]) - 0.550) < 1e-12
                and abs(float(row[f"target_knee{leg}_rad"]) + 1.125) < 1e-12
                for leg in range(4))
            for row in after
        ),
    }]
    result = {
        "run_id": run_id, "rows": rows, "checks": checks,
        "experiment_run_id": _ensure_experiment_run_id(),
        "PASS": all(check["pass"] for check in checks),
        "row_count": len(rows), "reject_code": reject_code,
    }
    if output_dir is not None:
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / "protection_P04.csv", rows)
        (directory / "protection_P04_summary.json").write_text(
            json.dumps({k: v for k, v in result.items() if k != "rows"},
                       ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return result


def run_p05(output_dir: Path | None = None) -> dict:
    run_id = "P05"
    config = default_config()
    model = WheelLegModel()
    adapter = BodyHeightAdapter()
    support = _SupportEvaluator()
    rows: list[dict] = []
    command_frames = {150: (1, 0.02), 250: (2, 0.0), 350: (3, 0.02),
                      450: (4, 0.0), 550: (5, 0.02), 650: (6, 0.0)}
    try:
        previous_command_sequence = 0
        command_sequence = 0
        for frame in range(0, 726):
            observation = model.observe()
            now_s = frame * CONTROL_PERIOD_S
            if frame == 0:
                if adapter.initialize(observation, now_s, config, 0.42) != 0:
                    raise RuntimeError("P05 initialize")
            if frame in command_frames:
                command_sequence, offset = command_frames[frame]
                code = adapter.start(command_sequence, offset, 1.0, now_s, config)
                if code != 0:
                    raise RuntimeError(f"P05 start frame {frame} failed: {code}")
            _, output, row = _record_valid_frame(
                model, adapter, support, rows, run_id, frame,
                previous_command_sequence, command_sequence, config,
            )
            previous_command_sequence = command_sequence
            if frame < 725:
                for _ in range(PHYSICS_STEPS_PER_CONTROL):
                    model.step()
        finalize_rows(rows)
    finally:
        adapter.close()
    cycles = []
    for end_k in (300, 500, 700):
        # 每次回零完成后取紧接的 25 帧末段保持窗；最终回零后额外保持至 k=725。
        window = [row for row in rows if end_k + 1 <= int(row["k"]) <= end_k + 25]
        cycles.append({
            "end_k": end_k,
            "mean_actual_offset_mm": _mean(
                row["actual_offset_m"] for row in window
            ) * 1000.0,
        })
    checks = [{
        "name": "each_return_window_within_1mm",
        "pass": all(abs(cycle["mean_actual_offset_mm"]) <= 1.0 for cycle in cycles),
        "cycles": cycles,
    }, {
        "name": "three_cycles_complete",
        "pass": len(rows) == 726 and all(int(rows[k]["finished"]) == 1 for k in (200, 400, 600, 700, 725)),
    }, {
        "name": "support_all_four_after_motion",
        "pass": all(int(row["support_mask"]) == 15 for row in rows[150:]),
    }, {
        "name": "all_actions_written",
        "pass": all(int(row["action_written"]) == 1 for row in rows),
    }]
    result = {
        "run_id": run_id, "rows": rows, "checks": checks,
        "experiment_run_id": _ensure_experiment_run_id(),
        "PASS": all(check["pass"] for check in checks),
        "row_count": len(rows), "cycles": cycles,
    }
    if output_dir is not None:
        directory = Path(output_dir)
        directory.mkdir(parents=True, exist_ok=True)
        _write_csv(directory / "protection_P05.csv", rows)
        (directory / "protection_P05_summary.json").write_text(
            json.dumps({k: v for k, v in result.items() if k != "rows"},
                       ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return result


def run_protection_scenarios(output_dir: Path | None = None) -> dict:
    """独立初始化运行 P01–P05，并写 protection CSV/JSON。

    每个故障场景都在独立子进程中创建唯一 MuJoCo 模型：MuJoCo/ctypes 资源在同一
    进程连续新建多个完整模型时不会及时回收（实测会滞留在数 GB 私有内存），
    子进程隔离既避免内存抖动，也保证失败场景不污染后续场景。
    """
    directory = Path(output_dir or DEFAULT_OUTPUT)
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "logs").mkdir(parents=True, exist_ok=True)
    experiment_run_id = _ensure_experiment_run_id()
    _clean_protection_artifacts(directory)
    case_ids = ("P01", "P02_short", "P02_long", "P03", "P04", "P05")
    case_summary_paths = {
        case_id: directory / f"protection_{case_id}_summary.json"
        for case_id in case_ids
    }
    for case_id in case_ids:
        command = [
            sys.executable, "-m", "hal.sim.wheelleg.body_height_experiments",
            "--protection-case", case_id, "--output", str(directory),
            "--run-id", experiment_run_id,
        ]
        log_path = directory / "logs" / f"protection_{case_id}.log"
        started = time.perf_counter()
        result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        log_path.write_text(
            f"$ {' '.join(command)}\nreturncode={result.returncode}\n"
            f"elapsed_s={time.perf_counter() - started:.6f}\n"
            f"--- stdout ---\n{result.stdout}\n--- stderr ---\n{result.stderr}\n",
            encoding="utf-8",
        )
        if result.returncode != 0:
            raise RuntimeError(
                f"{case_id} protection subprocess failed ({result.returncode}); "
                f"see {log_path}\n{result.stderr}"
            )

    all_rows: list[dict] = []
    scenarios: dict = {}
    loaded = {
        case_id: json.loads(case_summary_paths[case_id].read_text(encoding="utf-8"))
        for case_id in case_ids
    }
    for case_id in case_ids:
        _validate_protection_child_summary(
            case_id, loaded[case_id], experiment_run_id
        )
    part_rows = {
        case_id: _read_csv(directory / f"protection_{case_id}.csv")
        for case_id in case_ids
    }
    for case_id in case_ids:
        all_rows.extend(part_rows[case_id])
    scenarios["P01"] = loaded["P01"]
    p02_short = loaded["P02_short"]
    p02_long = loaded["P02_long"]
    scenarios["P02"] = {
        "PASS": p02_short["PASS"] and p02_long["PASS"],
        "subcases": {
            "short": p02_short,
            "long": p02_long,
        },
    }
    for case_id in ("P03", "P04", "P05"):
        scenarios[case_id] = loaded[case_id]
    _write_csv(directory / "protection_trials.csv", all_rows)
    summary = {
        "schema": "wheelleg_body_height_protection_v1",
        "experiment_run_id": experiment_run_id,
        "git_commit": _git_metadata()["actual_head"],
        "rows": len(all_rows),
        "scenarios": scenarios,
        "row_counts": {
            case_id: len(part_rows[case_id]) for case_id in case_ids
        },
    }
    (directory / "protection_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return summary


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial", choices=[name for name, _ in TRIALS])
    parser.add_argument("--offset", type=float, default=None)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--protection-only", action="store_true")
    parser.add_argument(
        "--protection-case",
        choices=["P01", "P02_short", "P02_long", "P03", "P04", "P05"],
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    if args.run_id is not None:
        _set_experiment_run_id(args.run_id)
    if args.trial is not None:
        offset = args.offset
        if offset is None:
            offset = dict(TRIALS)[args.trial]
        _, stat = run_height_trial(args.trial, offset, args.output, save=True)
        print(json.dumps(stat, ensure_ascii=False))
        return 0 if stat["PASS"] else 1
    if args.protection_only:
        experiment_run_id = _set_experiment_run_id(args.run_id)
        summary = run_protection_scenarios(args.output)
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 0 if _protection_scenario_set_report(
            summary, experiment_run_id
        )["pass"] else 1
    if args.protection_case is not None:
        _set_experiment_run_id(args.run_id)
        directory = Path(args.output)
        directory.mkdir(parents=True, exist_ok=True)
        if args.protection_case == "P01":
            result = run_p01(directory)
        elif args.protection_case == "P02_short":
            result = run_p02_short(directory)
        elif args.protection_case == "P02_long":
            result = run_p02_long(directory)
        elif args.protection_case == "P03":
            result = run_p03(directory)
        elif args.protection_case == "P04":
            result = run_p04(directory)
        else:
            result = run_p05(directory)
        print(json.dumps({k: v for k, v in result.items() if k != "rows"},
                         ensure_ascii=False, indent=2))
        return 0 if result["PASS"] else 1
    result = run_all(args.output, experiment_run_id=args.run_id)
    print(json.dumps(result["acceptance"], ensure_ascii=False, indent=2))
    return 0 if result["acceptance"]["all_experiment_checks_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
