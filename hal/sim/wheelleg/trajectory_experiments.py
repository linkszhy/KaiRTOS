"""FL Wheel Lift and Return：50 Hz、3.5 s、176 点的五次多项式+IK 联合实验。

时间轴：0–0.5 s 站立；0.5–1.5 s 抬升 100 mm；1.5–2.0 s 保持；
2.0–3.0 s 放下；3.0–3.5 s 恢复站立。每个周期只调用 C++ 轨迹执行器，
成功后由执行器提交参考角；本模块负责组装实验、CSV/JSON/SVG 与统计。
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np

from .trajectory import (
    TRAJECTORY_STATUS_NAMES,
    TrajectoryAdapter,
    TrajectoryError,
    TrajectoryState,
)

ROOT = Path(__file__).resolve().parents[3]
CONTROL_PERIOD_S = 0.02
SAMPLE_COUNT = 176
TOTAL_DURATION_S = 3.5
INITIAL_HIP_RAD = 0.550
INITIAL_KNEE_RAD = -1.125
HIP_LIMIT_RAD = 2.58
KNEE_LIMIT_RAD = 2.65
JOINT_SPEED_LIMIT_RAD_S = 12.0
LIFT_HEIGHT_M = 0.100

PHASES = (
    ("hold_stance", 0.0, 0.5, 0.0, 0.0),
    ("lift", 0.5, 1.0, 0.0, LIFT_HEIGHT_M),
    ("hold_lifted", 1.5, 0.5, LIFT_HEIGHT_M, LIFT_HEIGHT_M),
    ("lower", 2.0, 1.0, LIFT_HEIGHT_M, 0.0),
    ("recover_stance", 3.0, 0.5, 0.0, 0.0),
)


def _nice_range(values, include_zero=False):
    """根据一维数据给出适合绘图的上下界与刻度步长。

    参数：
        values: 可迭代数值序列。
        include_zero: 是否强制包含零。
    返回：
        (lower, upper, step) 三元组；数据全零也会得到非零高度图框。
    """
    array = np.asarray(list(values), dtype=np.float64)
    low = float(np.min(array))
    high = float(np.max(array))
    if include_zero:
        low = min(low, 0.0)
        high = max(high, 0.0)
    if high - low < 1e-9:
        padding = max(abs(high) * 0.1, 1.0)
        low, high = low - padding, high + padding
    span = high - low
    raw_step = span / 5.0
    magnitude = 10.0 ** math.floor(math.log10(raw_step))
    normalized = raw_step / magnitude
    if normalized <= 1.0:
        step = 1.0 * magnitude
    elif normalized <= 2.0:
        step = 2.0 * magnitude
    elif normalized <= 5.0:
        step = 5.0 * magnitude
    else:
        step = 10.0 * magnitude
    lower = math.floor(low / step) * step
    upper = math.ceil(high / step) * step
    if upper <= lower:
        upper = lower + step
    return lower, upper, step


def _write_multi_panel_svg(path: Path, title: str, times: list[float], panels: list[dict]) -> None:
    """把多组曲线绘制为轻量 SVG（每面板共享时间轴、独立纵轴）。

    参数：
        path: 输出 SVG 文件路径。
        title: 图标题。
        times: 每个采样点的时间，单位 s。
        panels: 面板列表；每项含 title、ylabel、series（label/color/values）和可选 hlines。
    """
    width = 1160
    panel_height = 250
    top_margin = 58
    bottom_margin = 42
    height = top_margin + bottom_margin + panel_height * len(panels)
    left, right = 86, 34
    plot_width = width - left - right
    x_min, x_max = min(times), max(times)

    def x_coord(time: float) -> float:
        """把时间转换为 SVG 横坐标。

        参数：
            time: 时间，单位 s。
        返回：
            像素横坐标。
        """
        return left + (time - x_min) / (x_max - x_min) * plot_width

    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width/2}" y="30" text-anchor="middle" '
        'font-family="sans-serif" font-size="21" fill="#111">'
        f'{title}</text>',
    ]
    for panel_index, panel in enumerate(panels):
        panel_top = top_margin + panel_index * panel_height
        plot_height = panel_height - 62
        all_values = []
        for series in panel["series"]:
            all_values.extend(series["values"])
        for hline in panel.get("hlines", []):
            all_values.append(float(hline["value"]))
        lower, upper, step = _nice_range(all_values, include_zero=True)

        def y_coord(value: float) -> float:
            """把当前面板纵值转换为 SVG 纵坐标。

            参数：
                value: 数据值。
            返回：
                像素纵坐标。
            """
            return panel_top + 20 + (upper - value) / (upper - lower) * plot_height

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
        # 阶段边界参考线（0.5/1.0/1.5 s 间隔也显示时间刻度）。
        for time in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5):
            x_pixel = x_coord(time)
            elements.append(
                f'<line x1="{x_pixel:.2f}" y1="{panel_top + 20}" '
                f'x2="{x_pixel:.2f}" y2="{panel_top + 20 + plot_height}" '
                'stroke="#eef2f7" stroke-width="1"/>'
            )
        for series in panel["series"]:
            points = " ".join(
                f'{x_coord(t):.2f},{y_coord(float(v)):.2f}'
                for t, v in zip(times, series["values"])
            )
            dash = f' stroke-dasharray="{series["dash"]}"' if series.get("dash") else ""
            elements.append(
                f'<polyline points="{points}" fill="none" stroke="{series["color"]}" '
                f'stroke-width="2.4" stroke-linejoin="round"{dash}/>'
            )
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
        legend_x = left + 20
        legend_y = panel_top + 32
        for series in panel["series"]:
            dash = f' stroke-dasharray="{series["dash"]}"' if series.get("dash") else ""
            elements.append(
                f'<line x1="{legend_x}" y1="{legend_y}" x2="{legend_x + 24}" '
                f'y2="{legend_y}" stroke="{series["color"]}" stroke-width="3"{dash}/>'
            )
            elements.append(
                f'<text x="{legend_x + 30}" y="{legend_y + 4}" font-family="sans-serif" '
                f'font-size="12" fill="#334155">{series["label"]}</text>'
            )
            legend_x += 32 + 7.2 * len(series["label"])
        elements.append(
            f'<text x="22" y="{panel_top + 20 + plot_height / 2}" text-anchor="middle" '
            f'font-family="sans-serif" font-size="13" fill="#334155" '
            f'transform="rotate(-90 22 {panel_top + 20 + plot_height / 2})">'
            f'{panel["ylabel"]}</text>'
        )
    # 共享时间轴。
    bottom = top_margin + panel_height * len(panels) - 18
    for time in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5):
        x_pixel = x_coord(time)
        elements.append(
            f'<text x="{x_pixel:.2f}" y="{bottom + 18}" text-anchor="middle" '
            f'font-family="sans-serif" font-size="12" fill="#334155">{time:.1f}</text>'
        )
    elements.append(
        f'<text x="{left + plot_width / 2}" y="{height - 8}" text-anchor="middle" '
        'font-family="sans-serif" font-size="14" fill="#334155">Time (s)</text>'
    )
    elements.append("</svg>")
    path.write_text("\n".join(elements) + "\n", encoding="utf-8")


def run_trajectory_experiment(
    adapter: TrajectoryAdapter | None = None,
    output_dir: Path | str | None = None,
) -> dict:
    """运行 FL Wheel Lift and Return 176 点实验并写 CSV/JSON/SVG。

    参数：
        adapter: 可选 TrajectoryAdapter；None 时新建。
        output_dir: 可选输出目录；None 时写入仓库 results/。
    返回：
        含验收指标、阶段/采样信息、错误与 SVG 路径的实验报告字典。
    """
    adapter = adapter or TrajectoryAdapter()
    directory = Path(output_dir) if output_dir is not None else ROOT / "results"
    directory.mkdir(parents=True, exist_ok=True)
    start = adapter.kinematics.forward_leg(0, INITIAL_HIP_RAD, INITIAL_KNEE_RAD)
    lifted = start.copy()
    lifted[2] += LIFT_HEIGHT_M
    # 末端误差要求 <1e-9 m；比 IK 默认 1e-6 m 更紧，只作用于本实验配置。
    overrides = {"free_axes_mask": 2, "ik": {"position_tolerance_m": 1e-10}}
    state = TrajectoryState(INITIAL_HIP_RAD, INITIAL_KNEE_RAD)
    rows: list[dict] = []
    failures: list[dict] = []
    for index in range(SAMPLE_COUNT):
        time_s = index * CONTROL_PERIOD_S
        phase = PHASES[-1]
        for candidate in PHASES:
            if time_s <= candidate[1] + candidate[2] + 1e-12:
                phase = candidate
                break
        phase_name, phase_start, phase_duration, from_height, to_height = phase
        local_time = max(0.0, time_s - phase_start)
        start_point = start.copy()
        start_point[2] += from_height
        end_point = start.copy()
        end_point[2] += to_height
        segment = {
            "start_m": start_point,
            "end_m": end_point,
            "duration_s": phase_duration,
        }
        try:
            result = adapter.step(
                0, segment, local_time, time_s, state, config=overrides
            )
        except TrajectoryError as exc:
            failures.append({
                "sample": index, "time_s": time_s, "status": exc.status,
                "status_name": exc.status_name, "ik_status": exc.ik_status,
                "ik_status_name": exc.ik_status_name,
            })
            raise RuntimeError(f"trajectory experiment failed at sample {index}: {exc}") from exc
        desired = result["desired_position_m"]
        achieved = result["achieved_position_m"]
        error_x_mm = float((achieved[0] - desired[0]) * 1000.0)
        error_y_mm = float((achieved[1] - desired[1]) * 1000.0)
        error_z_mm = float((achieved[2] - desired[2]) * 1000.0)
        constrained_error_mm = math.sqrt(error_x_mm * error_x_mm + error_z_mm * error_z_mm)
        row = {
            "sample": index,
            "time_s": time_s,
            "phase": phase_name,
            "relative_time_s": local_time,
            "target_x_m": float(desired[0]),
            "target_y_m": float(desired[1]),
            "target_z_m": float(desired[2]),
            "achieved_x_m": float(achieved[0]),
            "achieved_y_m": float(achieved[1]),
            "achieved_z_m": float(achieved[2]),
            "target_x_rel_mm": float((desired[0] - start[0]) * 1000.0),
            "target_y_rel_mm": float((desired[1] - start[1]) * 1000.0),
            "target_z_rel_mm": float((desired[2] - start[2]) * 1000.0),
            "achieved_x_rel_mm": float((achieved[0] - start[0]) * 1000.0),
            "achieved_y_rel_mm": float((achieved[1] - start[1]) * 1000.0),
            "achieved_z_rel_mm": float((achieved[2] - start[2]) * 1000.0),
            "error_x_mm": error_x_mm,
            "error_y_mm": error_y_mm,
            "error_z_mm": error_z_mm,
            "constrained_error_mm": constrained_error_mm,
            "desired_vx_mps": float(result["desired_velocity_mps"][0]),
            "desired_vy_mps": float(result["desired_velocity_mps"][1]),
            "desired_vz_mps": float(result["desired_velocity_mps"][2]),
            "desired_ax_mps2": float(result["desired_acceleration_mps2"][0]),
            "desired_ay_mps2": float(result["desired_acceleration_mps2"][1]),
            "desired_az_mps2": float(result["desired_acceleration_mps2"][2]),
            "desired_speed_mps": float(np.linalg.norm(result["desired_velocity_mps"])),
            "desired_acceleration_mps2": float(
                np.linalg.norm(result["desired_acceleration_mps2"])
            ),
            "hip_angle_rad": float(result["hip_angle_rad"]),
            "knee_angle_rad": float(result["knee_angle_rad"]),
            "hip_angle_deg": math.degrees(float(result["hip_angle_rad"])),
            "knee_angle_deg": math.degrees(float(result["knee_angle_rad"])),
            "hip_velocity_rad_s": float(result["hip_velocity_rad_s"]),
            "knee_velocity_rad_s": float(result["knee_velocity_rad_s"]),
            "hip_limit_rad_s": JOINT_SPEED_LIMIT_RAD_S,
            "knee_limit_rad_s": JOINT_SPEED_LIMIT_RAD_S,
            "ik_iterations": int(result["ik_iterations"]),
            "roundtrip_error_m": float(result["roundtrip_error_m"]),
            "trajectory_status": result["status_name"],
        }
        rows.append(row)

    if failures:
        raise RuntimeError(f"trajectory experiment had {len(failures)} failures")
    times = [row["time_s"] for row in rows]
    positions_path = directory / "wheelleg_trajectory_positions.svg"
    _write_multi_panel_svg(
        positions_path,
        "FL Wheel Lift and Return: target vs FK wheel center",
        times,
        [
            {
                "title": "X position relative to initial (mm)",
                "ylabel": "mm",
                "series": [
                    {"label": "target X", "color": "#1d4ed8",
                     "values": [row["target_x_rel_mm"] for row in rows]},
                    {"label": "FK X", "color": "#dc2626", "dash": "6 5",
                     "values": [row["achieved_x_rel_mm"] for row in rows]},
                ],
            },
            {
                "title": "Y position relative to initial (mm, free axis)",
                "ylabel": "mm",
                "series": [
                    {"label": "target Y", "color": "#047857",
                     "values": [row["target_y_rel_mm"] for row in rows]},
                    {"label": "FK Y", "color": "#d97706", "dash": "6 5",
                     "values": [row["achieved_y_rel_mm"] for row in rows]},
                ],
            },
            {
                "title": "Z position relative to initial (mm)",
                "ylabel": "mm",
                "series": [
                    {"label": "target Z", "color": "#1d4ed8",
                     "values": [row["target_z_rel_mm"] for row in rows]},
                    {"label": "FK Z", "color": "#dc2626", "dash": "6 5",
                     "values": [row["achieved_z_rel_mm"] for row in rows]},
                ],
            },
        ],
    )
    velocity_acceleration_path = directory / "wheelleg_trajectory_velocity_acceleration.svg"
    _write_multi_panel_svg(
        velocity_acceleration_path,
        "FL Wheel Lift and Return: planned wheel-center velocity and acceleration",
        times,
        [
            {
                "title": "Z velocity",
                "ylabel": "mm/s",
                "series": [
                    {"label": "desired vZ", "color": "#1d4ed8",
                     "values": [row["desired_vz_mps"] * 1000.0 for row in rows]},
                ],
            },
            {
                "title": "Z acceleration",
                "ylabel": "mm/s²",
                "series": [
                    {"label": "desired aZ", "color": "#7c3aed",
                     "values": [row["desired_az_mps2"] * 1000.0 for row in rows]},
                ],
            },
        ],
    )
    joint_angles_path = directory / "wheelleg_trajectory_joint_angles.svg"
    _write_multi_panel_svg(
        joint_angles_path,
        "FL Wheel Lift and Return: hip and knee joint angles",
        times,
        [
            {
                "title": "Hip and knee target angles",
                "ylabel": "deg",
                "series": [
                    {"label": "hip angle", "color": "#1d4ed8",
                     "values": [row["hip_angle_deg"] for row in rows]},
                    {"label": "knee angle", "color": "#dc2626",
                     "values": [row["knee_angle_deg"] for row in rows]},
                ],
            },
        ],
    )
    joint_velocities_path = directory / "wheelleg_trajectory_joint_velocities.svg"
    _write_multi_panel_svg(
        joint_velocities_path,
        "FL Wheel Lift and Return: adjacent-sample joint speeds and limits",
        times,
        [
            {
                "title": "Hip and knee angular velocity",
                "ylabel": "rad/s",
                "series": [
                    {"label": "hip speed", "color": "#1d4ed8",
                     "values": [row["hip_velocity_rad_s"] for row in rows]},
                    {"label": "knee speed", "color": "#dc2626",
                     "values": [row["knee_velocity_rad_s"] for row in rows]},
                ],
                "hlines": [
                    {"value": JOINT_SPEED_LIMIT_RAD_S, "color": "#64748b",
                     "label": "limit +12 rad/s"},
                    {"value": -JOINT_SPEED_LIMIT_RAD_S, "color": "#64748b",
                     "label": "limit -12 rad/s"},
                ],
            },
        ],
    )

    csv_path = directory / "wheelleg_trajectory.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    final_row = rows[-1]
    endpoint_error_m = math.sqrt(
        (final_row["achieved_x_m"] - start[0]) ** 2 +
        (final_row["achieved_z_m"] - start[2]) ** 2
    )
    initial_error_m = math.sqrt(
        (rows[0]["achieved_x_m"] - start[0]) ** 2 +
        (rows[0]["achieved_z_m"] - start[2]) ** 2
    )
    max_constrained_error_mm = max(row["constrained_error_mm"] for row in rows)
    max_fk_error_m = max(row["roundtrip_error_m"] for row in rows)
    max_hip_speed = max(abs(row["hip_velocity_rad_s"]) for row in rows)
    max_knee_speed = max(abs(row["knee_velocity_rad_s"]) for row in rows)
    max_hip_step = max(
        abs(rows[i]["hip_angle_rad"] - rows[i - 1]["hip_angle_rad"])
        for i in range(1, len(rows))
    )
    max_knee_step = max(
        abs(rows[i]["knee_angle_rad"] - rows[i - 1]["knee_angle_rad"])
        for i in range(1, len(rows))
    )
    hip_violations = sum(
        1 for row in rows if abs(row["hip_angle_rad"]) > HIP_LIMIT_RAD
    )
    knee_violations = sum(
        1 for row in rows if abs(row["knee_angle_rad"]) > KNEE_LIMIT_RAD
    )
    speed_violations = sum(
        1 for row in rows
        if abs(row["hip_velocity_rad_s"]) > JOINT_SPEED_LIMIT_RAD_S or
        abs(row["knee_velocity_rad_s"]) > JOINT_SPEED_LIMIT_RAD_S
    )
    knee_sign_switches = sum(
        1 for i in range(1, len(rows))
        if (rows[i]["knee_angle_rad"] < 0.0) !=
        (rows[i - 1]["knee_angle_rad"] < 0.0)
    )
    # 所有阶段边界上的目标速度与加速度应为零（C2 连续）。
    boundary_indices = (0, 25, 75, 100, 150, 175)
    max_boundary_speed = max(rows[i]["desired_speed_mps"] for i in boundary_indices)
    max_boundary_accel = max(
        rows[i]["desired_acceleration_mps2"] for i in boundary_indices
    )
    max_velocity_step = max(
        abs(rows[i]["desired_speed_mps"] - rows[i - 1]["desired_speed_mps"])
        for i in range(1, len(rows))
    )
    max_acceleration_step = max(
        abs(rows[i]["desired_acceleration_mps2"] -
            rows[i - 1]["desired_acceleration_mps2"])
        for i in range(1, len(rows))
    )
    initial_velocity_mps = float(rows[0]["desired_speed_mps"])
    final_velocity_mps = float(rows[-1]["desired_speed_mps"])
    initial_acceleration_mps2 = float(rows[0]["desired_acceleration_mps2"])
    final_acceleration_mps2 = float(rows[-1]["desired_acceleration_mps2"])
    report = {
        "schema": 1,
        "experiment": "FL Wheel Lift and Return",
        "control_period_s": CONTROL_PERIOD_S,
        "sample_count": len(rows),
        "duration_s": TOTAL_DURATION_S,
        "phases": [
            {"name": name, "start_s": start_s, "duration_s": duration_s,
             "from_height_mm": from_h * 1000.0, "to_height_mm": to_h * 1000.0}
            for name, start_s, duration_s, from_h, to_h in PHASES
        ],
        "initial_wheel_position_m": start.tolist(),
        "initial_hip_angle_rad": INITIAL_HIP_RAD,
        "initial_knee_angle_rad": INITIAL_KNEE_RAD,
        "initial_constraint_error_m": initial_error_m,
        "final_constraint_error_m": endpoint_error_m,
        "max_constrained_error_mm": max_constrained_error_mm,
        "max_roundtrip_error_m": max_fk_error_m,
        "max_hip_speed_rad_s": max_hip_speed,
        "max_knee_speed_rad_s": max_knee_speed,
        "joint_speed_limit_rad_s": JOINT_SPEED_LIMIT_RAD_S,
        "max_hip_step_rad": max_hip_step,
        "max_knee_step_rad": max_knee_step,
        "hip_position_limit_rad": HIP_LIMIT_RAD,
        "knee_position_limit_rad": KNEE_LIMIT_RAD,
        "hip_position_violations": hip_violations,
        "knee_position_violations": knee_violations,
        "joint_speed_violations": speed_violations,
        "knee_sign_switches": knee_sign_switches,
        "initial_target_speed_mps": initial_velocity_mps,
        "final_target_speed_mps": final_velocity_mps,
        "initial_target_acceleration_mps2": initial_acceleration_mps2,
        "final_target_acceleration_mps2": final_acceleration_mps2,
        "max_boundary_speed_mps": max_boundary_speed,
        "max_boundary_acceleration_mps2": max_boundary_accel,
        "max_adjacent_speed_step_mps": max_velocity_step,
        "max_adjacent_acceleration_step_mps2": max_acceleration_step,
        "ik_success_count": len(rows),
        "ik_success_rate": 1.0,
        "ik_iterations_total": sum(row["ik_iterations"] for row in rows),
        "ik_iterations_max": max(row["ik_iterations"] for row in rows),
        "final_hip_angle_rad": float(final_row["hip_angle_rad"]),
        "final_knee_angle_rad": float(final_row["knee_angle_rad"]),
        "final_y_drift_mm": float(final_row["achieved_y_rel_mm"]),
        "ik_position_tolerance_m": 1e-10,
        "free_axes_mask": 2,
        "trajectory_abi_version": 2,
        "initial_pose_validation": (
            "first success requires constrained FK(initial reference) to match target "
            "within config.ik.position_tolerance_m; mismatch returns initial_pose_mismatch"
        ),
        "joint_speed_time_reference": (
            "previous actual command time; effective dt = min(command dt, control_period_s); "
            "failure advances command time but keeps valid reference/success time"
        ),
        "dynamic_allocation_core": "verified zero by C++ native trajectory test",
        "artifacts": {
            "csv": "results/wheelleg_trajectory.csv",
            "report": "results/wheelleg_trajectory_report.json",
            "positions_svg": "results/wheelleg_trajectory_positions.svg",
            "velocity_acceleration_svg": "results/wheelleg_trajectory_velocity_acceleration.svg",
            "joint_angles_svg": "results/wheelleg_trajectory_joint_angles.svg",
            "joint_velocities_svg": "results/wheelleg_trajectory_joint_velocities.svg",
        },
    }
    report["passed"] = (
        len(rows) == SAMPLE_COUNT
        and initial_error_m < 1e-9
        and endpoint_error_m < 1e-9
        and abs(initial_velocity_mps) < 1e-12
        and abs(final_velocity_mps) < 1e-12
        and abs(initial_acceleration_mps2) < 1e-12
        and abs(final_acceleration_mps2) < 1e-12
        and max_boundary_speed < 1e-12
        and max_boundary_accel < 1e-12
        and max_constrained_error_mm < 0.1
        and max_fk_error_m < 1e-4
        and hip_violations == 0
        and knee_violations == 0
        and speed_violations == 0
        and knee_sign_switches == 0
    )
    report_path = directory / "wheelleg_trajectory_report.json"
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    return report


def main() -> int:
    """运行 FL Lift and Return 实验并打印报告。

    返回：
        通过返回0，否则返回1。
    """
    report = run_trajectory_experiment()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
