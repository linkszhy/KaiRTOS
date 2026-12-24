"""12-DOF 单腿逆运动学离线实验：FL 轮心保持 X、Z 抬高 100 mm（每步 1 mm）。

本模块只调用逆运动学 C ABI/Python 适配层，不修改 MuJoCo 动力学状态；
每步以上一次 IK 解作为参考，输出关节角、回代位置误差和 SVG 曲线。
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np

from .kinematics import KinematicsAdapter

ROOT = Path(__file__).resolve().parents[3]
LEG_INDEX = 0
DEFAULT_HIP_RAD = 0.550
DEFAULT_KNEE_RAD = -1.125
STEPS = 100
STEP_M = 0.001
FREE_Y_MASK = 2


def _write_svg(rows: list[dict], path: Path) -> None:
    """把每一步的髋/膝角度（度）绘制为轻量 SVG 曲线。

    参数：
        rows: 每一步实验记录，包含 step、hip_angle_deg、knee_angle_deg。
        path: 输出 SVG 文件路径。
    """
    width, height = 960, 560
    left, right, top, bottom = 78, 32, 58, 70
    plot_width = width - left - right
    plot_height = height - top - bottom
    values = [
        float(row["hip_angle_deg"]) for row in rows
    ] + [float(row["knee_angle_deg"]) for row in rows]
    min_value = math.floor(min(values) / 20.0) * 20.0
    max_value = math.ceil(max(values) / 20.0) * 20.0
    if max_value - min_value < 40.0:
        max_value = min_value + 40.0

    def x_coord(step: float) -> float:
        """把步数映射为 SVG 横坐标。

        参数：
            step: 0..100 的抬升步数。
        返回：
            SVG 像素横坐标。
        """
        return left + (step / STEPS) * plot_width

    def y_coord(value: float) -> float:
        """把角度值映射为 SVG 纵坐标。

        参数：
            value: 角度，单位度。
        返回：
            SVG 像素纵坐标。
        """
        return top + (max_value - value) / (max_value - min_value) * plot_height

    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<text x="480" y="30" text-anchor="middle" font-family="sans-serif" '
        'font-size="20" fill="#111">FL continuous wheel lift: 0 to 100 mm, 1 mm per step</text>',
        f'<rect x="{left}" y="{top}" width="{plot_width}" height="{plot_height}" '
        'fill="#fbfcfe" stroke="#cccccc"/>',
    ]
    tick = min_value
    while tick <= max_value + 1e-9:
        y_pixel = y_coord(tick)
        elements.append(
            f'<line x1="{left}" y1="{y_pixel:.2f}" x2="{left + plot_width}" '
            f'y2="{y_pixel:.2f}" stroke="#e2e8f0" stroke-width="1"/>'
        )
        elements.append(
            f'<text x="{left - 10}" y="{y_pixel + 4:.2f}" text-anchor="end" '
            f'font-family="sans-serif" font-size="13" fill="#334155">{tick:.0f}</text>'
        )
        tick += 20.0
    for step in range(0, STEPS + 1, 10):
        x_pixel = x_coord(step)
        elements.append(
            f'<line x1="{x_pixel:.2f}" y1="{top}" x2="{x_pixel:.2f}" '
            f'y2="{top + plot_height}" stroke="#e2e8f0" stroke-width="1"/>'
        )
        elements.append(
            f'<text x="{x_pixel:.2f}" y="{top + plot_height + 22}" '
            f'text-anchor="middle" font-family="sans-serif" font-size="13" '
            f'fill="#334155">{step}</text>'
        )
    for key, color, label in (
        ("hip_angle_deg", "#1d4ed8", "Hip angle (deg)"),
        ("knee_angle_deg", "#dc2626", "Knee angle (deg)"),
    ):
        points = " ".join(
            f'{x_coord(float(row["step"])):.2f},{y_coord(float(row[key])):.2f}'
            for row in rows
        )
        elements.append(
            f'<polyline points="{points}" fill="none" stroke="{color}" '
            'stroke-width="2.5" stroke-linejoin="round"/>'
        )
    elements.extend([
        f'<text x="{left + plot_width / 2}" y="{height - 20}" text-anchor="middle" '
        'font-family="sans-serif" font-size="15" fill="#334155">'
        'Target lift step (1 step = 1 mm)</text>',
        f'<text x="20" y="{top + plot_height / 2}" text-anchor="middle" '
        'font-family="sans-serif" font-size="15" fill="#334155" '
        f'transform="rotate(-90 20 {top + plot_height / 2})">Joint angle (deg)</text>',
        f'<line x1="{width - 260}" y1="{top + 16}" x2="{width - 232}" '
        f'y2="{top + 16}" stroke="#1d4ed8" stroke-width="3"/>',
        f'<text x="{width - 224}" y="{top + 21}" font-family="sans-serif" '
        'font-size="14" fill="#1d4ed8">Hip angle</text>',
        f'<line x1="{width - 260}" y1="{top + 40}" x2="{width - 232}" '
        f'y2="{top + 40}" stroke="#dc2626" stroke-width="3"/>',
        f'<text x="{width - 224}" y="{top + 45}" font-family="sans-serif" '
        'font-size="14" fill="#dc2626">Knee angle</text>',
        '</svg>',
    ])
    path.write_text("\n".join(elements) + "\n", encoding="utf-8")


def run_lift_experiment(
    adapter: KinematicsAdapter | None = None,
    output_dir: Path | str | None = None,
) -> dict:
    """运行 FL 连续抬轮 100 步实验并写 CSV/JSON/SVG 报告。

    参数：
        adapter: 可选 KinematicsAdapter；None 时使用默认构建动态库。
        output_dir: 可选输出目录；None 时使用仓库 results/。
    返回：
        含指标与通过状态的实验摘要字典。
    """
    adapter = adapter or KinematicsAdapter()
    directory = Path(output_dir) if output_dir is not None else ROOT / "results"
    directory.mkdir(parents=True, exist_ok=True)
    start = adapter.forward_leg(LEG_INDEX, DEFAULT_HIP_RAD, DEFAULT_KNEE_RAD)
    row_zero = {
        "step": 0,
        "target_x_m": float(start[0]),
        "target_y_m": float(start[1]),
        "target_z_m": float(start[2]),
        "achieved_x_m": float(start[0]),
        "achieved_y_m": float(start[1]),
        "achieved_z_m": float(start[2]),
        "y_delta_mm": 0.0,
        "z_lift_mm": 0.0,
        "hip_angle_rad": DEFAULT_HIP_RAD,
        "knee_angle_rad": DEFAULT_KNEE_RAD,
        "hip_angle_deg": math.degrees(DEFAULT_HIP_RAD),
        "knee_angle_deg": math.degrees(DEFAULT_KNEE_RAD),
        "position_error_mm": 0.0,
        "x_error_mm": 0.0,
        "iterations": 0,
    }
    rows = [row_zero]
    reference = np.array([DEFAULT_HIP_RAD, DEFAULT_KNEE_RAD], dtype=np.float64)
    constrained_mask = np.array([1.0, 0.0, 1.0])
    for step in range(1, STEPS + 1):
        target = start.copy()
        target[2] += STEP_M * step
        solution = adapter.inverse_leg_kinematics(
            LEG_INDEX, target, float(reference[0]), float(reference[1]),
            free_axes_mask=FREE_Y_MASK,
        )
        achieved = solution["achieved_position_m"]
        error_vector = (achieved - target) * constrained_mask
        position_error_mm = float(np.linalg.norm(error_vector) * 1000.0)
        hip = float(solution["hip_angle_rad"])
        knee = float(solution["knee_angle_rad"])
        rows.append({
            "step": step,
            "target_x_m": float(target[0]),
            "target_y_m": float(target[1]),
            "target_z_m": float(target[2]),
            "achieved_x_m": float(achieved[0]),
            "achieved_y_m": float(achieved[1]),
            "achieved_z_m": float(achieved[2]),
            "y_delta_mm": float((achieved[1] - start[1]) * 1000.0),
            "z_lift_mm": float((achieved[2] - start[2]) * 1000.0),
            "hip_angle_rad": hip,
            "knee_angle_rad": knee,
            "hip_angle_deg": math.degrees(hip),
            "knee_angle_deg": math.degrees(knee),
            "position_error_mm": position_error_mm,
            "x_error_mm": float(abs(achieved[0] - start[0]) * 1000.0),
            "iterations": int(solution["iterations"]),
        })
        reference = np.array([hip, knee], dtype=np.float64)

    csv_path = directory / "wheelleg_ik_lift.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    svg_path = directory / "wheelleg_ik_lift_angles.svg"
    _write_svg(rows, svg_path)

    max_error_mm = max(row["position_error_mm"] for row in rows)
    max_x_error_mm = max(row["x_error_mm"] for row in rows)
    max_y_drift_mm = max(abs(row["y_delta_mm"]) for row in rows)
    max_hip_step = max(
        abs(rows[i]["hip_angle_rad"] - rows[i - 1]["hip_angle_rad"])
        for i in range(1, len(rows))
    )
    max_knee_step = max(
        abs(rows[i]["knee_angle_rad"] - rows[i - 1]["knee_angle_rad"])
        for i in range(1, len(rows))
    )
    continuity_limit_rad = 0.05
    hip_values_rad = [row["hip_angle_rad"] for row in rows]
    knee_values_rad = [row["knee_angle_rad"] for row in rows]
    limit_violations = sum(
        1 for hip, knee in zip(hip_values_rad, knee_values_rad)
        if hip < -2.58 or hip > 2.58 or knee < -2.65 or knee > 2.65
    )
    report = {
        "schema": 1,
        "leg": "FL",
        "mode": "offline kinematic lift; no dynamic simulation modification",
        "step_count": STEPS,
        "rows_including_initial": len(rows),
        "step_mm": STEP_M * 1000.0,
        "solver_branch_switch_allowed": False,
        "solver_max_solution_delta_rad": 0.05,
        "start_position_m": start.tolist(),
        "target_x_fixed_m": float(start[0]),
        "free_axes": ["y"],
        "target_y_nominal_m": float(start[1]),
        "final_target_rise_mm": STEP_M * STEPS * 1000.0,
        "final_actual_rise_mm": float(rows[-1]["z_lift_mm"]),
        "max_position_error_mm": max_error_mm,
        "max_x_error_mm": max_x_error_mm,
        "max_y_drift_mm": max_y_drift_mm,
        "max_step_hip_rad": max_hip_step,
        "max_step_knee_rad": max_knee_step,
        "max_step_hip_deg": math.degrees(max_hip_step),
        "max_step_knee_deg": math.degrees(max_knee_step),
        "continuity_limit_rad": continuity_limit_rad,
        "hip_range_deg": [
            math.degrees(min(hip_values_rad)), math.degrees(max(hip_values_rad))
        ],
        "knee_range_deg": [
            math.degrees(min(knee_values_rad)), math.degrees(max(knee_values_rad))
        ],
        "knee_sign_switches": sum(
            1 for i in range(1, len(rows))
            if (rows[i]["knee_angle_rad"] < 0.0) !=
            (rows[i - 1]["knee_angle_rad"] < 0.0)
        ),
        "joint_limit_violations": limit_violations,
        "total_iterations": sum(row["iterations"] for row in rows),
        "max_iterations_per_step": max(row["iterations"] for row in rows),
        "artifacts": {
            "csv": "results/wheelleg_ik_lift.csv",
            "svg": "results/wheelleg_ik_lift_angles.svg",
            "report": "results/wheelleg_ik_lift_report.json",
        },
    }
    report["passed"] = (
        len(rows) == STEPS + 1
        and max_error_mm < 0.1
        and max_x_error_mm < 0.1
        and abs(report["final_actual_rise_mm"] - 100.0) < 0.1
        and max_hip_step < continuity_limit_rad
        and max_knee_step < continuity_limit_rad
        and limit_violations == 0
        and report["knee_sign_switches"] == 0
    )
    report_path = directory / "wheelleg_ik_lift_report.json"
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    return report


def main() -> int:
    """运行连续抬轮实验并打印关键指标与产物路径。

    返回：
        通过时返回 0，否则返回 1。
    """
    report = run_lift_experiment()
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
