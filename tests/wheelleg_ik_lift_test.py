"""验收 FL 轮心 X 固定、Z 每步 +1 mm 共抬升 100 mm 的连续 IK 实验。"""

from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    from hal.sim.wheelleg.ik_experiments import run_lift_experiment
except ImportError as exc:  # pragma: no cover - optional dependency path
    if os.environ.get("KAIRTOS_REQUIRE_SIM_DEPS") == "1":
        print(f"FAIL wheelleg IK lift test: missing dependency: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(f"SKIP wheelleg IK lift test: {exc}")
    raise SystemExit(0)


def check(condition, message):
    """断言条件，失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def main():
    """运行实验并验收步数、误差、Y 自由变化、连续性和限位。"""
    report = run_lift_experiment()
    check(report["passed"], f"lift report not passed: {report}")
    check(report["step_count"] == 100, "lift step count must be 100")
    check(report["rows_including_initial"] == 101, "lift rows must include initial + 100 steps")
    check(abs(report["final_target_rise_mm"] - 100.0) < 1e-9,
          "target rise must be 100 mm")
    check(abs(report["final_actual_rise_mm"] - 100.0) < 0.1,
          "actual wheel center rise must be 100 mm within 0.1 mm")
    check(report["max_position_error_mm"] < 0.1,
          "max constrained position error must be <0.1 mm")
    check(report["max_x_error_mm"] < 0.1,
          "FL target X must remain fixed within 0.1 mm")
    check(report["max_y_drift_mm"] > 0.0,
          "free Y must naturally vary with actual geometry")
    check(report["max_y_drift_mm"] < 1.0,
          "natural Y drift must stay small for this 100 mm motion")
    check(report["max_step_hip_rad"] < report["continuity_limit_rad"] and
          report["max_step_knee_rad"] < report["continuity_limit_rad"],
          "joint angle per-step change must show no branch jump")
    check(report["solver_branch_switch_allowed"] is False and
          report["solver_max_solution_delta_rad"] == 0.05,
          "lift must pass using default strict continuity solver settings")
    check(report["knee_sign_switches"] == 0,
          "continuity requires no knee sign switch")
    check(report["joint_limit_violations"] == 0,
          "lift must not emit out-of-limit joint angles")
    for artifact in (
        "results/wheelleg_ik_lift.csv",
        "results/wheelleg_ik_lift_angles.svg",
        "results/wheelleg_ik_lift_report.json",
    ):
        path = ROOT / artifact
        check(path.is_file() and path.stat().st_size > 100,
              f"missing lift artifact: {artifact}")
    svg = (ROOT / "results/wheelleg_ik_lift_angles.svg").read_text(encoding="utf-8")
    check(svg.count("<polyline") == 2, "SVG must contain hip and knee angle curves")
    check("Hip angle" in svg and "Knee angle" in svg, "SVG must label both joint curves")
    print(
        "PASS IK lift experiment / FL X fixed / 100 x 1 mm rise / "
        f"max_error={report['max_position_error_mm']:.3e} mm / "
        f"max_x_error={report['max_x_error_mm']:.3e} mm / "
        f"natural_y_drift={report['max_y_drift_mm']:.6f} mm / "
        f"max_step_hip={report['max_step_hip_deg']:.4f} deg / "
        f"max_step_knee={report['max_step_knee_deg']:.4f} deg / "
        f"knee_sign_switches={report['knee_sign_switches']}"
    )
    print(
        f"hip range={report['hip_range_deg'][0]:.3f}..{report['hip_range_deg'][1]:.3f} deg / "
        f"knee range={report['knee_range_deg'][0]:.3f}..{report['knee_range_deg'][1]:.3f} deg"
    )
    print("artifacts=results/wheelleg_ik_lift.csv, results/wheelleg_ik_lift_angles.svg, results/wheelleg_ik_lift_report.json")


if __name__ == "__main__":
    main()
