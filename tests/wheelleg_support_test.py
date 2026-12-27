"""D12 整机接触力、质心、支撑几何与实验结果 Python/MuJoCo 交叉验证。"""

from __future__ import annotations

import csv
import gc
import json
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.model import WheelLegModel  # noqa: E402
from hal.sim.wheelleg.support_geometry import SupportGeometryAdapter  # noqa: E402
from hal.sim.wheelleg.tracking_experiments import (  # noqa: E402
    SUPPORT_CONTACT_FORCE_THRESHOLD_N,
    run_tracking_experiments,
)


def check(condition: bool, message: str) -> None:
    """断言条件成立，否则抛出带说明的AssertionError。

    参数：
        condition: 必须为真的条件。
        message: 失败说明。
    """
    if not condition:
        raise AssertionError(message)


def _close(left: float, right: float, tolerance: float = 1e-12) -> bool:
    """比较两个浮点数在绝对容差内相等。

    参数：
        left: 左值。
        right: 右值。
        tolerance: 绝对容差。
    返回：
        差值不超过容差返回true。
    """
    return abs(left - right) <= tolerance


def test_support_geometry_math() -> None:
    """验证凸包四点/三点/退化状态与内正外负有符号稳定裕度。"""
    adapter = SupportGeometryAdapter()
    square = adapter.compute_polygon(
        [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]], 15
    )
    check(square["valid"] and not square["degenerate"] and
          square["vertex_count"] == 4 and _close(square["area_m2"], 4.0) and
          square["support_mask"] == 15, "four-point CCW square area4 valid")
    vertices = square["vertices"]
    for index in range(len(vertices)):
        start = vertices[index]
        end = vertices[(index + 1) % len(vertices)]
        following = vertices[(index + 2) % len(vertices)]
        cross = ((end[0] - start[0]) * (following[1] - start[1]) -
                 (end[1] - start[1]) * (following[0] - start[0]))
        check(cross > 0.0, "support hull vertices are counter-clockwise")
    interior = adapter.compute_static_stability_margin(square, [0.0, 0.0])
    boundary = adapter.compute_static_stability_margin(square, [1.0, 0.0])
    outside = adapter.compute_static_stability_margin(square, [2.0, 0.0])
    check(interior["valid"] and _close(interior["stability_margin_m"], 1.0) and
          interior["support_count"] == 4 and interior["support_mask"] == 15,
          "interior square margin +1m")
    check(boundary["valid"] and _close(boundary["stability_margin_m"], 0.0),
          "edge boundary margin exactly zero")
    check(outside["valid"] and _close(outside["stability_margin_m"], -1.0),
          "outside margin negative -1m, valid geometric polygon still")
    triangle = adapter.compute_polygon([[0.0, 0.0], [2.0, 0.0], [0.0, 2.0]], 7)
    triangle_state = adapter.compute_static_stability_margin(triangle, [0.5, 0.5])
    check(triangle["valid"] and triangle["vertex_count"] == 3 and
          _close(triangle["area_m2"], 2.0) and triangle_state["valid"] and
          _close(triangle_state["stability_margin_m"], 0.5),
          "non-collinear three-point triangle area/margin")
    cases = [
        ([], 0, 0, 0, 0),
        ([[0.5, -0.25]], 1, 1, 1, 1),
        ([[0.0, 0.0], [1.0, 0.0]], 3, 2, 2, 2),
        ([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]], 7, 3, 3, 2),
        ([[0.0, 0.0], [0.0, 0.0], [0.0, 0.0]], 7, 3, 1, 1),
    ]
    for points, mask, input_count, unique_count, vertex_count in cases:
        polygon = adapter.compute_polygon(points, mask)
        state = adapter.compute_static_stability_margin(polygon, [0.25, 0.5])
        check(not polygon["valid"] and polygon["degenerate"] and
              polygon["input_count"] == input_count and
              polygon["unique_count"] == unique_count and
              polygon["vertex_count"] == vertex_count and
              polygon["area_m2"] == 0.0 and polygon["support_mask"] == mask and
              not state["valid"] and state["stability_margin_m"] is None and
              state["support_area_m2"] == 0.0,
              f"degenerate support explicit invalid: {points}/{mask}")
    duplicates = adapter.compute_polygon(
        [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.0, 1.0]], 15
    )
    check(duplicates["valid"] and duplicates["unique_count"] == 4 and
          duplicates["vertex_count"] == 4 and _close(duplicates["area_m2"], 1.0),
          "repeated vertex deduplicated without changing area")
    print(
        "PASS D12 support math / 4/3 points, segment point empty, collinear, "
        "duplicates / inside +, boundary 0, outside negative / invalid margin None"
    )


def _raw_wheel_floor_forces(model) -> tuple[np.ndarray, np.ndarray, float, float]:
    """独立循环MuJoCo contact数组，累计轮地/非轮接法向力作交叉验证。

    参数：
        model: WheelLegModel实例。
    返回：
        (每轮轮地法向力, 每轮轮地接触点数, 非轮接触法向合力, 全部接触法向合)。
    """
    import mujoco

    wheel_forces = np.zeros(4, dtype=np.float64)
    wheel_counts = np.zeros(4, dtype=np.int64)
    non_wheel_force = 0.0
    all_force = 0.0
    for contact_index in range(int(model.data.ncon)):
        contact = model.data.contact[contact_index]
        geom1 = int(contact.geom1)
        geom2 = int(contact.geom2)
        force6 = np.zeros(6, dtype=np.float64)
        mujoco.mj_contactForce(model.model, model.data, contact_index, force6)
        normal = abs(float(force6[0]))
        all_force += normal
        wheel_index = model._wheel_collision_geom_to_index.get(geom1)
        other_geom = geom2
        if wheel_index is None:
            wheel_index = model._wheel_collision_geom_to_index.get(geom2)
            other_geom = geom1
        other_body = int(model.model.geom_bodyid[other_geom])
        if (wheel_index is not None and
                other_body not in model._robot_body_ids):
            wheel_forces[wheel_index] += normal
            wheel_counts[wheel_index] += 1
        else:
            non_wheel_force += normal
    return wheel_forces, wheel_counts, non_wheel_force, all_force


def test_observation_contact_and_com() -> None:
    """验证四轮法向力多接触点累计/排除非轮/零接触、非推进观察与双路径CoM。"""
    model = WheelLegModel()
    observation = model.observe()
    initial_time = float(model.data.time)
    qpos_before = np.asarray(model.data.qpos).copy()
    qvel_before = np.asarray(model.data.qvel).copy()
    repeated_a = model.observe()
    repeated_b = model.observe()
    check(float(model.data.time) == initial_time and
          np.array_equal(np.asarray(model.data.qpos), qpos_before) and
          np.array_equal(np.asarray(model.data.qvel), qvel_before),
          "D12 observe does not advance time or modify qpos/qvel")
    check(np.array_equal(observation.wheel_normal_force_n,
                         repeated_a.wheel_normal_force_n) and
          np.array_equal(repeated_a.wheel_normal_force_n,
                         repeated_b.wheel_normal_force_n) and
          np.array_equal(observation.wheel_contact_count,
                         repeated_a.wheel_contact_count) and
          np.array_equal(observation.com_world_m, repeated_b.com_world_m),
          "D12 repeated observation fields byte-identical at one state")
    raw_forces, raw_counts, non_wheel_force, all_force = _raw_wheel_floor_forces(model)
    check(np.array_equal(observation.wheel_contact_count, raw_counts) and
          np.all(raw_counts == 2) and
          np.allclose(observation.wheel_normal_force_n, raw_forces,
                      rtol=0.0, atol=1e-12) and
          _close(observation.total_normal_force_n, float(np.sum(raw_forces))) and
          observation.total_normal_force_n > 0.0 and
          non_wheel_force == 0.0 and _close(all_force, observation.total_normal_force_n),
          "D12 normal force equals independent per-contact MuJoCo normal sum; two contacts per wheel accumulate")
    check(observation.wheel_normal_force_n.shape == (4,) and
          observation.wheel_contact_count.shape == (4,) and
          observation.wheel_contact_center_world_m.shape == (4, 3) and
          np.isfinite(observation.wheel_contact_center_world_m).all() and
          np.array_equal(observation.wheel_contact_flags,
                         np.array([1, 1, 1, 1], dtype=np.int64)) and
          int(observation.wheel_contact_mask) == 15 and
          np.isfinite(observation.wheel_ground_gap_m).all(),
          "D12 fields finite and D11 contact flags/mask/gap preserved")
    mass_manual = float(np.sum(
        model.model.body_mass[model._robot_body_ids_array]
    ))
    com_manual = np.sum(
        np.asarray(model.data.xipos[model._robot_body_ids_array], dtype=np.float64) *
        model.model.body_mass[model._robot_body_ids_array, None], axis=0,
    ) / mass_manual
    subtree_truth = np.asarray(
        model.data.subtree_com[model._base_body_id], dtype=np.float64
    )
    base_position = np.asarray(
        model.data.qpos[model._base_qpos_adr:model._base_qpos_adr + 3],
        dtype=np.float64,
    )
    check(_close(observation.robot_mass_kg, mass_manual, 1e-14) and
          _close(observation.robot_mass_kg, 18.0377, 1e-9) and
          np.allclose(observation.com_world_m, com_manual, rtol=0.0, atol=1e-14) and
          np.allclose(observation.com_subtree_world_m, subtree_truth,
                      rtol=0.0, atol=1e-14) and
          observation.com_path_residual_m < 1e-8 and
          np.allclose(observation.com_projection_xy_m,
                      observation.com_world_m[:2], rtol=0.0, atol=1e-15) and
          _close(float(np.linalg.norm(observation.com_world_m - base_position)),
                 float(np.linalg.norm(observation.com_body_m)), 1e-12),
          "D12 CoM pathA body_mass*xipos equals pathB subtree_com <1e-8 and projection/body relation hold")

    # 抬高1m：无任何轮地接触，法向力/接触计数必须为零。
    base_z_address = model._base_qpos_adr + 2
    original_z = float(model.data.qpos[base_z_address])
    model.data.qpos[base_z_address] = original_z + 1.0
    no_contact = model.observe()
    check(np.array_equal(no_contact.wheel_normal_force_n, np.zeros(4)) and
          np.array_equal(no_contact.wheel_contact_count, np.zeros(4, dtype=np.int64)) and
          no_contact.total_normal_force_n == 0.0 and
          int(no_contact.wheel_contact_mask) == 0,
          "no wheel contact yields exactly zero normal forces/counts/total")
    # 降低0.26m：出现非轮部件的主动地面接触，但总法向力只累计轮碰撞圆柱。
    model.reset()
    model.data.qpos[base_z_address] = original_z - 0.26
    lowered = model.observe()
    raw_lowered, counts_lowered, non_wheel_lowered, all_lowered = (
        _raw_wheel_floor_forces(model)
    )
    check(non_wheel_lowered > 1.0 and
          all_lowered > lowered.total_normal_force_n + non_wheel_lowered * 0.5 and
          np.allclose(lowered.wheel_normal_force_n, raw_lowered,
                      rtol=0.0, atol=1e-10) and
          np.array_equal(lowered.wheel_contact_count, counts_lowered) and
          _close(lowered.total_normal_force_n, float(np.sum(raw_lowered))),
          "non-wheel body-floor contacts at lowered pose are excluded from per-wheel/total normal force")
    print(
        "PASS D12.1 normal forces / 4 independent cylinder geoms, two contacts/wheel "
        "accumulate, non-wheel floor load excluded, zero on no contact, observe non-advancing"
    )
    print(
        "PASS D12.2 CoM / pathA body_mass*xipos == pathB subtree_com residual "
        f"{observation.com_path_residual_m:.3e} m (<1e-8), world/body/XY projection finite"
    )
    del model
    gc.collect()


def test_results_and_figures() -> None:
    """验证603周期D12结果、审计参考数据、五组SVG、JSON、连续性及结论边界。"""
    report_path = ROOT / "results" / "wheelleg_tracking_report.json"
    if report_path.is_file():
        report = json.loads(report_path.read_text(encoding="utf-8"))
    else:
        report = {}
    if "support_analysis" not in report:
        report = run_tracking_experiments()
    check(report["passed"] is True, "D12 tracking report passed")
    acceptance = report["acceptance"]
    check(acceptance["static_free_normal_force_balance_within_1_percent"] and
          acceptance["static_free_normal_force_relative_error"] < 0.01 and
          acceptance["static_free_gravity_force_n"] > 0.0,
          "static free stance steady mean wheel normal forces within 1% of Mg")
    check(acceptance["com_path_residual_all_below_1e-8_m"] and
          acceptance["com_path_max_residual_m"] < 1e-8,
          "all three experiments CoM dual paths residual <1e-8m")
    check(acceptance["d12_normal_force_reference_all_match_0p01N"] and
          acceptance["d12_normal_force_reference_max_abs_difference_n"] < 0.01 and
          acceptance["d12_support_geometry_all_main_samples_valid"] and
          acceptance["d12_five_svg_generated"] and
          acceptance["d12_com_trajectory_continuous_all"] and
          max(acceptance["d12_com_max_control_step_m"].values()) < 0.01,
          "reference forces, valid polygons, continuous CoM and five figures all accepted")
    support = report["support_analysis"]
    support_disk = json.loads(
        (ROOT / "results" / "wheelleg_support_report.json").read_text(encoding="utf-8")
    )
    check(support == support_disk and support["schema"] == 1 and
          support["force_threshold_n"] == SUPPORT_CONTACT_FORCE_THRESHOLD_N == 1.0 and
          support["com_validation"]["passed"] and
          support["com_validation"]["continuity_passed"] and
          support["force_reference_all_match_0p01N"],
          "D12 JSON equals nested report and declares threshold/com/force validation")
    expected_counts = {
        "static_stance": 251, "fixed_lift": 176, "free_lift": 176
    }
    for name, count in expected_counts.items():
        experiment = report["experiments"][name]
        check(experiment["support_valid_samples"] == count and
              experiment["support_degenerate_samples"] == 0 and
              experiment["max_com_path_residual_m"] < 1e-8 and
              experiment["com_trajectory_continuous"],
              f"{name}: all {count} supports valid, no degenerate margin, CoM continuous")
    check(report["experiments"]["free_lift"]["support_mask_counts"] ==
          {"15": 93, "7": 83} and
          report["experiments"]["fixed_lift"]["support_mask_counts"] ==
          {"14": 101, "15": 75},
          "free RR-off samples83 use FL/FR/RL triangle mask7; fixed FL-off samples101 use mask14")
    phase = support["fl_normal_force_phases"]
    check(phase["initial_stance_sample_count"] == 16 and
          _close(phase["initial_stance_mean_n"], 44.702707189, 1e-6) and
          phase["hold_lifted_sample_count"] == 25 and
          _close(phase["hold_lifted_mean_n"], 83.260698456, 1e-6) and
          phase["hold_lifted_mean_n"] > 1.8 * phase["initial_stance_mean_n"],
          "FL load rises from 44.70N initial stance to 83.26N hold_lifted")
    for check_item in support["force_reference_checks"]:
        check(check_item["max_abs_difference_n"] < 0.01,
              f"normal force matches audit reference at {check_item['time_s']}s")
    expected_snapshots = {
        0.5: ([42.85, 38.29, 47.22, 49.07], 15, 4),
        1.04: ([8.27, 85.84, 88.54, 0.0], 7, 3),
        1.70: ([84.73, 42.96, 50.16, 0.0], 7, 3),
        2.0: ([80.99, 51.85, 45.06, 0.0], 7, 3),
        2.70: ([14.14, 81.53, 53.62, 55.99], 15, 4),
    }
    for snapshot in support["snapshots"]:
        expected_forces, mask, count = expected_snapshots[
            round(snapshot["target_time_s"], 2)
        ]
        check(all(_close(snapshot["wheel_normal_force_n"][index],
                         expected_forces[index], 0.01) for index in range(4)) and
              snapshot["support_mask"] == mask and
              snapshot["support_count"] == count and
              snapshot["support_polygon_valid"] and
              not snapshot["support_degenerate"] and
              snapshot["support_area_m2"] > 0.09 and
              snapshot["stability_margin_m"] > 0.014 and
              len(snapshot["support_polygon_vertices_xy_m"]) == count,
              f"snapshot at {snapshot['target_time_s']}s forces/mask/polygon/margin")
    # 初始CoM在去掉FL后的FR/RL/RR三角形外0.1417mm；向三角内部需后右移。
    geometry = support["fl_lift_com_geometry"]
    check(geometry["remaining_wheel_mask"] == 14 and
          geometry["remaining_wheels"] == ["FR", "RL", "RR"] and
          _close(geometry["initial_com_margin_m"], -0.00014170024024039434, 1e-12) and
          geometry["inward_unit_normal_xy"][0] < 0.0 and
          geometry["inward_unit_normal_xy"][1] < 0.0 and
          _close(geometry["minimum_inward_shift_m"], 0.00014170024024039434, 1e-12) and
          _close(geometry["suggested_shift_m"],
                 geometry["minimum_inward_shift_m"] + 0.005, 1e-12),
          "FL lift CoM geometry: initial CoM is 0.1417mm outside FR/RL/RR triangle; inside shift is rear-right")
    check(all(key in support["answers"] for key in (
        "why_FL_load_increases", "why_RR_lifts_first",
        "how_should_CoM_adjust_for_FL_lift",
    )) and len(support["verified_conclusions"]) >= 4 and
          len(support["still_hypotheses_or_limits"]) >= 3 and
          "quasi_static" in support["answers"]["how_should_CoM_adjust_for_FL_lift"]["status"],
          "D12 report answers three questions and separates verified evidence from hypotheses")
    with (ROOT / "results" / "wheelleg_tracking.csv").open(
        encoding="utf-8", newline=""
    ) as stream:
        rows = list(csv.DictReader(stream))
    counts = {}
    for row in rows:
        counts[row["experiment"]] = counts.get(row["experiment"], 0) + 1
        normal = np.array([
            float(row[f"wheel_normal_force_n_{wheel}"]) for wheel in range(4)
        ])
        contact_counts = np.array([
            int(row[f"wheel_contact_count_{wheel}"]) for wheel in range(4)
        ])
        mask = sum(
            1 << wheel for wheel in range(4)
            if normal[wheel] >= float(row["support_force_threshold_n"]) and
            contact_counts[wheel] > 0
        )
        check(np.isfinite(normal).all() and (normal >= 0.0).all() and
              np.all(contact_counts >= 0) and
              _close(float(row["total_normal_force_n"]), float(normal.sum()), 1e-9) and
              np.all(normal[contact_counts == 0] == 0.0) and
              int(row["support_mask"]) == mask and
              int(row["support_valid"]) == 1 and int(row["support_degenerate"]) == 0 and
              math.isfinite(float(row["stability_margin_m"])) and
              int(row["support_polygon_vertex_count"]) == int(row["support_count"]) and
              float(row["support_area_m2"]) > 0.0 and
              float(row["robot_mass_kg"]) > 0.0 and
              all(math.isfinite(float(row[f"com_world_{axis}_m"])) for axis in "xyz") and
              all(math.isfinite(float(row[f"com_body_{axis}_m"])) for axis in "xyz") and
              float(row["com_path_residual_m"]) < 1e-8 and
              _close(float(row["support_force_threshold_n"]), 1.0),
              "CSV D12 fields finite/consistent: per-wheel force, count, mask, CoM, support")
    check(counts == expected_counts and len(rows) == 603,
          "three D7 replays complete 603 D12 cycles (251+176+176)")
    artifacts = report["artifacts"]
    figure_titles = {
        "support_normal_forces_svg": "D12 four-wheel ground normal force",
        "support_com_svg": "center of mass XYZ",
        "support_polygons_svg": "five key times",
        "support_stability_margin_svg": "signed static stability margin",
        "support_synchronized_svg": "free-body synchronization",
    }
    for key, expected_title in figure_titles.items():
        relative = artifacts[key]
        path = ROOT / relative
        check(path.is_file() and relative.startswith("results/"),
              f"declared D12 SVG exists: {relative}")
        text = path.read_text(encoding="utf-8")
        root = ET.fromstring(text)
        minimum_curves = 5 if key == "support_polygons_svg" else 3
        check(root.tag.endswith("svg") and expected_title in text and
              (text.count("<polygon") + text.count("<polyline")) >= minimum_curves,
              f"D12 SVG XML/title/curves: {relative}")
    polygon_text = (ROOT / artifacts["support_polygons_svg"]).read_text(encoding="utf-8")
    check(all(label in polygon_text for label in (
        "t = 0.50 s", "t = 1.04 s", "t = 1.70 s", "t = 2.00 s", "t = 2.70 s",
        "initial stance", "RR first liftoff", "maximum body tilt",
        "hold-lifted end", "RR recontact", "mask 15", "mask 7",
        "S = +193.16 mm", "S = +15.00 mm", "S = +112.46 mm",
        "S = +118.53 mm", "S = +199.16 mm", "Quasi-static geometric margin only",
    )), "top-view figure plots five required moments and margins")
    sync_text = (ROOT / artifacts["support_synchronized_svg"]).read_text(encoding="utf-8")
    check(all(text in sync_text for text in (
        "base attitude", "four-wheel ground normal force",
        "four-wheel independent contact flags", "signed support stability margin",
        "hold_stance", "lift", "hold_lifted", "lower", "recover_stance",
        "FL retract start 0.52s", "RR liftoff 1.04s",
    )), "synchronized figure contains attitude, contact force, contact state and phases/events")
    print(
        "PASS D12.5 results / 603 cycles, audit forces at 0.50/1.04/1.70/2.70s, "
        "FL force 44.70->83.26N, CoM continuity, support masks and five SVG groups"
    )
    print(
        "PASS D12 acceptance / static free mean total normal "
        f"{support['static_free_balance']['mean_total_normal_force_n']:.6f}N vs Mg "
        f"{support['static_free_balance']['weight_n']:.6f}N relative error "
        f"{support['static_free_balance']['relative_error']:.3e}; CoM residual "
        f"{support['com_validation']['max_path_residual_m']:.3e}m"
    )


def main() -> int:
    """运行D12支撑几何/观测/实验产物全部Python回归。

    返回：
        通过返回0，否则抛出AssertionError。
    """
    test_support_geometry_math()
    test_observation_contact_and_com()
    test_results_and_figures()
    print(
        "PASS wheelleg support force / CoM / convex hull / static stability validation"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
