"""D12 整机接触力、质心、支撑几何与实验结果 Python/MuJoCo 交叉验证。"""

from __future__ import annotations

import csv
import copy
import gc
import io
import json
import math
import shutil
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import hal.sim.wheelleg.tracking_experiments as tracking_experiments_module  # noqa: E402
from hal.sim.wheelleg.model import (  # noqa: E402
    WheelLegModel,
    compute_wheel_support_mask,
)
from hal.sim.wheelleg.support_geometry import SupportGeometryAdapter  # noqa: E402
from hal.sim.wheelleg.tracking_experiments import (  # noqa: E402
    LIFT_DURATION_S,
    SUPPORT_CONTACT_FORCE_THRESHOLD_N,
    _build_support_analysis,
    _optional_margin_mm,
    _summarize_experiment,
    _support_polygon_for_row,
    _write_dashboard_svg,
    _write_support_polygon_svg,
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
          np.array_equal(observation.wheel_vertical_support_force_n,
                         repeated_a.wheel_vertical_support_force_n) and
          observation.wheel_support_mask == repeated_a.wheel_support_mask and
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
    check(np.allclose(observation.wheel_vertical_support_force_n,
                      observation.wheel_normal_force_n, rtol=0.0, atol=1e-12) and
          _close(observation.total_vertical_support_force_n,
                 float(np.sum(observation.wheel_vertical_support_force_n))) and
          np.allclose(observation.wheel_ground_support_force_n,
                      observation.wheel_normal_force_n, rtol=0.0, atol=1e-12) and
          _close(observation.total_ground_support_force_n,
                 float(np.sum(observation.wheel_ground_support_force_n))) and
          observation.wheel_support_mask == 15 and
          np.array_equal(observation.wheel_support_contact_center_world_m,
                         observation.wheel_contact_center_world_m),
          "flat-floor vertical support force equals normal magnitude and all four wheels qualify")
    check(observation.wheel_normal_force_n.shape == (4,) and
          observation.wheel_contact_count.shape == (4,) and
          observation.wheel_vertical_support_force_n.shape == (4,) and
          observation.wheel_ground_support_force_n.shape == (4,) and
          observation.wheel_contact_center_world_m.shape == (4, 3) and
          observation.wheel_support_contact_center_world_m.shape == (4, 3) and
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
          no_contact.total_vertical_support_force_n == 0.0 and
          no_contact.total_ground_support_force_n == 0.0 and
          no_contact.wheel_support_mask == 0 and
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
          _close(lowered.total_normal_force_n, float(np.sum(raw_lowered))) and
          np.allclose(lowered.wheel_vertical_support_force_n, raw_lowered,
                      rtol=0.0, atol=1e-10) and
          np.allclose(lowered.wheel_ground_support_force_n, raw_lowered,
                      rtol=0.0, atol=1e-10) and
          lowered.wheel_support_mask == 15,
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


def test_wall_contact_is_not_ground_support() -> None:
    """构造四轮腾空但FL侧碰竖直墙的场景，验证法向力与地面支撑mask分离。"""
    from hal.sim.wheelleg.constants import SCENE_12DOF_XML

    scene = SCENE_12DOF_XML.resolve()
    temp_path = None
    model = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", suffix=".xml",
            prefix="_wheelleg_d12_wall_", dir=str(scene.parent), delete=False
        ) as stream:
            temp_path = Path(stream.name)
            wall_geom = (
                "    <geom name='d12_test_wall' type='box' "
                "pos='0.4705 0.1969 0.45' size='0.02 0.12 0.5' "
                "condim='1' priority='1' friction='0 0 0'/>\n"
                "  </worldbody>"
            )
            stream.write(
                scene.read_text(encoding="utf-8").replace(
                    "</worldbody>", wall_geom
                )
            )
            temp_path = Path(stream.name)
        model = WheelLegModel(scene_xml=temp_path)
        original_z = float(model.data.qpos[model._base_qpos_adr + 2])
        model.data.qpos[model._base_qpos_adr + 2] = original_z + 0.04
        observation = model.observe()
        gaps_mm = observation.wheel_geom_ground_gap_m * 1000.0
        check(np.all(gaps_mm > 30.0) and
              (int(observation.wheel_contact_mask) & 1) == 1 and
              observation.wheel_contact_count[0] == 2 and
              observation.wheel_normal_force_n[0] > 1.0 and
              np.all(observation.wheel_normal_force_n[1:] == 0.0),
              "four wheels airborne >30mm; FL cylinder has two horizontal wall contacts with >1N normal magnitude")
        check(abs(float(observation.wheel_vertical_support_force_n[0])) < 1e-9 and
              abs(float(observation.total_vertical_support_force_n)) < 1e-9 and
              abs(float(observation.wheel_ground_support_force_n[0])) < 1e-9 and
              abs(float(observation.total_ground_support_force_n)) < 1e-9 and
              observation.wheel_support_mask == 0 and
              np.array_equal(observation.wheel_support_contact_center_world_m,
                             np.zeros((4, 3))) and
              observation.total_normal_force_n > 1.0,
              "horizontal wall normal has zero vertical support component and is excluded from wheel_support_mask")
        print(
            "PASS P1-3 wall contact / FL gap "
            f"{gaps_mm[0]:.2f}mm, normal {observation.wheel_normal_force_n[0]:.3f}N, "
            "vertical support 0N, wheel_support_mask=0, D11 contact mask preserved"
        )
    finally:
        if model is not None:
            del model
        gc.collect()
        if temp_path is not None:
            temp_path.unlink(missing_ok=True)


def test_mixed_ground_wall_support_uses_ground_component() -> None:
    """P2-1：FL同时接地和撞墙时，总竖直合力与仅向上地表支撑力分开且mask按后者。"""
    # 解析判据：总竖直合力只有0.947N(<1N)，但向上地表分力86.436N>1N必须保留。
    upward_ground = np.array([86.436, 0.0, 0.0, 0.0])
    total_vertical = np.array([0.947, 0.0, 0.0, 0.0])
    upward_counts = np.array([2, 0, 0, 0], dtype=np.int64)
    check(total_vertical[0] < 1.0 and upward_ground[0] > 1.0 and
          compute_wheel_support_mask(upward_ground, upward_counts, 1.0) == 1 and
          compute_wheel_support_mask(total_vertical, upward_counts, 1.0) == 0,
          "synthetic opposing wall friction: mask uses upward ground support, not total vertical sum")
    from hal.sim.wheelleg.constants import SCENE_12DOF_XML

    scene = SCENE_12DOF_XML.resolve()
    temp_path = None
    model = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", suffix=".xml",
            prefix="_wheelleg_d12_mixed_", dir=str(scene.parent), delete=False
        ) as stream:
            temp_path = Path(stream.name)
            wall_geom = (
                "    <geom name='d12_mixed_wall' type='box' "
                "pos='0.4905 0.1969 0.42' size='0.02 0.12 0.5' "
                "priority='1' friction='2 0.05 0.01'/>\n"
                "  </worldbody>"
            )
            stream.write(
                scene.read_text(encoding="utf-8").replace(
                    "</worldbody>", wall_geom
                )
            )
            temp_path = Path(stream.name)
        model = WheelLegModel(scene_xml=temp_path)
        original_z = float(model.data.qpos[model._base_qpos_adr + 2])
        original_x = float(model.data.qpos[model._base_qpos_adr])
        model.data.qpos[model._base_qpos_adr + 2] = original_z + 0.004
        model.data.qpos[model._base_qpos_adr] = original_x + 0.002
        mixed = model.observe()
        check(np.all(np.asarray(mixed.wheel_geom_ground_gap_m) * 1000.0 < 0.0) and
              (int(mixed.wheel_contact_mask) & 1) == 1 and
              mixed.wheel_contact_count[0] > 2 and
              float(mixed.wheel_ground_support_force_n[0]) > 1.0 and
              float(mixed.wheel_vertical_support_force_n[0]) > 1.0 and
              float(mixed.wheel_ground_support_force_n[0]) >
              float(mixed.wheel_vertical_support_force_n[0]) + 1.0 and
              (mixed.wheel_support_mask & 1) == 1 and
              mixed.wheel_ground_support_force_n[0] !=
              mixed.wheel_vertical_support_force_n[0],
              "physical mixed FL floor+wall: ground support and all-environment vertical force differ; FL mask retained by ground contribution")
        print(
            "PASS P2-1 mixed floor+wall / FL normal "
            f"{mixed.wheel_normal_force_n[0]:.3f}N, all-env vertical "
            f"{mixed.wheel_vertical_support_force_n[0]:.3f}N, upward-ground support "
            f"{mixed.wheel_ground_support_force_n[0]:.3f}N, wheel_support_mask "
            f"0x{mixed.wheel_support_mask:x}; opposing synthetic 0.947N ignored, 86.436N ground retained"
        )
    finally:
        if model is not None:
            del model
        gc.collect()
        if temp_path is not None:
            temp_path.unlink(missing_ok=True)


def _load_report_rows_and_experiments() -> tuple[dict, dict[str, list[dict]], dict]:
    """读取当前D12结果并把CSV数值列还原为float，供数据变化一致性测试。

    返回：
        (当前主报告, 三实验逐周期行映射, 三实验摘要副本)。
    """
    report_path = ROOT / "results" / "wheelleg_tracking_report.json"
    report = json.loads(report_path.read_text(encoding="utf-8"))
    text_fields = {"experiment", "phase", "tracking_status", "trajectory_status"}
    rows_by_name: dict[str, list[dict]] = {
        "static_stance": [], "fixed_lift": [], "free_lift": []
    }
    with (ROOT / "results" / "wheelleg_tracking.csv").open(
        encoding="utf-8", newline=""
    ) as stream:
        for raw in csv.DictReader(stream):
            row = {}
            for key, value in raw.items():
                if key in text_fields:
                    row[key] = value
                elif value == "":
                    row[key] = None
                else:
                    row[key] = float(value)
            rows_by_name[row["experiment"]].append(row)
    return report, rows_by_name, copy.deepcopy(report["experiments"])


def _apply_mutated_support(
    row: dict, mask: int, support_geometry: SupportGeometryAdapter
) -> None:
    """把一行实验数据改为给定地面支撑mask并同步重算其凸包/裕度字段。

    参数：
        row: 可变实验行（数值为Python float）。
        mask: 新的wheel_support_mask/support_mask。
        support_geometry: C++支撑几何Python适配器。
    """
    for wheel in range(4):
        if mask & (1 << wheel):
            row[f"wheel_vertical_support_force_n_{wheel}"] = max(
                float(row[f"wheel_vertical_support_force_n_{wheel}"]), 1.0
            )
            row[f"wheel_ground_support_force_n_{wheel}"] = max(
                float(row[f"wheel_ground_support_force_n_{wheel}"]), 1.0
            )
            row[f"wheel_normal_force_n_{wheel}"] = max(
                float(row[f"wheel_normal_force_n_{wheel}"]), 1.0
            )
        else:
            row[f"wheel_vertical_support_force_n_{wheel}"] = min(
                float(row[f"wheel_vertical_support_force_n_{wheel}"]), 0.5
            )
            row[f"wheel_ground_support_force_n_{wheel}"] = min(
                float(row[f"wheel_ground_support_force_n_{wheel}"]), 0.5
            )
            row[f"wheel_normal_force_n_{wheel}"] = min(
                float(row[f"wheel_normal_force_n_{wheel}"]), 0.5
            )
    row["wheel_support_mask"] = int(mask)
    row["support_mask"] = int(mask)
    row["total_vertical_support_force_n"] = float(sum(
        row[f"wheel_vertical_support_force_n_{wheel}"] for wheel in range(4)
    ))
    row["total_ground_support_force_n"] = float(sum(
        row[f"wheel_ground_support_force_n_{wheel}"] for wheel in range(4)
    ))
    row["total_normal_force_n"] = float(sum(
        row[f"wheel_normal_force_n_{wheel}"] for wheel in range(4)
    ))
    polygon, state, _, _ = _support_polygon_for_row(row, support_geometry)
    row["support_count"] = int(state["support_count"])
    row["support_area_m2"] = float(state["support_area_m2"])
    row["support_valid"] = int(bool(state["valid"]))
    row["support_degenerate"] = int(bool(polygon["degenerate"]))
    row["support_polygon_vertex_count"] = int(polygon["vertex_count"])
    row["stability_margin_m"] = state["stability_margin_m"]


def _support_panels(rows_by_name: dict[str, list[dict]]) -> list[dict]:
    """构造与结果图4相同的三项实验S(mm) dashboard面板，供退化渲染测试。

    参数：
        rows_by_name: 三实验逐周期行映射。
    返回：
        供_write_dashboard_svg使用的三面板列表，无效裕度保持None。
    """
    return [
        {
            "title": f"{name}: margin rendering test",
            "ylabel": "S (mm)",
            "times": [float(row["time_s"]) for row in rows_by_name[name]],
            "series": [{
                "label": "signed margin",
                "color": "#7c3aed",
                "values": [
                    _optional_margin_mm(row["stability_margin_m"])
                    for row in rows_by_name[name]
                ],
            }],
            "hlines": [{
                "value": 0.0, "label": "boundary", "color": "#64748b",
            }],
        }
        for name in ("static_stance", "fixed_lift", "free_lift")
    ]


def test_degenerate_support_report_generation() -> None:
    """P1-1：两轮/单轮/腾空/共线都必须可生成JSON(null)、CSV(空值)、SVG(断线)。"""
    report, rows_by_name, experiments = _load_report_rows_and_experiments()
    support_geometry = SupportGeometryAdapter()
    gravity = float(report["model"]["gravity_magnitude_mps2"])
    target_index = min(
        range(len(rows_by_name["free_lift"])),
        key=lambda index: abs(
            float(rows_by_name["free_lift"][index]["time_s"]) - 1.04
        ),
    )
    target_time = float(rows_by_name["free_lift"][target_index]["time_s"])
    scenarios = [
        ("two_wheel", 0b0011, 2, 2),
        ("single_wheel", 0b0001, 1, 1),
        ("airborne", 0, 0, 0),
        ("collinear", 0b0111, 3, 2),
    ]
    for scenario, mask, expected_count, expected_vertices in scenarios:
        mutated = copy.deepcopy(rows_by_name)
        row = mutated["free_lift"][target_index]
        if scenario == "collinear":
            for wheel, x_value in ((0, -0.10), (1, 0.10), (2, 0.30)):
                row[f"wheel_support_contact_center_world_x_m_{wheel}"] = x_value
                row[f"wheel_support_contact_center_world_y_m_{wheel}"] = 0.05
        _apply_mutated_support(row, mask, support_geometry)
        mutated_experiments = copy.deepcopy(experiments)
        mutated_experiments["free_lift"] = _summarize_experiment(
            mutated["free_lift"], LIFT_DURATION_S
        )
        support_report = _build_support_analysis(
            mutated_experiments, mutated, gravity, {"events": {}}
        )
        strict_text = json.dumps(support_report, allow_nan=False)
        parsed = json.loads(strict_text)
        snapshot = min(
            parsed["snapshots"],
            key=lambda item: abs(item["actual_time_s"] - target_time),
        )
        check(snapshot["stability_margin_m"] is None and
              snapshot["support_polygon_valid"] is False and
              snapshot["support_degenerate"] is True and
              snapshot["support_mask"] == mask and
              snapshot["support_count"] == expected_count and
              len(snapshot["support_polygon_vertices_xy_m"]) == expected_vertices and
              snapshot["support_area_m2"] == 0.0 and
              "null" in strict_text and
              "NaN" not in strict_text and "Infinity" not in strict_text,
              f"{scenario}: invalid margin is JSON null (not0), polygon degenerate")
        # CSV必须留空，而不是0或字符串None/nan。
        output = io.StringIO()
        csv_writer = csv.DictWriter(output, fieldnames=list(row.keys()))
        csv_writer.writeheader()
        csv_writer.writerows(mutated["free_lift"])
        parsed_rows = list(csv.DictReader(io.StringIO(output.getvalue())))
        mutated_csv_row = min(
            parsed_rows,
            key=lambda item: abs(float(item["time_s"]) - target_time),
        )
        check(mutated_csv_row["stability_margin_m"] == "",
              f"{scenario}: CSV invalid margin remains empty")
        with tempfile.TemporaryDirectory(
            prefix="wheelleg_degenerate_report_", dir=str(ROOT / "build")
        ) as temp_name:
            output_dir = Path(temp_name)
            margin_path = output_dir / "margin.svg"
            _write_dashboard_svg(
                margin_path, "Degenerate support rendering", _support_panels(mutated)
            )
            margin_text = margin_path.read_text(encoding="utf-8")
            ET.fromstring(margin_text)
            check("nan" not in margin_text.lower() and
                  margin_text.count("<polyline") > 3,
                  f"{scenario}: margin SVG breaks curve over invalid sample without NaN")
            polygon_path = output_dir / "polygons.svg"
            _write_support_polygon_svg(polygon_path, parsed["snapshots"])
            polygon_text = polygon_path.read_text(encoding="utf-8")
            ET.fromstring(polygon_text)
            check("DEGENERATE" in polygon_text and
                  "nan" not in polygon_text.lower() and
                  "S = invalid" in polygon_text,
                  f"{scenario}: top-view SVG renders invalid support without fake zero margin")
    print(
        "PASS P1-1 degenerate report / two-wheel segment, single point, airborne empty, "
        "collinear hull / JSON null, CSV blank, SVG invalid interval break without zero substitution"
    )


def test_data_driven_report_consistency() -> None:
    """P1-2：改输入后文字/事件/已证实结论随数据变化；相反结果不得被硬编码覆盖。"""
    report, original_rows, original_experiments = _load_report_rows_and_experiments()
    support_geometry = SupportGeometryAdapter()
    gravity = float(report["model"]["gravity_magnitude_mps2"])

    def build(rows_by_name: dict[str, list[dict]], experiments: dict) -> dict:
        """重建自由实验摘要并生成D12分析，保持其它两实验不变。

        参数：
            rows_by_name: 可变三实验逐周期行。
            experiments: 三实验摘要副本。
        返回：
            新的D12分析报告。
        """
        experiments["free_lift"] = _summarize_experiment(
            rows_by_name["free_lift"], LIFT_DURATION_S
        )
        return _build_support_analysis(
            experiments, rows_by_name, gravity, {"events": {}}
        )

    # 1) 将1.04s FL 8.27N改为12.27N，同时FR减4.0N保持轮地总力不变。
    changed_rows = copy.deepcopy(original_rows)
    changed_experiments = copy.deepcopy(original_experiments)
    row_at_liftoff = min(
        changed_rows["free_lift"],
        key=lambda row: abs(float(row["time_s"]) - 1.04),
    )
    old_fl = float(row_at_liftoff["wheel_normal_force_n_0"])
    old_fr = float(row_at_liftoff["wheel_normal_force_n_1"])
    row_at_liftoff["wheel_normal_force_n_0"] = 12.27
    row_at_liftoff["wheel_normal_force_n_1"] = old_fr - (12.27 - old_fl)
    row_at_liftoff["wheel_vertical_support_force_n_0"] = 12.27
    row_at_liftoff["wheel_vertical_support_force_n_1"] = old_fr - (12.27 - old_fl)
    row_at_liftoff["wheel_ground_support_force_n_0"] = 12.27
    row_at_liftoff["wheel_ground_support_force_n_1"] = old_fr - (12.27 - old_fl)
    row_at_liftoff["total_normal_force_n"] = sum(
        float(row_at_liftoff[f"wheel_normal_force_n_{wheel}"]) for wheel in range(4)
    )
    row_at_liftoff["total_vertical_support_force_n"] = sum(
        float(row_at_liftoff[f"wheel_vertical_support_force_n_{wheel}"])
        for wheel in range(4)
    )
    row_at_liftoff["total_ground_support_force_n"] = sum(
        float(row_at_liftoff[f"wheel_ground_support_force_n_{wheel}"])
        for wheel in range(4)
    )
    changed_report = build(changed_rows, changed_experiments)
    changed_text = json.dumps(changed_report, ensure_ascii=False, allow_nan=False)
    first_liftoff = changed_report["event_detection"]["first_liftoff"]
    snapshot_at_liftoff = min(
        changed_report["snapshots"],
        key=lambda item: abs(item["actual_time_s"] - first_liftoff["time_s"]),
    )
    check(_close(snapshot_at_liftoff["wheel_normal_force_n"][0], 12.27, 1e-12) and
          _close(snapshot_at_liftoff["wheel_vertical_support_force_n"][0],
                 12.27, 1e-12) and
          _close(snapshot_at_liftoff["wheel_normal_force_n"][1],
                 old_fr - (12.27 - old_fl), 1e-12) and
          "12.270N" in changed_report["answers"]["why_first_liftoff_wheel"]["evidence"][1] and
          "First liftoff is RR at 1.040s with normal force" in
          changed_report["answers"]["why_first_liftoff_wheel"]["observed"] and
          "8.27N" not in json.dumps(changed_report["answers"], ensure_ascii=False) and
          "8.270N" not in changed_text,
          "changing FL force at1.04s changes JSON, snapshot and generated text; old8.27 oracle absent")

    # 2) 反例：hold_lifted期间FL均值降到20N，低于初始站立；报告必须推翻载荷增加假设。
    opposite_rows = copy.deepcopy(original_rows)
    opposite_experiments = copy.deepcopy(original_experiments)
    hold_rows = [
        row for row in opposite_rows["free_lift"]
        if row["phase"] == "hold_lifted"
    ]
    for row in hold_rows:
        old_vertical = float(row["wheel_vertical_support_force_n_0"])
        old_ground = float(row["wheel_ground_support_force_n_0"])
        old_normal = float(row["wheel_normal_force_n_0"])
        row["wheel_normal_force_n_0"] = 20.0
        row["wheel_vertical_support_force_n_0"] = 20.0
        row["wheel_ground_support_force_n_0"] = 20.0
        row["total_normal_force_n"] = float(row["total_normal_force_n"]) - old_normal + 20.0
        row["total_vertical_support_force_n"] = (
            float(row["total_vertical_support_force_n"]) - old_vertical + 20.0
        )
        row["total_ground_support_force_n"] = (
            float(row["total_ground_support_force_n"]) - old_ground + 20.0
        )
    opposite_report = build(opposite_rows, opposite_experiments)
    phase = opposite_report["fl_normal_force_phases"]
    opposite_answer = opposite_report["answers"]["why_FL_load_increases"]
    opposite_verified = " ".join(opposite_report["verified_conclusions"])
    check(phase["load_increased"] is False and
          phase["hold_lifted_mean_n"] < phase["initial_stance_mean_n"] and
          phase["increase_ratio"] < 1.0 and
          "falls" in opposite_answer["observed"] and
          opposite_answer["status"] ==
          "hypothesis_not_supported_by_observed_force_and_com_direction" and
          "not supported" in opposite_verified.lower() and
          "rises by +86.25%" not in json.dumps(opposite_report, ensure_ascii=False),
          "opposite FL load data refutes increase hypothesis instead of repeating hard-coded conclusion")

    # 3) 事件检测：把FL在第0.60s短暂接触丢失，并在另一时刻制造新的最大倾角。
    event_rows = copy.deepcopy(original_rows)
    event_experiments = copy.deepcopy(original_experiments)
    early_row = min(
        event_rows["free_lift"], key=lambda row: abs(float(row["time_s"]) - 0.60)
    )
    early_previous = event_rows["free_lift"][
        event_rows["free_lift"].index(early_row) - 1
    ]
    check(int(early_previous["wheel_contact_0"]) == 1 and
          int(early_row["wheel_contact_0"]) == 1,
          "precondition for temporary FL liftoff event")
    early_row["wheel_contact_0"] = 0
    early_row["wheel_contact_mask"] = int(early_row["wheel_contact_mask"]) & ~1
    _apply_mutated_support(
        early_row, int(early_row["wheel_support_mask"]) & ~1, support_geometry
    )
    early_row["wheel_normal_force_n_0"] = 0.0
    early_row["wheel_vertical_support_force_n_0"] = 0.0
    early_row["wheel_ground_support_force_n_0"] = 0.0
    early_row["total_normal_force_n"] = sum(
        float(early_row[f"wheel_normal_force_n_{wheel}"]) for wheel in range(4)
    )
    early_row["total_vertical_support_force_n"] = sum(
        float(early_row[f"wheel_vertical_support_force_n_{wheel}"])
        for wheel in range(4)
    )
    early_row["total_ground_support_force_n"] = sum(
        float(early_row[f"wheel_ground_support_force_n_{wheel}"])
        for wheel in range(4)
    )
    tilt_row = min(
        event_rows["free_lift"], key=lambda row: abs(float(row["time_s"]) - 1.60)
    )
    old_max_tilt = max(
        float(row["base_tilt_rad"]) for row in event_rows["free_lift"]
    )
    tilt_row["base_tilt_rad"] = old_max_tilt + 0.10
    event_report = build(event_rows, event_experiments)
    detected = event_report["event_detection"]
    check(detected["first_liftoff"]["wheel_name"] == "FL" and
          _close(detected["first_liftoff"]["time_s"], float(early_row["time_s"]), 1e-12) and
          _close(detected["first_recontact"]["time_s"],
                 float(event_rows["free_lift"][
                     event_rows["free_lift"].index(early_row) + 1
                 ]["time_s"]), 1e-12) and
          _close(detected["max_body_tilt"]["time_s"], float(tilt_row["time_s"]), 1e-12) and
          "not RR" in " ".join(event_report["verified_conclusions"]) and
          event_report["answers"]["why_first_liftoff_wheel"]["first_liftoff_wheel"] == "FL" and
          "refuted" in " ".join(event_report["verified_conclusions"]) and
          all("RR first liftoff" not in json.dumps(item, ensure_ascii=False)
              for item in event_report["answers"].values()) and
          all("t = 1.70 s" not in json.dumps(item, ensure_ascii=False)
              for item in [event_report["snapshots"]]),
          "changed contact/tilt data relocates liftoff/recontact/max-tilt and refutes 'RR first' narrative")
    # 4) 初始时刻缺RR有效支撑：敏感性不得用零坐标构造假想三支撑三角形。
    missing_rows = copy.deepcopy(original_rows)
    missing_experiments = copy.deepcopy(original_experiments)
    early_initial = min(
        missing_rows["free_lift"],
        key=lambda row: abs(float(row["time_s"]) - 0.20),
    )
    reduced_mask = int(early_initial["wheel_support_mask"]) & ~0b1000
    _apply_mutated_support(early_initial, reduced_mask, support_geometry)
    missing_report = build(missing_rows, missing_experiments)
    missing_sensitivity = missing_report["steady_state_com_sensitivity"]
    first_state = missing_sensitivity["states"][0]
    check(first_state["id"] == "free_lift_0.20s" and
          first_state["all_samples_confirm_FR_RL_RR_ground_support"] is False and
          first_state["valid"] is False and
          first_state["remaining_triangle_area_m2"] is None and
          first_state["remaining_triangle_vertices_xy_m"] is None and
          first_state["stability_margin_m"] is None and
          first_state["required_shift_for_5mm_margin_m"] is None and
          first_state["mean_support_points"] is None and
          "not every selected sample confirms" in first_state["invalid_reason"] and
          missing_sensitivity["all_states_valid"] is False and
          "no hypothetical remaining triangle" in json.dumps(
              missing_report["verified_conclusions"], ensure_ascii=False
          ),
          "missing RR ground support at initial state: sensitivity refuses to build fake zero-coordinate triangle")
    # 5) P2：0.50s缺RR时，原fl_lift_com_geometry也必须与敏感性同源失效，不能给5.142mm建议。
    missing_baseline_rows = copy.deepcopy(original_rows)
    missing_baseline_experiments = copy.deepcopy(original_experiments)
    baseline_point = min(
        missing_baseline_rows["free_lift"],
        key=lambda row: abs(float(row["time_s"]) - 0.50),
    )
    reduced_baseline_mask = int(baseline_point["wheel_support_mask"]) & ~0b1000
    _apply_mutated_support(baseline_point, reduced_baseline_mask, support_geometry)
    missing_baseline_report = build(
        missing_baseline_rows, missing_baseline_experiments
    )
    invalid_geometry = missing_baseline_report["fl_lift_com_geometry"]
    invalid_answer = missing_baseline_report["answers"][
        "how_should_CoM_adjust_for_FL_lift"
    ]
    invalid_sensitivity = missing_baseline_report[
        "steady_state_com_sensitivity"
    ]["states"][1]
    check(invalid_geometry["remaining_triangle_valid"] is False and
          invalid_geometry["remaining_triangle_area_m2"] is None and
          invalid_geometry["remaining_triangle_vertices_xy_m"] is None and
          invalid_geometry["initial_com_margin_m"] is None and
          invalid_geometry["minimum_inward_shift_m"] is None and
          invalid_geometry["inward_unit_normal_xy"] is None and
          invalid_geometry["suggested_shift_m"] is None and
          invalid_geometry["suggested_com_projection_xy_m"] is None and
          "shared _build_steady_com_sensitivity" in
          invalid_geometry["validity_source"] and
          invalid_sensitivity["id"] == "free_lift_0.50s" and
          invalid_sensitivity["valid"] is False and
          invalid_answer["minimum_inward_shift_m"] is None and
          invalid_answer["inward_unit_normal_xy"] is None and
          invalid_answer["suggested_5mm_margin_shift_m"] is None and
          invalid_answer["suggested_com_projection_xy_at_5mm_margin_m"] is None and
          invalid_answer["status"] ==
          "undefined_degenerate_remaining_support_geometry" and
          "no finite S or required inward shift exists" in
          " ".join(missing_baseline_report["verified_conclusions"]) and
          "5.142" not in json.dumps(
              missing_baseline_report["fl_lift_com_geometry"], ensure_ascii=False
          ) and "5.142" not in json.dumps(
              missing_baseline_report["answers"]["how_should_CoM_adjust_for_FL_lift"],
              ensure_ascii=False,
          ),
          "P2: missing RR support at0.50s invalidates both sensitivity and fl_lift_com_geometry; no5.142mm recommendation or zero-coordinate triangle")
    print(
        "PASS P1-2 data-driven consistency / changed 8.27->12.27N propagated to JSON/snapshot/text, "
        "opposite FL-load trend refuted hypothesis, FL transient liftoff + shifted max-tilt detected dynamically"
    )


def _load_protection_rows_fixture() -> list[dict]:
    """从已生成保护CSV还原数值类型，供完整实验报告入口的反事实测试替换worker输出。

    返回：
        protection worker同结构的逐周期行列表；文本字段保留字符串，空值还原None。
    """
    text_fields = {"experiment", "phase", "tracking_status"}
    rows = []
    with (ROOT / "results" / "wheelleg_tracking_protection.csv").open(
        encoding="utf-8", newline=""
    ) as stream:
        for raw in csv.DictReader(stream):
            row = {}
            for key, value in raw.items():
                if key in text_fields:
                    row[key] = value
                elif value == "":
                    row[key] = None
                else:
                    row[key] = float(value)
            rows.append(row)
    return rows


def _run_full_report_entrypoint(
    free_rows: list[dict],
) -> tuple[dict, Path]:
    """用真实主报告入口生成反事实报告，仅把MuJoCo worker输出替换为给定行。

    参数：
        free_rows: 反事实free_lift逐周期行；其它两实验和保护行保持基线数值。
    返回：
        (完整主报告, 临时输出目录)。输出目录内容在调用者清理前有效。
    """
    _baseline, baseline_rows, _experiments = _load_report_rows_and_experiments()
    rows_by_name = {
        name: (free_rows if name == "free_lift" else baseline_rows[name])
        for name in ("static_stance", "fixed_lift", "free_lift")
    }
    protection_rows = _load_protection_rows_fixture()
    output_root = Path(tempfile.mkdtemp(
        prefix="wheelleg_full_entry_", dir=str(ROOT / "build")
    ))
    output_dir = output_root / "out"

    def fake_worker_run(command, **kwargs):
        """模拟已完成的隔离子进程：向它声称的输出目录写实验/保护CSV对应JSON。

        参数：
            command: 生产代码的python -m ... --worker name directory命令列表。
            **kwargs: 原subprocess.run选项；仅返回相同结构对象。
        返回：
            returncode=0、空stdout/stderr的SimpleNamespace。
        """
        worker_index = command.index("--worker") + 1
        worker_name = command[worker_index]
        directory = Path(command[-1])
        if worker_name in rows_by_name:
            (directory / f"{worker_name}_rows.json").write_text(
                json.dumps(rows_by_name[worker_name], ensure_ascii=False),
                encoding="utf-8",
            )
            metadata = {
                "physics_dt_s": 0.002,
                "gravity_on": True,
                "gravity_vector_mps2": [0.0, 0.0, -9.81],
                "gravity_magnitude_mps2": 9.81,
            }
            (directory / f"{worker_name}_meta.json").write_text(
                json.dumps(metadata, ensure_ascii=False), encoding="utf-8"
            )
        elif worker_name == "protection":
            (directory / "protection_rows.json").write_text(
                json.dumps(protection_rows, ensure_ascii=False), encoding="utf-8"
            )
        else:
            raise AssertionError(f"unexpected fake worker: {worker_name}")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    with patch.object(
        tracking_experiments_module.subprocess, "run", side_effect=fake_worker_run
    ):
        report = tracking_experiments_module.run_tracking_experiments(
            output_dir=output_dir
        )
    return report, output_dir


def _set_contact_flags(row: dict, flags: list[int]) -> None:
    """更新一行的四轮接触flags和合并mask。

    参数：
        row: 可变实验行。
        flags: FL/FR/RL/RR的0/1列表。
    """
    for wheel, flag in enumerate(flags):
        row[f"wheel_contact_{wheel}"] = float(int(flag))
    row["wheel_contact_mask"] = float(sum(
        (1 << wheel) for wheel, flag in enumerate(flags) if int(flag)
    ))


def test_full_report_entry_counterfactual_contacts() -> None:
    """P1：完整run_tracking_experiments入口可处理始终接地、FL先离地、RR不重接。"""
    _baseline, baseline_rows, _experiments = _load_report_rows_and_experiments()
    original_free = baseline_rows["free_lift"]

    # 1) 四轮始终接地：所有离地/重接事件缺失但不抛异常。
    grounded_rows = copy.deepcopy(original_free)
    for row in grounded_rows:
        _set_contact_flags(row, [1, 1, 1, 1])
    grounded_report, grounded_dir = _run_full_report_entrypoint(grounded_rows)
    grounded_contact = grounded_report["contact_analysis"]
    grounded_events = grounded_contact["events"]
    grounded_svg = (
        grounded_dir / "wheelleg_contact_analysis.svg"
    ).read_text(encoding="utf-8")
    grounded_support_svg = (
        grounded_dir / "wheelleg_support_sync.svg"
    ).read_text(encoding="utf-8")
    check(grounded_report["passed"] is True and
          grounded_contact["event_detection"] ==
          grounded_report["support_analysis"]["event_detection"] and
          grounded_events["first_liftoff"] is None and
          grounded_events["first_recontact"] is None and
          grounded_events["rr_first_liftoff"] is None and
          grounded_events["rr_recontact"] is None and
          grounded_contact["metrics"]["airborne_samples_by_wheel"] == [0, 0, 0, 0] and
          "first_liftoff=None" in grounded_contact["narrative"] and
          "no wheel liftoff detected" in grounded_svg and
          "no wheel liftoff detected" in grounded_support_svg and
          "RR liftoff" not in grounded_svg and "RR recontact" not in grounded_svg,
          "full report entry: always-grounded counterfactual has None events, D11/D12 shared detection, SVG no fake RR annotations")

    # 2) FL在1.04s离地、2.70s重接，RR始终接地：首个轮应为FL而不是RR。
    fl_success_rows = copy.deepcopy(original_free)
    for row in fl_success_rows:
        time_s = float(row["time_s"])
        fl_contact = 0 if 1.04 - 1e-9 <= time_s < 2.70 - 1e-9 else 1
        _set_contact_flags(row, [fl_contact, int(row["wheel_contact_1"]),
                                 int(row["wheel_contact_2"]), 1])
    fl_report, fl_dir = _run_full_report_entrypoint(fl_success_rows)
    fl_contact = fl_report["contact_analysis"]
    fl_events = fl_contact["events"]
    fl_svg = (fl_dir / "wheelleg_contact_analysis.svg").read_text(encoding="utf-8")
    fl_support_svg = (fl_dir / "wheelleg_support_sync.svg").read_text(encoding="utf-8")
    check(fl_report["passed"] is True and
          fl_events["first_liftoff"]["wheel_name"] == "FL" and
          _close(fl_events["first_liftoff"]["time_s"], 1.0400000000000007, 1e-9) and
          fl_events["first_recontact"]["wheel_name"] == "FL" and
          _close(fl_events["first_recontact"]["time_s"], 2.6999999999999242, 1e-9) and
          fl_events["rr_first_liftoff"] is None and
          fl_events["rr_recontact"] is None and
          fl_contact["metrics"]["fl_airborne_samples"] > 20 and
          fl_contact["metrics"]["rr_airborne_samples"] == 0 and
          "不是RR" in fl_contact["narrative"] and
          fl_report["support_analysis"]["event_detection"]["first_liftoff"]["wheel_name"] == "FL" and
          "FL liftoff 1.04s" in fl_svg and "FL recontact 2.70s" in fl_svg and
          "RR liftoff" not in fl_svg and "RR recontact" not in fl_svg and
          "FL first liftoff 1.04s" in fl_support_svg and
          fl_report["support_analysis"]["answers"]["why_first_liftoff_wheel"][
              "first_liftoff_wheel"
          ] == "FL",
          "full report entry: FL successful liftoff/RR always grounded writes FL events and rejects hard-coded RR first claim")

    # 3) RR在1.04s离地但从不重接：重接事件为None，仍完整出报告/图。
    no_recontact_rows = copy.deepcopy(original_free)
    for row in no_recontact_rows:
        if float(row["time_s"]) >= 1.04 - 1e-9:
            _set_contact_flags(row, [int(row["wheel_contact_0"]),
                                     int(row["wheel_contact_1"]),
                                     int(row["wheel_contact_2"]), 0])
    no_recontact_report, no_recontact_dir = _run_full_report_entrypoint(
        no_recontact_rows
    )
    no_recontact_contact = no_recontact_report["contact_analysis"]
    no_recontact_events = no_recontact_contact["events"]
    no_recontact_svg = (
        no_recontact_dir / "wheelleg_contact_analysis.svg"
    ).read_text(encoding="utf-8")
    no_recontact_support_svg = (
        no_recontact_dir / "wheelleg_support_sync.svg"
    ).read_text(encoding="utf-8")
    check(no_recontact_report["passed"] is True and
          no_recontact_events["first_liftoff"]["wheel_name"] == "RR" and
          no_recontact_events["first_recontact"] is None and
          no_recontact_events["rr_first_liftoff"] is not None and
          no_recontact_events["rr_recontact"] is None and
          no_recontact_contact["metrics"]["rr_airborne_samples"] > 83 and
          "first_recontact=None" in no_recontact_contact["narrative"] and
          "RR liftoff 1.04s" in no_recontact_svg and
          "no RR recontact detected" in no_recontact_svg and
          "no RR recontact detected" in no_recontact_support_svg and
          "RR recontact 2.70s" not in no_recontact_svg and
          no_recontact_report["support_analysis"]["event_detection"][
              "first_recontact"
          ] is None and no_recontact_report["support_analysis"]["answers"][
              "why_first_liftoff_wheel"
          ]["first_recontact_time_s"] is None,
          "full report entry: RR lifts but never recontacts, first_recontact is None and SVG omits nonexistent recontact event")
    print(
        "PASS P1 full report entry counterfactuals / always grounded -> None events; "
        "FL lifts first with RR grounded -> FL narrative/annotations; RR never recontacts -> None recontact; D11/D12 share event_detection"
    )
    shutil.rmtree(grounded_dir.parent, ignore_errors=True)
    shutil.rmtree(fl_dir.parent, ignore_errors=True)
    shutil.rmtree(no_recontact_dir.parent, ignore_errors=True)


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
    check(acceptance["static_free_ground_support_balance_within_1_percent"] and
          acceptance["static_free_ground_support_relative_error"] < 0.01 and
          acceptance["static_free_steady_mean_total_ground_support_force_n"] > 0.0 and
          acceptance["static_free_vertical_support_balance_within_1_percent"] and
          acceptance["static_free_vertical_support_relative_error"] < 0.01 and
          acceptance["static_free_gravity_force_n"] > 0.0,
          "static free stance steady mean upward-ground support force within 1% of Mg; all-environment vertical also reported")
    check(acceptance["com_path_residual_all_below_1e-8_m"] and
          acceptance["com_path_max_residual_m"] < 1e-8,
          "all three experiments CoM dual paths residual <1e-8m")
    check(acceptance["d12_support_geometry_all_main_samples_valid"] and
          acceptance["d12_five_svg_generated"] and
          acceptance["d12_com_trajectory_continuous_all"] and
          max(acceptance["d12_com_max_control_step_m"].values()) < 0.01,
          "valid polygons, continuous CoM and five figures all accepted")
    support = report["support_analysis"]
    support_disk = json.loads(
        (ROOT / "results" / "wheelleg_support_report.json").read_text(encoding="utf-8")
    )
    check(support == support_disk and support["schema"] == 1 and
          support["force_threshold_n"] == SUPPORT_CONTACT_FORCE_THRESHOLD_N == 1.0 and
          support["normal_min_upward_z"] > 0.0 and
          support["com_validation"]["passed"] and
          support["com_validation"]["continuity_passed"] and
          "force_reference_checks" not in support and
          "expected_reference_n" not in json.dumps(support),
          "D12 JSON equals nested report, declares thresholds, and contains no fixed reference oracle")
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
    check(report["experiments"]["free_lift"]["wheel_support_mask_counts"] ==
          {"15": 93, "7": 83} and
          report["experiments"]["fixed_lift"]["wheel_support_mask_counts"] ==
          {"14": 101, "15": 75},
          "vertical-support ground mask: free RR-off83 use FL/FR/RL mask7; fixed FL-off101 use mask14")
    phase = support["fl_normal_force_phases"]
    check(phase["initial_stance_sample_count"] == 16 and
          _close(phase["initial_stance_mean_n"], 44.702707189, 1e-6) and
          phase["hold_lifted_sample_count"] == 25 and
          _close(phase["hold_lifted_mean_n"], 83.260698456, 1e-6) and
          phase["hold_lifted_mean_n"] > 1.8 * phase["initial_stance_mean_n"],
          "FL load rises from 44.70N initial stance to 83.26N hold_lifted")
    # 固定审计参考值只存在于回归测试，由测试断言实际测量值，不写入科学报告。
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
    event_detection = support["event_detection"]
    check(event_detection["first_liftoff"]["wheel_name"] == "RR" and
          _close(event_detection["first_liftoff"]["time_s"], 1.0400000000000007, 1e-9) and
          _close(event_detection["first_recontact"]["time_s"], 2.6999999999999242, 1e-9) and
          event_detection["airborne_samples"] == [0, 0, 0, 83],
          "events dynamically detected from actual row contact transitions: RR liftoff/recontact")
    # 初始CoM在去掉FL后的FR/RL/RR三角形外0.1417mm；向三角内部需后右移。
    geometry = support["fl_lift_com_geometry"]
    check(geometry["remaining_wheel_mask"] == 14 and
          geometry["remaining_wheels"] == ["FR", "RL", "RR"] and
          _close(geometry["initial_com_margin_m"], -0.00014170024024039434, 1e-12) and
          geometry["inward_unit_normal_xy"][0] < 0.0 and
          geometry["inward_unit_normal_xy"][1] < 0.0 and
          geometry["remaining_triangle_valid"] and
          _close(geometry["minimum_inward_shift_m"], 0.00014170024024039434, 1e-12) and
          _close(geometry["suggested_shift_m"],
                 geometry["minimum_inward_shift_m"] + 0.005, 1e-12),
          "FL lift CoM geometry: initial CoM is 0.1417mm outside FR/RL/RR triangle; inside shift is rear-right")
    sensitivity = support["steady_state_com_sensitivity"]
    expected_sensitivity = (
        ("free_lift_0.20s", 1, -7.325542145787591, 12.325542145787592),
        ("free_lift_0.50s", 1, -0.14170024024039435, 5.141700240240394),
        ("free_lift_0.20_0.50s_mean", 16, -3.027652721504201, 8.027652721504202),
        ("static_stance_4.00_5.00s_mean", 51, -3.867243299519128, 8.867243299519128),
    )
    check(sensitivity["all_states_valid"] and
          sensitivity["excluded_wheel"] == "FL" and
          sensitivity["remaining_wheel_mask"] == 14 and
          sensitivity["target_positive_margin_m"] == 0.005 and
          len(sensitivity["states"]) == len(expected_sensitivity),
          "steady-state CoM sensitivity has four valid FL-excluded states with target5mm")
    for state, (state_id, count, margin_mm, shift_mm) in zip(
        sensitivity["states"], expected_sensitivity
    ):
        check(state["id"] == state_id and state["sample_count"] == count and
              state["all_samples_confirm_FR_RL_RR_ground_support"] and
              state["hypothetical_remaining_triangle_valid"] and state["valid"] and
              _close(state["stability_margin_mm"], margin_mm, 1e-9) and
              _close(state["required_shift_for_5mm_margin_mm"], shift_mm, 1e-9) and
              state["invalid_reason"] is None,
              f"CoM sensitivity {state_id}: confirmed three supports, margin {margin_mm:.3f}mm, +5mm shift {shift_mm:.3f}mm")
    check(all(key in support["answers"] for key in (
        "why_FL_load_increases", "why_first_liftoff_wheel",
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
        vertical_support = np.array([
            float(row[f"wheel_vertical_support_force_n_{wheel}"])
            for wheel in range(4)
        ])
        ground_support = np.array([
            float(row[f"wheel_ground_support_force_n_{wheel}"])
            for wheel in range(4)
        ])
        mask = sum(
            1 << wheel for wheel in range(4)
            if ground_support[wheel] >= float(row["support_force_threshold_n"])
            and contact_counts[wheel] > 0
        )
        check(np.isfinite(normal).all() and (normal >= 0.0).all() and
              np.all(contact_counts >= 0) and
              _close(float(row["total_normal_force_n"]), float(normal.sum()), 1e-9) and
              _close(float(row["total_vertical_support_force_n"]),
                     float(vertical_support.sum()), 1e-9) and
              _close(float(row["total_ground_support_force_n"]),
                     float(ground_support.sum()), 1e-9) and
              np.allclose(vertical_support, normal, rtol=0.0, atol=1e-9) and
              np.allclose(ground_support, normal, rtol=0.0, atol=1e-9) and
              np.all(normal[contact_counts == 0] == 0.0) and
              int(row["support_mask"]) == mask and
              int(row["wheel_support_mask"]) == mask and
              int(row["support_valid"]) == 1 and int(row["support_degenerate"]) == 0 and
              math.isfinite(float(row["stability_margin_m"])) and
              int(row["support_polygon_vertex_count"]) == int(row["support_count"]) and
              float(row["support_area_m2"]) > 0.0 and
              float(row["robot_mass_kg"]) > 0.0 and
              all(math.isfinite(float(row[f"com_world_{axis}_m"])) for axis in "xyz") and
              all(math.isfinite(float(row[f"com_body_{axis}_m"])) for axis in "xyz") and
              float(row["com_path_residual_m"]) < 1e-8 and
              all(math.isfinite(float(
                  row[f"wheel_support_contact_center_world_{axis}_m_{wheel}"]
              )) for wheel in range(4) for axis in "xyz") and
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
        "FL retraction start 0.52s", "RR first liftoff 1.04s",
    )), "synchronized figure contains attitude, contact force, contact state and phases/events")
    print(
        "PASS D12.5 results / 603 cycles, audit forces at 0.50/1.04/1.70/2.70s, "
        "FL force 44.70->83.26N, CoM continuity, support masks and five SVG groups"
    )
    print(
        "PASS D12 acceptance / static free mean total ground support "
        f"{support['static_free_balance']['mean_total_ground_support_force_n']:.6f}N vs Mg "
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
    test_wall_contact_is_not_ground_support()
    test_mixed_ground_wall_support_uses_ground_component()
    test_degenerate_support_report_generation()
    test_data_driven_report_consistency()
    test_full_report_entry_counterfactual_contacts()
    test_results_and_figures()
    print(
        "PASS wheelleg support force / CoM / convex hull / static stability validation"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
