"""D15 Python/ABI、验收汇总与真实 MuJoCo P01–P05 回归。

P01–P05 在独立临时目录和独立子进程中运行，避免 MuJoCo 模型跨工况滞留内存；
失败直接抛出异常并以非零退出码结束。
"""

from __future__ import annotations

import ctypes
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.body_height import (  # noqa: E402
    BODY_HEIGHT_ABI_VERSION,
    BodyHeightAdapter,
    Config,
    ModelTopologyError,
    default_config,
)
import hal.sim.wheelleg.body_height_experiments as d15_experiments  # noqa: E402
from hal.sim.wheelleg.body_height_experiments import (  # noqa: E402
    EXPECTED_PROTECTION_IDS,
    EXPECTED_TRIAL_IDS,
    _direction_and_reference_checks,
    _height_trial_set_report,
    _leg_names_from_mask,
    _protection_scenario_set_report,
    _row_checks_for_trial,
    _validate_protection_child_summary,
    build_acceptance_summary,
    run_protection_scenarios,
)
from hal.sim.wheelleg.model import WheelLegModel  # noqa: E402


def check(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def _assert_raises(exception_type, function, *args, **kwargs) -> Exception:
    try:
        function(*args, **kwargs)
    except exception_type as error:
        return error
    raise AssertionError(f"expected {exception_type.__name__}")


def test_abi_and_validation() -> None:
    # Windows 上必须先构造 MuJoCo 模型，再加载 libwheelleg_kinematics；
    # 反向顺序会让模型编译进入病态慢路径。本进程只保留一个真实模型。
    model12 = WheelLegModel()
    observation = model12.observe()
    adapter = BodyHeightAdapter()
    adapter_invalid = BodyHeightAdapter()
    try:
        check(adapter.lib.wheelleg_body_height_abi_version() == BODY_HEIGHT_ABI_VERSION,
              "ABI version must be 1")
        c_config = Config()
        check(
            adapter.lib.wheelleg_body_height_default_config(ctypes.byref(c_config)) == 0,
            "C default config call",
        )
        python_config = default_config()
        for field, _ctype in Config._fields_:
            check(
                getattr(c_config, field) == getattr(python_config, field),
                f"default config mismatch: {field}",
            )
        check(
            adapter.lib.wheelleg_body_height_default_config(None) == 17,
            "null default-config pointer must return invalid_argument",
        )
        handle = ctypes.c_void_p()
        check(adapter.lib.wheelleg_body_height_create(None) == 17,
              "create null out must return invalid_argument")
        check(adapter.lib.wheelleg_body_height_create(ctypes.byref(handle)) == 0
              and bool(handle.value), "create valid handle")
        check(adapter.lib.wheelleg_body_height_start(None, None, 0.0, None) == 17,
              "start null handle")
        adapter.lib.wheelleg_body_height_destroy(handle)
        adapter.lib.wheelleg_body_height_destroy(None)

        check(adapter.initialize(observation, 0.0, python_config, 0.42) == 0,
              "initialize 12-DOF")
        obs02 = replace(observation, time_s=0.02)
        status, output = adapter.update(obs02, 0.02, python_config, valid=2)
        check(status == 14 and output["status"] == 14,
              "valid>1 must route to tracking failure")
        check(output["tracking"]["last_status"] == 2 and output["action_written"],
              "valid>1 must trigger invalid-state hold action")

        # 指令序号在进入 uint64_t ABI 前严格检查，禁止负数和溢出回绕。
        for bad_sequence in (-1, 2**64, 2**64 + 5, 1.5, True, "1"):
            _assert_raises(
                ValueError, adapter.start, bad_sequence,
                0.01, 1.0, 0.04, python_config,
            )
        check(adapter.start(1, 0.01, 1.0, 0.04, python_config) == 0,
              "valid positive sequence must still be accepted after rejected ones")

        # 急停叠加 NaN、非法维度、非法观测时间戳、非法控制时间戳：
        # 控制循环不能先抛异常绕过 C++；必须进入有效保护动作路径。
        check(adapter.request_emergency_stop() == 0, "emergency request")
        bad_nan = np.asarray(observation.leg_joint_positions_rad, dtype=np.float64).copy()
        bad_nan[1] = float("nan")
        invalid_observations = [
            ("NaN leg encoder", replace(observation, leg_joint_positions_rad=bad_nan), 0.06, True),
            ("wrong dimension", replace(
                observation, leg_joint_positions_rad=np.zeros(11, dtype=np.float64)
            ), 0.08, True),
            ("NaN observation time", replace(observation, time_s=float("nan")), 0.10, True),
            ("NaN control time", observation, float("nan"), True),
            ("observation is None", None, 0.12, True),
            ("valid float 1.5", observation, 0.14, 1.5),
            ("valid out of uint32", observation, 0.16, 4294967297),
            ("valid infinite", observation, 0.18, float("inf")),
            ("valid negative", observation, 0.20, -1),
        ]
        for label, bad_observation, now_s, valid_flag in invalid_observations:
            status, output = adapter.update(
                bad_observation, now_s, python_config, valid=valid_flag
            )
            check(status == 15 and output["status_name"] == "emergency_stop",
                  f"emergency must win for {label}")
            check(output["action_written"] and output["tracking"]["emergency_stop_latched"],
                  f"emergency latch/action missing for {label}")
            check(output["action"]["joint_count"] == 12,
                  f"emergency action shape wrong for {label}")
            check(all(float(value) == 0.0
                      for value in output["action"]["velocity_rad_s"][8:12]),
                  f"emergency wheel targets must be zero for {label}")
            check(output["reference_valid"] is False,
                  f"illegal observation must not submit new reference for {label}")
            if label != "NaN control time":
                check(bool(output.get("observation_error")),
                      f"invalid observation reason must be recorded for {label}")

        # 普通数据转换接口保持严格校验，不把错误数据悄悄转为有效观测。
        bad_dimension = replace(
            observation,
            leg_joint_positions_rad=np.zeros(11, dtype=np.float64),
        )
        _assert_raises(ValueError, adapter.observation_struct, bad_dimension)
        bad_finite = replace(observation, time_s=float("nan"))
        _assert_raises(ValueError, adapter.observation_struct, bad_finite)
        bad_base = observation.base_position_m.copy()
        bad_base[2] = float("nan")
        _assert_raises(
            ValueError, adapter.observation_struct,
            replace(observation, base_position_m=bad_base),
        )
        for bad_valid in (1.5, -1, 2**32, 4294967297, float("inf"), "1"):
            _assert_raises(
                ValueError, adapter.observation_struct,
                observation, valid=bad_valid,
            )
        check(adapter.reset_for_recovery() == 0, "reset recovery code")

        # 无急停时非法观测也必须给出保护动作，而不是沿用上一帧运动指令。
        check(adapter_invalid.initialize(observation, 0.0, python_config, 0.42) == 0,
              "invalid-path adapter initialize")
        check(adapter_invalid.start(1, 0.01, 1.0, 0.0, python_config) == 0,
              "invalid-path adapter start")
        status, baseline = adapter_invalid.update(observation, 0.0, python_config)
        check(status == 0 and baseline["action_written"] and baseline["reference_valid"],
              "invalid-path baseline motion frame")
        status, protected = adapter_invalid.update(
            replace(observation, leg_joint_positions_rad=bad_nan),
            0.02, python_config,
        )
        check(status == 14 and protected["status"] == 14,
              "illegal observation without emergency must enter tracking protection")
        check(protected["tracking"]["last_status"] == 2,
              "illegal observation must be treated as invalid state by C++")
        check(protected["action_written"] and not protected["reference_valid"],
              "illegal observation must write hold action and submit no reference")
        check(protected["tracking"]["max_command_rate_rad_s"] == 0.0
              or protected["reference_valid"] is False,
              "illegal observation must not continue previous motion reference")
        check(bool(protected.get("observation_error")),
              "illegal observation fallback reason must be retained")
        status, protected_none = adapter_invalid.update(
            None, 0.04, python_config
        )
        check(status == 14 and protected_none["action_written"]
              and not protected_none["reference_valid"],
              "observation=None must enter C++ hold protection")
        check(protected_none.get("observation_error") == "observation is None",
              "observation=None reason must be retained")
        status, protected_flag = adapter_invalid.update(
            observation, 0.06, python_config, valid=1.5
        )
        check(status == 14 and protected_flag["action_written"]
              and not protected_flag["reference_valid"],
              "illegal valid flag must enter C++ hold protection")
        check(bool(protected_flag.get("observation_error")),
              "illegal valid flag reason must be retained")
    finally:
        adapter.close()
        adapter_invalid.close()


def _check_real_16dof_rejected() -> None:
    """独立子进程入口：真实 16-DOF 参考模型必须被适配层拒绝。"""
    model16 = WheelLegModel(profile="16dof_reference")
    observation16 = model16.observe()
    check(
        getattr(observation16, "wheel_fk_available", None) is False
        and getattr(observation16, "wheel_fk_profile", "missing") is None,
        "real 16-DOF observation must carry unavailable-FK topology",
    )
    adapter = BodyHeightAdapter()
    try:
        config = default_config()
        _assert_raises(
            ModelTopologyError, adapter.observation_struct, observation16
        )
        _assert_raises(
            ModelTopologyError, adapter.initialize,
            observation16, 0.0, config, 0.42,
        )
        _assert_raises(
            ModelTopologyError, adapter.update,
            observation16, 0.0, config,
        )
    finally:
        adapter.close()


def test_real_16dof_model_rejected() -> None:
    """在独立子进程中验证真实 16-DOF 模型，避免同进程多模型 Windows 慢路径。"""
    result = subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), "--check-16dof"],
        cwd=ROOT, capture_output=True, text=True, timeout=300,
    )
    check(
        result.returncode == 0,
        f"real 16-DOF rejection subprocess failed ({result.returncode}): "
        f"{result.stdout}\n{result.stderr}",
    )


def _fake_stat(run_id: str, *, passed=True, experiment_run_id="run-1") -> dict:
    return {
        "run_id": run_id,
        "PASS": passed,
        "experiment_run_id": experiment_run_id,
        "rows": 401,
        "commanded_offset_mm": 0.0,
        "actual_steady_offset_mm": 0.0,
        "steady_error_mm": 0.0,
        "final_abs_mm": 0.0,
        "peak_tilt_deg": 0.0,
        "min_static_margin_mm": 193.0,
        "support_rate_150_400": 1.0,
        "checks": [],
        "failures": [],
    }


def _fake_protection(*, experiment_run_id="run-1") -> dict:
    return {
        "experiment_run_id": experiment_run_id,
        "scenarios": {
            name: {"PASS": True} for name in EXPECTED_PROTECTION_IDS
        },
    }


def test_acceptance_helpers() -> None:
    # 方向：比较实际位移与指令，而不是比较误差方向；参考目标单独校验。
    checks, failures = _direction_and_reference_checks(0.020, 19.0, 0.020)
    by_name = {item["name"]: item for item in checks}
    check(by_name["nonzero_direction"]["pass"] is True,
          "19 mm actual rise must still be in the commanded +20 mm direction")
    check(by_name["steady_reference_matches_command"]["pass"] is True,
          "steady reference equal to command must pass")
    check(not failures, "19 mm actual rise must not fail direction/reference checks")
    checks, _ = _direction_and_reference_checks(0.020, 0.0, 0.0)
    by_name = {item["name"]: item for item in checks}
    check(by_name["steady_reference_matches_command"]["pass"] is False,
          "zero reference cannot satisfy +20 mm command")
    check(by_name["nonzero_direction"]["pass"] is False,
          "zero actual displacement must fail direction")
    checks, _ = _direction_and_reference_checks(0.020, -21.0, 0.020)
    check({item["name"]: item for item in checks}["nonzero_direction"]["pass"] is False,
          "opposite actual displacement must fail direction")
    checks, _ = _direction_and_reference_checks(0.020, 22.0, 0.021)
    check({item["name"]: item for item in checks}["steady_reference_matches_command"]["pass"] is False,
          "reference deviating 1 mm from command must fail independent reference check")

    # 失败轮位必须来自 mask 的真实位图，而不是固定 RR。
    check(_leg_names_from_mask(0) == [], "zero mask maps to no legs")
    check(_leg_names_from_mask(1) == ["FL"], "mask 1 maps FL")
    check(_leg_names_from_mask(2) == ["FR"], "mask 2 maps FR")
    check(_leg_names_from_mask(4) == ["RL"], "mask 4 maps RL")
    check(_leg_names_from_mask(8) == ["RR"], "mask 8 maps RR")
    check(_leg_names_from_mask(1 | 8) == ["FL", "RR"], "mask 9 maps FL/RR")
    check(_leg_names_from_mask(15) == ["FL", "FR", "RL", "RR"], "mask 15 maps all")

    # 通过真实失败记录生成路径验证：IK 检查的 failed_legs 来自该帧 failed_leg_mask。
    def fake_height_row(mask: int) -> dict:
        row = {
            "k": 225, "time_s": 4.5, "error_m": 0.0, "actual_offset_m": 0.0,
            "desired_height_offset_m": 0.0, "support_mask": 15,
            "support_polygon_valid": 1, "static_margin_m": 0.193,
            "tilt_rad": 0.0, "ik_status": 10, "max_fk_error_m": 0.0,
            "reference_valid": 1, "action_written": 1, "tracking_status": 0,
            "planning_status": 0, "tracking_emergency_latched": 0,
            "tracking_observation_latched": 0, "tracking_reference_latched": 0,
            "failed_leg_mask": mask, "support_area_m2": 0.1, "max_y_offset_m": 0.0,
        }
        for leg in range(4):
            row[f"target_wheel{leg}_rad_s"] = 0.0
            row[f"target_hip{leg}_rad"] = 0.550
            row[f"target_knee{leg}_rad"] = -1.125
            row[f"actual_hip{leg}_rad"] = 0.550
            row[f"actual_knee{leg}_rad"] = -1.125
            row[f"ground_support_force{leg}_n"] = 4.4
            row[f"target_wheel_body_z_m_{leg}"] = 0.0
            row[f"fk_wheel_body_z_m_{leg}"] = 0.0
        return row
    for mask, expected_names in (
        (1, ["FL"]), (2, ["FR"]), (4, ["RL"]), (8, ["RR"]),
        (1 | 4, ["FL", "RL"]),
    ):
        _, failures = _row_checks_for_trial("H04", [fake_height_row(mask)])
        ik_failure = next(item for item in failures if item["check"] == "ik_ok")
        check(ik_failure["failed_leg_mask"] == mask,
              f"IK failure must retain failed_leg_mask={mask}")
        check(ik_failure["failed_legs"] == expected_names,
              f"IK failure must map mask {mask} to {expected_names}, "
              f"got {ik_failure['failed_legs']}")

    run_id = "run-1"
    good_stats = [_fake_stat(name) for name in EXPECTED_TRIAL_IDS]
    good_protection = _fake_protection()
    check(_height_trial_set_report(good_stats, run_id)["pass"] is True,
          "complete unique five H trials must pass set check")
    one_failed = [dict(stat) for stat in good_stats]
    one_failed[3]["PASS"] = False
    report = _height_trial_set_report(one_failed, run_id)
    check(report["pass"] is False and report["failed"] == ["H04"],
          "a single failed H trial must fail aggregate set check")
    check(_height_trial_set_report(good_stats[:-1], run_id)["pass"] is False,
          "missing H trial must fail aggregate set check")
    duplicate = [dict(stat) for stat in good_stats[:4]] + [dict(good_stats[3])]
    report = _height_trial_set_report(duplicate, run_id)
    check(report["pass"] is False and "H04" in report["duplicates"]
          and "H05" in report["missing"],
          "duplicate H trial substituting for missing trial must fail")
    wrong_run = [dict(stat) for stat in good_stats]
    wrong_run[0]["experiment_run_id"] = "other-run"
    check(_height_trial_set_report(wrong_run, run_id)["pass"] is False,
          "H trial from another run must be rejected")

    check(_protection_scenario_set_report(good_protection, run_id)["pass"] is True,
          "complete protection set must pass")
    missing_p = {"experiment_run_id": run_id, "scenarios": {
        name: {"PASS": True} for name in EXPECTED_PROTECTION_IDS if name != "P04"
    }}
    check(_protection_scenario_set_report(missing_p, run_id)["pass"] is False,
          "missing P04 must fail protection set")
    failed_p = {"experiment_run_id": run_id, "scenarios": {
        name: {"PASS": name != "P03"} for name in EXPECTED_PROTECTION_IDS
    }}
    check(_protection_scenario_set_report(failed_p, run_id)["pass"] is False,
          "failed P03 must fail protection set")
    extra_p = {"experiment_run_id": run_id, "scenarios": {
        **{name: {"PASS": True} for name in EXPECTED_PROTECTION_IDS},
        "P06": {"PASS": True},
    }}
    check(_protection_scenario_set_report(extra_p, run_id)["pass"] is False,
          "unexpected protection case must fail set")
    other_run_p = _fake_protection(experiment_run_id="other-run")
    check(_protection_scenario_set_report(other_run_p, run_id)["pass"] is False,
          "protection report from another run must be rejected")
    _validate_protection_child_summary(
        "P01", {"experiment_run_id": run_id, "PASS": True}, run_id
    )
    for bad_report in (
        None,
        {},
        {"experiment_run_id": "other-run", "PASS": True},
        "not-a-dict",
    ):
        _assert_raises(
            RuntimeError, _validate_protection_child_summary,
            "P01", bad_report, run_id,
        )

    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    output_dir = build / f"d15_acceptance_test_{os.getpid()}"
    output_dir.mkdir(exist_ok=True)
    acceptance = build_acceptance_summary(
        good_stats, good_protection, output_dir,
        experiment_run_id=run_id, git_commit="commit-x",
    )
    check(acceptance["all_experiment_checks_pass"] is True,
          "complete H/P sets must make experiment acceptance true")
    acceptance = build_acceptance_summary(
        one_failed, good_protection, output_dir,
        experiment_run_id=run_id, git_commit="commit-x",
    )
    check(acceptance["all_experiment_checks_pass"] is False,
          "one failed H trial must make experiment acceptance false")
    acceptance = build_acceptance_summary(
        duplicate, good_protection, output_dir,
        experiment_run_id=run_id, git_commit="commit-x",
    )
    check(acceptance["all_experiment_checks_pass"] is False,
          "duplicate/missing H trial must make experiment acceptance false")
    acceptance = build_acceptance_summary(
        good_stats, missing_p, output_dir,
        experiment_run_id=run_id, git_commit="commit-x",
    )
    check(acceptance["all_experiment_checks_pass"] is False,
          "missing protection case must make experiment acceptance false")
    old_acceptance = build_acceptance_summary(
        good_stats, good_protection, output_dir,
        experiment_run_id="other-run", git_commit="commit-x",
    )
    check(old_acceptance["all_experiment_checks_pass"] is False,
          "other-run H/P evidence must not pass current-run acceptance")
    shutil.rmtree(output_dir, ignore_errors=True)

    # 同一 Python 进程连续调用 run_all() 必须产生不同的本次运行标识。
    run_dir = build / f"d15_run_id_test_{os.getpid()}"
    shutil.rmtree(run_dir, ignore_errors=True)
    run_dir.mkdir(parents=True, exist_ok=True)

    def fake_native(directory, experiment_run_id, git_commit):
        return {"ran": True, "returncode": 0}

    def fake_height(run_id, offset, output_dir, experiment_run_id):
        return _fake_stat(run_id, experiment_run_id=experiment_run_id)

    def fake_protection_for_current_run(output_dir):
        return _fake_protection(
            experiment_run_id=d15_experiments._ensure_experiment_run_id()
        )

    try:
        with mock.patch.object(
            d15_experiments, "_run_native_test_for_run", side_effect=fake_native
        ), mock.patch.object(
            d15_experiments, "_run_height_subprocess", side_effect=fake_height
        ), mock.patch.object(
            d15_experiments, "merge_height_parts", return_value=[]
        ), mock.patch.object(
            d15_experiments, "generate_figures_from_csv", return_value=[]
        ), mock.patch.object(
            d15_experiments, "run_protection_scenarios",
            side_effect=fake_protection_for_current_run,
        ), mock.patch.object(
            d15_experiments, "_git_metadata",
            return_value={
                "actual_head": "commit-x", "working_tree_status": "", "baseline": "x"
            },
        ):
            with contextlib.redirect_stdout(io.StringIO()):
                first = d15_experiments.run_all(run_dir)
                second = d15_experiments.run_all(run_dir)
        first_id = first["height_summary"]["experiment_run_id"]
        second_id = second["height_summary"]["experiment_run_id"]
        check(first_id != second_id,
              "consecutive run_all() calls in one process must get new run ids")
        check(first["acceptance"]["all_experiment_checks_pass"] is True
              and second["acceptance"]["all_experiment_checks_pass"] is True,
              "mocked complete runs must pass H/P set validation")
        for result in (first, second):
            check(all(
                stat["experiment_run_id"] == result["height_summary"]["experiment_run_id"]
                for stat in result["height_summary"]["trials"]
            ), "H stats must be bound to the current run id")
    finally:
        shutil.rmtree(run_dir, ignore_errors=True)


def test_protection_dynamics() -> None:
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    directory = build / f"d15_protection_test_{os.getpid()}"
    if directory.exists():
        shutil.rmtree(directory, ignore_errors=True)
    directory.mkdir(parents=True, exist_ok=True)
    try:
        summary = run_protection_scenarios(directory)
        check(bool(summary.get("experiment_run_id")),
              "protection run must carry an experiment_run_id")
        check(
            set(summary["scenarios"]) == {"P01", "P02", "P03", "P04", "P05"},
            "protection scenario set",
        )
        for name, scenario in summary["scenarios"].items():
            check(bool(scenario.get("PASS")), f"{name} must pass")
        p02 = summary["scenarios"]["P02"]["subcases"]
        check(bool(p02["short"]["PASS"]) and bool(p02["long"]["PASS"]),
              "P02 short and long subcases must both pass")
        check(summary["row_counts"]["P05"] == 726,
              "P05 must include three returns and post-return hold")
        for case_id in ("P01", "P02_short", "P02_long", "P03", "P04", "P05"):
            part = directory / f"protection_{case_id}_summary.json"
            check(part.is_file(), f"missing summary for {case_id}")
            part_data = json.loads(part.read_text(encoding="utf-8"))
            check(
                part_data.get("experiment_run_id") == summary["experiment_run_id"],
                f"{case_id} child summary must carry its own current run id",
            )
        check((directory / "protection_trials.csv").is_file(),
              "protected trial CSV must be written")
    finally:
        # 构建目录是忽略产物；清理失败不影响测试结论，但成功时不留临时目录。
        shutil.rmtree(directory, ignore_errors=True)


if __name__ == "__main__":
    if "--check-16dof" in sys.argv:
        _check_real_16dof_rejected()
        print("PASS real 16-DOF model rejected by D15 Python adapter")
        raise SystemExit(0)
    # 先跑子进程隔离的动力学回归，再在本进程加载 libwheelleg_kinematics；
    # 避免父进程持有该 DLL 时子进程 Windows MuJoCo 模型编译变慢。
    test_protection_dynamics()
    test_acceptance_helpers()
    test_real_16dof_model_rejected()
    test_abi_and_validation()
    print("PASS D15 Python ABI/validation, acceptance sets and P01-P05 MuJoCo protection")
