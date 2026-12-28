"""D13 通用摩擦/波形/特征接口测试；不打印或保存实验结论到公开日志。"""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.probe import ProbeAdapter, ProbeConfig, ProbeMode  # noqa: E402
from hal.sim.wheelleg.probe_experiments import (  # noqa: E402
    EXPERIMENT_SPECS, PRIVATE_DIR, _run_worker, _summarize_run, extract_features,
)
from hal.sim.wheelleg.terrain import (  # noqa: E402
    DEFAULT_TERRAIN, TERRAIN_HIGH, TERRAIN_LOW, TERRAIN_MEDIUM, TerrainConfig,
)


def check(condition: bool, message: str) -> None:
    """断言条件，否则抛AssertionError。

    参数：
        condition: 待检查条件。
        message: 失败说明。
    """
    if not condition:
        raise AssertionError(message)


def test_config_validation() -> None:
    """TerrainConfig与ProbeConfig拒绝非法值，合法配置保留。"""
    check(TERRAIN_LOW.sliding_friction == 0.2 and
          TERRAIN_MEDIUM.sliding_friction == 0.5 and
          TERRAIN_HIGH.sliding_friction == 0.9 and
          DEFAULT_TERRAIN.sliding_friction == 1.0,
          "three target sliding presets plus original-effective default")
    for kwargs in (
        {"sliding_friction": -0.1}, {"sliding_friction": math.nan},
        {"torsional_friction": math.inf}, {"rolling_friction": -0.01},
        {"sliding_friction": True},
    ):
        try:
            TerrainConfig(**kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid terrain accepted: {kwargs}")
    adapter = ProbeAdapter()
    default = adapter.default_config
    check((default.baseline_speed_rad_s, default.amplitude_rad_s,
           default.duration_s, default.control_period_s) == (2.0, 2.0, 0.4, 0.02),
          "probe default config 2/2/0.4/0.02")
    for bad in (
        ProbeConfig(-1.0, 2.0, 0.4, 0.02),
        ProbeConfig(2.0, math.nan, 0.4, 0.02),
        ProbeConfig(2.0, 2.0, 0.0, 0.02),
        ProbeConfig(2.0, 2.0, 0.4, -0.02),
    ):
        try:
            adapter.configure(bad)
        except ValueError:
            pass
        else:
            raise AssertionError("invalid probe config accepted")


def test_waveform_python_adapter() -> None:
    """C++波形的端点/峰值/三模式/中途stop/reset通过Python ABI验证。"""
    adapter = ProbeAdapter(ProbeConfig(2.0, 2.0, 0.4, 0.02))
    adapter.set_mode(ProbeMode.front_wheel_pulse)
    adapter.start(7.0)
    before = adapter.update(6.98)
    at_start = adapter.update(7.0)
    quarter = adapter.update(7.1)
    peak = adapter.update(7.2)
    end = adapter.update(7.4)
    check(not before["active"] and before["reference_increment_rad_s"] == 0.0 and
          at_start["active"] and at_start["reference_increment_rad_s"] == 0.0 and
          abs(quarter["reference_increment_rad_s"] - 1.0) < 1e-12 and
          abs(peak["reference_increment_rad_s"] - 2.0) < 1e-12,
          "sin^2 waveform start0 quarter1 peak2")
    check(peak["wheel_speed_rad_s"] == [4.0, 4.0, 2.0, 2.0],
          "front pulse only FL/FR +A")
    check(not end["active"] and end["completed"] and
          abs(end["wheel_speed_rad_s"][0] - 2.0) < 1e-12,
          "T endpoint zero/completed baseline")
    adapter.reset()
    adapter.set_mode(ProbeMode.uniform_acceleration)
    adapter.start(0.0)
    uniform = adapter.update(0.2)
    check(abs(uniform["reference_increment_rad_s"] - 1.0) < 1e-12 and
          uniform["wheel_speed_rad_s"] == [3.0, 3.0, 3.0, 3.0],
          "uniform acceleration each wheel +A/2")
    adapter.reset()
    adapter.set_mode(ProbeMode.steady)
    adapter.start(0.0)
    steady = adapter.update(0.2)
    check(steady["active"] and steady["reference_increment_rad_s"] == 0.0 and
          steady["wheel_speed_rad_s"] == [2.0, 2.0, 2.0, 2.0],
          "steady baseline no increment")
    adapter.stop()
    stopped = adapter.update(0.2)
    check(not stopped["active"] and stopped["stopped"] and
          stopped["wheel_speed_rad_s"] == [2.0, 2.0, 2.0, 2.0],
          "mid-stop zeroes increment and locks stopped")
    adapter.reset()
    check(not adapter.update(0.2)["stopped"], "reset clears stopped")


def test_actual_contact_friction_in_isolated_processes() -> None:
    """每档目标摩擦读取实际data.contact[i].friction；每个实例独立且reset不漂移。"""
    probe_code = (
        "import json,sys;sys.path.insert(0, '.');"
        "from hal.sim.wheelleg.model import WheelLegModel;"
        "from hal.sim.wheelleg.terrain import TerrainConfig,observe_actual_contact_friction;"
        "mu=float(sys.argv[1]);terrain=None if mu<0 else TerrainConfig(mu);"
        "m=WheelLegModel(terrain=terrain);m.reset();o=m.observe();"
        "f=observe_actual_contact_friction(m.model,m.data,floor_geom_id=m._floor_geom_id,wheel_geom_ids=m._wheel_collision_geom_ids);"
        "print(json.dumps({'target':mu,'observed':f['observed_sliding_friction'],"
        "'per_wheel':f['contact_count_by_wheel'],'has_contact':f['has_wheel_ground_contact'],"
        "'torsion':f['observed_torsional_friction'],'rolling':f['observed_rolling_friction']}))"
    )
    for target in (-1.0, 0.2, 0.5, 0.9):
        completed = subprocess.run(
            [sys.executable, "-c", probe_code, str(target)],
            cwd=str(ROOT), text=True, capture_output=True, check=False,
        )
        check(completed.returncode == 0,
              f"terrain subprocess failed: {completed.stderr}")
        result = json.loads(completed.stdout.strip().splitlines()[-1])
        expected = 1.0 if target < 0.0 else target
        check(result["has_contact"] and sum(result["per_wheel"]) > 0 and
              abs(result["observed"] - expected) < 1e-6 and
              abs(result["torsion"] - 0.05) < 1e-6 and
              abs(result["rolling"] - 0.01) < 1e-6,
              f"actual MuJoCo contact friction equals target {expected} from data.contact, not only model config")


def test_emergency_stop_and_feature_formulas() -> None:
    """真实试探中现有急停零轮速打断动作；五特征只用候选通道计算。"""
    spec = next(item for item in EXPERIMENT_SPECS
                if item.run_id == "front_pulse_A4_low")
    with tempfile.TemporaryDirectory(
        prefix="probe_emergency_", dir=str(ROOT / "build")
    ) as temp_name:
        rows = _run_worker(
            spec, Path(temp_name), emergency_stop_time_s=7.1
        )
    before = [row for row in rows if row["time_s"] < 7.1]
    after = [row for row in rows if row["time_s"] >= 7.1]
    check(any(row["target_wheel_speed_rad_s_0"] > 2.5 for row in before) and
          all(row["tracking_status"] == "emergency_stop" for row in after) and
          all(abs(row["target_wheel_speed_rad_s_0"]) < 1e-12 for row in after),
          "existing emergency stop latches and replaces front-wheel probe with zero target")
    features = extract_features(rows)
    check(all(math.isfinite(features[name]) for name in (
        "f1_front_rear_speed_difference_rad_s",
        "f2_wheel_speed_tracking_rmse_rad_s",
        "f3_longitudinal_acceleration_peak_mps2",
        "f4_absolute_mechanical_power_integral_j",
        "f5_attitude_disturbance_peak_rad",
    )) and features["sample_count"] == 401 and
          features["action_duration_s"] == 0.4,
          "all five response features finite and use the common 8s window")
    check(all(not key.startswith("truth_") for key in rows[0]
              if key in (
                  "target_wheel_speed_rad_s_0", "observed_wheel_speed_rad_s_0",
                  "observed_wheel_torque_nm_0", "imu_acceleration_mps2_0",
                  "imu_gyroscope_rad_s_0", "imu_roll_rad", "imu_pitch_rad",
              )), "feature input channels carry no truth prefix")
    summary = _summarize_run(spec, rows)
    check(summary["actual_contact_friction"]["matches_target_within_1e-6"],
          "emergency test keeps measured actual contact friction matching local target")


def main() -> int:
    """运行D13公开接口/物理/急停回归，不输出环境辨识结论。"""
    test_config_validation()
    test_waveform_python_adapter()
    test_actual_contact_friction_in_isolated_processes()
    test_emergency_stop_and_feature_formulas()
    check(PRIVATE_DIR.parent.name == "wheelleg_probe",
          "private experiment storage lives under ignored results directory")
    print(
        "PASS D13 terrain friction / waveform modes boundaries / actual contact friction / "
        "emergency-stop interruption / five finite candidate-only features"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
