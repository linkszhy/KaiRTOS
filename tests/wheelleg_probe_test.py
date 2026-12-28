"""D13公开可独立测试：地形配置/真实接触摩擦逐轮校验与传感器候选接口。

不导入私有probe策略实现、probe_experiments或任何私有数据文件。
"""

from __future__ import annotations

from dataclasses import FrozenInstanceError
import json
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.probe import (  # noqa: E402
    ProbeAdapter, ProbeMode, normalize_probe_mode,
)
from hal.sim.wheelleg.sensor_observation import (  # noqa: E402
    SensorObservation, sensor_observation_from_model,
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


def test_terrain_config_validation() -> None:
    """公开TerrainConfig冻结、三档预设、默认与非法输入校验。"""
    check(TERRAIN_LOW.sliding_friction == 0.2 and
          TERRAIN_MEDIUM.sliding_friction == 0.5 and
          TERRAIN_HIGH.sliding_friction == 0.9 and
          DEFAULT_TERRAIN.sliding_friction == 1.0 and
          DEFAULT_TERRAIN.torsional_friction == 0.05 and
          DEFAULT_TERRAIN.rolling_friction == 0.01,
          "three target sliding presets plus original-effective default")
    try:
        TERRAIN_LOW.sliding_friction = 0.7
    except FrozenInstanceError:
        pass
    else:
        raise AssertionError("TerrainConfig must be frozen")
    for kwargs in (
        {"sliding_friction": -0.1}, {"sliding_friction": math.nan},
        {"torsional_friction": math.inf}, {"rolling_friction": -0.01},
        {"sliding_friction": True}, {"rolling_friction": "0.1"},
    ):
        try:
            TerrainConfig(**kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid terrain accepted: {kwargs}")


def test_strict_mode_validation_and_dependency_hint() -> None:
    """Python模式进入C ABI前严格类型/范围校验；缺私有库提示明确。"""
    check(normalize_probe_mode(ProbeMode.front_wheel_pulse) is ProbeMode.front_wheel_pulse
          and normalize_probe_mode(0) is ProbeMode.steady
          and normalize_probe_mode(2) is ProbeMode.front_wheel_pulse,
          "valid ProbeMode enum/integer accepted")
    for bad in (1.9, True, False, "1", None, [1]):
        try:
            normalize_probe_mode(bad)
        except TypeError:
            pass
        else:
            raise AssertionError(f"implicit mode conversion accepted: {bad!r}")
    for bad in (-1, 3, 4294967298, 2**63):
        try:
            normalize_probe_mode(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"out-of-range mode accepted: {bad!r}")
    missing = ROOT / "build" / "definitely_private_probe_library_missing.dll"
    try:
        ProbeAdapter(library_path=missing)
    except RuntimeError as error:
        message = str(error)
        check("私有" in message and "private" not in message.lower() or
              "私有" in message, "missing private library gives explicit dependency hint")
    else:
        raise AssertionError("missing private probe library must not silently succeed")


def _run_terrain_probe(target: float, anomaly_fl: bool = False) -> dict:
    """在独立进程实例化一个地形配置并读取真实接触/异常注入结果。

    参数：
        target: 滑动摩擦目标；-1表示不指定terrain保留原默认。
        anomaly_fl: True时只把FL轮geom目标改为0.9模拟单轮异常。
    返回：
        子进程JSON结果。
    """
    code = "\n".join((
        "import json,sys",
        "sys.path.insert(0, '.')",
        "from hal.sim.wheelleg.model import WheelLegModel",
        "from hal.sim.wheelleg.terrain import TerrainConfig,observe_actual_contact_friction",
        "import mujoco",
        "mu=float(sys.argv[1]); anomaly=sys.argv[2]=='1'",
        "terrain=None if mu<0 else TerrainConfig(mu)",
        "m=WheelLegModel(terrain=terrain)",
        "if anomaly: m.model.geom_friction[m._wheel_collision_geom_ids[0],0]=0.9",
        "m.reset();mujoco.mj_forward(m.model,m.data)",
        "expected=1.0 if mu<0 else (0.2 if anomaly else mu)",
        "f=observe_actual_contact_friction(m.model,m.data,floor_geom_id=m._floor_geom_id,",
        "wheel_geom_ids=m._wheel_collision_geom_ids,",
        "target_sliding_friction=expected)",
        "print(json.dumps(f))",
    ))
    completed = subprocess.run(
        [sys.executable, "-c", code, str(target), "1" if anomaly_fl else "0"],
        cwd=str(ROOT), text=True, capture_output=True, check=False,
    )
    check(completed.returncode == 0,
          f"terrain subprocess failed: {completed.stderr}")
    return json.loads(completed.stdout.strip().splitlines()[-1])


def test_actual_contact_friction_all_points() -> None:
    """三档实际data.contact.friction逐点核对，聚合最小最大/最大误差；单轮异常不可被min掩盖。"""
    for target in (-1.0, 0.2, 0.5, 0.9):
        result = _run_terrain_probe(target)
        expected = 1.0 if target < 0.0 else target
        check(result["has_wheel_ground_contact"] and result["all_four_wheels_have_contact"] and
              sum(result["contact_count_by_wheel"]) > 0 and
              abs(result["min_friction"] - expected) < 1e-6 and
              abs(result["max_friction"] - expected) < 1e-6 and
              abs(result["max_absolute_error"]) < 1e-6 and
              result["all_contacts_match"] is True and
              all(abs(value - expected) < 1e-6 for value in result["per_wheel_min_friction"]) and
              abs(result["observed_torsional_friction"] - 0.05) < 1e-6 and
              abs(result["observed_rolling_friction"] - 0.01) < 1e-6,
              f"all actual MuJoCo contact points match target {expected} from data.contact, not only model config")
    anomaly = _run_terrain_probe(0.2, anomaly_fl=True)
    check(abs(anomaly["min_friction"] - 0.2) < 1e-6 and
          abs(anomaly["max_friction"] - 0.9) < 1e-6 and
          abs(anomaly["max_absolute_error"] - 0.7) < 1e-6 and
          anomaly["all_contacts_match"] is False and
          abs(anomaly["per_wheel_min_friction"][0] - 0.9) < 1e-6 and
          all(abs(value - 0.2) < 1e-6 for value in anomaly["per_wheel_min_friction"][1:]) and
          abs(anomaly["per_wheel_max_absolute_error"][0] - 0.7) < 1e-6 and
          all(abs(value) < 1e-6 for value in anomaly["per_wheel_max_absolute_error"][1:]),
          "FL-only friction anomaly0.9 vs target0.2: aggregate max/error+per-wheel catch it; min alone not accepted")


def test_sensor_candidate_observation() -> None:
    """通用SensorObservation只含候选通道并显式标记仿真代理；与真值字段隔离。"""
    observation = SimpleNamespace(
        time_s=1.25,
        base_linear_velocity_mps=np.array([1.0, 0.0, 0.0]),
        base_quaternion_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
        wheel_velocities_rad_s=np.array([1.0, 2.0, 3.0, 4.0]),
        joint_torques_nm=np.arange(16, dtype=np.float64),
        base_angular_velocity_rad_s=np.array([0.1, 0.2, 0.3]),
        roll_rad=0.01, pitch_rad=-0.02,
    )
    sensor = sensor_observation_from_model(
        observation, previous_base_linear_velocity_mps=[0.0, 0.0, 0.0],
        period_s=0.02,
    )
    check(isinstance(sensor, SensorObservation) and sensor.time_s == 1.25 and
          sensor.wheel_velocity_rad_s == (1.0, 2.0, 3.0, 4.0) and
          sensor.wheel_torque_nm == (12.0, 13.0, 14.0, 15.0) and
          sensor.imu_acceleration_mps2 == (50.0, 0.0, 0.0) and
          sensor.imu_gyroscope_rad_s == (0.1, 0.2, 0.3) and
          sensor.imu_roll_rad == 0.01 and sensor.imu_pitch_rad == -0.02 and
          "simulation_channel_proxy_not_hardware_measurement" in sensor.source_label,
          "generic sensor interface returns encoder/motor/IMU proxy candidates with explicit labels")
    check(not any(name.startswith("truth_") for name in vars(sensor)) and
          not any("friction" in name for name in vars(sensor)),
          "sensor candidate dataclass carries no truth environment/contact labels")
    try:
        sensor_observation_from_model(observation, period_s=0.0)
    except ValueError:
        pass
    else:
        raise AssertionError("non-positive control period must be rejected")
    try:
        sensor.time_s = 0.0
    except FrozenInstanceError:
        pass
    else:
        raise AssertionError("SensorObservation must be frozen")


def main() -> int:
    """运行公开D13地形/传感器/模式测试；不依赖私有策略或数据。"""
    test_terrain_config_validation()
    test_strict_mode_validation_and_dependency_hint()
    test_actual_contact_friction_all_points()
    test_sensor_candidate_observation()
    print(
        "PASS D13 public terrain config / per-contact and per-wheel actual friction including anomaly / "
        "sensor candidate interface / strict mode type-range validation / private-dependency hint"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
