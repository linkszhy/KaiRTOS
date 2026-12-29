"""D14公开噪声模型回归 N01–N10：本地RNG、固定零偏、逐周期白噪声、不修改原观测。"""

from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.sensor_noise import (  # noqa: E402
    SensorNoiseConfig, SensorNoiseModel, validate_sensor_observation,
)
from hal.sim.wheelleg.sensor_observation import SensorObservation  # noqa: E402


def check(condition: bool, message: str) -> None:
    """断言条件，否则抛AssertionError。

    参数：
        condition: 待检查条件。
        message: 失败说明。
    """
    if not condition:
        raise AssertionError(message)


def sample_observation(index: int = 0) -> SensorObservation:
    """构造确定性冻结候选观测夹具。

    参数：
        index: 周期索引，用于微调轮速。
    返回：
        SensorObservation。
    """
    return SensorObservation(
        time_s=0.02 * index,
        wheel_velocity_rad_s=(1.0, 2.0, 3.0, 4.0 + 0.001 * index),
        wheel_torque_nm=(0.1, 0.2, 0.3, 0.4),
        imu_acceleration_mps2=(0.5, -0.2, 9.0),
        imu_gyroscope_rad_s=(0.01, 0.02, 0.03),
        imu_roll_rad=0.04, imu_pitch_rad=-0.05,
        source_label="synthetic_public_test_candidate",
    )


def collect_channel_samples(
    config: SensorNoiseConfig, seed: int, count: int
) -> np.ndarray:
    """对全零候选观测重复apply，按固定16通道顺序收集样本。

    参数：
        config: 噪声配置。
        seed: 本地基准种子。
        count: apply采样次数。
    返回：
        shape(count,16)，依次轮速4、力矩4、加速度3、陀螺仪3、姿态2。
    """
    model = SensorNoiseModel(config, seed)
    zero = SensorObservation(
        time_s=0.0, wheel_velocity_rad_s=(0.0,) * 4,
        wheel_torque_nm=(0.0,) * 4, imu_acceleration_mps2=(0.0,) * 3,
        imu_gyroscope_rad_s=(0.0,) * 3, imu_roll_rad=0.0, imu_pitch_rad=0.0,
    )
    rows = []
    for _ in range(count):
        output = model.apply(zero)
        rows.append((
            *output.wheel_velocity_rad_s, *output.wheel_torque_nm,
            *output.imu_acceleration_mps2, *output.imu_gyroscope_rad_s,
            output.imu_roll_rad, output.imu_pitch_rad,
        ))
    return np.asarray(rows, dtype=np.float64)


def _zero_bias_config(**standard_deviations) -> SensorNoiseConfig:
    """构造固定零偏标准差全0、仅白噪声启用/可覆盖std的配置。

    参数：
        standard_deviations: 需要覆盖的白噪声std字段。
    返回：
        SensorNoiseConfig。
    """
    values = {
        "enabled": True,
        "wheel_velocity_bias_std_rad_s": 0.0,
        "wheel_torque_bias_std_nm": 0.0,
        "accelerometer_bias_std_mps2": 0.0,
        "gyroscope_bias_std_rad_s": 0.0,
        "attitude_bias_std_rad": 0.0,
    }
    values.update(standard_deviations)
    return SensorNoiseConfig(**values)


def test_n01_n02_disabled_and_zero() -> None:
    """N01默认关闭原对象一致；N02所有标准差含零偏全0完全一致。"""
    original = sample_observation()
    disabled = SensorNoiseModel(SensorNoiseConfig(), 101)
    check(disabled.apply(original) is original,
          "N01 disabled returns exact original observation")
    # 字段名后缀混合，直接显式列举保证所有10个std参数归零。
    zero_config = SensorNoiseConfig(
        enabled=True,
        wheel_velocity_std_rad_s=0.0, wheel_torque_std_nm=0.0,
        accelerometer_std_mps2=0.0, gyroscope_std_rad_s=0.0,
        attitude_std_rad=0.0, wheel_velocity_bias_std_rad_s=0.0,
        wheel_torque_bias_std_nm=0.0, accelerometer_bias_std_mps2=0.0,
        gyroscope_bias_std_rad_s=0.0, attitude_bias_std_rad=0.0,
    )
    zero_model = SensorNoiseModel(zero_config, 101)
    output = zero_model.apply(original)
    check(output == original and output is not original and
          output.time_s == original.time_s and
          output.source_label == original.source_label,
          "N02 zero white/bias std yields field-identical observation, preserves time/source")


def test_n03_n04_seed_reproducibility_and_difference() -> None:
    """N03相同种子全输出一致；N04不同种子存在差异。"""
    config = SensorNoiseConfig(enabled=True)
    first = SensorNoiseModel(config, 101)
    second = SensorNoiseModel(config, 101)
    other = SensorNoiseModel(config, 202)
    for index in range(8):
        observation = sample_observation(index)
        a, b, c = first.apply(observation), second.apply(observation), other.apply(observation)
        check(a == b, "N03 same seed all outputs identical across models/cycles")
        check(a != c, "N04 different seed output differs")
    check(first.bias == second.bias and first.bias != other.bias,
          "N03/N04 fixed bias also follows local seed")


def test_n05_n06_invalid_config() -> None:
    """N05负标准差拒绝；N06 NaN/Inf拒绝。"""
    for field_name in SensorNoiseConfig.__dataclass_fields__:
        if field_name == "enabled":
            continue
        for bad in (-0.001, math.nan, math.inf, -math.inf):
            try:
                SensorNoiseConfig(**{field_name: bad})
            except ValueError:
                pass
            else:
                raise AssertionError(f"N05/N06 invalid {field_name}={bad} accepted")
    for bad_seed in (True, 1.5, -1, "101"):
        try:
            SensorNoiseModel(SensorNoiseConfig(enabled=True), bad_seed)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid local seed accepted: {bad_seed!r}")


def test_n07_n08_no_mutation_and_constant_bias() -> None:
    """N07输出修改不影响原观测；N08一次实验内固定零偏不变。"""
    original = sample_observation()
    snapshot = original
    config = SensorNoiseConfig(
        enabled=True, wheel_velocity_std_rad_s=0.0, wheel_torque_std_nm=0.0,
        accelerometer_std_mps2=0.0, gyroscope_std_rad_s=0.0,
        attitude_std_rad=0.0,
    )
    model = SensorNoiseModel(config, 303)
    check(original == snapshot, "N07 input observation unchanged")
    outputs = [model.apply(original) for _ in range(12)]
    check(original == snapshot and all(item is not original for item in outputs),
          "N07 frozen original never mutated")
    first_deltas = (
        np.asarray(outputs[0].wheel_velocity_rad_s) - np.asarray(original.wheel_velocity_rad_s),
        np.asarray(outputs[0].wheel_torque_nm) - np.asarray(original.wheel_torque_nm),
        np.asarray(outputs[0].imu_acceleration_mps2) - np.asarray(original.imu_acceleration_mps2),
        np.asarray(outputs[0].imu_gyroscope_rad_s) - np.asarray(original.imu_gyroscope_rad_s),
        np.asarray([outputs[0].imu_roll_rad - original.imu_roll_rad,
                    outputs[0].imu_pitch_rad - original.imu_pitch_rad]),
    )
    for index in range(1, len(outputs)):
        next_deltas = (
            np.asarray(outputs[index].wheel_velocity_rad_s) - np.asarray(original.wheel_velocity_rad_s),
            np.asarray(outputs[index].wheel_torque_nm) - np.asarray(original.wheel_torque_nm),
            np.asarray(outputs[index].imu_acceleration_mps2) - np.asarray(original.imu_acceleration_mps2),
            np.asarray(outputs[index].imu_gyroscope_rad_s) - np.asarray(original.imu_gyroscope_rad_s),
            np.asarray([outputs[index].imu_roll_rad - original.imu_roll_rad,
                        outputs[index].imu_pitch_rad - original.imu_pitch_rad]),
        )
        check(all(np.array_equal(a, b) for a, b in zip(first_deltas, next_deltas)),
              "N08 zero white noise leaves exactly constant fixed bias within one experiment")
    bias = model.bias
    check(np.allclose(first_deltas[0], bias["wheel_velocity"], atol=1e-15, rtol=0) and
          np.allclose(first_deltas[1], bias["wheel_torque"], atol=1e-15, rtol=0) and
          np.allclose(first_deltas[2], bias["accelerometer"], atol=1e-15, rtol=0) and
          np.allclose(first_deltas[3], bias["gyroscope"], atol=1e-15, rtol=0) and
          np.allclose(first_deltas[4], bias["attitude"], atol=1e-15, rtol=0),
          "N08 offset equals exposed experiment-fixed bias for every channel")


def test_n09_n10_statistics_and_reset_replay() -> None:
    """N09 10000次白噪声均值/标准差符合预期；N10 reset同种子逐位重放。"""
    noise_only = SensorNoiseConfig(
        enabled=True, wheel_velocity_std_rad_s=1.0,
        wheel_torque_std_nm=1.0, accelerometer_std_mps2=1.0,
        gyroscope_std_rad_s=1.0, attitude_std_rad=1.0,
        wheel_velocity_bias_std_rad_s=0.0, wheel_torque_bias_std_nm=0.0,
        accelerometer_bias_std_mps2=0.0, gyroscope_bias_std_rad_s=0.0,
        attitude_bias_std_rad=0.0,
    )
    model = SensorNoiseModel(noise_only, 404)
    base = SensorObservation(
        time_s=0.0, wheel_velocity_rad_s=(0.0, 0.0, 0.0, 0.0),
        wheel_torque_nm=(0.0, 0.0, 0.0, 0.0),
        imu_acceleration_mps2=(0.0, 0.0, 0.0),
        imu_gyroscope_rad_s=(0.0, 0.0, 0.0),
        imu_roll_rad=0.0, imu_pitch_rad=0.0,
    )
    values = []
    for _ in range(10000):
        output = model.apply(base)
        values.extend((
            *output.wheel_velocity_rad_s, *output.wheel_torque_nm,
            *output.imu_acceleration_mps2, *output.imu_gyroscope_rad_s,
            output.imu_roll_rad, output.imu_pitch_rad,
        ))
    samples = np.asarray(values, dtype=np.float64)
    check(abs(float(np.mean(samples))) < 0.02 and
          abs(float(np.std(samples)) - 1.0) < 0.02,
          "N09 10000 samples: zero-bias unit-std channel mean≈0 and std≈1")
    ones = SensorObservation(
        time_s=1.25, wheel_velocity_rad_s=(1.0, 1.0, 1.0, 1.0),
        wheel_torque_nm=(2.0, 2.0, 2.0, 2.0),
        imu_acceleration_mps2=(3.0, 3.0, 3.0),
        imu_gyroscope_rad_s=(4.0, 4.0, 4.0),
        imu_roll_rad=5.0, imu_pitch_rad=6.0,
        source_label="replay_source_label",
    )
    model.reset(505)
    before_reset = [model.apply(ones) for _ in range(6)]
    model.reset(505)
    after_reset = [model.apply(ones) for _ in range(6)]
    check(before_reset == after_reset, "N10 reset same seed replays all six outputs exactly")
    model.reset()
    replayed_without_new_seed = [model.apply(ones) for _ in range(6)]
    check(after_reset == replayed_without_new_seed,
          "N10 reset(None) reuses current seed for exact replay")
    check(all(item.time_s == ones.time_s and item.source_label == ones.source_label
              for item in after_reset),
          "timestamps/source labels never perturbed")
    check(any(item != ones for item in after_reset),
          "enabled noise actually changes measurements")
    # 无固定基准种子时不保证重放：reset(None)生成新随机流，文档已明确。
    unseeded = SensorNoiseModel(SensorNoiseConfig(enabled=True), None)
    unseeded_before = unseeded.apply(ones)
    unseeded.reset()
    unseeded_after = unseeded.apply(ones)
    check(unseeded_before != unseeded_after and unseeded.seed is None,
          "seed=None reset generates a new entropy-driven stream, not guaranteed replay")


def test_n11_per_channel_statistics() -> None:
    """N11：16通道逐通道均值/std独立校验，默认标定配置不合并掩盖单通道错误。"""
    config = _zero_bias_config()
    sample_count = 10000
    data = collect_channel_samples(config, 606, sample_count)
    expected = np.asarray(
        [0.01] * 4 + [0.02] * 4 + [0.05] * 3 + [0.005] * 3 + [0.002] * 2,
        dtype=np.float64,
    )
    check(data.shape == (sample_count, 16), "16 channels independently sampled")
    mean = np.mean(data, axis=0)
    std = np.std(data, axis=0)
    mean_tolerance = 5.0 * expected / np.sqrt(sample_count) + 1e-12
    std_tolerance = 8.0 * expected / np.sqrt(2.0 * sample_count) + 1e-12
    check(np.all(np.abs(mean) <= mean_tolerance) and
          np.all(np.abs(std - expected) <= std_tolerance),
          "N11 every one of16 channels mean≈0 and std matches its own configured value")


def test_n12_cross_channel_correlation() -> None:
    """N12：16通道之间Pearson相关系数接近0，白噪声独立。"""
    config = _zero_bias_config()
    data = collect_channel_samples(config, 707, 20000)
    correlation = np.corrcoef(data, rowvar=False)
    off_diagonal = correlation[~np.eye(16, dtype=bool)]
    check(np.all(np.isfinite(correlation)) and
          float(np.max(np.abs(off_diagonal))) < 0.04,
          "N12 all off-diagonal cross-channel correlations near zero (<0.04)")


def test_n13_distinct_std_configuration() -> None:
    """N13：非默认/不同类型std配置独立验证，各通道按预期通道值缩放。"""
    config = _zero_bias_config(
        wheel_velocity_std_rad_s=0.031, wheel_torque_std_nm=0.113,
        accelerometer_std_mps2=0.237, gyroscope_std_rad_s=0.017,
        attitude_std_rad=0.009,
    )
    sample_count = 20000
    data = collect_channel_samples(config, 808, sample_count)
    expected = np.asarray(
        [0.031] * 4 + [0.113] * 4 + [0.237] * 3 + [0.017] * 3 + [0.009] * 2,
        dtype=np.float64,
    )
    mean = np.mean(data, axis=0)
    std = np.std(data, axis=0)
    check(np.all(np.abs(mean) <= 5.0 * expected / np.sqrt(sample_count) + 1e-12) and
          np.all(np.abs(std - expected) <= 8.0 * expected / np.sqrt(2.0 * sample_count) + 1e-12),
          "N13 non-default distinct per-channel stds independently verified for all16 channels")


def test_n14_abnormal_vector_dimensions_rejected() -> None:
    """N14：四轮/三轴异常长度或嵌套维度在噪声模型入口默认拒绝，不广播补齐。"""
    original = sample_observation()
    malformed = [
        ("wheel_velocity_rad_s", (1.0,)),
        ("wheel_velocity_rad_s", (1.0, 2.0, 3.0, 4.0, 5.0)),
        ("wheel_torque_nm", (0.1, 0.2, 0.3)),
        ("imu_acceleration_mps2", (0.5, -0.2)),
        ("imu_acceleration_mps2", ((1.0, 2.0), (3.0, 4.0))),
        ("imu_gyroscope_rad_s", (0.01, 0.02, 0.03, 0.04)),
    ]
    for field_name, bad_value in malformed:
        bad_observation = replace(original, **{field_name: bad_value})
        try:
            validate_sensor_observation(bad_observation)
        except ValueError:
            pass
        else:
            raise AssertionError(f"N14 malformed {field_name} shape accepted by validator")
        for enabled in (False, True):
            model = SensorNoiseModel(SensorNoiseConfig(enabled=enabled), 909)
            try:
                model.apply(bad_observation)
            except ValueError:
                pass
            else:
                raise AssertionError(
                    f"N14 malformed {field_name} silently broadcast (enabled={enabled})"
                )
    check(validate_sensor_observation(original) is None,
          "N14 valid four-wheel/three-axis observation passes validation")


def test_n15_nonfinite_default_reject_and_explicit_fault_path() -> None:
    """N15：NaN/Inf默认拒绝；仅显式故障注入路径跳过有限性检查且保留非有限值。"""
    original = sample_observation()
    cases = [
        ("wheel_velocity_rad_s", (math.nan, 2.0, 3.0, 4.0)),
        ("wheel_torque_nm", (0.1, math.inf, 0.3, 0.4)),
        ("imu_acceleration_mps2", (0.5, -math.inf, 9.0)),
        ("imu_gyroscope_rad_s", (0.01, 0.02, math.nan)),
        ("imu_roll_rad", math.nan),
        ("imu_pitch_rad", math.inf),
        ("time_s", math.nan),
        ("time_s", math.inf),
    ]
    disabled = SensorNoiseModel(SensorNoiseConfig(enabled=False), 1001)
    enabled = SensorNoiseModel(SensorNoiseConfig(enabled=True), 1001)
    for field_name, bad_value in cases:
        bad_observation = replace(original, **{field_name: bad_value})
        for action in (
            lambda: validate_sensor_observation(bad_observation),
            lambda: disabled.apply(bad_observation),
            lambda: enabled.apply(bad_observation),
        ):
            try:
                action()
            except ValueError:
                pass
            else:
                raise AssertionError(
                    f"N15 default path accepted non-finite {field_name}={bad_value!r}"
                )
        # 独立、显式的科研故障注入路径：维度仍有效，只跳过有限性检查。
        check(validate_sensor_observation(
            bad_observation, allow_nonfinite_fault_injection=True) is None and
              disabled.apply(
                  bad_observation, allow_nonfinite_fault_injection=True
              ) is bad_observation,
              f"N15 explicit fault path preserves original non-finite {field_name}")
    injected = replace(original, wheel_velocity_rad_s=(math.nan, 2.0, 3.0, 4.0))
    output = enabled.apply(injected, allow_nonfinite_fault_injection=True)
    check(math.isnan(output.wheel_velocity_rad_s[0]) and
          all(math.isfinite(value) for value in output.wheel_velocity_rad_s[1:]),
          "N15 enabled noise model with explicit fault opt-in does not mask injected NaN")
    try:
        validate_sensor_observation(
            replace(injected, wheel_velocity_rad_s=(math.nan,)),
            allow_nonfinite_fault_injection=True,
        )
    except ValueError:
        pass
    else:
        raise AssertionError("N15 fault-injection opt-in still must reject malformed dimensions")


def main() -> int:
    """运行N01–N10公开回归，不读取私有实验数据。"""
    test_n01_n02_disabled_and_zero()
    test_n03_n04_seed_reproducibility_and_difference()
    test_n05_n06_invalid_config()
    test_n07_n08_no_mutation_and_constant_bias()
    test_n09_n10_statistics_and_reset_replay()
    test_n11_per_channel_statistics()
    test_n12_cross_channel_correlation()
    test_n13_distinct_std_configuration()
    test_n14_abnormal_vector_dimensions_rejected()
    test_n15_nonfinite_default_reject_and_explicit_fault_path()
    print(
        "PASS D14 N01 disabled / N02 zero / N03 same seed / N04 different seed / "
        "N05 negative / N06 NaN-Inf / N07 no mutation / N08 constant bias / "
        "N09 10000-sample statistics / N10 reset replay + unseeded new stream / "
        "N11 per-channel mean-std / N12 cross-channel correlation / N13 distinct stds / "
        "N14 abnormal dimensions rejected / N15 NaN-Inf rejected with explicit fault path"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
