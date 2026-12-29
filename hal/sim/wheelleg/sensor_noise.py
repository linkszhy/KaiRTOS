"""D14 通用传感器测量噪声模型：固定零偏+逐周期白噪声，仅供辨识侧离线注入。"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

import numpy as np

from .sensor_observation import SensorObservation


@dataclass(frozen=True)
class SensorNoiseConfig:
    """传感器各通道白噪声与慢变固定零偏假设参数；默认完全关闭。

    字段：
        enabled: 是否注入噪声；False时apply返回原观测对象，历史实验不变。
        wheel_velocity_std_rad_s: 四轮轮速逐周期白噪声标准差，rad/s。
        wheel_torque_std_nm: 四轮力矩白噪声标准差，N*m。
        accelerometer_std_mps2: 三轴加速度计白噪声标准差，m/s^2。
        gyroscope_std_rad_s: 三轴陀螺仪白噪声标准差，rad/s。
        attitude_std_rad: roll/pitch白噪声标准差，rad。
        wheel_velocity_bias_std_rad_s: 每次实验每轮固定零偏标准差，rad/s。
        wheel_torque_bias_std_nm: 每次实验每轮固定零偏标准差，N*m。
        accelerometer_bias_std_mps2: 每次实验每轴固定零偏标准差，m/s^2。
        gyroscope_bias_std_rad_s: 每次实验每轴固定零偏标准差，rad/s。
        attitude_bias_std_rad: 每次实验roll/pitch固定零偏标准差，rad。
    """

    enabled: bool = False
    wheel_velocity_std_rad_s: float = 0.01
    wheel_torque_std_nm: float = 0.02
    accelerometer_std_mps2: float = 0.05
    gyroscope_std_rad_s: float = 0.005
    attitude_std_rad: float = 0.002
    wheel_velocity_bias_std_rad_s: float = 0.002
    wheel_torque_bias_std_nm: float = 0.005
    accelerometer_bias_std_mps2: float = 0.02
    gyroscope_bias_std_rad_s: float = 0.001
    attitude_bias_std_rad: float = 0.001

    def __post_init__(self) -> None:
        """校验enabled为bool且所有标准差有限非负，拒绝bool伪装数值。"""
        if not isinstance(self.enabled, bool):
            raise ValueError("enabled must be bool")
        for name in self.__dataclass_fields__:
            if name == "enabled":
                continue
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a real number")
            numeric = float(value)
            if not math.isfinite(numeric) or numeric < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")


def _validate_seed(seed: int | None) -> None:
    """校验本地随机种子类型；None允许由default_rng产生独立流但不用于复现归档。

    参数：
        seed: 非负整数或None。
    异常：
        ValueError: bool/非整数/负数。
    """
    if seed is None:
        return
    if isinstance(seed, bool) or not isinstance(seed, (int, np.integer)):
        raise ValueError("seed must be a non-negative integer or None")
    if int(seed) < 0:
        raise ValueError("seed must be non-negative")


def _validate_vector(value, name: str, expected_length: int) -> None:
    """运行时验证传感器向量为一维、精确长度且元素可转float。

    参数：
        value: 待验证的tuple/list/ndarray等名义向量。
        name: 字段名，用于可定位错误。
        expected_length: 必须精确匹配的长度。
    异常：
        TypeError: 非数值/非法容器或bool元素。
        ValueError: 非一维、长度不符或无法转换float。
    """
    if isinstance(value, (str, bytes, dict)):
        raise TypeError(f"{name} must be a numeric vector")
    try:
        array = np.asarray(value)
    except Exception as error:
        raise TypeError(f"{name} must be a numeric vector") from error
    if array.dtype.kind == "b":
        raise TypeError(f"{name} must contain numeric values, not bool")
    if array.ndim != 1:
        raise ValueError(f"{name} must be one-dimensional, got ndim={array.ndim}")
    if array.shape[0] != expected_length:
        raise ValueError(
            f"{name} must have length {expected_length}, got {array.shape[0]}"
        )
    try:
        numeric = array.astype(np.float64)
    except (TypeError, ValueError) as error:
        raise TypeError(f"{name} must contain numeric values") from error
    if numeric.ndim != 1 or numeric.shape[0] != expected_length:
        raise ValueError(f"{name} must remain a one-dimensional vector")


def _validate_scalar(value, name: str) -> None:
    """运行时验证标量字段为实数类型而非数组/bool/字符串。

    参数：
        value: 待验证标量。
        name: 字段名。
    异常：
        TypeError: 非实数值或bool。
    """
    if isinstance(value, bool) or not isinstance(
        value, (int, float, np.integer, np.floating)
    ):
        raise TypeError(f"{name} must be a real scalar")


def validate_sensor_observation(
    observation: SensorObservation, *, allow_nonfinite_fault_injection: bool = False
) -> None:
    """在噪声模型入口验证运行类型、四轮/三轴维度、有限标量时间与全部有限值。

    参数：
        observation: 待验证候选观测。
        allow_nonfinite_fault_injection: 仅独立故障注入测试可显式True，
            跳过有限性检查但保留类型/维度校验；正常科研噪声路径默认False。
    异常：
        TypeError: 输入类型/通道类型非法。
        ValueError: 向量长度/维度非法，或默认路径含NaN/Inf。
    """
    if not isinstance(observation, SensorObservation):
        raise TypeError("observation must be SensorObservation")
    vector_requirements = (
        ("wheel_velocity_rad_s", 4),
        ("wheel_torque_nm", 4),
        ("imu_acceleration_mps2", 3),
        ("imu_gyroscope_rad_s", 3),
    )
    for name, expected_length in vector_requirements:
        _validate_vector(getattr(observation, name), name, expected_length)
    for name in ("imu_roll_rad", "imu_pitch_rad", "time_s"):
        _validate_scalar(getattr(observation, name), name)
    if not isinstance(observation.source_label, str) or not observation.source_label:
        raise TypeError("source_label must be a non-empty string")
    if allow_nonfinite_fault_injection:
        return
    for name, _expected_length in vector_requirements:
        try:
            numeric = np.asarray(getattr(observation, name), dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise TypeError(f"{name} must contain real numbers") from error
        if not np.all(np.isfinite(numeric)):
            raise ValueError(f"{name} contains NaN or Inf")
    for name in ("imu_roll_rad", "imu_pitch_rad", "time_s"):
        if not math.isfinite(float(getattr(observation, name))):
            raise ValueError(f"{name} must be finite")


class SensorNoiseModel:
    """状态化噪声模型：每实验bias一次生成，每次apply采样新白噪声。

    使用numpy.random.default_rng本地生成器，不读写全局随机数状态。
    构造时提供固定基准种子且apply调用顺序一致时可完全重放。若构造/reset后
    基准种子为None，则每次reset使用新的熵源随机流，不能保证精确重放。
    同种子、同环境不同动作应各自创建模型，通道与周期顺序一致时共享同一噪声实现。
    """

    CHANNEL_SHAPES = {
        "wheel_velocity": 4,
        "wheel_torque": 4,
        "accelerometer": 3,
        "gyroscope": 3,
        "attitude": 2,
    }

    def __init__(self, config: SensorNoiseConfig, seed: int | None = None) -> None:
        """保存配置并初始化实验级固定零偏。

        参数：
            config: SensorNoiseConfig；默认关闭。
            seed: 本地numpy Generator基准种子；None时由numpy熵源产生随机流，
                不保证跨运行或跨reset可复现。
        异常：
            TypeError: config不是SensorNoiseConfig。
            ValueError: seed非法。
        """
        if not isinstance(config, SensorNoiseConfig):
            raise TypeError("config must be SensorNoiseConfig")
        _validate_seed(seed)
        self._config = config
        self._base_seed = None if seed is None else int(seed)
        self._rng = np.random.default_rng(self._base_seed)
        self._bias = self._draw_bias()

    @property
    def config(self) -> SensorNoiseConfig:
        """返回不可变配置。"""
        return self._config

    @property
    def seed(self) -> int | None:
        """返回构造/reset使用的本地基准种子。"""
        return self._base_seed

    @property
    def bias(self) -> dict[str, tuple[float, ...]]:
        """返回当前实验固定零偏只读副本，按通道和通道内索引排列。"""
        return {
            name: tuple(float(value) for value in values)
            for name, values in self._bias.items()
        }

    def _draw_bias(self) -> dict[str, np.ndarray]:
        """按固定通道顺序从本地RNG抽取一次实验固定零偏。

        返回：
            通道名到shape(n,)的标准差缩放零偏数组。
        """
        config = self._config
        return {
            "wheel_velocity": self._rng.normal(
                0.0, config.wheel_velocity_bias_std_rad_s, 4
            ),
            "wheel_torque": self._rng.normal(
                0.0, config.wheel_torque_bias_std_nm, 4
            ),
            "accelerometer": self._rng.normal(
                0.0, config.accelerometer_bias_std_mps2, 3
            ),
            "gyroscope": self._rng.normal(
                0.0, config.gyroscope_bias_std_rad_s, 3
            ),
            "attitude": self._rng.normal(
                0.0, config.attitude_bias_std_rad, 2
            ),
        }

    def reset(self, seed: int | None = None) -> None:
        """从实验起点重置：重新生成零偏并重置白噪声序列。

        参数：
            seed: 新基准种子；None时复用当前基准种子。只有基准种子为非None整数时
                才保证精确重放；若构造/当前基准种子也是None，每次reset会生成新的
                随机流，不保证与上次相同。
        异常：
            ValueError: seed非法。
        """
        _validate_seed(seed)
        if seed is not None:
            self._base_seed = int(seed)
        self._rng = np.random.default_rng(self._base_seed)
        self._bias = self._draw_bias()

    def apply(
        self, observation: SensorObservation, *,
        allow_nonfinite_fault_injection: bool = False,
    ) -> SensorObservation:
        """对一份候选观测注入白噪声与本次实验固定零偏，不修改输入。

        参数：
            observation: 原始冻结SensorObservation。
            allow_nonfinite_fault_injection: 仅独立故障注入测试可显式True；
                默认False严格拒绝异常维度及NaN/Inf，不静默广播或掩盖上游故障。
        返回：
            enabled=False时原对象；否则新SensorObservation。
            时间戳、source_label、四轮独立采样顺序和通道映射不变。
        异常：
            TypeError/ValueError: 输入类型、向量长度/维度或非有限值非法。
        """
        validate_sensor_observation(
            observation,
            allow_nonfinite_fault_injection=allow_nonfinite_fault_injection,
        )
        if not self._config.enabled:
            return observation
        config = self._config
        rng = self._rng
        wheel_velocity_noise = rng.normal(
            0.0, config.wheel_velocity_std_rad_s, 4
        )
        wheel_torque_noise = rng.normal(
            0.0, config.wheel_torque_std_nm, 4
        )
        acceleration_noise = rng.normal(
            0.0, config.accelerometer_std_mps2, 3
        )
        gyroscope_noise = rng.normal(
            0.0, config.gyroscope_std_rad_s, 3
        )
        attitude_noise = rng.normal(
            0.0, config.attitude_std_rad, 2
        )
        noisy_velocity = np.asarray(
            observation.wheel_velocity_rad_s, dtype=np.float64
        ) + self._bias["wheel_velocity"] + wheel_velocity_noise
        noisy_torque = np.asarray(
            observation.wheel_torque_nm, dtype=np.float64
        ) + self._bias["wheel_torque"] + wheel_torque_noise
        noisy_acceleration = np.asarray(
            observation.imu_acceleration_mps2, dtype=np.float64
        ) + self._bias["accelerometer"] + acceleration_noise
        noisy_gyroscope = np.asarray(
            observation.imu_gyroscope_rad_s, dtype=np.float64
        ) + self._bias["gyroscope"] + gyroscope_noise
        noisy_attitude = np.array(
            [observation.imu_roll_rad, observation.imu_pitch_rad],
            dtype=np.float64,
        ) + self._bias["attitude"] + attitude_noise
        return replace(
            observation,
            wheel_velocity_rad_s=tuple(float(v) for v in noisy_velocity),
            wheel_torque_nm=tuple(float(v) for v in noisy_torque),
            imu_acceleration_mps2=tuple(float(v) for v in noisy_acceleration),
            imu_gyroscope_rad_s=tuple(float(v) for v in noisy_gyroscope),
            imu_roll_rad=float(noisy_attitude[0]),
            imu_pitch_rad=float(noisy_attitude[1]),
        )
