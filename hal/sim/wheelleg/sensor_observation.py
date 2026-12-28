"""D13 通用实机可观测候选接口；仿真代理量均显式标记，不混入环境真值标签。"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .constants import ACTIVE_16DOF_REFERENCE_INDICES


@dataclass(frozen=True)
class SensorObservation:
    """控制周期内可来自编码器/电机反馈/IMU与历史指令的候选观测。

    字段：
        time_s: 控制器时间，s。
        wheel_velocity_rad_s: 四轮实际编码器角速度，rad/s。
        wheel_torque_nm: 四轮电机反馈力矩（当前仿真取actuator_force代理），N*m。
        imu_acceleration_mps2: 机体纵向/横向/竖向加速度，仿真代理，m/s^2。
        imu_gyroscope_rad_s: 机体三轴角速度，rad/s。
        imu_roll_rad: IMU姿态估计roll代理，rad。
        imu_pitch_rad: IMU姿态估计pitch代理，rad。
        source_label: 各通道来源明确标记；不包含真实摩擦/接触力等评价标签。
    """

    time_s: float
    wheel_velocity_rad_s: tuple[float, float, float, float]
    wheel_torque_nm: tuple[float, float, float, float]
    imu_acceleration_mps2: tuple[float, float, float]
    imu_gyroscope_rad_s: tuple[float, float, float]
    imu_roll_rad: float
    imu_pitch_rad: float
    source_label: str = "simulation_channel_proxy_not_hardware_measurement"


def _quaternion_rotation_wxyz(quaternion) -> np.ndarray:
    """由wxyz四元数返回世界←机体的旋转矩阵。

    参数：
        quaternion: 归一化四元数[w,x,y,z]。
    返回：
        shape(3,3)旋转矩阵。
    """
    w, x, y, z = [float(value) for value in quaternion]
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def sensor_observation_from_model(
    observation,
    previous_base_linear_velocity_mps=None,
    period_s: float = 0.02,
) -> SensorObservation:
    """从同一时刻WheelLegObservation提取候选观测，并显式生成IMU仿真代理。

    参数：
        observation: WheelLegObservation。
        previous_base_linear_velocity_mps: 上一控制周期世界系base线速度；
            None时本周期加速度代理取0。
        period_s: 控制周期，s；用于线速度差分加速度代理。
    返回：
        冻结SensorObservation；所有量是部署候选通道的仿真代理/等价，
        不读取真实摩擦系数、精确接触力、精确CoM等评价标签。
    """
    period = float(period_s)
    if not math.isfinite(period) or period <= 0.0:
        raise ValueError("period_s must be positive finite")
    velocity = np.asarray(observation.base_linear_velocity_mps, dtype=np.float64)
    if previous_base_linear_velocity_mps is None:
        acceleration_world = np.zeros(3, dtype=np.float64)
    else:
        previous = np.asarray(previous_base_linear_velocity_mps, dtype=np.float64)
        acceleration_world = (velocity - previous) / period
    rotation = _quaternion_rotation_wxyz(observation.base_quaternion_wxyz)
    acceleration_body = rotation.T @ acceleration_world
    wheel_velocities = np.asarray(
        observation.wheel_velocities_rad_s, dtype=np.float64
    ).reshape(4)
    torques = np.asarray(observation.joint_torques_nm, dtype=np.float64)
    wheel_torques = torques[list(ACTIVE_16DOF_REFERENCE_INDICES[8:12])]
    angular_velocity = np.asarray(
        observation.base_angular_velocity_rad_s, dtype=np.float64
    ).reshape(3)
    return SensorObservation(
        time_s=float(observation.time_s),
        wheel_velocity_rad_s=tuple(float(value) for value in wheel_velocities),
        wheel_torque_nm=tuple(float(value) for value in wheel_torques),
        imu_acceleration_mps2=tuple(float(value) for value in acceleration_body),
        imu_gyroscope_rad_s=tuple(float(value) for value in angular_velocity),
        imu_roll_rad=float(observation.roll_rad),
        imu_pitch_rad=float(observation.pitch_rad),
    )
