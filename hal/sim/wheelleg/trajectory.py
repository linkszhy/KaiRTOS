"""Python/ctypes 适配 12-DOF 五次多项式轨迹 C ABI，并驱动带状态的周期执行器。

核心五次多项式与执行检查在 ``controllers/wheelleg/trajectory.cpp``；
本模块只做 ctypes 内存布局、参数转换、结果字典化和明确错误上报。
"""

from __future__ import annotations

import ctypes
import math
from numbers import Integral
from pathlib import Path

import numpy as np

from .kinematics import (
    IK_STATUS_NAMES,
    KinematicsAdapter,
    KinematicsLibraryError,
    _Config,
    _IKConfig,
    _LegIKResult,
    _WheelPosition,
    _WheelVelocity,
    _validated_free_axes_mask,
)

TRAJECTORY_STATUS_NAMES = {
    0: "ok",
    1: "finished",
    2: "invalid_parameter",
    3: "invalid_time",
    4: "invalid_config",
    5: "limit_exceeded",
    6: "ik_failed",
    7: "joint_position_limit",
    8: "joint_velocity_limit",
    9: "roundtrip_error",
    10: "numeric_error",
    11: "initial_pose_mismatch",
}


class TrajectoryError(RuntimeError):
    """轨迹采样或周期执行返回非零状态时抛出，含轨迹与 IK 诊断。"""

    def __init__(self, status: int, message: str = "", ik_status: int = 0) -> None:
        """保存轨迹/IK 状态码并构造可读错误信息。

        参数：
            status: 轨迹状态码。
            message: 可选上下文说明。
            ik_status: 最近一次 IK 状态码，非 IK 失败时通常为0(ok)。
        """
        self.status = int(status)
        self.status_name = TRAJECTORY_STATUS_NAMES.get(self.status, "unknown")
        self.ik_status = int(ik_status)
        self.ik_status_name = IK_STATUS_NAMES.get(self.ik_status, "unknown")
        text = message or "trajectory operation failed"
        suffix = ""
        if self.status == 6:
            suffix = f", ik_status={self.ik_status} ({self.ik_status_name})"
        super().__init__(f"{text}: {self.status_name} (status={self.status}{suffix})")


class _TrajectoryAcceleration(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class _TrajectorySegment(ctypes.Structure):
    _fields_ = [
        ("start_m", _WheelPosition),
        ("end_m", _WheelPosition),
        ("duration_s", ctypes.c_double),
    ]


class _TrajectorySample(ctypes.Structure):
    _fields_ = [
        ("position_m", _WheelPosition),
        ("velocity_mps", _WheelVelocity),
        ("acceleration_mps2", _TrajectoryAcceleration),
        ("status", ctypes.c_int32),
    ]


class _TrajectoryConfig(ctypes.Structure):
    _fields_ = [
        ("max_linear_speed_mps", ctypes.c_double),
        ("max_linear_acceleration_mps2", ctypes.c_double),
        ("control_period_s", ctypes.c_double),
        ("max_joint_speed_rad_s", ctypes.c_double),
        ("max_roundtrip_error_m", ctypes.c_double),
        ("free_axes_mask", ctypes.c_uint32),
        ("ik", _IKConfig),
    ]


class _TrajectoryExecutionState(ctypes.Structure):
    _fields_ = [
        ("previous_hip_angle_rad", ctypes.c_double),
        ("previous_knee_angle_rad", ctypes.c_double),
        ("previous_success_time_s", ctypes.c_double),
        ("previous_command_time_s", ctypes.c_double),
        ("has_success", ctypes.c_uint32),
        ("has_command", ctypes.c_uint32),
        ("last_ik_status", ctypes.c_int32),
    ]


class _TrajectoryStepResult(ctypes.Structure):
    _fields_ = [
        ("desired", _TrajectorySample),
        ("ik", _LegIKResult),
        ("achieved_position_m", _WheelPosition),
        ("hip_velocity_rad_s", ctypes.c_double),
        ("knee_velocity_rad_s", ctypes.c_double),
        ("roundtrip_error_m", ctypes.c_double),
        ("status", ctypes.c_int32),
    ]


class TrajectoryState:
    """周期执行器的显式状态；只有成功步骤才更新参考角与上一时刻。"""

    def __init__(
        self,
        initial_hip_angle_rad: float,
        initial_knee_angle_rad: float,
    ) -> None:
        """创建尚未有成功步骤的状态，并保存初始参考角。

        参数：
            initial_hip_angle_rad: 初始有效髋角，单位 rad。
            initial_knee_angle_rad: 初始有效膝角，单位 rad。
        """
        self._c = _TrajectoryExecutionState()
        self._c.previous_hip_angle_rad = float(initial_hip_angle_rad)
        self._c.previous_knee_angle_rad = float(initial_knee_angle_rad)
        self._c.previous_success_time_s = 0.0
        self._c.previous_command_time_s = 0.0
        self._c.has_success = 0
        self._c.has_command = 0
        self._c.last_ik_status = 0

    @property
    def previous_hip_angle_rad(self) -> float:
        """最近一次成功/初始的髋参考角，单位 rad。"""
        return float(self._c.previous_hip_angle_rad)

    @property
    def previous_knee_angle_rad(self) -> float:
        """最近一次成功/初始的膝参考角，单位 rad。"""
        return float(self._c.previous_knee_angle_rad)

    @property
    def previous_success_time_s(self) -> float:
        """上一次成功求解并提交新参考角的全局时间，单位 s。"""
        return float(self._c.previous_success_time_s)

    @property
    def previous_command_time_s(self) -> float:
        """上一次实际控制时刻（新指令或失败保持旧指令），单位 s。"""
        return float(self._c.previous_command_time_s)

    @property
    def has_success(self) -> bool:
        """是否已经至少成功提交过一个控制周期。"""
        return bool(self._c.has_success)

    @property
    def has_command(self) -> bool:
        """是否已有实际控制基准；失败保持旧指令也会置位。"""
        return bool(self._c.has_command)

    @property
    def last_ik_status(self) -> int:
        """最近一次 IK 诊断状态码（不参与下一周期参考角）。"""
        return int(self._c.last_ik_status)

    @property
    def last_ik_status_name(self) -> str:
        """最近一次 IK 状态码的诊断名称。"""
        return IK_STATUS_NAMES.get(self.last_ik_status, "unknown")


class TrajectoryAdapter:
    """加载轨迹 C ABI，复用 KinematicsAdapter 的动态库与真实几何配置。"""

    def __init__(
        self,
        library_path: Path | str | None = None,
        kinematics: KinematicsAdapter | None = None,
    ) -> None:
        """加载轨迹扩展符号并读取默认轨迹配置。

        参数：
            library_path: 可选动态库路径；None 使用 build 目录默认产物。
            kinematics: 可选复用的 KinematicsAdapter；None 时新建并加载同库。
        异常：
            KinematicsLibraryError: 动态库缺轨迹符号、ABI 不匹配或默认配置读取失败。
        """
        self.kinematics = kinematics or KinematicsAdapter(library_path=library_path)
        self._lib = self.kinematics._lib
        required = (
            "wheelleg_trajectory_abi_version",
            "wheelleg_trajectory_default_config",
            "wheelleg_trajectory_validate",
            "wheelleg_trajectory_sample",
            "wheelleg_trajectory_step",
        )
        missing = [name for name in required if not hasattr(self._lib, name)]
        if missing:
            raise KinematicsLibraryError(
                "运动学动态库缺少轨迹规划 C ABI 符号：" + ", ".join(missing)
                + "；请重新运行 make wheelleg-kinematics-lib 或 "
                "build_wheelleg_kinematics.ps1 -Force 重建库。"
            )
        self._lib.wheelleg_trajectory_abi_version.argtypes = []
        self._lib.wheelleg_trajectory_abi_version.restype = ctypes.c_uint32
        self._lib.wheelleg_trajectory_default_config.argtypes = [
            ctypes.POINTER(_TrajectoryConfig)
        ]
        self._lib.wheelleg_trajectory_default_config.restype = ctypes.c_int
        self._lib.wheelleg_trajectory_validate.argtypes = [
            ctypes.POINTER(_TrajectorySegment), ctypes.POINTER(_TrajectoryConfig)
        ]
        self._lib.wheelleg_trajectory_validate.restype = ctypes.c_int
        self._lib.wheelleg_trajectory_sample.argtypes = [
            ctypes.POINTER(_TrajectorySegment), ctypes.POINTER(_TrajectoryConfig),
            ctypes.c_double, ctypes.POINTER(_TrajectorySample),
        ]
        self._lib.wheelleg_trajectory_sample.restype = ctypes.c_int
        self._lib.wheelleg_trajectory_step.argtypes = [
            ctypes.POINTER(_Config), ctypes.c_uint32,
            ctypes.POINTER(_TrajectorySegment), ctypes.POINTER(_TrajectoryConfig),
            ctypes.c_double, ctypes.c_double,
            ctypes.POINTER(_TrajectoryExecutionState),
            ctypes.POINTER(_TrajectoryStepResult),
        ]
        self._lib.wheelleg_trajectory_step.restype = ctypes.c_int
        if int(self._lib.wheelleg_trajectory_abi_version()) != 2:
            raise KinematicsLibraryError("轨迹 C ABI 版本不匹配，期望 2")
        self._config = _TrajectoryConfig()
        if self._lib.wheelleg_trajectory_default_config(ctypes.byref(self._config)) != 0:
            raise KinematicsLibraryError("无法读取默认轨迹配置")

    def _make_config(self, overrides: dict | None = None) -> _TrajectoryConfig:
        """从 C++ 默认值构造轨迹配置并按可选字典覆盖字段。

        参数：
            overrides: 可选 dict，允许 max_linear_speed_mps、
                max_linear_acceleration_mps2、control_period_s、max_joint_speed_rad_s、
                max_roundtrip_error_m、free_axes_mask（0..6）、ik（IK 配置 dict）。
        返回：
            ctypes 轨迹配置结构体。
        异常：
            ValueError: 未知键、非法类型或范围。
        """
        config = _TrajectoryConfig()
        if self._lib.wheelleg_trajectory_default_config(ctypes.byref(config)) != 0:
            raise KinematicsLibraryError("无法读取默认轨迹配置")
        if overrides is not None:
            allowed = {
                "max_linear_speed_mps", "max_linear_acceleration_mps2",
                "control_period_s", "max_joint_speed_rad_s",
                "max_roundtrip_error_m", "free_axes_mask", "ik",
            }
            unknown = set(overrides) - allowed
            if unknown:
                raise ValueError(f"unknown trajectory config keys: {sorted(unknown)}")
            for key, value in overrides.items():
                if key == "free_axes_mask":
                    config.free_axes_mask = _validated_free_axes_mask(value)
                elif key == "ik":
                    if not isinstance(value, dict):
                        raise ValueError("trajectory config ik must be a dict")
                    config.ik = self.kinematics._make_ik_config(value)
                else:
                    config_value = float(value)
                    if not math.isfinite(config_value) or config_value <= 0.0:
                        raise ValueError(f"{key} must be a positive finite number")
                    setattr(config, key, config_value)
        return config

    @staticmethod
    def _make_segment(segment: dict) -> _TrajectorySegment:
        """把 Python 起点/终点/时长字典转换为 C ABI 轨迹段。

        参数：
            segment: 含 start_m、end_m（长度3，单位m）与 duration_s（s）的 dict。
        返回：
            ctypes 轨迹段结构体。
        异常：
            ValueError: 缺少/多出键或数组形状非法。
        """
        required = {"start_m", "end_m", "duration_s"}
        if set(segment) != required:
            raise ValueError(f"trajectory segment requires keys {sorted(required)}")
        start = np.asarray(segment["start_m"], dtype=np.float64)
        end = np.asarray(segment["end_m"], dtype=np.float64)
        if start.shape != (3,) or end.shape != (3,):
            raise ValueError("start_m and end_m must have shape (3,)")
        result = _TrajectorySegment()
        result.start_m = _WheelPosition(*map(float, start))
        result.end_m = _WheelPosition(*map(float, end))
        result.duration_s = float(segment["duration_s"])
        return result

    @staticmethod
    def _decode_sample(sample: _TrajectorySample) -> dict:
        """把 ctypes 轨迹采样转换为 Python 字典。

        参数：
            sample: 已成功填充的 C 轨迹采样。
        返回：
            含 position_m、velocity_mps、acceleration_mps2（ndarray）、status/status_name 的字典。
        """
        status = int(sample.status)
        return {
            "position_m": np.array(
                [sample.position_m.x, sample.position_m.y, sample.position_m.z],
                dtype=np.float64,
            ),
            "velocity_mps": np.array(
                [sample.velocity_mps.x, sample.velocity_mps.y, sample.velocity_mps.z],
                dtype=np.float64,
            ),
            "acceleration_mps2": np.array(
                [sample.acceleration_mps2.x, sample.acceleration_mps2.y,
                 sample.acceleration_mps2.z],
                dtype=np.float64,
            ),
            "status": status,
            "status_name": TRAJECTORY_STATUS_NAMES.get(status, "unknown"),
        }

    def validate(self, segment: dict, config: dict | None = None) -> int:
        """验证段/配置并返回轨迹状态码，不抛出非零状态。

        参数：
            segment: 起点、终点、持续时间字典。
            config: 可选轨迹配置覆盖字典。
        返回：
            WHEEL_LEG_TRAJECTORY_* 数值状态码。
        """
        c_segment = self._make_segment(segment)
        c_config = self._make_config(config)
        return int(self._lib.wheelleg_trajectory_validate(
            ctypes.byref(c_segment), ctypes.byref(c_config)
        ))

    def sample(
        self, segment: dict, relative_time_s: float, config: dict | None = None
    ) -> dict:
        """在相对时间采样五次多项式目标位置/速度/加速度。

        参数：
            segment: 起点、终点、持续时间字典。
            relative_time_s: 相对时间 t，单位 s；t≥T 返回 finished 与终点零速度/加速度。
            config: 可选轨迹配置覆盖字典。
        返回：
            采样字典，含 position_m、velocity_mps、acceleration_mps2、status/status_name。
        异常：
            TrajectoryError: C++ 返回非零且非 finished 的状态。
        """
        c_segment = self._make_segment(segment)
        c_config = self._make_config(config)
        sample = _TrajectorySample()
        status = int(self._lib.wheelleg_trajectory_sample(
            ctypes.byref(c_segment), ctypes.byref(c_config),
            float(relative_time_s), ctypes.byref(sample),
        ))
        if status not in (0, 1):
            raise TrajectoryError(status, "trajectory sample failed")
        return self._decode_sample(sample)

    def step(
        self,
        leg_index: int,
        segment: dict,
        relative_time_s: float,
        control_time_s: float,
        state: TrajectoryState,
        config: dict | None = None,
    ) -> dict:
        """执行一个控制周期：采样→IK→限位/限速→FK回代，成功才提交状态。

        参数：
            leg_index: 0..3 对应 FL、FR、RL、RR。
            segment: 当前轨迹段（起点/终点/持续时间）。
            relative_time_s: 相对段起点的时间，单位 s。
            control_time_s: 全局单调控制时刻，单位 s，用于 Δq/Δt。
            state: TrajectoryState，由本调用成功时更新；失败时数值参考角/时间不变。
            config: 可选轨迹配置覆盖字典（含自由轴 mask 与 IK 配置）。
        返回：
            含 desired_position_m、desired_velocity_mps、desired_acceleration_mps2、
            hip_angle_rad、knee_angle_rad、achieved_position_m、hip/knee_velocity_rad_s、
            roundtrip_error_m、ik_iterations、status/status_name 的字典。
        异常：
            TrajectoryError: 非零且非 finished 状态；含 status/status_name/ik_status。
            ValueError: 腿编号类型/范围非法或配置/段字典非法。
        """
        if isinstance(leg_index, bool) or not isinstance(leg_index, Integral) or not (
            0 <= int(leg_index) < 4
        ):
            raise ValueError("leg_index must be an integer in 0..3")
        if not isinstance(state, TrajectoryState):
            raise ValueError("state must be a TrajectoryState")
        c_segment = self._make_segment(segment)
        c_config = self._make_config(config)
        result = _TrajectoryStepResult()
        status = int(self._lib.wheelleg_trajectory_step(
            ctypes.byref(self.kinematics._config), int(leg_index),
            ctypes.byref(c_segment), ctypes.byref(c_config),
            float(relative_time_s), float(control_time_s),
            ctypes.byref(state._c), ctypes.byref(result),
        ))
        if status not in (0, 1):
            raise TrajectoryError(
                status, f"leg {leg_index} trajectory step failed",
                int(state._c.last_ik_status),
            )
        sample = self._decode_sample(result.desired)
        return {
            "desired_position_m": sample["position_m"],
            "desired_velocity_mps": sample["velocity_mps"],
            "desired_acceleration_mps2": sample["acceleration_mps2"],
            "hip_angle_rad": float(result.ik.hip_angle_rad),
            "knee_angle_rad": float(result.ik.knee_angle_rad),
            "achieved_position_m": np.array(
                [result.achieved_position_m.x, result.achieved_position_m.y,
                 result.achieved_position_m.z],
                dtype=np.float64,
            ),
            "hip_velocity_rad_s": float(result.hip_velocity_rad_s),
            "knee_velocity_rad_s": float(result.knee_velocity_rad_s),
            "roundtrip_error_m": float(result.roundtrip_error_m),
            "ik_iterations": int(result.ik.iterations),
            "ik_position_error_m": float(result.ik.position_error_m),
            "status": int(result.status),
            "status_name": TRAJECTORY_STATUS_NAMES.get(int(result.status), "unknown"),
        }
