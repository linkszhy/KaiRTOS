"""统一 C++ 控制器（RobotObservation -> State -> Controller -> RobotAction）的 Python 适配层。

旧的 ``CppVelocityController`` 继续调用 ``wheelleg_velocity.h``，用于 16-DOF 对照；
本模块调用新的 ``wheelleg_controller.h``，仿真侧默认使用 12-DOF 配置。ctypes
只负责整理结构体与动作布局，速度公式、状态估计、过期观测判定和限幅都在 C++。
"""

from __future__ import annotations

import ctypes
import math
from pathlib import Path

import numpy as np

from .cpp_controller import (
    CppControllerLibraryError,
    VelocityControlDiagnostics,
    default_library_path,
)

# 原始/估计/动作结构在 C ABI 中固定为 16 个槽位；调用者按 joint_count 取前 N 个。
_MAX_JOINTS = 16
_WHEEL_COUNT = 4
_ACTIVE_12DOF_REF_INDICES = (1, 2, 4, 5, 7, 8, 10, 11, 12, 13, 14, 15)
_STATUS_NAMES = {
    0: "ok",
    1: "invalid_config",
    2: "invalid_state",
    3: "stale_observation",
    4: "invalid_command",
    5: "unsupported_command",
    6: "numeric_error",
    7: "invalid_argument",
}


class _CObservation(ctypes.Structure):
    _fields_ = [
        ("sequence", ctypes.c_uint64), ("joint_count", ctypes.c_uint32),
        ("valid", ctypes.c_uint32), ("sample_time_s", ctypes.c_double),
        ("base_position_m", ctypes.c_double * 3),
        ("base_quaternion_wxyz", ctypes.c_double * 4),
        ("base_linear_velocity_world_mps", ctypes.c_double * 3),
        ("base_angular_velocity_rad_s", ctypes.c_double * 3),
        ("joint_positions_rad", ctypes.c_double * _MAX_JOINTS),
        ("joint_velocities_rad_s", ctypes.c_double * _MAX_JOINTS),
        ("joint_torques_nm", ctypes.c_double * _MAX_JOINTS),
        ("wheel_contact_mask", ctypes.c_uint32),
        ("motor_saturated_mask", ctypes.c_uint32),
    ]


class _CState(ctypes.Structure):
    _fields_ = [
        ("sequence", ctypes.c_uint64), ("joint_count", ctypes.c_uint32),
        ("valid", ctypes.c_uint32), ("sample_time_s", ctypes.c_double),
        ("age_s", ctypes.c_double), ("base_position_m", ctypes.c_double * 3),
        ("base_quaternion_wxyz", ctypes.c_double * 4),
        ("base_linear_velocity_body_mps", ctypes.c_double * 3),
        ("base_angular_velocity_rad_s", ctypes.c_double * 3),
        ("roll_rad", ctypes.c_double), ("pitch_rad", ctypes.c_double),
        ("yaw_rad", ctypes.c_double),
        ("joint_positions_rad", ctypes.c_double * _MAX_JOINTS),
        ("joint_velocities_rad_s", ctypes.c_double * _MAX_JOINTS),
        ("joint_torques_nm", ctypes.c_double * _MAX_JOINTS),
        ("wheel_contact_mask", ctypes.c_uint32),
        ("motor_saturated_mask", ctypes.c_uint32),
    ]


class _CCommand(ctypes.Structure):
    _fields_ = [
        ("sequence", ctypes.c_uint64), ("mode", ctypes.c_uint32),
        ("emergency_stop", ctypes.c_uint32),
        ("body_velocity_mps", ctypes.c_double * 3), ("yaw_rate_rad_s", ctypes.c_double),
    ]


class _CAction(ctypes.Structure):
    _fields_ = [
        ("command_sequence", ctypes.c_uint64), ("joint_count", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("position_rad", ctypes.c_double * _MAX_JOINTS),
        ("velocity_rad_s", ctypes.c_double * _MAX_JOINTS),
        ("torque_nm", ctypes.c_double * _MAX_JOINTS),
    ]


class _CDiagnostics(ctypes.Structure):
    _fields_ = [
        ("target_vx_mps", ctypes.c_double), ("observed_vx_mps", ctypes.c_double),
        ("feedforward_rad_s", ctypes.c_double), ("feedback_rad_s", ctypes.c_double),
        ("unsaturated_wheel_rad_s", ctypes.c_double),
        ("wheel_saturated", ctypes.c_uint32), ("reserved", ctypes.c_uint32),
    ]


class _CInfo(ctypes.Structure):
    _fields_ = [
        ("dof", ctypes.c_uint32), ("leg_joint_count", ctypes.c_uint32),
        ("wheel_joint_count", ctypes.c_uint32),
        ("hip_abduction_actuated", ctypes.c_uint32),
        ("control_period_s", ctypes.c_double),
        ("observation_timeout_s", ctypes.c_double),
        ("wheel_radius_m", ctypes.c_double), ("velocity_kp", ctypes.c_double),
        ("correction_limit_rad_s", ctypes.c_double),
        ("wheel_speed_limit_rad_s", ctypes.c_double),
        ("default_joint_positions_rad", ctypes.c_double * _MAX_JOINTS),
    ]


def _status_name(status: int) -> str:
    """把统一控制器 C ABI 状态码转为可读名称。

    参数：
        status: C ABI 返回的整数状态码。
    返回：
        对应名称；未知值返回 unknown_status_<编号>。
    """
    return _STATUS_NAMES.get(int(status), f"unknown_status_{int(status)}")


class UnifiedCppController:
    """仿真端统一控制器适配器；默认 dof=12，同一 C ABI 也支持 dof=16 参考配置。"""

    def __init__(
        self,
        library_path: Path | str | None = None,
        *,
        dof: int = 12,
        kp: float | None = None,
        correction_limit_rad_s: float | None = None,
        wheel_limit_rad_s: float | None = None,
    ) -> None:
        """加载 C ABI 并创建一个不透明控制器句柄。

        参数：
            library_path: 动态库路径；None 时使用 build 目录的默认产物。
            dof: 主动自由度数，当前支持 12 或 16。
            kp: 可选速度外环增益覆盖，单位 (rad/s)/(m/s)。
            correction_limit_rad_s: 可选反馈校正上限覆盖，单位 rad/s。
            wheel_limit_rad_s: 可选最终轮速上限覆盖，单位 rad/s。
        异常：
            CppControllerLibraryError: 动态库缺失、符号或 ABI 不匹配。
            ValueError: dof 或增益参数非法。
        """
        self.library_path = Path(library_path or default_library_path()).resolve()
        self._lib = self._load_library(self.library_path)
        self._handle = self._lib.wheelleg_controller_create(int(dof))
        if not self._handle:
            raise ValueError(f"不支持的轮腿控制器自由度：{dof}")
        self._observation = _CObservation()
        self._action = _CAction()
        self._command = _CCommand()
        self._diagnostics = _CDiagnostics()
        self._target_vx_mps = 0.0
        self._last_diagnostics: VelocityControlDiagnostics | None = None
        self._sequence = 0
        self._info = _CInfo()
        try:
            self._refresh_info()
            info = self._info
            self._active_reference_indices = (
                _ACTIVE_12DOF_REF_INDICES if info.dof == 12 else tuple(range(16))
            )
            if kp is not None or correction_limit_rad_s is not None or wheel_limit_rad_s is not None:
                effective_kp = info.velocity_kp if kp is None else float(kp)
                effective_limit = (
                    info.correction_limit_rad_s
                    if correction_limit_rad_s is None
                    else float(correction_limit_rad_s)
                )
                effective_wheel = (
                    info.wheel_speed_limit_rad_s
                    if wheel_limit_rad_s is None
                    else float(wheel_limit_rad_s)
                )
                status = self._lib.wheelleg_controller_set_velocity_gains(
                    self._handle, effective_kp, effective_limit, effective_wheel
                )
                if status != 0:
                    raise ValueError(_status_name(status))
                self._refresh_info()
        except Exception:
            self.close()
            raise

    @staticmethod
    def _load_library(path: Path) -> ctypes.CDLL:
        """加载共享库、声明统一 C ABI 函数签名并检查版本。

        参数：
            path: 动态库文件路径。
        返回：
            已绑定签名的 CDLL。
        异常：
            CppControllerLibraryError: 文件缺失、格式不支持或 ABI 版本不符。
        """
        if not path.is_file():
            raise CppControllerLibraryError(
                f"未找到轮腿控制器动态库：{path}。请先运行 make wheelleg-controller-lib"
            )
        try:
            library = ctypes.CDLL(str(path))
        except OSError as exc:
            raise CppControllerLibraryError(f"无法加载动态库 {path}: {exc}") from exc
        library.wheelleg_controller_abi_version.argtypes = []
        library.wheelleg_controller_abi_version.restype = ctypes.c_uint32
        library.wheelleg_controller_create.argtypes = [ctypes.c_uint32]
        library.wheelleg_controller_create.restype = ctypes.c_void_p
        library.wheelleg_controller_destroy.argtypes = [ctypes.c_void_p]
        library.wheelleg_controller_destroy.restype = None
        library.wheelleg_controller_reset.argtypes = [ctypes.c_void_p]
        library.wheelleg_controller_reset.restype = ctypes.c_int
        library.wheelleg_controller_get_info.argtypes = [ctypes.c_void_p, ctypes.POINTER(_CInfo)]
        library.wheelleg_controller_get_info.restype = ctypes.c_int
        library.wheelleg_controller_set_velocity_gains.argtypes = [
            ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double
        ]
        library.wheelleg_controller_set_velocity_gains.restype = ctypes.c_int
        library.wheelleg_controller_update_observation.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(_CObservation), ctypes.c_double,
            ctypes.POINTER(_CCommand), ctypes.POINTER(_CAction),
            ctypes.POINTER(_CDiagnostics),
        ]
        library.wheelleg_controller_update_observation.restype = ctypes.c_int
        if int(library.wheelleg_controller_abi_version()) != 1:
            raise CppControllerLibraryError("统一轮腿控制器 ABI 版本不匹配，期望 1")
        return library

    def _refresh_info(self) -> None:
        """从 C++ 句柄读取当前配置；失败时抛出 ValueError。"""
        status = self._lib.wheelleg_controller_get_info(
            self._handle, ctypes.byref(self._info)
        )
        if status != 0:
            raise ValueError(f"读取统一控制器配置失败：{_status_name(status)}")

    @property
    def dof(self) -> int:
        """当前控制器的主动自由度数。"""
        return int(self._info.dof)

    @property
    def linear_velocity_mps(self) -> float:
        """当前机体系前向速度目标，单位 m/s。"""
        return self._target_vx_mps

    @linear_velocity_mps.setter
    def linear_velocity_mps(self, value: float) -> None:
        """设置前向速度目标；仅接受有限值，限幅由 C++ 控制器完成。

        参数：
            value: 目标机体系前进速度，单位 m/s。
        """
        command = float(value)
        if not math.isfinite(command):
            raise ValueError("linear_velocity_mps must be finite")
        self._target_vx_mps = command

    @property
    def last_diagnostics(self) -> VelocityControlDiagnostics | None:
        """最近一次成功更新的诊断量；失败或 reset 后为 None。"""
        return self._last_diagnostics

    @property
    def config_dict(self) -> dict[str, object]:
        """返回统一控制器当前配置副本，供实验记录和摘要使用。"""
        return {
            "dof": int(self._info.dof),
            "leg_joint_count": int(self._info.leg_joint_count),
            "wheel_joint_count": int(self._info.wheel_joint_count),
            "hip_abduction_actuated": bool(self._info.hip_abduction_actuated),
            "radius_m": float(self._info.wheel_radius_m),
            "kp": float(self._info.velocity_kp),
            "correction_limit_rad_s": float(self._info.correction_limit_rad_s),
            "wheel_limit_rad_s": float(self._info.wheel_speed_limit_rad_s),
            "stance_rad": tuple(
                float(self._info.default_joint_positions_rad[i])
                for i in range(self._info.dof)
            ),
        }

    def reset(self) -> None:
        """重置 C++ 控制器内部状态、前向指令与诊断量。"""
        status = self._lib.wheelleg_controller_reset(self._handle)
        if status != 0:
            raise ValueError(f"重置统一控制器失败：{_status_name(status)}")
        self._target_vx_mps = 0.0
        self._last_diagnostics = None

    def close(self) -> None:
        """释放 C++ 不透明句柄；可重复调用。"""
        handle = getattr(self, "_handle", None)
        if handle:
            self._lib.wheelleg_controller_destroy(handle)
            self._handle = None

    def __del__(self) -> None:
        """对象销毁时尽力释放 C++ 资源，不在析构中抛出异常。"""
        try:
            self.close()
        except Exception:
            pass

    def act(self, observation) -> tuple[np.ndarray, np.ndarray]:
        """把一条延迟观测送入统一 C++ 状态估计器并取回兼容仿真的动作。

        参数：
            observation: MuJoCo 观测；``age_s`` 表示该帧年龄，缺省视为 0。
        返回：
            (leg_targets_12, wheel_targets_4)，腿数组保持稳定旧布局，12-DOF 的固定位填 0。
        """
        self._last_diagnostics = None
        age_s = float(getattr(observation, "age_s", 0.0))
        if not math.isfinite(age_s) or age_s < 0.0:
            raise ValueError("observation age_s must be finite and non-negative")
        now_s = float(observation.time_s) + age_s
        self._fill_observation(observation)
        self._sequence += 1
        self._command = _CCommand(
            sequence=self._sequence, mode=1, emergency_stop=0,
            body_velocity_mps=(float(self._target_vx_mps), 0.0, 0.0), yaw_rate_rad_s=0.0,
        )
        status = self._lib.wheelleg_controller_update_observation(
            self._handle, ctypes.byref(self._observation), ctypes.c_double(now_s),
            ctypes.byref(self._command), ctypes.byref(self._action),
            ctypes.byref(self._diagnostics),
        )
        if status != 0:
            raise ValueError(
                f"轮腿统一控制器拒绝本次观测（{_status_name(status)}）"
            )

        leg_targets = np.zeros(12, dtype=np.float64)
        wheel_targets = np.zeros(_WHEEL_COUNT, dtype=np.float64)
        for active_index, reference_index in enumerate(self._active_reference_indices):
            if reference_index < 12:
                leg_targets[reference_index] = self._action.position_rad[active_index]
            else:
                wheel_targets[reference_index - 12] = self._action.velocity_rad_s[active_index]
        if not np.isfinite(leg_targets).all() or not np.isfinite(wheel_targets).all():
            raise ValueError("统一 C++ 控制器返回了非有限动作")
        diagnostics = self._diagnostics
        self._last_diagnostics = VelocityControlDiagnostics(
            target_vx_mps=float(diagnostics.target_vx_mps),
            observed_vx_mps=float(diagnostics.observed_vx_mps),
            feedforward_rad_s=float(diagnostics.feedforward_rad_s),
            feedback_rad_s=float(diagnostics.feedback_rad_s),
            unsaturated_wheel_rad_s=float(diagnostics.unsaturated_wheel_rad_s),
            wheel_saturated=bool(diagnostics.wheel_saturated),
        )
        return leg_targets, wheel_targets

    def _fill_observation(self, observation) -> None:
        """把 Python/MuJoCo 观测整理为 C ABI 原始观测结构。

        参数：
            observation: 具有 MuJoCo 字段与可选接触/饱和位图的观测对象。
        """
        raw = self._observation
        raw.sequence = self._sequence + 1
        raw.joint_count = self.dof
        raw.valid = 1
        raw.sample_time_s = float(observation.time_s)
        for index in range(3):
            raw.base_position_m[index] = float(observation.base_position_m[index])
            raw.base_linear_velocity_world_mps[index] = float(
                observation.base_linear_velocity_mps[index]
            )
            raw.base_angular_velocity_rad_s[index] = float(
                observation.base_angular_velocity_rad_s[index]
            )
        for index in range(4):
            raw.base_quaternion_wxyz[index] = float(
                observation.base_quaternion_wxyz[index]
            )
        torques = np.asarray(
            getattr(observation, "joint_torques_nm", None)
            if getattr(observation, "joint_torques_nm", None) is not None
            else np.zeros(_MAX_JOINTS, dtype=np.float64),
            dtype=np.float64,
        )
        if torques.shape != (_MAX_JOINTS,):
            raise ValueError("joint_torques_nm must have shape (16,)")
        raw.wheel_contact_mask = int(getattr(observation, "wheel_contact_mask", 0))
        reference_saturated = int(getattr(observation, "motor_saturated_mask", 0))
        active_saturated = 0
        for active_index, reference_index in enumerate(self._active_reference_indices):
            if reference_index < 12:
                position = float(observation.leg_joint_positions_rad[reference_index])
                velocity = float(observation.leg_joint_velocities_rad_s[reference_index])
                torque = float(torques[reference_index])
            else:
                wheel_index = reference_index - 12
                position = float(observation.wheel_positions_rad[wheel_index])
                velocity = float(observation.wheel_velocities_rad_s[wheel_index])
                torque = float(torques[reference_index])
            raw.joint_positions_rad[active_index] = position
            raw.joint_velocities_rad_s[active_index] = velocity
            raw.joint_torques_nm[active_index] = torque
            if reference_saturated & (1 << reference_index):
                active_saturated |= 1 << active_index
        raw.motor_saturated_mask = active_saturated
