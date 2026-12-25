"""Day 7 关节轨迹跟踪 C ABI v1 的 ctypes 适配。

复用统一控制器的 C 原始观测/动作结构布局；Python 只负责把 MuJoCo
观测整理成 C ABI、把 12-DOF 参考交给 C++ 跟踪状态机，并把动作写回
MuJoCo。位置 PD 仍在 MuJoCo 腿部 position actuator 中，Python/C++ 不重复叠加。
"""

from __future__ import annotations

import ctypes
import math
import sys
import time
from pathlib import Path

import numpy as np

from .constants import (
    ACTIVE_16DOF_REFERENCE_INDICES,
    DEFAULT_LEG_POSITION_RAD,
)
from .unified_controller import _CAction, _CObservation

_MAX_JOINTS = 16
_ACTIVE_12DOF_REF_INDICES = ACTIVE_16DOF_REFERENCE_INDICES

JOINT_TRACKING_STATUS_NAMES = {
    0: "ok",
    1: "invalid_config",
    2: "invalid_state",
    3: "stale_observation",
    4: "invalid_reference",
    5: "reference_unavailable",
    6: "joint_target_out_of_range",
    7: "joint_velocity_limit_exceeded",
    8: "wheel_velocity_limit_exceeded",
    9: "command_rate_exceeded",
    10: "tracking_error_exceeded",
    11: "emergency_stop",
    12: "numeric_error",
    13: "invalid_argument",
    14: "persistent_reference_loss",
    15: "persistent_observation_loss",
    16: "rearm_in_progress",
}

DEFAULT_ACTIVE_LEG_POSITION_RAD = tuple(
    float(DEFAULT_LEG_POSITION_RAD[index])
    for index in _ACTIVE_12DOF_REF_INDICES[:8]
)


class JointTrackingLibraryError(RuntimeError):
    """关节跟踪动态库缺失、符号/ABI不匹配或对象创建失败时抛出。"""


class _CJointTrackingConfig(ctypes.Structure):
    _fields_ = [
        ("max_joint_speed_rad_s", ctypes.c_double),
        ("max_wheel_speed_rad_s", ctypes.c_double),
        ("max_command_rate_rad_s", ctypes.c_double),
        ("max_tracking_position_error_rad", ctypes.c_double),
        ("max_tracking_velocity_error_rad_s", ctypes.c_double),
        ("max_tracking_error_cycles", ctypes.c_uint32),
        ("max_reference_loss_cycles", ctypes.c_uint32),
        ("max_observation_loss_cycles", ctypes.c_uint32),
        ("emergency_stop_requested", ctypes.c_uint32),
    ]


class _CJointTrackingReference(ctypes.Structure):
    _fields_ = [
        ("joint_count", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
        ("position_rad", ctypes.c_double * _MAX_JOINTS),
        ("velocity_rad_s", ctypes.c_double * _MAX_JOINTS),
    ]


class _CJointTrackingDiagnostics(ctypes.Structure):
    _fields_ = [
        ("update_count", ctypes.c_uint64),
        ("last_status", ctypes.c_int32),
        ("consecutive_tracking_error_cycles", ctypes.c_uint32),
        ("tracking_error_latched", ctypes.c_uint32),
        ("emergency_stop_latched", ctypes.c_uint32),
        ("max_position_error_rad", ctypes.c_double),
        ("max_velocity_error_rad_s", ctypes.c_double),
        ("max_reference_velocity_rad_s", ctypes.c_double),
        ("max_wheel_velocity_rad_s", ctypes.c_double),
        ("max_command_rate_rad_s", ctypes.c_double),
        ("max_command_step_rad", ctypes.c_double),
        ("position_error_rad", ctypes.c_double * _MAX_JOINTS),
        ("velocity_error_rad_s", ctypes.c_double * _MAX_JOINTS),
        ("action_written", ctypes.c_uint32),
        ("reference_loss_latched", ctypes.c_uint32),
        ("consecutive_reference_loss_cycles", ctypes.c_uint32),
        ("hold_target_latched", ctypes.c_uint32),
        ("observation_loss_latched", ctypes.c_uint32),
        ("consecutive_observation_loss_cycles", ctypes.c_uint32),
    ]


def default_joint_tracking_library_path() -> Path:
    """返回含 FK/IK/轨迹/跟踪扩展的运动学共享库路径。

    返回：
        Linux/WSL 为 build/libwheelleg_kinematics.so；Windows 为同名 .dll。
    """
    filename = (
        "libwheelleg_kinematics.dll"
        if sys.platform == "win32"
        else "libwheelleg_kinematics.so"
    )
    return Path(__file__).resolve().parents[3] / "build" / filename


class JointTrackingAdapter:
    """加载关节跟踪 C ABI，提供参考、配置、诊断和动作的 Python 字典接口。"""

    def __init__(self, library_path: Path | str | None = None) -> None:
        """加载共享库、检查 ABI/符号并创建不透明跟踪控制器。

        参数：
            library_path: 可选共享库路径；None 使用 build 目录默认运动学库。
        异常：
            JointTrackingLibraryError: 文件缺失、符号/ABI不匹配或创建失败。
        """
        path = Path(library_path or default_joint_tracking_library_path()).resolve()
        if not path.is_file():
            raise JointTrackingLibraryError(
                f"未找到关节跟踪动态库：{path}；请先构建 libwheelleg_kinematics"
            )
        try:
            library = ctypes.CDLL(str(path))
        except OSError as exc:
            raise JointTrackingLibraryError(f"无法加载动态库 {path}: {exc}") from exc
        required = (
            "wheelleg_joint_tracking_abi_version",
            "wheelleg_joint_tracking_default_config",
            "wheelleg_joint_tracking_create",
            "wheelleg_joint_tracking_destroy",
            "wheelleg_joint_tracking_reset",
            "wheelleg_joint_tracking_request_emergency_stop",
            "wheelleg_joint_tracking_update_observation",
        )
        missing = [name for name in required if not hasattr(library, name)]
        if missing:
            raise JointTrackingLibraryError(
                "运动学动态库缺少关节跟踪 C ABI 符号：" + ", ".join(missing)
                + "；请重新构建库。"
            )
        library.wheelleg_joint_tracking_abi_version.argtypes = []
        library.wheelleg_joint_tracking_abi_version.restype = ctypes.c_uint32
        library.wheelleg_joint_tracking_default_config.argtypes = [
            ctypes.POINTER(_CJointTrackingConfig)
        ]
        library.wheelleg_joint_tracking_default_config.restype = ctypes.c_int
        library.wheelleg_joint_tracking_create.argtypes = []
        library.wheelleg_joint_tracking_create.restype = ctypes.c_void_p
        library.wheelleg_joint_tracking_destroy.argtypes = [ctypes.c_void_p]
        library.wheelleg_joint_tracking_destroy.restype = None
        library.wheelleg_joint_tracking_reset.argtypes = [ctypes.c_void_p]
        library.wheelleg_joint_tracking_reset.restype = ctypes.c_int
        library.wheelleg_joint_tracking_request_emergency_stop.argtypes = [
            ctypes.c_void_p
        ]
        library.wheelleg_joint_tracking_request_emergency_stop.restype = ctypes.c_int
        library.wheelleg_joint_tracking_update_observation.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(_CObservation), ctypes.c_double,
            ctypes.POINTER(_CJointTrackingReference),
            ctypes.POINTER(_CJointTrackingConfig),
            ctypes.POINTER(_CAction),
            ctypes.POINTER(_CJointTrackingDiagnostics),
        ]
        library.wheelleg_joint_tracking_update_observation.restype = ctypes.c_int
        if int(library.wheelleg_joint_tracking_abi_version()) != 3:
            raise JointTrackingLibraryError("关节跟踪 C ABI 版本不匹配，期望 3")
        self.library_path = path
        self._lib = library
        self._handle = library.wheelleg_joint_tracking_create()
        if not self._handle:
            raise JointTrackingLibraryError("无法创建关节跟踪控制器")
        self._observation = _CObservation()
        self._action = _CAction()
        self._diagnostics = _CJointTrackingDiagnostics()
        self._emergency_observation = _CObservation()
        self._emergency_observation.valid = 0
        self._emergency_observation.joint_count = 12
        self._emergency_reference = _CJointTrackingReference()
        self._emergency_reference.joint_count = 12
        self._emergency_reference.valid = 0
        self._sequence = 0
        self._emergency_latched = False
        self._default_clock_anchor_monotonic_s: float | None = None
        self._default_clock_anchor_observation_time_s = 0.0
        self._default_clock_last_observation_time_s = float("-inf")
        self._default_config_c = _CJointTrackingConfig()
        if library.wheelleg_joint_tracking_default_config(
            ctypes.byref(self._default_config_c)
        ) != 0:
            self.close()
            raise JointTrackingLibraryError("无法读取默认跟踪配置")

    def close(self) -> None:
        """释放 C++ 跟踪控制器；可重复调用。"""
        handle = getattr(self, "_handle", None)
        if handle:
            self._lib.wheelleg_joint_tracking_destroy(handle)
            self._handle = None

    def __del__(self) -> None:
        """对象销毁时尽力释放 C++ 控制器，不在析构中抛出异常。"""
        try:
            self.close()
        except Exception:
            pass

    def reset(self) -> None:
        """清除 C++ 跟踪历史/误差计数/保护与急停锁存；故障后下一有效观测走平滑重使能。"""
        if not self._handle:
            raise JointTrackingLibraryError("tracking controller is closed")
        status = int(self._lib.wheelleg_joint_tracking_reset(self._handle))
        if status != 0:
            raise JointTrackingLibraryError(
                f"reset failed: {JOINT_TRACKING_STATUS_NAMES.get(status, status)}"
            )
        self._emergency_latched = False

    def request_emergency_stop(self) -> None:
        """独立锁存急停请求，不经过普通配置校验；下一周期必写腿保持/轮速0。

        异常：
            JointTrackingLibraryError: 控制器已关闭或底层返回非OK。
        """
        if not self._handle:
            raise JointTrackingLibraryError("tracking controller is closed")
        status = int(
            self._lib.wheelleg_joint_tracking_request_emergency_stop(self._handle)
        )
        if status != 0:
            raise JointTrackingLibraryError(
                "request_emergency_stop failed: "
                f"{JOINT_TRACKING_STATUS_NAMES.get(status, status)}"
            )
        self._emergency_latched = True

    def _make_config(self, overrides: dict | None = None) -> _CJointTrackingConfig:
        """读取C++默认配置并应用可选覆盖。

        参数：
            overrides: 允许 max_joint_speed_rad_s、max_wheel_speed_rad_s、
                max_command_rate_rad_s、max_tracking_position_error_rad、
                max_tracking_velocity_error_rad_s、max_tracking_error_cycles、
                max_reference_loss_cycles、max_observation_loss_cycles、
                emergency_stop_requested。
        返回：
            已校验的 ctypes 跟踪配置。
        异常：
            ValueError: 未知键、非有限/非正阈值或非法整数/标志。
        """
        config = _CJointTrackingConfig()
        if self._lib.wheelleg_joint_tracking_default_config(
            ctypes.byref(config)
        ) != 0:
            raise JointTrackingLibraryError("无法读取默认跟踪配置")
        if overrides is None:
            return config
        allowed = {
            "max_joint_speed_rad_s", "max_wheel_speed_rad_s",
            "max_command_rate_rad_s", "max_tracking_position_error_rad",
            "max_tracking_velocity_error_rad_s", "max_tracking_error_cycles",
            "max_reference_loss_cycles",
            "max_observation_loss_cycles",
            "emergency_stop_requested",
        }
        unknown = set(overrides) - allowed
        if unknown:
            raise ValueError(f"unknown joint tracking config keys: {sorted(unknown)}")
        for key, value in overrides.items():
            if key == "emergency_stop_requested":
                if isinstance(value, bool):
                    flag = int(value)
                elif isinstance(value, int) and value in (0, 1):
                    flag = value
                else:
                    raise ValueError("emergency_stop_requested must be bool or 0/1")
                config.emergency_stop_requested = flag
            elif key in (
                "max_tracking_error_cycles", "max_reference_loss_cycles",
                "max_observation_loss_cycles",
            ):
                if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                    raise ValueError(f"{key} must be an integer >= 1")
                if value > 0xFFFFFFFF:
                    raise ValueError(f"{key} exceeds uint32")
                setattr(config, key, value)
            else:
                number = float(value)
                if not math.isfinite(number) or number <= 0.0:
                    raise ValueError(f"{key} must be a positive finite number")
                setattr(config, key, number)
        return config

    def make_reference(
        self,
        position_rad,
        velocity_rad_s,
        *,
        valid: bool = True,
    ) -> _CJointTrackingReference:
        """构造活动12-DOF参考（8腿位置/速度+4轮速度目标）。

        参数：
            position_rad: 长度12或16的数组；前8槽为腿位置，轮位置忽略。
            velocity_rad_s: 长度12或16的数组；前8槽腿目标速度，8..11槽轮目标速度。
            valid: 上游参考是否有效；False时C++返回reference_unavailable并保持。
        返回：
            ctypes 关节参考。
        异常：
            ValueError: 数组形状非法。
        """
        positions = np.asarray(position_rad, dtype=np.float64).reshape(-1)
        velocities = np.asarray(velocity_rad_s, dtype=np.float64).reshape(-1)
        if positions.shape not in ((12,), (16,)):
            raise ValueError("position_rad must have shape (12,) or (16,)")
        if velocities.shape not in ((12,), (16,)):
            raise ValueError("velocity_rad_s must have shape (12,) or (16,)")
        reference = _CJointTrackingReference()
        reference.joint_count = 12
        reference.valid = 1 if valid else 0
        for index in range(min(16, len(positions))):
            reference.position_rad[index] = float(positions[index])
        for index in range(min(16, len(velocities))):
            reference.velocity_rad_s[index] = float(velocities[index])
        return reference

    def reference_from_trajectory_result(
        self,
        result: dict,
        leg_index: int = 0,
        wheel_velocities_rad_s=None,
        *,
        valid: bool = True,
    ) -> _CJointTrackingReference:
        """从 TrajectoryAdapter.step 的结果字典构造单腿跟踪参考。

        参数：
            result: 轨迹步骤字典；需要 hip/knee_angle_rad 与 hip/knee_velocity_rad_s。
            leg_index: 0..3 对应FL/FR/RL/RR，轨迹作用于该腿。
            wheel_velocities_rad_s: 可选4轮速度目标；None为0。
            valid: 上游参考有效标志；IK失败时应传False。
        返回：
            12-DOF 活动布局参考；未驱动腿保留默认站姿、速度0。
        异常：
            ValueError: 腿号或轮速数组形状非法。
        """
        if isinstance(leg_index, bool) or not isinstance(leg_index, int) or not (
            0 <= leg_index < 4
        ):
            raise ValueError("leg_index must be an integer in 0..3")
        positions = [0.0] * 12
        velocities = [0.0] * 12
        for index, value in enumerate(DEFAULT_ACTIVE_LEG_POSITION_RAD):
            positions[index] = float(value)
        wheels = (
            np.zeros(4, dtype=np.float64)
            if wheel_velocities_rad_s is None
            else np.asarray(wheel_velocities_rad_s, dtype=np.float64).reshape(-1)
        )
        if wheels.shape != (4,):
            raise ValueError("wheel_velocities_rad_s must have shape (4,)")
        for index in range(4):
            velocities[8 + index] = float(wheels[index])
        if valid:
            hip_index = 2 * leg_index
            positions[hip_index] = float(result["hip_angle_rad"])
            positions[hip_index + 1] = float(result["knee_angle_rad"])
            velocities[hip_index] = float(result["hip_velocity_rad_s"])
            velocities[hip_index + 1] = float(result["knee_velocity_rad_s"])
        return self.make_reference(positions, velocities, valid=valid)

    def _fill_observation(self, observation) -> None:
        """把MuJoCo旧16槽观测映射为统一C ABI的12主动槽观测。

        参数：
            observation: WheelLegObservation 或具有同名字段的观测。
        """
        raw = self._observation
        raw.sequence = self._sequence
        raw.joint_count = 12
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
        torques = np.asarray(observation.joint_torques_nm, dtype=np.float64)
        if torques.shape != (16,):
            raise ValueError("joint_torques_nm must have shape (16,)")
        raw.wheel_contact_mask = int(getattr(observation, "wheel_contact_mask", 0))
        reference_saturated = int(getattr(observation, "motor_saturated_mask", 0))
        active_saturated = 0
        for active_index, reference_index in enumerate(_ACTIVE_12DOF_REF_INDICES):
            if reference_index < 12:
                position = float(observation.leg_joint_positions_rad[reference_index])
                velocity = float(
                    observation.leg_joint_velocities_rad_s[reference_index]
                )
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

    def _decode_action(self) -> dict:
        """把当前 ctypes 动作解码为字典。

        返回：
            含 command_sequence/joint_count/position_rad/velocity_rad_s/torque_nm。
        """
        action = self._action
        return {
            "command_sequence": int(action.command_sequence),
            "joint_count": int(action.joint_count),
            "position_rad": np.array(action.position_rad, dtype=np.float64).copy(),
            "velocity_rad_s": np.array(action.velocity_rad_s, dtype=np.float64).copy(),
            "torque_nm": np.array(action.torque_nm, dtype=np.float64).copy(),
        }

    def _decode_diagnostics(self) -> dict:
        """把当前 ctypes 诊断解码为字典。

        返回：
            含状态、误差数组、最大误差、变化率、限速观测与锁存标志的字典。
        """
        diagnostic = self._diagnostics
        status = int(diagnostic.last_status)
        return {
            "update_count": int(diagnostic.update_count),
            "last_status": status,
            "status_name": JOINT_TRACKING_STATUS_NAMES.get(status, "unknown"),
            "consecutive_tracking_error_cycles": int(
                diagnostic.consecutive_tracking_error_cycles
            ),
            "tracking_error_latched": bool(diagnostic.tracking_error_latched),
            "emergency_stop_latched": bool(diagnostic.emergency_stop_latched),
            "reference_loss_latched": bool(diagnostic.reference_loss_latched),
            "hold_target_latched": bool(diagnostic.hold_target_latched),
            "action_written": bool(diagnostic.action_written),
            "consecutive_reference_loss_cycles": int(
                diagnostic.consecutive_reference_loss_cycles
            ),
            "observation_loss_latched": bool(
                diagnostic.observation_loss_latched
            ),
            "consecutive_observation_loss_cycles": int(
                diagnostic.consecutive_observation_loss_cycles
            ),
            "max_position_error_rad": float(diagnostic.max_position_error_rad),
            "max_velocity_error_rad_s": float(diagnostic.max_velocity_error_rad_s),
            "max_reference_velocity_rad_s": float(
                diagnostic.max_reference_velocity_rad_s
            ),
            "max_wheel_velocity_rad_s": float(diagnostic.max_wheel_velocity_rad_s),
            "max_command_rate_rad_s": float(diagnostic.max_command_rate_rad_s),
            "max_command_step_rad": float(diagnostic.max_command_step_rad),
            "position_error_rad": np.array(
                diagnostic.position_error_rad, dtype=np.float64
            ).copy(),
            "velocity_error_rad_s": np.array(
                diagnostic.velocity_error_rad_s, dtype=np.float64
            ).copy(),
        }

    def _monotonic_now_for(self, observation_time_s: float) -> float:
        """用独立推进的单调时钟为省略 now_s 的调用构造观测年龄基准。

        参数：
            observation_time_s: 本帧 observation.time_s，单位s。
        返回：
            observation 时钟系中的当前估计时刻；同时间戳重复/回退时只增加年龄、
            不重置基准，使零 age_s 的冻结旧观测最终触发超时保护。
        """
        monotonic_now = time.monotonic()
        if self._default_clock_anchor_monotonic_s is None:
            self._default_clock_anchor_monotonic_s = monotonic_now
            self._default_clock_anchor_observation_time_s = observation_time_s
            self._default_clock_last_observation_time_s = observation_time_s
        elif observation_time_s > self._default_clock_last_observation_time_s + 1e-12:
            self._default_clock_anchor_monotonic_s = monotonic_now
            self._default_clock_anchor_observation_time_s = observation_time_s
            self._default_clock_last_observation_time_s = observation_time_s
        else:
            self._default_clock_last_observation_time_s = max(
                self._default_clock_last_observation_time_s, observation_time_s
            )
        return self._default_clock_anchor_observation_time_s + (
            monotonic_now - self._default_clock_anchor_monotonic_s
        )

    def update(
        self,
        observation,
        reference: _CJointTrackingReference,
        *,
        now_s: float | None = None,
        config: dict | None = None,
    ) -> dict:
        """向C++跟踪器送入一帧真实观测与参考，返回状态/动作/诊断。

        参数：
            observation: 当前 WheelLegObservation（由仿真 mj_step 后读取）。
            reference: make_reference 或 reference_from_trajectory_result 生成的参考。
            now_s: 独立推进的控制单调时刻，单位s；None 时适配器使用 time.monotonic()
                检测同一时间戳观测冻结。物理循环仍应显式提供独立看门狗时钟。
            config: 可选跟踪配置覆盖字典；合法 emergency_stop_requested 优先锁存，
                即使同字典的其他普通跟踪参数非法也不会阻断急停。
        返回：
            含 status/status_name、action_written、action、diagnostics 的字典。
        """
        if not self._handle:
            raise JointTrackingLibraryError("tracking controller is closed")
        self._sequence += 1
        emergency_requested = self._emergency_latched
        if isinstance(config, dict):
            emergency_flag = config.get("emergency_stop_requested", 0)
            emergency_requested = emergency_requested or emergency_flag is True or (
                isinstance(emergency_flag, int) and
                not isinstance(emergency_flag, bool) and emergency_flag == 1
            )
        if emergency_requested:
            # 在任何普通观测/配置解析之前先锁存急停；随后即使解析异常也有安全
            # 占位观测分支把轮速0停止动作真正写入执行器。
            self.request_emergency_stop()
        try:
            self._fill_observation(observation)
            if now_s is None:
                effective_now = self._monotonic_now_for(float(observation.time_s))
            else:
                effective_now = float(now_s)
            if emergency_requested:
                try:
                    self._config = self._make_config(config)
                except Exception:
                    # 普通参数无效时仍以默认安全参数把已锁存急停送到下一周期。
                    self._config = self._make_config(
                        {"emergency_stop_requested": True}
                    )
            else:
                self._config = self._make_config(config)
            status = int(self._lib.wheelleg_joint_tracking_update_observation(
                self._handle, ctypes.byref(self._observation), effective_now,
                ctypes.byref(reference), ctypes.byref(self._config),
                ctypes.byref(self._action), ctypes.byref(self._diagnostics),
            ))
        except Exception:
            if not emergency_requested:
                raise
            # 急停已锁存：损坏观测/参考/配置不再阻断停车；用无效占位观测走
            # C++急停优先路径，腿保持取上一有效指令/默认站姿，四轮写0。
            self._emergency_observation.sequence = self._sequence
            self._emergency_observation.valid = 0
            self._emergency_observation.sample_time_s = 0.0
            self._config = self._make_config({"emergency_stop_requested": True})
            status = int(self._lib.wheelleg_joint_tracking_update_observation(
                self._handle, ctypes.byref(self._emergency_observation), 0.0,
                ctypes.byref(self._emergency_reference),
                ctypes.byref(self._config), ctypes.byref(self._action),
                ctypes.byref(self._diagnostics),
            ))
        status_name = JOINT_TRACKING_STATUS_NAMES.get(status, "unknown")
        diagnostics = self._decode_diagnostics()
        return {
            "status": status,
            "status_name": status_name,
            "action_written": diagnostics["action_written"],
            "action": self._decode_action(),
            "diagnostics": diagnostics,
        }
