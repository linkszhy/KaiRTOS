"""D15 自由机身高度 C ABI 的 ctypes 适配。

运行时轨迹、四腿 IK、关节跟踪与保护全部在 C++；本模块只整理观测、调用 C ABI
并解码结果，不实现第二套 IK 或高度控制器。动态库与 D11–D14 相同，
仍是 ``build/libwheelleg_kinematics``。
"""

from __future__ import annotations

import ctypes
import math
import operator
import sys
from pathlib import Path

import numpy as np

from .constants import ACTIVE_16DOF_REFERENCE_INDICES
from .joint_tracking import JOINT_TRACKING_STATUS_NAMES, _CJointTrackingDiagnostics
from .kinematics import IK_STATUS_NAMES
from .unified_controller import _CAction, _CObservation

_MAX_JOINTS = 16
_ACTIVE_12DOF_REF_INDICES = ACTIVE_16DOF_REFERENCE_INDICES
BODY_HEIGHT_ABI_VERSION = 1

BODY_HEIGHT_STATUS_NAMES = {
    0: "ok",
    1: "finished",
    2: "busy",
    3: "not_initialized",
    4: "invalid_config",
    5: "invalid_command",
    6: "invalid_state",
    7: "invalid_time",
    8: "height_limit_exceeded",
    9: "trajectory_limit_exceeded",
    10: "ik_failed",
    11: "joint_limit_exceeded",
    12: "joint_velocity_exceeded",
    13: "fk_error_exceeded",
    14: "tracking_failed",
    15: "emergency_stop",
    16: "numeric_error",
    17: "invalid_argument",
}


class BodyHeightLibraryError(RuntimeError):
    """动态库缺失、符号/ABI 不匹配或句柄创建失败。"""


class ModelTopologyError(ValueError):
    """D15 只支持 12-DOF 固定髋外展模型；模型拓扑错误必须显式拒绝。"""


def _uint64_sequence(value) -> int:
    """把 Python 指令/观测序号严格转换为 C ABI 的 uint64_t。"""
    if isinstance(value, bool):
        raise ValueError("sequence must be an integer, not bool")
    try:
        sequence = operator.index(value)
    except TypeError as exc:
        raise ValueError("sequence must be an integer") from exc
    if sequence < 0 or sequence > 0xFFFFFFFFFFFFFFFF:
        raise ValueError("sequence must be in [0, 2^64-1]")
    return int(sequence)


def _valid_flag(value) -> int:
    """严格校验 C ABI 的 uint32 valid 标志，禁止截断和 ctypes 回绕。"""
    if isinstance(value, (bool, np.bool_)):
        return 1 if bool(value) else 0
    try:
        flag = operator.index(value)
    except TypeError as exc:
        raise ValueError("valid must be a boolean or integer") from exc
    if flag < 0 or flag > 0xFFFFFFFF:
        raise ValueError("valid must be in [0, 2^32-1]")
    return int(flag)


_MISSING = object()


def _validate_model_topology(observation) -> None:
    """拒绝真实 16-DOF/未知拓扑模型，绝不由适配器伪装成 12-DOF。

    WheelLegModel(profile="16dof_reference").observe() 明确给出
    wheel_fk_available=False、wheel_fk_profile=None；真实 12-DOF 则给出
    True/"12dof"。测试中不含这些字段的轻量替身仍按显式数组维度校验。
    """
    fk_available = getattr(observation, "wheel_fk_available", _MISSING)
    fk_profile = getattr(observation, "wheel_fk_profile", _MISSING)
    if fk_available is not _MISSING and not bool(fk_available):
        raise ModelTopologyError(
            "D15 requires the 12-DOF wheel-leg model with available FK "
            f"(got wheel_fk_available={fk_available!r})"
        )
    if (
        fk_profile is not _MISSING
        and fk_profile is not None
        and str(fk_profile) != "12dof"
    ):
        raise ModelTopologyError(
            f"D15 requires wheel_fk_profile='12dof', got {fk_profile!r}"
        )
    profile = getattr(observation, "model_profile", _MISSING)
    if profile is _MISSING:
        profile = getattr(observation, "profile", _MISSING)
    if profile is not _MISSING and str(profile) not in ("12dof", "wheelleg_12dof"):
        raise ModelTopologyError(
            f"D15 rejects model profile {profile!r}; only 12-DOF is supported"
        )
    source_count = getattr(observation, "joint_count", _MISSING)
    if source_count is _MISSING:
        source_count = getattr(observation, "dof", _MISSING)
    if source_count is not _MISSING:
        try:
            count = int(source_count)
        except (TypeError, ValueError) as exc:
            raise ModelTopologyError("model joint count must be an integer") from exc
        if count != 12:
            raise ModelTopologyError(
                f"D15 rejects {count}-DOF model; only 12-DOF is supported"
            )


class Config(ctypes.Structure):
    _fields_ = [
        ("max_up_offset_m", ctypes.c_double),
        ("max_down_offset_m", ctypes.c_double),
        ("max_vertical_speed_mps", ctypes.c_double),
        ("max_vertical_acceleration_mps2", ctypes.c_double),
        ("control_period_s", ctypes.c_double),
        ("max_fk_error_m", ctypes.c_double),
    ]


class Command(ctypes.Structure):
    _fields_ = [
        ("sequence", ctypes.c_uint64),
        ("height_offset_m", ctypes.c_double),
        ("duration_s", ctypes.c_double),
    ]


class Output(ctypes.Structure):
    _fields_ = [
        ("status", ctypes.c_int32),
        ("active", ctypes.c_uint32),
        ("finished", ctypes.c_uint32),
        ("segment_faulted", ctypes.c_uint32),
        ("action_written", ctypes.c_uint32),
        ("accepted_sequence", ctypes.c_uint64),
        ("failed_leg_mask", ctypes.c_uint32),
        ("ik_status", ctypes.c_int32),
        ("ik_leg_status", ctypes.c_uint32 * 4),
        ("ik_iterations", ctypes.c_uint32 * 4),
        ("desired_height_offset_m", ctypes.c_double),
        ("desired_vertical_speed_mps", ctypes.c_double),
        ("desired_vertical_acceleration_mps2", ctypes.c_double),
        ("max_fk_error_m", ctypes.c_double),
        ("max_y_offset_m", ctypes.c_double),
        ("leg_fk_error_m", ctypes.c_double * 4),
        ("leg_y_offset_m", ctypes.c_double * 4),
        ("target_joint_rad", ctypes.c_double * 8),
        ("target_joint_velocity_rad_s", ctypes.c_double * 8),
        ("target_wheel_body_m", (ctypes.c_double * 3) * 4),
        ("achieved_wheel_body_m", (ctypes.c_double * 3) * 4),
        ("initial_wheel_body_m", (ctypes.c_double * 3) * 4),
        ("reference_valid", ctypes.c_uint32),
        ("reference_joint_count", ctypes.c_uint32),
        ("reference_position_rad", ctypes.c_double * _MAX_JOINTS),
        ("reference_velocity_rad_s", ctypes.c_double * _MAX_JOINTS),
        ("tracking_status", ctypes.c_int32),
        ("action", _CAction),
        ("tracking", _CJointTrackingDiagnostics),
        ("planned_elapsed_s", ctypes.c_double),
    ]


def default_library_path() -> Path:
    """返回含 D15 符号的既有运动学共享库路径。"""
    filename = (
        "libwheelleg_kinematics.dll"
        if sys.platform == "win32"
        else "libwheelleg_kinematics.so"
    )
    return Path(__file__).resolve().parents[3] / "build" / filename


def default_config() -> Config:
    """返回任务书默认配置：上下20 mm、0.05 m/s、0.20 m/s²、50 Hz、0.1 mm。"""
    return Config(0.020, 0.020, 0.05, 0.20, 0.020, 1e-4)


def _array3(values, name: str) -> np.ndarray:
    array = np.asarray(values, dtype=np.float64)
    if array.shape != (3,):
        raise ValueError(f"{name} must have shape (3,)")
    return array


def _decode_tracking(diagnostic: _CJointTrackingDiagnostics) -> dict:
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
        "observation_loss_latched": bool(diagnostic.observation_loss_latched),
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


def _decode_action(action: _CAction) -> dict:
    return {
        "command_sequence": int(action.command_sequence),
        "joint_count": int(action.joint_count),
        "position_rad": np.array(action.position_rad, dtype=np.float64).copy(),
        "velocity_rad_s": np.array(action.velocity_rad_s, dtype=np.float64).copy(),
        "torque_nm": np.array(action.torque_nm, dtype=np.float64).copy(),
    }


def decode_output(output: Output) -> dict:
    """把 C ABI 输出复制为 Python 字典；数组顺序固定，数值保留原始精度。"""
    status = int(output.status)
    tracking = _decode_tracking(output.tracking)
    return {
        "status": status,
        "status_name": BODY_HEIGHT_STATUS_NAMES.get(status, "unknown"),
        "active": bool(output.active),
        "finished": bool(output.finished),
        "segment_faulted": bool(output.segment_faulted),
        "action_written": bool(output.action_written),
        "accepted_sequence": int(output.accepted_sequence),
        "failed_leg_mask": int(output.failed_leg_mask),
        "ik_status": int(output.ik_status),
        "ik_status_name": IK_STATUS_NAMES.get(int(output.ik_status), "unknown"),
        "ik_leg_status": [int(value) for value in output.ik_leg_status],
        "ik_iterations": [int(value) for value in output.ik_iterations],
        "desired_height_offset_m": float(output.desired_height_offset_m),
        "desired_vertical_speed_mps": float(output.desired_vertical_speed_mps),
        "desired_vertical_acceleration_mps2": float(
            output.desired_vertical_acceleration_mps2
        ),
        "max_fk_error_m": float(output.max_fk_error_m),
        "max_y_offset_m": float(output.max_y_offset_m),
        "leg_fk_error_m": np.array(output.leg_fk_error_m, dtype=np.float64).copy(),
        "leg_y_offset_m": np.array(output.leg_y_offset_m, dtype=np.float64).copy(),
        "target_joint_rad": np.array(
            output.target_joint_rad, dtype=np.float64
        ).copy(),
        "target_joint_velocity_rad_s": np.array(
            output.target_joint_velocity_rad_s, dtype=np.float64
        ).copy(),
        "target_wheel_body_m": np.array(
            output.target_wheel_body_m, dtype=np.float64
        ).copy(),
        "achieved_wheel_body_m": np.array(
            output.achieved_wheel_body_m, dtype=np.float64
        ).copy(),
        "initial_wheel_body_m": np.array(
            output.initial_wheel_body_m, dtype=np.float64
        ).copy(),
        "reference_valid": bool(output.reference_valid),
        "reference_joint_count": int(output.reference_joint_count),
        "reference_position_rad": np.array(
            output.reference_position_rad, dtype=np.float64
        ).copy(),
        "reference_velocity_rad_s": np.array(
            output.reference_velocity_rad_s, dtype=np.float64
        ).copy(),
        "tracking_status": int(output.tracking_status),
        "tracking_status_name": JOINT_TRACKING_STATUS_NAMES.get(
            int(output.tracking_status), "unknown"
        ),
        "tracking": tracking,
        "action": _decode_action(output.action),
        "planned_elapsed_s": float(output.planned_elapsed_s),
    }


class BodyHeightAdapter:
    """加载 D15 C ABI、维护句柄并解码每个控制周期的输出。"""

    def __init__(self, path: Path | str | None = None) -> None:
        library_path = Path(path or default_library_path()).resolve()
        if not library_path.is_file():
            raise BodyHeightLibraryError(
                f"未找到机身高度动态库：{library_path}；请先构建 libwheelleg_kinematics"
            )
        try:
            library = ctypes.CDLL(str(library_path))
        except OSError as exc:
            raise BodyHeightLibraryError(
                f"无法加载机身高度动态库 {library_path}: {exc}"
            ) from exc
        required = (
            "wheelleg_body_height_abi_version",
            "wheelleg_body_height_default_config",
            "wheelleg_body_height_create",
            "wheelleg_body_height_destroy",
            "wheelleg_body_height_reset",
            "wheelleg_body_height_reset_for_recovery",
            "wheelleg_body_height_request_emergency_stop",
            "wheelleg_body_height_initialize",
            "wheelleg_body_height_start",
            "wheelleg_body_height_update",
            "wheelleg_body_height_status_name",
        )
        missing = [name for name in required if not hasattr(library, name)]
        if missing:
            raise BodyHeightLibraryError(
                "运动学动态库缺少 D15 符号：" + ", ".join(missing)
                + "；请重新构建库。"
            )
        library.wheelleg_body_height_abi_version.argtypes = []
        library.wheelleg_body_height_abi_version.restype = ctypes.c_uint32
        library.wheelleg_body_height_default_config.argtypes = [
            ctypes.POINTER(Config)
        ]
        library.wheelleg_body_height_default_config.restype = ctypes.c_int
        library.wheelleg_body_height_create.argtypes = [
            ctypes.POINTER(ctypes.c_void_p)
        ]
        library.wheelleg_body_height_create.restype = ctypes.c_int
        library.wheelleg_body_height_destroy.argtypes = [ctypes.c_void_p]
        library.wheelleg_body_height_destroy.restype = None
        for name in (
            "wheelleg_body_height_reset",
            "wheelleg_body_height_reset_for_recovery",
            "wheelleg_body_height_request_emergency_stop",
        ):
            function = getattr(library, name)
            function.argtypes = [ctypes.c_void_p]
            function.restype = ctypes.c_int
        library.wheelleg_body_height_initialize.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(_CObservation),
            ctypes.c_double,
            ctypes.POINTER(Config),
            ctypes.c_double,
        ]
        library.wheelleg_body_height_initialize.restype = ctypes.c_int
        library.wheelleg_body_height_start.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(Command),
            ctypes.c_double,
            ctypes.POINTER(Config),
        ]
        library.wheelleg_body_height_start.restype = ctypes.c_int
        library.wheelleg_body_height_update.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(_CObservation),
            ctypes.c_double,
            ctypes.POINTER(Config),
            ctypes.POINTER(Output),
        ]
        library.wheelleg_body_height_update.restype = ctypes.c_int
        library.wheelleg_body_height_status_name.argtypes = [ctypes.c_int]
        library.wheelleg_body_height_status_name.restype = ctypes.c_char_p
        if int(library.wheelleg_body_height_abi_version()) != BODY_HEIGHT_ABI_VERSION:
            raise BodyHeightLibraryError(
                "机身高度 ABI 版本不匹配，期望 "
                f"{BODY_HEIGHT_ABI_VERSION}"
            )
        self.library_path = library_path
        self.lib = library
        self.h: ctypes.c_void_p | None = ctypes.c_void_p()
        code = library.wheelleg_body_height_create(ctypes.byref(self.h))
        if code != 0 or not self.h:
            raise BodyHeightLibraryError(
                f"无法创建机身高度控制器（status={code}）"
            )
        self._sequence = 0
        self.last_observation_error: str | None = None

    def close(self) -> None:
        """释放 C++ 句柄；可重复调用。"""
        handle = getattr(self, "h", None)
        if handle:
            self.lib.wheelleg_body_height_destroy(handle)
            self.h = None

    def __enter__(self) -> "BodyHeightAdapter":
        return self

    def __exit__(self, *_args) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    @staticmethod
    def default_config() -> Config:
        return default_config()

    def status_name(self, status: int) -> str:
        return BODY_HEIGHT_STATUS_NAMES.get(int(status), "unknown")

    def _next_sequence(self) -> int:
        self._sequence += 1
        return self._sequence

    def observation_struct(
        self,
        observation,
        *,
        valid: bool | int = True,
        check_finite: bool = True,
        sequence: int | None = None,
    ) -> _CObservation:
        """把 MuJoCo 旧16槽观测映射为 C ABI 的12活动槽输入。

        参数：
            observation: 具有 WheelLegObservation 同名字段的观测。
            valid: 传给 C ABI 的 0/1 标志；允许显式传入 >1 以测试整数范围保护。
            check_finite: 对有效帧检查 Python 侧必需数组维度与有限性。
            sequence: 可选覆盖观测序号；None 时自增。
        返回：
            已填充的 C ABI 观测结构体。
        异常：
            ModelTopologyError: 真实模型不是受支持的 12-DOF 拓扑。
            ValueError: 数组维度错误或有效帧含非有限必填值。
        """
        _validate_model_topology(observation)
        valid_value = _valid_flag(valid)
        age_s = float(getattr(observation, "age_s", 0.0))
        if not math.isfinite(age_s):
            raise ValueError("observation.age_s must be finite")

        base_position = _array3(
            observation.base_position_m, "base_position_m"
        )
        base_quaternion = np.asarray(
            observation.base_quaternion_wxyz, dtype=np.float64
        )
        if base_quaternion.shape != (4,):
            raise ValueError("base_quaternion_wxyz must have shape (4,)")
        base_linear = _array3(
            observation.base_linear_velocity_mps, "base_linear_velocity_mps"
        )
        base_angular = _array3(
            observation.base_angular_velocity_rad_s,
            "base_angular_velocity_rad_s",
        )
        leg_positions = np.asarray(
            observation.leg_joint_positions_rad, dtype=np.float64
        )
        leg_velocities = np.asarray(
            observation.leg_joint_velocities_rad_s, dtype=np.float64
        )
        wheel_positions = np.asarray(
            observation.wheel_positions_rad, dtype=np.float64
        )
        wheel_velocities = np.asarray(
            observation.wheel_velocities_rad_s, dtype=np.float64
        )
        if leg_positions.shape != (12,) or leg_velocities.shape != (12,):
            raise ValueError("leg joint positions/velocities must have shape (12,)")
        if wheel_positions.shape != (4,) or wheel_velocities.shape != (4,):
            raise ValueError("wheel positions/velocities must have shape (4,)")
        torques = np.asarray(observation.joint_torques_nm, dtype=np.float64)
        if torques.shape != (16,):
            raise ValueError("joint_torques_nm must have shape (16,)")
        scalars = np.asarray(
            [observation.roll_rad, observation.pitch_rad, observation.yaw_rad],
            dtype=np.float64,
        )
        if valid_value == 1 and check_finite:
            vectors = (
                base_position, base_quaternion, base_linear, base_angular,
                leg_positions, leg_velocities, wheel_positions, wheel_velocities,
                torques, scalars,
            )
            if not all(np.isfinite(value).all() for value in vectors):
                raise ValueError("valid observation contains non-finite values")
        if not np.isfinite(float(observation.time_s)):
            raise ValueError("observation.time_s must be finite")

        raw = _CObservation()
        raw.sequence = (
            _uint64_sequence(sequence) if sequence is not None else self._next_sequence()
        )
        raw.joint_count = 12
        raw.valid = valid_value
        raw.sample_time_s = float(observation.time_s)
        for index in range(3):
            raw.base_position_m[index] = float(base_position[index])
            raw.base_linear_velocity_world_mps[index] = float(base_linear[index])
            raw.base_angular_velocity_rad_s[index] = float(base_angular[index])
        for index in range(4):
            raw.base_quaternion_wxyz[index] = float(base_quaternion[index])
        raw.wheel_contact_mask = int(getattr(observation, "wheel_contact_mask", 0))
        saturated_reference = int(
            getattr(observation, "motor_saturated_mask", 0)
        )
        active_saturated = 0
        for active_index, reference_index in enumerate(
            _ACTIVE_12DOF_REF_INDICES
        ):
            if reference_index < 12:
                position = leg_positions[reference_index]
                velocity = leg_velocities[reference_index]
                torque = torques[reference_index]
            else:
                wheel_index = reference_index - 12
                position = wheel_positions[wheel_index]
                velocity = wheel_velocities[wheel_index]
                torque = torques[reference_index]
            raw.joint_positions_rad[active_index] = float(position)
            raw.joint_velocities_rad_s[active_index] = float(velocity)
            raw.joint_torques_nm[active_index] = float(torque)
            if saturated_reference & (1 << reference_index):
                active_saturated |= 1 << active_index
        raw.motor_saturated_mask = active_saturated
        return raw

    def _invalid_observation_struct(self) -> _CObservation:
        """为控制循环构造显式无效观测，让 C++ 进入保持/急停仲裁路径。

        该对象只用于 update 的异常输入降级，不是对原始观测的合法转换；
        不得用上一帧 command/action 冒充当前观测。
        """
        raw = _CObservation()
        raw.sequence = self._next_sequence()
        raw.joint_count = 12
        raw.valid = 0
        raw.sample_time_s = 0.0
        raw.base_quaternion_wxyz[0] = 1.0
        return raw

    def initialize(
        self,
        observation,
        now_s: float,
        config: Config,
        measured_height_m: float = 0.0,
    ) -> int:
        raw = self.observation_struct(observation)
        return int(self.lib.wheelleg_body_height_initialize(
            self.h, ctypes.byref(raw), float(now_s),
            ctypes.byref(config), float(measured_height_m),
        ))

    def start(
        self,
        sequence: int,
        height_offset_m: float,
        duration_s: float,
        now_s: float,
        config: Config,
    ) -> int:
        command = Command(
            _uint64_sequence(sequence),
            float(height_offset_m),
            float(duration_s),
        )
        return int(self.lib.wheelleg_body_height_start(
            self.h, ctypes.byref(command), float(now_s), ctypes.byref(config)
        ))

    def update(
        self,
        observation,
        now_s: float,
        config: Config,
        *,
        valid: bool | int = True,
        check_finite: bool = True,
    ) -> tuple[int, dict]:
        if observation is None:
            self.last_observation_error = "observation is None"
            raw = self._invalid_observation_struct()
        else:
            try:
                raw = self.observation_struct(
                    observation, valid=valid, check_finite=check_finite
                )
            except ModelTopologyError:
                raise
            except (AttributeError, OverflowError, TypeError, ValueError) as error:
                # 控制循环不能因传感器损坏/缺失而绕过 C++ 保护；构造明确的
                # valid=0 观测进入唯一跟踪器，由急停优先/观测保持路径给出安全动作。
                # 禁止在这里吞掉异常后沿用上一帧运动指令。
                self.last_observation_error = str(error)
                raw = self._invalid_observation_struct()
            else:
                self.last_observation_error = None
        output = Output()
        status = int(self.lib.wheelleg_body_height_update(
            self.h, ctypes.byref(raw), float(now_s),
            ctypes.byref(config), ctypes.byref(output),
        ))
        decoded = decode_output(output)
        decoded["observation_error"] = self.last_observation_error
        return status, decoded

    def request_emergency_stop(self) -> int:
        return int(self.lib.wheelleg_body_height_request_emergency_stop(self.h))

    def reset(self) -> int:
        """只清 D15 规划状态；保留跟踪器急停/故障锁存。"""
        return int(self.lib.wheelleg_body_height_reset(self.h))

    def reset_for_recovery(self) -> int:
        """清规划状态并 reset 跟踪器；之后仍须有效观测 initialize。"""
        return int(self.lib.wheelleg_body_height_reset_for_recovery(self.h))
