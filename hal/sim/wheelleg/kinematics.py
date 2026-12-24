"""Python/ctypes 调用 12-DOF 正运动学 C ABI 的轻量适配层。

核心计算在 ``controllers/wheelleg/kinematics.cpp``；本模块只负责内存布局匹配、
输入长度/有限性检查和 NumPy 结果整理，不复制运动学公式。
"""

from __future__ import annotations

import ctypes
import math
import sys
from pathlib import Path

import numpy as np

_MAX_JOINTS = 16
_LEG_COUNT = 4


class KinematicsLibraryError(RuntimeError):
    """正运动学动态库缺失、无法加载或 ABI 不匹配。"""


class _Vec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class _Quaternion(ctypes.Structure):
    _fields_ = [
        ("w", ctypes.c_double), ("x", ctypes.c_double),
        ("y", ctypes.c_double), ("z", ctypes.c_double),
    ]


class _LegGeometry(ctypes.Structure):
    _fields_ = [
        ("base_to_abduction", _Vec3), ("abduction_to_hip", _Vec3),
        ("hip_to_knee", _Vec3), ("knee_to_wheel", _Vec3),
        ("wheel_to_center", _Vec3), ("hip_rotation", _Quaternion),
        ("knee_rotation", _Quaternion),
    ]


class _Config(ctypes.Structure):
    _fields_ = [
        ("joint_count", ctypes.c_uint32),
        ("hip_abduction_actuated", ctypes.c_uint32),
        ("observation_timeout_s", ctypes.c_double),
        ("legs", _LegGeometry * _LEG_COUNT),
    ]


class _State(ctypes.Structure):
    _fields_ = [
        ("joint_count", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
        ("age_s", ctypes.c_double),
        ("joint_positions_rad", ctypes.c_double * _MAX_JOINTS),
    ]


class _WheelPosition(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class _Result(ctypes.Structure):
    _fields_ = [("wheel_positions", _WheelPosition * _LEG_COUNT)]


class _LegJacobian(ctypes.Structure):
    _fields_ = [("data", (ctypes.c_double * 2) * 3)]


class _WheelVelocity(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class _DifferentialState(ctypes.Structure):
    _fields_ = [
        ("joint_count", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
        ("age_s", ctypes.c_double),
        ("joint_positions_rad", ctypes.c_double * _MAX_JOINTS),
        ("joint_velocities_rad_s", ctypes.c_double * _MAX_JOINTS),
    ]


class _DifferentialResult(ctypes.Structure):
    _fields_ = [
        ("jacobians", _LegJacobian * _LEG_COUNT),
        ("wheel_velocities", _WheelVelocity * _LEG_COUNT),
    ]


def default_kinematics_library_path() -> Path:
    """返回构建目录中的正运动学共享库路径。

    返回：
        Linux/WSL 为 build/libwheelleg_kinematics.so；Windows 为同名 .dll。
    """
    filename = (
        "libwheelleg_kinematics.dll"
        if sys.platform == "win32"
        else "libwheelleg_kinematics.so"
    )
    return Path(__file__).resolve().parents[3] / "build" / filename


class KinematicsAdapter:
    """加载正运动学 C ABI，并用 8 个主动腿角度计算四个轮心坐标。"""

    def __init__(self, library_path: Path | str | None = None) -> None:
        """加载动态库并读取默认 12-DOF 四腿真实几何。

        参数：
            library_path: 可选动态库路径；None 时使用 build 目录默认产物。
        异常：
            KinematicsLibraryError: 动态库缺失、加载失败、缺少所需符号或 ABI 版本不符。
        """
        self.library_path = Path(
            library_path or default_kinematics_library_path()
        ).resolve()
        if not self.library_path.is_file():
            raise KinematicsLibraryError(
                f"未找到正运动学动态库：{self.library_path}。"
                "请先运行 make wheelleg-kinematics-lib 或 build_wheelleg_kinematics.ps1"
            )
        try:
            self._lib = ctypes.CDLL(str(self.library_path))
        except OSError as exc:
            raise KinematicsLibraryError(
                f"无法加载正运动学动态库 {self.library_path}: {exc}"
            ) from exc
        # 新旧库的 ABI 版本号都可能是 2；必须逐个确认今天新增的雅可比/速度符号。
        # 旧版 v2 库缺少这些导出时在构造阶段给出可定位的错误，而不是调用方法时泄漏
        # ctypes 的裸 AttributeError: undefined symbol。
        required_symbols = (
            "wheelleg_kinematics_abi_version",
            "wheelleg_kinematics_default_config",
            "wheelleg_kinematics_forward_leg",
            "wheelleg_kinematics_forward",
            "wheelleg_kinematics_leg_jacobian",
            "wheelleg_kinematics_wheel_velocity",
            "wheelleg_kinematics_differential",
        )
        missing_symbols = [
            name for name in required_symbols if not hasattr(self._lib, name)
        ]
        if missing_symbols:
            raise KinematicsLibraryError(
                "运动学动态库缺少所需 C ABI 符号："
                + ", ".join(missing_symbols)
                + "。该库可能是旧版 v2 正运动学库，不含雅可比/轮心速度接口；"
                "请重新运行 make wheelleg-kinematics-lib 或 "
                "build_wheelleg_kinematics.ps1 -Force 重建库。"
            )
        self._lib.wheelleg_kinematics_abi_version.argtypes = []
        self._lib.wheelleg_kinematics_abi_version.restype = ctypes.c_uint32
        self._lib.wheelleg_kinematics_default_config.argtypes = [
            ctypes.POINTER(_Config)
        ]
        self._lib.wheelleg_kinematics_default_config.restype = ctypes.c_int
        self._lib.wheelleg_kinematics_forward_leg.argtypes = [
            ctypes.POINTER(_LegGeometry), ctypes.c_double, ctypes.c_double,
            ctypes.POINTER(_WheelPosition),
        ]
        self._lib.wheelleg_kinematics_forward_leg.restype = ctypes.c_int
        self._lib.wheelleg_kinematics_forward.argtypes = [
            ctypes.POINTER(_Config), ctypes.POINTER(_State),
            ctypes.POINTER(_Result),
        ]
        self._lib.wheelleg_kinematics_forward.restype = ctypes.c_int
        self._lib.wheelleg_kinematics_leg_jacobian.argtypes = [
            ctypes.POINTER(_LegGeometry), ctypes.c_double, ctypes.c_double,
            ctypes.POINTER(_LegJacobian),
        ]
        self._lib.wheelleg_kinematics_leg_jacobian.restype = ctypes.c_int
        self._lib.wheelleg_kinematics_wheel_velocity.argtypes = [
            ctypes.POINTER(_LegJacobian), ctypes.c_double, ctypes.c_double,
            ctypes.POINTER(_WheelVelocity),
        ]
        self._lib.wheelleg_kinematics_wheel_velocity.restype = ctypes.c_int
        self._lib.wheelleg_kinematics_differential.argtypes = [
            ctypes.POINTER(_Config), ctypes.POINTER(_DifferentialState),
            ctypes.POINTER(_DifferentialResult),
        ]
        self._lib.wheelleg_kinematics_differential.restype = ctypes.c_int
        if int(self._lib.wheelleg_kinematics_abi_version()) != 2:
            raise KinematicsLibraryError("正运动学 ABI 版本不匹配，期望 2")
        self._config = _Config()
        if self._lib.wheelleg_kinematics_default_config(ctypes.byref(self._config)) != 0:
            raise KinematicsLibraryError("无法读取默认正运动学配置")
        self._state = _State()
        self._result = _Result()
        self._differential_state = _DifferentialState()
        self._differential_result = _DifferentialResult()

    def forward(self, leg_angles_rad, state_age_s: float = 0.0) -> np.ndarray:
        """由 8 个髋/膝角度计算四个轮心相对 base_link 的坐标。

        参数：
            leg_angles_rad: 长度 8 的序列，顺序为 FL 髋/膝、FR、RL、RR；单位 rad。
            state_age_s: 状态年龄，单位 s；默认 0（实时），必须位于配置超时阈值内。
        返回：
            shape=(4,3) 的 float64 数组，单位 m，行顺序 FL、FR、RL、RR。
        异常：
            ValueError: 输入长度/有限性非法，或 C++ 核心拒绝该拓扑/数值。
        """
        angles = np.asarray(leg_angles_rad, dtype=np.float64)
        if angles.shape != (8,):
            raise ValueError(f"leg_angles_rad must have shape (8,), got {angles.shape}")
        if not np.isfinite(angles).all():
            raise ValueError("leg_angles_rad must all be finite")
        age_s = float(state_age_s)
        if not math.isfinite(age_s) or age_s < 0.0:
            raise ValueError("state_age_s must be finite and non-negative")
        self._state.joint_count = 12
        self._state.valid = 1
        self._state.age_s = age_s
        for i in range(16):
            self._state.joint_positions_rad[i] = 0.0
        for i in range(8):
            self._state.joint_positions_rad[i] = float(angles[i])
        status = self._lib.wheelleg_kinematics_forward(
            ctypes.byref(self._config), ctypes.byref(self._state),
            ctypes.byref(self._result),
        )
        if status != 0:
            raise ValueError("正运动学 C++ 核心拒绝了输入")
        return np.asarray(
            [
                [
                    self._result.wheel_positions[leg].x,
                    self._result.wheel_positions[leg].y,
                    self._result.wheel_positions[leg].z,
                ]
                for leg in range(4)
            ],
            dtype=np.float64,
        )

    def forward_leg(
        self, leg_index: int, hip_angle_rad: float, knee_angle_rad: float
    ) -> np.ndarray:
        """用默认几何计算指定单腿的轮心位置，便于与整机结果交叉检查。

        参数：
            leg_index: 0..3，对应 FL、FR、RL、RR。
            hip_angle_rad: 髋俯仰角，单位 rad。
            knee_angle_rad: 膝关节角，单位 rad。
        返回：
            shape=(3,) 的 float64 轮心坐标，单位 m。
        异常：
            ValueError: 腿编号或角度非法，或 C++ 核心拒绝输入。
        """
        if leg_index not in range(4):
            raise ValueError("leg_index must be in 0..3")
        position = _WheelPosition()
        status = self._lib.wheelleg_kinematics_forward_leg(
            ctypes.byref(self._config.legs[leg_index]),
            float(hip_angle_rad), float(knee_angle_rad),
            ctypes.byref(position),
        )
        if status != 0:
            raise ValueError("单腿正运动学 C++ 核心拒绝了输入")
        return np.array([position.x, position.y, position.z], dtype=np.float64)

    def leg_jacobian(
        self, leg_index: int, hip_angle_rad: float, knee_angle_rad: float
    ) -> np.ndarray:
        """用默认几何计算指定单腿的 3×2 几何雅可比。

        参数：
            leg_index: 0..3，对应 FL、FR、RL、RR。
            hip_angle_rad: 髋俯仰角，单位 rad。
            knee_angle_rad: 膝关节角，单位 rad。
        返回：
            shape=(3,2) 的 float64 数组，行 x/y/z、列 [髋,膝]，单位 m/rad。
        异常：
            ValueError: 腿编号或角度非法，或 C++ 核心拒绝输入。
        """
        if leg_index not in range(4):
            raise ValueError("leg_index must be in 0..3")
        jacobian = _LegJacobian()
        status = self._lib.wheelleg_kinematics_leg_jacobian(
            ctypes.byref(self._config.legs[leg_index]),
            float(hip_angle_rad), float(knee_angle_rad), ctypes.byref(jacobian),
        )
        if status != 0:
            raise ValueError("单腿雅可比 C++ 核心拒绝了输入")
        return np.asarray(
            [[jacobian.data[row][column] for column in range(2)] for row in range(3)],
            dtype=np.float64,
        )

    def wheel_velocity_from_jacobian(
        self,
        jacobian,
        hip_velocity_rad_s: float,
        knee_velocity_rad_s: float,
    ) -> np.ndarray:
        """用 3×2 几何雅可比和两个关节角速度计算轮心相对速度。

        参数：
            jacobian: shape=(3,2) 的雅可比，行 x/y/z、列 [髋,膝]，单位 m/rad。
            hip_velocity_rad_s: 髋俯仰角速度，单位 rad/s。
            knee_velocity_rad_s: 膝关节角速度，单位 rad/s。
        返回：
            shape=(3,) 的机体系轮心相对速度，单位 m/s。
        异常：
            ValueError: 雅可比形状/数值非法，或 C++ 核心拒绝角速度/计算结果。
        """
        values = np.asarray(jacobian, dtype=np.float64)
        if values.shape != (3, 2) or not np.isfinite(values).all():
            raise ValueError("jacobian must be a finite array with shape (3,2)")
        c_jacobian = _LegJacobian()
        for row in range(3):
            for column in range(2):
                c_jacobian.data[row][column] = float(values[row, column])
        velocity = _WheelVelocity()
        status = self._lib.wheelleg_kinematics_wheel_velocity(
            ctypes.byref(c_jacobian), float(hip_velocity_rad_s),
            float(knee_velocity_rad_s), ctypes.byref(velocity),
        )
        if status != 0:
            raise ValueError("轮心速度 C++ 核心拒绝了输入")
        return np.array([velocity.x, velocity.y, velocity.z], dtype=np.float64)

    def differential_kinematics(
        self,
        leg_angles_rad,
        leg_velocities_rad_s,
        state_age_s: float = 0.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        """由 8 个腿角及对应角速度计算四腿雅可比和四轮心相对 base_link 速度。

        参数：
            leg_angles_rad: 长度 8 的髋/膝角，顺序 FL、FR、RL、RR，单位 rad。
            leg_velocities_rad_s: 长度 8 的髋/膝角速度，同顺序，单位 rad/s。
            state_age_s: 状态年龄，单位 s；默认 0，必须位于配置超时阈值内。
        返回：
            (jacobians, wheel_velocities)：J 的 shape=(4,3,2)、单位 m/rad；
            v 的 shape=(4,3)、单位 m/s；两数组均按 FL、FR、RL、RR。
        异常：
            ValueError: 形状/有限性/年龄非法，或 C++ 核心拒绝输入。
        """
        angles = np.asarray(leg_angles_rad, dtype=np.float64)
        velocities = np.asarray(leg_velocities_rad_s, dtype=np.float64)
        if angles.shape != (8,):
            raise ValueError(f"leg_angles_rad must have shape (8,), got {angles.shape}")
        if velocities.shape != (8,):
            raise ValueError(
                f"leg_velocities_rad_s must have shape (8,), got {velocities.shape}"
            )
        if not np.isfinite(angles).all() or not np.isfinite(velocities).all():
            raise ValueError("leg angles and velocities must all be finite")
        age_s = float(state_age_s)
        if not math.isfinite(age_s) or age_s < 0.0:
            raise ValueError("state_age_s must be finite and non-negative")
        state = self._differential_state
        state.joint_count = 12
        state.valid = 1
        state.age_s = age_s
        for i in range(16):
            state.joint_positions_rad[i] = 0.0
            state.joint_velocities_rad_s[i] = 0.0
        for i in range(8):
            state.joint_positions_rad[i] = float(angles[i])
            state.joint_velocities_rad_s[i] = float(velocities[i])
        status = self._lib.wheelleg_kinematics_differential(
            ctypes.byref(self._config), ctypes.byref(state),
            ctypes.byref(self._differential_result),
        )
        if status != 0:
            raise ValueError("微分运动学 C++ 核心拒绝了输入")
        result = self._differential_result
        jacobians = np.asarray(
            [
                [
                    [result.jacobians[leg].data[row][column] for column in range(2)]
                    for row in range(3)
                ]
                for leg in range(4)
            ],
            dtype=np.float64,
        )
        wheel_velocities = np.asarray(
            [
                [
                    result.wheel_velocities[leg].x,
                    result.wheel_velocities[leg].y,
                    result.wheel_velocities[leg].z,
                ]
                for leg in range(4)
            ],
            dtype=np.float64,
        )
        return jacobians, wheel_velocities
