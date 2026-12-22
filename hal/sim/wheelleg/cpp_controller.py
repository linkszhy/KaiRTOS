"""仿真到 C++ 速度控制器的适配层。

真正的算法位于 ``controllers/wheelleg/velocity.cpp``。本模块只负责：

* 用 ctypes 加载 ``libwheelleg_velocity`` 动态库；
* 把完整 MuJoCo 观测换算成控制器需要的车身前进速度；
* 把 C++ 返回的 12 个腿目标和 4 个轮目标交回现有仿真循环。

这里不把控制器逻辑复制到 Python，避免仿真结果与真机部署使用两套公式。
"""

from __future__ import annotations

import ctypes
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    # 仅用于类型检查；加载适配层本身不要求已安装 MuJoCo。
    from .model import WheelLegObservation

ABI_VERSION = 1            # 需要与 include/kairtos/wheelleg_velocity.h 的 C ABI 版本一致。
LEG_JOINT_COUNT = 12       # 4 条腿 × 每腿 3 个关节。
WHEEL_COUNT = 4            # FL、FR、RL、RR 四个轮。

_STATUS_NAMES = {
    0: "OK",                   # 计算成功，输出已更新。
    1: "INVALID_CONFIG",       # 配置含非有限值或越界参数。
    2: "INVALID_OBSERVATION",  # 观测速度不是有限值。
    3: "INVALID_TARGET",       # 目标速度不是有限值。
    4: "INVALID_ARGUMENT",     # 必需的 C 指针为空。
    5: "NUMERIC_OVERFLOW",     # 有限输入在中间运算中溢出。
}


class CppControllerLibraryError(RuntimeError):
    """动态库缺失、无法加载或 ABI 不匹配。"""


class _Config(ctypes.Structure):
    """与 include/kairtos/wheelleg_velocity.h 的 WheelLegVelocityConfig 对齐。"""

    _fields_ = [
        ("radius_m", ctypes.c_double),  # 轮半径，单位 m；必须有限且大于 0。
        ("kp", ctypes.c_double),        # 车身速度外环比例增益，单位 (rad/s)/(m/s)；必须有限且不小于 0。
        ("correction_limit_rad_s", ctypes.c_double),  # 反馈修正幅度上限，单位 rad/s；必须有限且不小于 0。
        ("wheel_limit_rad_s", ctypes.c_double),       # 最终轮速目标上限，单位 rad/s；必须有限且大于 0。
        # 默认站姿，单位 rad；按 FL、FR、RL、RR 各 3 个关节排列，必须全部有限。
        ("stance_rad", ctypes.c_double * LEG_JOINT_COUNT),
    ]


class _Observation(ctypes.Structure):
    """与 WheelLegVelocityObservation 对齐的单字段观测结构。"""

    _fields_ = [
        ("vx_mps", ctypes.c_double),  # 控制器看到(可带延迟)的车身 x 向前进速度，单位 m/s；必须有限。
    ]


class _Action(ctypes.Structure):
    """与 WheelLegVelocityAction 对齐的 12 腿 + 4 轮动作结构。"""

    _fields_ = [
        # 12 个腿关节位置目标，单位 rad；顺序同 _Config.stance_rad。
        ("leg_rad", ctypes.c_double * LEG_JOINT_COUNT),
        # FL、FR、RL、RR 四个轮的角速度目标，单位 rad/s；直行时四轮相同。
        ("wheel_rad_s", ctypes.c_double * WHEEL_COUNT),
    ]


class _Diagnostics(ctypes.Structure):
    """与 WheelLegVelocityDiagnostics 对齐的诊断量结构。"""

    _fields_ = [
        ("feedforward_rad_s", ctypes.c_double),        # 前馈轮速 v_target / radius_m，单位 rad/s。
        ("feedback_rad_s", ctypes.c_double),           # 已按 correction_limit_rad_s 限幅的反馈，单位 rad/s。
        ("unsaturated_wheel_rad_s", ctypes.c_double),  # 前馈 + 反馈、最终限幅前的轮速，单位 rad/s。
        ("wheel_saturated", ctypes.c_int),             # 最终轮速是否饱和；C 接口用 0/1 表示。
    ]


@dataclass(frozen=True)
class VelocityControlDiagnostics:
    """一次 C++ 计算产生的诊断量，用于 CSV 记录和实验分析。"""

    target_vx_mps: float              # 本次控制使用的目标车身前进速度，单位 m/s。
    observed_vx_mps: float            # 从延迟观测投影出的车身前进速度，单位 m/s。
    feedforward_rad_s: float          # 前馈轮速 v_target / radius_m，单位 rad/s。
    feedback_rad_s: float             # 已按校正上限限幅的反馈，单位 rad/s。
    unsaturated_wheel_rad_s: float    # 前馈 + 反馈、最终限幅前的轮速，单位 rad/s。
    wheel_saturated: bool             # 最终轮速是否超过 wheel_limit_rad_s。


def default_library_path() -> Path:
    """返回构建目录中的共享库路径；Linux 为 .so，Windows 本地验证为 .dll。"""

    filename = (
        "libwheelleg_velocity.dll"
        if sys.platform == "win32"
        else "libwheelleg_velocity.so"
    )
    return Path(__file__).resolve().parents[3] / "build" / filename


class CppVelocityController:
    """按现有 ``act(observation) -> (leg_targets, wheel_targets)`` 协议调用 C++。"""

    def __init__(
        self,
        library_path: Path | str | None = None,
        *,
        kp: float | None = None,
        radius_m: float | None = None,
        correction_limit_rad_s: float | None = None,
        wheel_limit_rad_s: float | None = None,
    ) -> None:
        """加载 C ABI 动态库并建立一份独立的控制器实例。

        参数：
            library_path: 动态库路径；None 时使用 build 目录的默认产物。
            kp、radius_m、correction_limit_rad_s、wheel_limit_rad_s:
                仅用于实验/测试的覆盖值；None 表示沿用 C++ 核心默认配置。

        异常：
            CppControllerLibraryError: 动态库缺失、加载失败或 ABI 不匹配。
            ValueError: 传入的覆盖参数违反 C++ 核心的配置约束。
        """
        self.library_path = Path(library_path or default_library_path()).resolve()
        self._lib = self._load_library(self.library_path)
        self._config = _Config()
        status = self._lib.wheelleg_velocity_default_config(ctypes.byref(self._config))
        if status != 0:
            raise CppControllerLibraryError(
                f"wheelleg_velocity_default_config failed: {_status_name(status)}"
            )

        # 参数覆盖只用于可复现实验/测试；正常仿真使用 C++ 中的唯一默认配置。
        overrides = {
            "kp": kp,
            "radius_m": radius_m,
            "correction_limit_rad_s": correction_limit_rad_s,
            "wheel_limit_rad_s": wheel_limit_rad_s,
        }
        for field_name, value in overrides.items():
            if value is not None:
                setattr(self._config, field_name, float(value))
        self._validate_config()

        self._observation = _Observation()
        self._action = _Action()
        self._diagnostics = _Diagnostics()
        self._target_vx_mps = 0.0
        self._last_diagnostics: VelocityControlDiagnostics | None = None

    @staticmethod
    def _load_library(path: Path) -> ctypes.CDLL:
        """加载动态库，声明 ctypes 参数类型并核对 ABI 版本。

        参数：
            path: 已解析的动态库文件路径。
        返回：
            已绑定函数签名、可直接调用的 CDLL 对象。
        异常：
            CppControllerLibraryError: 文件未找到、格式不兼容或 ABI 版本不符。
        """
        if not path.is_file():
            raise CppControllerLibraryError(
                f"未找到轮腿控制器动态库：{path}。"
                " 请先运行 `make wheelleg-controller-lib`；"
                " Windows 可运行 `powershell -ExecutionPolicy Bypass "
                "-File .\\build_wheelleg_controller.ps1`。"
            )
        try:
            library = ctypes.CDLL(str(path))
        except OSError as exc:
            raise CppControllerLibraryError(
                f"无法加载轮腿控制器动态库 {path}: {exc}"
            ) from exc

        library.wheelleg_velocity_abi_version.argtypes = []
        library.wheelleg_velocity_abi_version.restype = ctypes.c_uint32
        library.wheelleg_velocity_default_config.argtypes = [ctypes.POINTER(_Config)]
        library.wheelleg_velocity_default_config.restype = ctypes.c_int
        library.wheelleg_velocity_compute.argtypes = [
            ctypes.POINTER(_Config),
            ctypes.POINTER(_Observation),
            ctypes.c_double,
            ctypes.POINTER(_Action),
        ]
        library.wheelleg_velocity_compute.restype = ctypes.c_int
        library.wheelleg_velocity_compute_detailed.argtypes = [
            ctypes.POINTER(_Config),
            ctypes.POINTER(_Observation),
            ctypes.c_double,
            ctypes.POINTER(_Action),
            ctypes.POINTER(_Diagnostics),
        ]
        library.wheelleg_velocity_compute_detailed.restype = ctypes.c_int

        version = int(library.wheelleg_velocity_abi_version())
        if version != ABI_VERSION:
            raise CppControllerLibraryError(
                f"轮腿控制器 ABI 版本不匹配：期望 {ABI_VERSION}，动态库为 {version}"
            )
        return library

    def _validate_config(self) -> None:
        """构造时用零观测/零指令调用一次，尽早暴露非法参数。"""

        zero_observation = _Observation(0.0)
        scratch_action = _Action()
        status = self._lib.wheelleg_velocity_compute(
            ctypes.byref(self._config),
            ctypes.byref(zero_observation),
            0.0,
            ctypes.byref(scratch_action),
        )
        if status != 0:
            raise ValueError(f"非法轮腿控制器配置：{_status_name(status)}")

    @property
    def linear_velocity_mps(self) -> float:
        """当前直线速度指令，保持与 StanceDriveController 的查看器接口一致。"""

        return self._target_vx_mps

    @linear_velocity_mps.setter
    def linear_velocity_mps(self, value: float) -> None:
        """设置直线目标速度；拒绝 NaN 和无穷，范围限幅交给 C++ 核心。

        参数：
            value: 新的目标车身前进速度，单位 m/s，必须为有限值。
        """
        command = float(value)
        if not math.isfinite(command):
            raise ValueError("linear_velocity_mps must be finite")
        self._target_vx_mps = command

    @property
    def last_diagnostics(self) -> VelocityControlDiagnostics | None:
        """最近一次成功更新的诊断量；下一次失败时会清空。"""

        return self._last_diagnostics

    @property
    def config_dict(self) -> dict[str, object]:
        """返回当前配置副本，供实验记录使用。"""

        return {
            "radius_m": float(self._config.radius_m),
            "kp": float(self._config.kp),
            "correction_limit_rad_s": float(
                self._config.correction_limit_rad_s
            ),
            "wheel_limit_rad_s": float(self._config.wheel_limit_rad_s),
            "stance_rad": tuple(float(value) for value in self._config.stance_rad),
        }

    def reset(self) -> None:
        """清除指令和诊断量；控制器本身无积分器，没有其他隐藏状态。"""

        self._target_vx_mps = 0.0
        self._last_diagnostics = None

    def act(
        self, observation: WheelLegObservation
    ) -> tuple[np.ndarray, np.ndarray]:
        """用延迟观测中的车身前进速度计算动作。

        MuJoCo 自由关节的线速度定义在世界系；这里按偏航角投影到车身 x 轴，
        这样机器人转向后 ``vx`` 仍表示“沿车头向前”的速度，而不是世界 x 分量。

        参数：
            observation: 当前控制周期选中的 MuJoCo 观测，可带观测延迟。
        返回：
            (leg_targets, wheel_targets)：分别有 12 个腿目标和 4 个轮目标。
        """

        self._last_diagnostics = None
        velocity_world = np.asarray(
            observation.base_linear_velocity_mps, dtype=np.float64
        )
        if velocity_world.shape != (3,):
            raise ValueError(
                "base_linear_velocity_mps must have shape (3,), "
                f"got {velocity_world.shape}"
            )
        if not np.isfinite(velocity_world).all():
            raise ValueError("base_linear_velocity_mps must be finite")

        yaw_rad = float(observation.yaw_rad)
        if not math.isfinite(yaw_rad):
            raise ValueError("yaw_rad must be finite")
        forward_vx_mps = float(
            math.cos(yaw_rad) * velocity_world[0]
            + math.sin(yaw_rad) * velocity_world[1]
        )
        if not math.isfinite(forward_vx_mps):
            raise ValueError("projected body velocity must be finite")

        self._observation.vx_mps = forward_vx_mps
        status = self._lib.wheelleg_velocity_compute_detailed(
            ctypes.byref(self._config),
            ctypes.byref(self._observation),
            ctypes.c_double(self._target_vx_mps),
            ctypes.byref(self._action),
            ctypes.byref(self._diagnostics),
        )
        if status != 0:
            raise ValueError(f"轮腿 C++ 控制器拒绝本次输入：{_status_name(status)}")

        # 复制出独立的 NumPy 数组；下一次调用覆盖 ctypes 缓冲区不会影响旧记录。
        leg_targets = np.ctypeslib.as_array(self._action.leg_rad).copy()
        wheel_targets = np.ctypeslib.as_array(self._action.wheel_rad_s).copy()
        self._last_diagnostics = VelocityControlDiagnostics(
            target_vx_mps=self._target_vx_mps,
            observed_vx_mps=forward_vx_mps,
            feedforward_rad_s=float(self._diagnostics.feedforward_rad_s),
            feedback_rad_s=float(self._diagnostics.feedback_rad_s),
            unsaturated_wheel_rad_s=float(
                self._diagnostics.unsaturated_wheel_rad_s
            ),
            wheel_saturated=bool(self._diagnostics.wheel_saturated),
        )
        return leg_targets, wheel_targets


def _status_name(status: int) -> str:
    """把 C ABI 状态码转换为日志和异常中可读的固定名称。

    参数：
        status: wheelleg_velocity_* 返回的整数状态码。
    返回：
        对应的固定名称；未知值返回 UNKNOWN_STATUS_<编号>。
    """
    return _STATUS_NAMES.get(int(status), f"UNKNOWN_STATUS_{int(status)}")
