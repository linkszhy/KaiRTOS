"""D13 C++主动试探波形器的ctypes适配；核心算法在共享库内，无Python波形逻辑。"""

from __future__ import annotations

import ctypes
from enum import IntEnum
from numbers import Integral
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[3]


class ProbeMode(IntEnum):
    """与C++ ProbeMode相同的三档激励模式。"""

    steady = 0
    uniform_acceleration = 1
    front_wheel_pulse = 2


def normalize_probe_mode(mode: ProbeMode | int) -> ProbeMode:
    """在进入C ABI前严格校验模式，禁止float/bool/越界整数隐式转换。

    参数：
        mode: ProbeMode或Python整数0..2。
    返回：
        对应ProbeMode枚举。
    异常：
        TypeError: bool、float、字符串等非整数类型。
        ValueError: 整数不在0..2。
    """
    if isinstance(mode, bool) or not isinstance(mode, Integral):
        raise TypeError("ProbeMode must be ProbeMode or integer 0..2; bool/float rejected")
    value = int(mode)
    if value not in (0, 1, 2):
        raise ValueError("ProbeMode integer must be in 0..2")
    return ProbeMode(value)


class ProbeConfig:
    """Python侧配置值对象；字段语义与C++ ProbeConfig一致。

    参数：
        baseline_speed_rad_s: 四轮基线目标角速度，rad/s。
        amplitude_rad_s: sin^2速度增量幅度，rad/s。
        duration_s: 波形持续时间，s。
        control_period_s: 控制周期，s。
    """

    def __init__(
        self,
        baseline_speed_rad_s: float = 2.0,
        amplitude_rad_s: float = 2.0,
        duration_s: float = 0.4,
        control_period_s: float = 0.02,
    ) -> None:
        """保存配置并转float；范围/有限性由C++ C ABI验证。

        参数：
            baseline_speed_rad_s: 四轮基线目标角速度，rad/s。
            amplitude_rad_s: sin^2速度增量幅度，rad/s。
            duration_s: 波形持续时间，s。
            control_period_s: 控制采样周期，s。
        """
        self.baseline_speed_rad_s = float(baseline_speed_rad_s)
        self.amplitude_rad_s = float(amplitude_rad_s)
        self.duration_s = float(duration_s)
        self.control_period_s = float(control_period_s)

    def as_tuple(self) -> tuple[float, float, float, float]:
        """返回C ABI字段顺序的四元组。"""
        return (
            self.baseline_speed_rad_s, self.amplitude_rad_s,
            self.duration_s, self.control_period_s,
        )


class _CConfig(ctypes.Structure):
    _fields_ = [
        ("baseline_speed_rad_s", ctypes.c_double),
        ("amplitude_rad_s", ctypes.c_double),
        ("duration_s", ctypes.c_double),
        ("control_period_s", ctypes.c_double),
    ]


class _CState(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32), ("mode", ctypes.c_uint32),
        ("active", ctypes.c_uint32), ("stopped", ctypes.c_uint32),
        ("completed", ctypes.c_uint32), ("reserved", ctypes.c_uint32),
        ("start_time_s", ctypes.c_double), ("config", _CConfig),
    ]


class _COutput(ctypes.Structure):
    _fields_ = [
        ("time_s", ctypes.c_double), ("elapsed_s", ctypes.c_double),
        ("reference_increment_rad_s", ctypes.c_double),
        ("wheel_speed_rad_s", ctypes.c_double * 4),
        ("active", ctypes.c_uint32), ("stopped", ctypes.c_uint32),
        ("completed", ctypes.c_uint32),
    ]


def default_probe_library_path() -> Path:
    """返回本地编译的探测共享库路径；该私有策略库不随公开仓库分发。"""
    import sys

    name = "libwheelleg_probe.dll" if sys.platform == "win32" else "libwheelleg_probe.so"
    return _ROOT / "build" / name


def _to_c(config: ProbeConfig) -> _CConfig:
    """把Python配置转为ctypes结构；类型/字段由构造器校验。

    参数：
        config: ProbeConfig实例。
    返回：
        对应_CConfig；类型非ProbeConfig抛TypeError。
    """
    if not isinstance(config, ProbeConfig):
        raise TypeError("config must be ProbeConfig")
    return _CConfig(*config.as_tuple())


class ProbeAdapter:
    """加载C++探测C ABI并拥有调用方固定容量状态。"""

    def __init__(
        self, config: ProbeConfig | None = None,
        library_path: Path | str | None = None,
    ) -> None:
        """加载共享库、初始化固定状态；默认配置为baseline2/amplitude2/T0.4。

        参数：
            config: 可选配置；非法由C ABI拒绝并抛ValueError。
            library_path: 可选共享库路径；None使用本地build目录。
        """
        path = Path(library_path or default_probe_library_path()).resolve()
        if not path.is_file():
            raise RuntimeError(
                f"未找到主动试探共享库：{path}。"
                "公开仓库不包含私有具体策略实现probe.cpp/共享库；"
                "请在具有私有工作区文件的代码副本中构建DLL或使用私有测试目标。"
            )
        lib = ctypes.CDLL(str(path))
        required = (
            "wheelleg_probe_abi_version", "wheelleg_probe_default_config",
            "wheelleg_probe_config_valid", "wheelleg_probe_init",
            "wheelleg_probe_configure", "wheelleg_probe_set_mode",
            "wheelleg_probe_reset", "wheelleg_probe_start",
            "wheelleg_probe_stop", "wheelleg_probe_update",
        )
        missing = [name for name in required if not hasattr(lib, name)]
        if missing:
            raise RuntimeError("探测库缺少C ABI符号：" + ",".join(missing))
        lib.wheelleg_probe_abi_version.restype = ctypes.c_uint32
        if int(lib.wheelleg_probe_abi_version()) != 1:
            raise RuntimeError("探测C ABI版本不匹配")
        lib.wheelleg_probe_default_config.argtypes = [ctypes.POINTER(_CConfig)]
        lib.wheelleg_probe_default_config.restype = ctypes.c_int
        lib.wheelleg_probe_config_valid.argtypes = [ctypes.POINTER(_CConfig)]
        lib.wheelleg_probe_config_valid.restype = ctypes.c_int
        lib.wheelleg_probe_init.argtypes = [ctypes.POINTER(_CState), ctypes.POINTER(_CConfig)]
        lib.wheelleg_probe_init.restype = ctypes.c_int
        lib.wheelleg_probe_configure.argtypes = [ctypes.POINTER(_CState), ctypes.POINTER(_CConfig)]
        lib.wheelleg_probe_configure.restype = ctypes.c_int
        lib.wheelleg_probe_set_mode.argtypes = [ctypes.POINTER(_CState), ctypes.c_uint32]
        lib.wheelleg_probe_set_mode.restype = ctypes.c_int
        for name in ("wheelleg_probe_reset", "wheelleg_probe_stop"):
            function = getattr(lib, name)
            function.argtypes = [ctypes.POINTER(_CState)]
            function.restype = ctypes.c_int
        lib.wheelleg_probe_start.argtypes = [ctypes.POINTER(_CState), ctypes.c_double]
        lib.wheelleg_probe_start.restype = ctypes.c_int
        lib.wheelleg_probe_update.argtypes = [
            ctypes.POINTER(_CState), ctypes.c_double, ctypes.POINTER(_COutput)
        ]
        lib.wheelleg_probe_update.restype = ctypes.c_int
        self._lib = lib
        self._state = _CState()
        self._defaults = _CConfig()
        if int(lib.wheelleg_probe_default_config(ctypes.byref(self._defaults))) != 0:
            raise RuntimeError("读取默认ProbeConfig失败")
        if config is None:
            initial = self._defaults
        else:
            initial = _to_c(config)
            if int(lib.wheelleg_probe_config_valid(ctypes.byref(initial))) != 1:
                raise ValueError(f"非法ProbeConfig：{config.as_tuple()}")
        if int(lib.wheelleg_probe_init(ctypes.byref(self._state), ctypes.byref(initial))) != 0:
            raise ValueError("ProbeState初始化失败")

    @property
    def default_config(self) -> ProbeConfig:
        """返回C++默认配置副本。"""
        return ProbeConfig(
            self._defaults.baseline_speed_rad_s, self._defaults.amplitude_rad_s,
            self._defaults.duration_s, self._defaults.control_period_s,
        )

    def configure(self, config: ProbeConfig) -> None:
        """应用新配置；C ABI拒绝非法值时抛ValueError且旧状态不变。

        参数：
            config: 新ProbeConfig。
        """
        c_config = _to_c(config)
        if int(self._lib.wheelleg_probe_configure(
            ctypes.byref(self._state), ctypes.byref(c_config)
        )) != 0:
            raise ValueError(f"非法ProbeConfig：{config.as_tuple()}")

    def set_mode(self, mode: ProbeMode | int) -> None:
        """设置策略模式；接受ProbeMode或0..2。

        参数：
            mode: ProbeMode或整数模式值。
        """
        normalized = normalize_probe_mode(mode)
        if int(self._lib.wheelleg_probe_set_mode(
            ctypes.byref(self._state), int(normalized)
        )) != 0:
            raise ValueError(f"非法ProbeMode：{mode!r}")

    def reset(self) -> None:
        """清零活动/停止/完成/时间起点，保留配置和模式。"""
        if int(self._lib.wheelleg_probe_reset(ctypes.byref(self._state))) != 0:
            raise RuntimeError("探针reset失败")

    def start(self, start_time_s: float = 0.0) -> None:
        """以外部绝对时间启动；时间非有限时抛ValueError。

        参数：
            start_time_s: 外部起始绝对时间，s。
        """
        if int(self._lib.wheelleg_probe_start(
            ctypes.byref(self._state), float(start_time_s)
        )) != 0:
            raise ValueError("Probe start time必须有限")

    def stop(self) -> None:
        """中途停止，输出保持基线直到reset/start。"""
        if int(self._lib.wheelleg_probe_stop(ctypes.byref(self._state))) != 0:
            raise RuntimeError("探针stop失败")

    def update(self, time_s: float) -> dict:
        """外部时间驱动一次并返回四轮目标/活动/停止/完成状态。

        参数：
            time_s: 外部绝对时间，单位s。
        返回：
            含time_s/elapsed_s/reference_increment_rad_s/wheel_speed_rad_s/
            active/stopped/completed的字典。
        """
        output = _COutput()
        if int(self._lib.wheelleg_probe_update(
            ctypes.byref(self._state), float(time_s), ctypes.byref(output)
        )) != 0:
            raise ValueError("Probe update failed: invalid time/state")
        return {
            "time_s": float(output.time_s),
            "elapsed_s": float(output.elapsed_s),
            "reference_increment_rad_s": float(output.reference_increment_rad_s),
            "wheel_speed_rad_s": [
                float(output.wheel_speed_rad_s[index]) for index in range(4)
            ],
            "active": bool(output.active),
            "stopped": bool(output.stopped),
            "completed": bool(output.completed),
        }
