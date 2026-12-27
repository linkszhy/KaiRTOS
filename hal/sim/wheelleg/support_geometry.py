"""D12 支撑多项式/静态稳定裕度的C ABI Python适配（不依赖MuJoCo）。"""

from __future__ import annotations

import ctypes
import math
from pathlib import Path

import numpy as np

from .kinematics import default_kinematics_library_path

_MAX_POINTS = 16
_OK = 0
_INVALID_ARGUMENT = 1
_INVALID_VALUE = 2


class SupportGeometryError(RuntimeError):
    """支撑几何C ABI返回非零状态或输入不合法。"""


class _SupportPoint2(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double)]


class _SupportPolygon(ctypes.Structure):
    _fields_ = [
        ("input_count", ctypes.c_uint32),
        ("unique_count", ctypes.c_uint32),
        ("vertex_count", ctypes.c_uint32),
        ("support_mask", ctypes.c_uint32),
        ("area_m2", ctypes.c_double),
        ("valid", ctypes.c_uint32),
        ("degenerate", ctypes.c_uint32),
        ("vertices", _SupportPoint2 * _MAX_POINTS),
    ]


class _SupportState(ctypes.Structure):
    _fields_ = [
        ("stability_margin_m", ctypes.c_double),
        ("support_area_m2", ctypes.c_double),
        ("support_mask", ctypes.c_uint32),
        ("support_count", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
    ]


class SupportGeometryAdapter:
    """调用编译好的C++支撑凸包/稳定裕度实现；算法本体不含MuJoCo依赖。"""

    def __init__(self, library_path: Path | str | None = None) -> None:
        """加载运动学动态库中的支撑几何C ABI并检查版本/符号。

        参数：
            library_path: 可选共享库路径；None使用build目录默认运动学库。
        异常：
            SupportGeometryError: 库缺少支撑几何符号、版本不匹配或ABI调用失败。
        """
        path = Path(library_path or default_kinematics_library_path()).resolve()
        if not path.is_file():
            raise SupportGeometryError(
                f"未找到运动学动态库（支撑几何ABI）：{path}"
            )
        library = ctypes.CDLL(str(path))
        required = (
            "wheelleg_support_geometry_abi_version",
            "wheelleg_support_geometry_compute_polygon",
            "wheelleg_support_geometry_compute_stability",
        )
        missing = [name for name in required if not hasattr(library, name)]
        if missing:
            raise SupportGeometryError(
                "动态库缺少支撑几何C ABI符号：" + ", ".join(missing)
            )
        library.wheelleg_support_geometry_abi_version.argtypes = []
        library.wheelleg_support_geometry_abi_version.restype = ctypes.c_uint32
        library.wheelleg_support_geometry_compute_polygon.argtypes = [
            ctypes.POINTER(_SupportPoint2), ctypes.c_uint32, ctypes.c_uint32,
            ctypes.POINTER(_SupportPolygon),
        ]
        library.wheelleg_support_geometry_compute_polygon.restype = ctypes.c_int
        library.wheelleg_support_geometry_compute_stability.argtypes = [
            ctypes.POINTER(_SupportPolygon), ctypes.POINTER(_SupportPoint2),
            ctypes.POINTER(_SupportState),
        ]
        library.wheelleg_support_geometry_compute_stability.restype = ctypes.c_int
        if int(library.wheelleg_support_geometry_abi_version()) != 1:
            raise SupportGeometryError("支撑几何C ABI版本不匹配，期望1")
        self.library_path = path
        self._lib = library

    def compute_polygon(self, points, support_mask: int = 0) -> dict:
        """由有效支撑点的世界XY坐标构造CCW凸包。

        参数：
            points: shape(N,2)坐标，N=0..16；重复/共线会按显式退化规则处理。
            support_mask: 有效支撑轮位图，原样保存。
        返回：
            含input_count/unique_count/vertex_count/support_mask/area_m2/
            valid/degenerate及vertices列表(CCW)的字典。
        异常：
            SupportGeometryError: 点数越界、坐标非有限或C ABI返回错误。
        """
        coordinates = np.asarray(points, dtype=np.float64)
        if coordinates.size == 0:
            coordinates = coordinates.reshape((0, 2))
        if coordinates.ndim != 2 or coordinates.shape[1] != 2:
            raise SupportGeometryError("points must have shape (N,2)")
        count = int(coordinates.shape[0])
        if count > _MAX_POINTS:
            raise SupportGeometryError("points exceeds 16-entry capacity")
        if count and not np.isfinite(coordinates).all():
            raise SupportGeometryError("support points must be finite")
        c_points = None
        if count:
            c_points = (_SupportPoint2 * count)()
            for index, (x_value, y_value) in enumerate(coordinates):
                c_points[index].x = float(x_value)
                c_points[index].y = float(y_value)
        polygon = _SupportPolygon()
        status = int(self._lib.wheelleg_support_geometry_compute_polygon(
            c_points, count, int(support_mask), ctypes.byref(polygon)
        ))
        if status != _OK:
            if status == _INVALID_VALUE or status == _INVALID_ARGUMENT:
                raise SupportGeometryError(
                    f"support polygon C ABI rejected input (status={status})"
                )
            raise SupportGeometryError(f"support polygon C ABI status={status}")
        vertices = [
            [float(polygon.vertices[index].x), float(polygon.vertices[index].y)]
            for index in range(int(polygon.vertex_count))
        ]
        return {
            "input_count": int(polygon.input_count),
            "unique_count": int(polygon.unique_count),
            "vertex_count": int(polygon.vertex_count),
            "support_mask": int(polygon.support_mask),
            "area_m2": float(polygon.area_m2),
            "valid": bool(polygon.valid),
            "degenerate": bool(polygon.degenerate),
            "vertices": vertices,
        }

    def compute_static_stability_margin(
        self, polygon: dict, com_projection_xy
    ) -> dict:
        """计算CoM世界XY投影到CCW支撑各边的有符号最小距离。

        参数：
            polygon: compute_polygon返回的字典（使用count/mask/area/valid/vertices）。
            com_projection_xy: 长度2的CoM水平投影世界XY，单位m。
        返回：
            含stability_margin_m（退化/无效时为None）、support_area_m2、
            support_mask、support_count、valid的状态字典。
        异常：
            SupportGeometryError: 输入形状非法或C ABI空指针/返回错误。
        """
        projection = np.asarray(com_projection_xy, dtype=np.float64).reshape(-1)
        if projection.shape != (2,) or not np.isfinite(projection).all():
            raise SupportGeometryError("com_projection_xy must be finite shape (2,)")
        c_polygon = _SupportPolygon()
        c_polygon.input_count = int(polygon["input_count"])
        c_polygon.unique_count = int(polygon["unique_count"])
        vertices = polygon["vertices"]
        c_polygon.vertex_count = int(polygon["vertex_count"])
        c_polygon.support_mask = int(polygon["support_mask"])
        c_polygon.area_m2 = float(polygon["area_m2"])
        c_polygon.valid = 1 if polygon["valid"] else 0
        c_polygon.degenerate = 1 if polygon["degenerate"] else 0
        for index, vertex in enumerate(vertices):
            c_polygon.vertices[index].x = float(vertex[0])
            c_polygon.vertices[index].y = float(vertex[1])
        com = _SupportPoint2(float(projection[0]), float(projection[1]))
        state = _SupportState()
        status = int(self._lib.wheelleg_support_geometry_compute_stability(
            ctypes.byref(c_polygon), ctypes.byref(com), ctypes.byref(state)
        ))
        if status != _OK:
            raise SupportGeometryError(f"support stability C ABI status={status}")
        margin = float(state.stability_margin_m)
        return {
            "stability_margin_m": margin if math.isfinite(margin) else None,
            "support_area_m2": float(state.support_area_m2),
            "support_mask": int(state.support_mask),
            "support_count": int(state.support_count),
            "valid": bool(state.valid),
        }
