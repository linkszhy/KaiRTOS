"""D13 可配置摩擦环境：只修改指定 MuJoCo 模型实例的编译参数，不改XML源文件。"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class TerrainConfig:
    """滑动、扭转、滚动摩擦目标；非法值立即拒绝。

    参数：
        sliding_friction: 滑动摩擦系数，必须有限且非负。
        torsional_friction: 扭转摩擦系数，必须有限且非负。
        rolling_friction: 滚动摩擦系数，必须有限且非负。
    """

    sliding_friction: float = 1.0
    torsional_friction: float = 0.05
    rolling_friction: float = 0.01

    def __post_init__(self) -> None:
        """校验三个摩擦参数有限且非负，并拒绝bool伪装数值。"""
        for name in (
            "sliding_friction", "torsional_friction", "rolling_friction"
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a real number")
            numeric = float(value)
            if not math.isfinite(numeric) or numeric < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")


# 默认值对应原始模型实际接触摩擦[slide1,slide2,torsion,roll,roll]中的
# slide=1.0、torsion=0.05、roll=0.01；TerrainConfig仅显式指定运行实例。
DEFAULT_TERRAIN = TerrainConfig()
TERRAIN_LOW = TerrainConfig(sliding_friction=0.2)
TERRAIN_MEDIUM = TerrainConfig(sliding_friction=0.5)
TERRAIN_HIGH = TerrainConfig(sliding_friction=0.9)
TERRAIN_PRESETS = {
    "low": TERRAIN_LOW,
    "medium": TERRAIN_MEDIUM,
    "high": TERRAIN_HIGH,
}


def apply_terrain_friction(
    model,
    config: TerrainConfig,
    *,
    floor_geom_id: int,
    wheel_geom_ids,
) -> None:
    """把同一目标摩擦写入一个已编译MuJoCo实例的floor与四轮碰撞geom。

    参数：
        model: mujoco.MjModel实例；仅该实例被修改，XML/其它实例保持不变。
        config: 已校验TerrainConfig。
        floor_geom_id: floor平面geom id。
        wheel_geom_ids: 四个轮碰撞圆柱geom id。
    """
    if not isinstance(config, TerrainConfig):
        raise TypeError("config must be TerrainConfig")
    wheel_ids = np.asarray(wheel_geom_ids, dtype=np.int64).reshape(-1)
    if wheel_ids.shape != (4,):
        raise ValueError("wheel_geom_ids must contain exactly four geom ids")
    floor_id = int(floor_geom_id)
    for geom_id in (floor_id, *[int(value) for value in wheel_ids]):
        model.geom_friction[geom_id, 0] = config.sliding_friction
        model.geom_friction[geom_id, 1] = config.torsional_friction
        model.geom_friction[geom_id, 2] = config.rolling_friction


def observe_actual_contact_friction(
    model,
    data,
    *,
    floor_geom_id: int,
    wheel_geom_ids,
    target_sliding_friction: float | None = None,
    tolerance: float = 1e-6,
) -> dict:
    """只从MuJoCo已创建的接触读取实际摩擦，而非只回读geom目标配置。

    参数：
        model: mujoco.MjModel实例。
        data: 已执行mj_forward/mj_step的同一模型MjData。
        floor_geom_id: floor geom id。
        wheel_geom_ids: FL/FR/RL/RR碰撞圆柱geom id。
        target_sliding_friction: 期望滑动摩擦；None时以floor geom编译目标为基准，
            但校验值仍来自真实contact.friction逐接触列表。
        tolerance: 单接触绝对误差容差，必须有限非负。
    返回：
        含每轮实际contact.friction列表、观测到的滑动/扭转/滚动系数、
        是否有接触及接触点数的字典；无接触轮向量为空。
    """
    wheel_ids = [int(value) for value in np.asarray(
        wheel_geom_ids, dtype=np.int64
    ).reshape(-1)]
    if len(wheel_ids) != 4:
        raise ValueError("wheel_geom_ids must contain exactly four geom ids")
    wheel_map = {geom_id: wheel for wheel, geom_id in enumerate(wheel_ids)}
    floor_id = int(floor_geom_id)
    target = (
        float(model.geom_friction[floor_id, 0])
        if target_sliding_friction is None else float(target_sliding_friction)
    )
    tolerance_value = float(tolerance)
    if not math.isfinite(target) or target < 0.0:
        raise ValueError("target_sliding_friction must be finite non-negative")
    if not math.isfinite(tolerance_value) or tolerance_value < 0.0:
        raise ValueError("tolerance must be finite non-negative")
    per_wheel = [[] for _ in range(4)]
    for contact_index in range(int(data.ncon)):
        contact = data.contact[contact_index]
        geom1, geom2 = int(contact.geom1), int(contact.geom2)
        wheel = None
        if geom1 == floor_id and geom2 in wheel_map:
            wheel = wheel_map[geom2]
        elif geom2 == floor_id and geom1 in wheel_map:
            wheel = wheel_map[geom1]
        if wheel is not None:
            per_wheel[wheel].append([
                float(value) for value in contact.friction
            ])
    observed_sliding = []
    observed_torsional = []
    observed_rolling = []
    for values in per_wheel:
        for friction in values:
            # MjContact.friction=[slide1,slide2,torsion,roll,roll] (5 entries).
            observed_sliding.append(float(friction[0]))
            if len(friction) > 2:
                observed_torsional.append(float(friction[2]))
            if len(friction) > 3:
                observed_rolling.append(float(friction[3]))
    return {
        "per_wheel_contact_friction": per_wheel,
        "contact_count_by_wheel": [len(values) for values in per_wheel],
        "has_wheel_ground_contact": bool(any(per_wheel)),
        "all_four_wheels_have_contact": bool(all(per_wheel)),
        "observed_sliding_friction": min(observed_sliding) if observed_sliding else None,
        "observed_torsional_friction": min(observed_torsional) if observed_torsional else None,
        "observed_rolling_friction": min(observed_rolling) if observed_rolling else None,
        "target_sliding_friction": target,
        "tolerance": tolerance_value,
        "min_friction": min(observed_sliding) if observed_sliding else None,
        "max_friction": max(observed_sliding) if observed_sliding else None,
        "max_absolute_error": (
            max(abs(value - target) for value in observed_sliding)
            if observed_sliding else None
        ),
        "all_contacts_match": bool(
            observed_sliding and all(
                abs(value - target) <= tolerance_value
                for value in observed_sliding
            )
        ),
        "per_wheel_min_friction": [
            min(values[0] for values in wheel_values) if wheel_values else None
            for wheel_values in per_wheel
        ],
        "per_wheel_max_absolute_error": [
            max(abs(values[0] - target) for values in wheel_values)
            if wheel_values else None
            for wheel_values in per_wheel
        ],
    }
