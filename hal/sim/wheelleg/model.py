"""MuJoCo interface for the unmodified RC_WheelLeg MJCF model.

The XML assets are copied verbatim from the upstream training tree.  The only
runtime change is the actuator interpretation that upstream training/sim2sim
also applies: legs are position PD actuators (Kp=50, Kd=1.5) and wheels are
velocity actuators (Kd=1.0), both limited to 17 Nm per joint.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

try:
    import mujoco
except ImportError as exc:  # pragma: no cover - exercised only without deps
    raise ImportError(
        "The wheelleg MuJoCo simulation needs the 'mujoco' and 'numpy' packages. "
        "Install them with: python3 -m pip install -r hal/sim/wheelleg/requirements.txt"
    ) from exc

from .constants import (
    ACTIVE_16DOF_REFERENCE_INDICES,
    ACTUATOR_NAMES,
    ACTUATOR_NAMES_12DOF,
    DEFAULT_BASE_POSITION_M,
    DEFAULT_LEG_POSITION_RAD,
    DEFAULT_WHEEL_VELOCITY_RAD_S,
    EFFORT_LIMIT_NM,
    LEG_ACTION_CUTOFF_HZ,
    LEG_ACTION_SCALE_RAD,
    LEG_JOINT_NAMES,
    LEG_JOINT_NAMES_12DOF,
    LEG_POSITION_KD,
    LEG_POSITION_KP,
    POLICY_CONTROL_HZ,
    POLICY_OBSERVATION_DIM,
    PROFILE_12DOF,
    PROFILE_16DOF_REFERENCE,
    SCENE_12DOF_XML,
    SCENE_XML,
    WHEEL_ACTION_CUTOFF_HZ,
    WHEEL_ACTION_SCALE_RAD_S,
    WHEEL_JOINT_NAMES,
    WHEEL_VELOCITY_KD,
)
from .kinematics import KinematicsAdapter
from .terrain import TerrainConfig, apply_terrain_friction


def _required_id(model: mujoco.MjModel, kind: mujoco.mjtObj, name: str) -> int:
    """按名称查找 MuJoCo 对象 id，缺失时抛出可定位的 ValueError。

    参数：
        model: 已编译的 MjModel。
        kind: 对象类型，例如 mjOBJ_JOINT / mjOBJ_ACTUATOR / mjOBJ_GEOM。
        name: 对象名称。
    返回：
        对应的非负整数 id。
    """
    object_id = mujoco.mj_name2id(model, kind, name)
    if object_id < 0:
        raise ValueError(f"wheelleg model is missing {kind.name} '{name}'")
    return int(object_id)


@dataclass(frozen=True)
class WheelLegObservation:
    """Complete robot state, in SI units and MuJoCo's world frame."""

    time_s: float
    
    base_position_m: np.ndarray
    base_quaternion_wxyz: np.ndarray
    base_linear_velocity_mps: np.ndarray
    base_angular_velocity_rad_s: np.ndarray
    
    leg_joint_positions_rad: np.ndarray
    leg_joint_velocities_rad_s: np.ndarray
    
    wheel_positions_rad: np.ndarray
    wheel_velocities_rad_s: np.ndarray
    
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    joint_torques_nm: np.ndarray | None = None       # 旧 16 布局的实际关节力矩，长度 16；12-DOF 固定关节位补 0。
    wheel_contact_mask: int = 0                      # bit0..3 = FL、FR、RL、RR 轮是否与任意外部 geom（地面/台阶/平台）接触。
    motor_saturated_mask: int = 0                    # 旧 16 执行器布局的力矩饱和位图，按各执行器实际 forcerange 判断。
    age_s: float = 0.0                               # 该观测距离当前控制时刻的年龄，单位 s；真值读取为 0。
    wheel_center_body_m: np.ndarray | None = None     # (4,3) FK路径A：base_link系轮碰撞圆柱几何中心。
    wheel_center_world_m: np.ndarray | None = None    # (4,3) FK+机身位姿路径A的世界系几何中心。
    wheel_ground_gap_m: np.ndarray | None = None      # (4,) 路径A轮心+实际圆柱朝向的最低点到地面距离。
    wheel_geom_center_world_m: np.ndarray | None = None  # (4,3) 路径B：MuJoCo geom_xpos真值几何中心。
    wheel_geom_ground_gap_m: np.ndarray | None = None    # (4,) 路径B几何真值最低点到地面距离。
    wheel_center_model_residual_m: np.ndarray | None = None  # (4,) 路径A与B几何中心位置残差范数。
    wheel_contact_flags: np.ndarray | None = None     # (4,) 与wheel_contact_mask bit0..3一致的独立接触标志。
    ground_z_m: float = 0.0                           # 地面平面世界z，单位m。
    wheel_fk_available: bool = False                   # D11路径A是否可用；16DOF参考模型明确不可用。
    wheel_fk_profile: str | None = None                # 路径A对应profile；当前仅"12dof"，否则None。
    wheel_normal_force_n: np.ndarray | None = None     # (4,) 轮-环境接触法向力FL/FR/RL/RR，单位N。
    wheel_contact_count: np.ndarray | None = None      # (4,) 每轮与地面碰撞点数，可多接触点。
    total_normal_force_n: float = 0.0                  # 四轮法向力之和，单位N。
    wheel_contact_center_world_m: np.ndarray | None = None  # (4,3) 每轮法向力加权接触中心。
    wheel_vertical_support_force_n: np.ndarray | None = None  # (4,) 轮-环境接触力对机器人的世界竖直分量，向上为正，N。
    total_vertical_support_force_n: float = 0.0        # 四轮接触力世界竖直分量之和，向上为正，N。
    wheel_ground_support_force_n: np.ndarray | None = None  # (4,) 仅向上法线地表接触的正竖直支撑力，N。
    total_ground_support_force_n: float = 0.0          # 四轮向上地表支撑力之和，N。
    wheel_support_mask: int = 0                       # 向上法线接触的地表竖直支撑力>=阈值的轮位图。
    wheel_support_contact_center_world_m: np.ndarray | None = None  # (4,3) 向上接触点按正竖直分力加权中心。
    robot_mass_kg: float = 0.0                         # 机器人所属刚体总质量（排除地面/外部物体）。
    com_world_m: np.ndarray | None = None              # (3,) 路径A body_mass*xipos质量加权CoM世界系。
    com_subtree_world_m: np.ndarray | None = None      # (3,) 路径B MuJoCo根节点subtree_com真值。
    com_body_m: np.ndarray | None = None               # (3,) 路径A CoM相对base_link机身系坐标。
    com_projection_xy_m: np.ndarray | None = None      # (2,) 整机CoM在世界地面水平面的投影。
    com_path_residual_m: float = 0.0                   # 路径A与B CoM欧氏距离残差，单位m。

    @property
    def tilt_rad(self) -> float:
        """由横滚/俯仰合成倾角 hypot(roll, pitch)，单位 rad。"""
        return float(np.hypot(self.roll_rad, self.pitch_rad))

SUPPORT_FORCE_THRESHOLD_N = 1.0
"""D12地面支撑筛选默认法向/竖直力阈值，单位N；CSV/JSON记录实际采用值。"""

SUPPORT_NORMAL_MIN_UPWARD_Z = 1e-6
"""接触法线作用在机器人上的世界z分量须严格大于该值才算向上地表接触。"""


def compute_wheel_support_mask(
    ground_support_forces_n,
    upward_contact_counts,
    threshold_n: float = SUPPORT_FORCE_THRESHOLD_N,
) -> int:
    """仅由向上地表支撑力和向上接触计数计算有效地表支撑mask。

    参数：
        ground_support_forces_n: shape(4,)的wheel_ground_support_force_n。
        upward_contact_counts: shape(4,)每轮向上法线接触点数。
        threshold_n: 地表竖直支撑力阈值，单位N。
    返回：
        FL/FR/RL/RR bit0..3组成的整数mask；所有环境接触的竖直代数和
        不参与此函数，墙面摩擦不能抵消或替代地面接触。
    """
    forces = np.asarray(ground_support_forces_n, dtype=np.float64).reshape(-1)
    counts = np.asarray(upward_contact_counts, dtype=np.int64).reshape(-1)
    if forces.shape != (4,) or counts.shape != (4,):
        raise ValueError("ground support forces and upward counts must have shape (4,)")
    mask = 0
    for wheel_index in range(4):
        if counts[wheel_index] > 0 and forces[wheel_index] >= threshold_n:
            mask |= 1 << wheel_index
    return mask


class WheelLegModel:
    """加载、重置并推进默认 12-DOF 轮腿模型；保留 16-DOF 参考模型。"""

    def __init__(
        self,
        scene_xml: Path | str | None = None,
        *,
        profile: str = PROFILE_12DOF,
        terrain: TerrainConfig | None = None,
    ) -> None:
        """按自由度配置加载 MJCF，并建立活动关节到稳定观测布局的映射。

        参数：
            scene_xml: 可选自定义 MJCF 场景路径；None 时使用 profile 对应的仓库模型。
            profile: "12dof"（默认，固定髋外展）或 "16dof_reference"（上游完整参考）。
            terrain: 可选TerrainConfig；仅修改本实例floor与四轮碰撞geom的摩擦目标。None保持MJCF原始参数，不修改XML或其它模型实例。
        异常：
            ValueError: profile 未知，或编译后的模型维数与配置不匹配。
        """
        if profile in (PROFILE_12DOF, "12", "12dof"):
            self.profile = PROFILE_12DOF
            self.dof = 12
            self.leg_joint_names = LEG_JOINT_NAMES_12DOF
            self.actuator_names = ACTUATOR_NAMES_12DOF
            self.active_leg_reference_indices = tuple(
                index for index in range(len(LEG_JOINT_NAMES))
                if LEG_JOINT_NAMES[index] in LEG_JOINT_NAMES_12DOF
            )
            self.reference_actuator_indices = ACTIVE_16DOF_REFERENCE_INDICES
            default_scene = SCENE_12DOF_XML
        elif profile in (PROFILE_16DOF_REFERENCE, "16", "16dof"):
            self.profile = PROFILE_16DOF_REFERENCE
            self.dof = 16
            self.leg_joint_names = LEG_JOINT_NAMES
            self.actuator_names = ACTUATOR_NAMES
            self.active_leg_reference_indices = tuple(range(len(LEG_JOINT_NAMES)))
            self.reference_actuator_indices = tuple(range(len(ACTUATOR_NAMES)))
            default_scene = SCENE_XML
        else:
            raise ValueError(f"unknown wheelleg profile: {profile}")

        self.scene_xml = Path(scene_xml or default_scene).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.scene_xml))
        self.data = mujoco.MjData(self.model)

        expected_nq = 7 + self.dof
        expected_nv = 6 + self.dof
        expected_nu = self.dof
        if (
            self.model.nq != expected_nq
            or self.model.nv != expected_nv
            or self.model.nu != expected_nu
        ):
            raise ValueError(
                "unexpected wheelleg dimensions: "
                f"nq={self.model.nq}, nv={self.model.nv}, nu={self.model.nu}; "
                f"expected nq={expected_nq}, nv={expected_nv}, nu={expected_nu} "
                f"for profile {self.profile}"
            )
        self._base_body_id = _required_id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        self._joint_ids = {
            name: _required_id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in self.actuator_names
        }
        self._actuator_ids = {
            name: _required_id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in self.actuator_names
        }

        # The free joint belongs to base_link and must be the first base joint.
        base_joint_adr = int(self.model.body_jntadr[self._base_body_id])
        if int(self.model.body_jntnum[self._base_body_id]) != 1:
            raise ValueError("base_link must have exactly one free joint")
        self._base_joint_id = base_joint_adr
        if self.model.jnt_type[self._base_joint_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("base_link joint is not a free joint")
        self._base_qpos_adr = int(self.model.jnt_qposadr[self._base_joint_id])
        self._base_dof_adr = int(self.model.jnt_dofadr[self._base_joint_id])
        if self._base_qpos_adr != 0 or self._base_dof_adr != 0:
            raise ValueError("the free base joint must be the first joint")

        # 对外始终保留稳定的 12 腿布局（FL/FR/RL/RR 各 3 个位置）；12-DOF 的
        # 四个固定髋外展位置用 0 填充，-1 表示该位置没有真实关节/执行器。
        self._leg_qpos_adr = np.full(len(LEG_JOINT_NAMES), -1, dtype=np.int64)
        self._leg_dof_adr = np.full(len(LEG_JOINT_NAMES), -1, dtype=np.int64)
        self._leg_actuator_id_by_ref = np.full(len(LEG_JOINT_NAMES), -1, dtype=np.int64)
        for reference_index in self.active_leg_reference_indices:
            name = LEG_JOINT_NAMES[reference_index]
            joint_id = self._joint_ids[name]
            self._leg_qpos_adr[reference_index] = self.model.jnt_qposadr[joint_id]
            self._leg_dof_adr[reference_index] = self.model.jnt_dofadr[joint_id]
            self._leg_actuator_id_by_ref[reference_index] = self._actuator_ids[name]
        self._wheel_qpos_adr = np.array(
            [self.model.jnt_qposadr[self._joint_ids[name]] for name in WHEEL_JOINT_NAMES],
            dtype=np.int64,
        )
        self._wheel_dof_adr = np.array(
            [self.model.jnt_dofadr[self._joint_ids[name]] for name in WHEEL_JOINT_NAMES],
            dtype=np.int64,
        )
        self._wheel_actuator_ids = np.array(
            [self._actuator_ids[name] for name in WHEEL_JOINT_NAMES],
            dtype=np.int64,
        )
        self._actuator_ref_index_by_id = np.full(self.model.nu, -1, dtype=np.int64)
        for active_order, reference_index in enumerate(self.reference_actuator_indices):
            actuator_id = self._actuator_ids[self.actuator_names[active_order]]
            self._actuator_ref_index_by_id[actuator_id] = reference_index
        self._wheel_contact_bit_by_body = {}
        wheel_collision_geom_ids = []
        for leg_index, leg in enumerate(("fl", "fr", "rl", "rr")):
            body_id = _required_id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_wheel_Link"
            )
            self._wheel_contact_bit_by_body[body_id] = 1 << leg_index
            candidates = [
                int(geom_id)
                for geom_id in np.nonzero(self.model.geom_bodyid == body_id)[0]
                if int(self.model.geom_type[geom_id]) ==
                int(mujoco.mjtGeom.mjGEOM_CYLINDER)
            ]
            if len(candidates) != 1:
                raise ValueError(
                    f"{leg}_wheel_Link must have exactly one collision cylinder"
                )
            wheel_collision_geom_ids.append(candidates[0])
        self._wheel_collision_geom_ids = np.asarray(
            wheel_collision_geom_ids, dtype=np.int64
        )
        self._wheel_collision_geom_to_index = {
            int(geom_id): wheel_index
            for wheel_index, geom_id in enumerate(self._wheel_collision_geom_ids)
        }
        self._floor_geom_id = _required_id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor"
        )
        # D11路径A：首次observe时再加载FK动态库，避免仅构造/重载MuJoCo模型时
        # 提前载入共享库干扰DLL重载回归。
        self._kinematics = None
        # 预计算属于本机器人本体树的 body；轮接触判定应接受任何外部 geom
        # （地面、台阶、平台、其他物体），只排除机器人自己的 link 互碰。
        self._robot_body_ids: set[int] = set()
        pending = [self._base_body_id]
        while pending:
            body_id = pending.pop()
            if body_id in self._robot_body_ids:
                continue
            self._robot_body_ids.add(body_id)
            children = np.nonzero(self.model.body_parentid == body_id)[0]
            pending.extend(int(child) for child in children)
        self._robot_body_ids_array = np.asarray(
            sorted(self._robot_body_ids), dtype=np.int64
        )
        self._robot_mass_kg = float(np.sum(
            self.model.body_mass[self._robot_body_ids_array]
        ))
        self.terrain_config = terrain
        if terrain is not None:
            apply_terrain_friction(
                self.model,
                terrain,
                floor_geom_id=self._floor_geom_id,
                wheel_geom_ids=self._wheel_collision_geom_ids,
            )

        self._verify_actuator_targets()
        self._apply_training_actuators()
        self.reset()

    @property
    def physics_dt(self) -> float:
        """返回模型物理步长，单位 s。"""
        return float(self.model.opt.timestep)

    @property
    def total_mass_kg(self) -> float:
        """返回所有 MuJoCo body 的质量之和，单位 kg。"""
        return float(self.model.body_mass.sum())

    @property
    def actuator_ids(self) -> dict[str, int]:
        """返回当前 profile 的活动执行器名到 MuJoCo id 的副本。"""
        return dict(self._actuator_ids)

    def _verify_actuator_targets(self) -> None:
        """Make sure each named actuator drives the joint with the same name."""

        for name, actuator_id in self._actuator_ids.items():
            joint_id = self._joint_ids[name]
            if self.model.actuator_trntype[actuator_id] != mujoco.mjtTrn.mjTRN_JOINT:
                raise ValueError(f"actuator '{name}' is not a joint transmission")
            if int(self.model.actuator_trnid[actuator_id, 0]) != joint_id:
                raise ValueError(f"actuator '{name}' targets a different joint")

    def _apply_training_actuators(self) -> None:
        """Apply the actuator contract used by upstream training and sim2sim.

        This modifies the compiled model only.  The source XML on disk stays
        byte-identical, which lets the assets keep their provenance checks.
        """

        for name in self.leg_joint_names:
            actuator_id = self._actuator_ids[name]
            self.model.actuator_dyntype[actuator_id] = mujoco.mjtDyn.mjDYN_NONE
            self.model.actuator_gaintype[actuator_id] = mujoco.mjtGain.mjGAIN_FIXED
            self.model.actuator_biastype[actuator_id] = mujoco.mjtBias.mjBIAS_AFFINE
            self.model.actuator_gainprm[actuator_id, :] = 0.0
            self.model.actuator_biasprm[actuator_id, :] = 0.0
            self.model.actuator_gainprm[actuator_id, 0] = LEG_POSITION_KP
            self.model.actuator_biasprm[actuator_id, 1] = -LEG_POSITION_KP
            self.model.actuator_biasprm[actuator_id, 2] = -LEG_POSITION_KD
            self.model.actuator_ctrllimited[actuator_id] = 0
            self.model.actuator_forcelimited[actuator_id] = 1
            self.model.actuator_forcerange[actuator_id, :] = [
                -EFFORT_LIMIT_NM,
                EFFORT_LIMIT_NM,
            ]

        for name in WHEEL_JOINT_NAMES:
            actuator_id = self._actuator_ids[name]
            self.model.actuator_dyntype[actuator_id] = mujoco.mjtDyn.mjDYN_NONE
            self.model.actuator_gaintype[actuator_id] = mujoco.mjtGain.mjGAIN_FIXED
            self.model.actuator_biastype[actuator_id] = mujoco.mjtBias.mjBIAS_AFFINE
            self.model.actuator_gainprm[actuator_id, :] = 0.0
            self.model.actuator_biasprm[actuator_id, :] = 0.0
            self.model.actuator_gainprm[actuator_id, 0] = 1.0
            self.model.actuator_biasprm[actuator_id, 2] = -WHEEL_VELOCITY_KD
            self.model.actuator_ctrllimited[actuator_id] = 0
            self.model.actuator_forcelimited[actuator_id] = 1
            self.model.actuator_forcerange[actuator_id, :] = [
                -EFFORT_LIMIT_NM,
                EFFORT_LIMIT_NM,
            ]

    def reset(self) -> None:
        """重置到 0.42 m 高的默认训练站姿；12-DOF 固定髋外展保持固定连接。"""

        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self._base_qpos_adr:self._base_qpos_adr + 3] = (
            DEFAULT_BASE_POSITION_M
        )
        self.data.qpos[self._base_qpos_adr + 3:self._base_qpos_adr + 7] = (
            1.0, 0.0, 0.0, 0.0
        )
        active_leg_qpos = self._leg_qpos_adr >= 0
        self.data.qpos[self._leg_qpos_adr[active_leg_qpos]] = np.asarray(
            DEFAULT_LEG_POSITION_RAD
        )[active_leg_qpos]
        self.data.qpos[self._wheel_qpos_adr] = 0.0
        self.data.qvel[:] = 0.0
        self.set_action(DEFAULT_LEG_POSITION_RAD, DEFAULT_WHEEL_VELOCITY_RAD_S)
        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        """按模型物理步长推进一次 MuJoCo 状态。"""
        mujoco.mj_step(self.model, self.data)

    def set_action(
        self,
        leg_positions_rad: Iterable[float],
        wheel_velocities_rad_s: Iterable[float],
    ) -> None:
        """按稳定训练动作布局写位置/速度目标。

        参数：
            leg_positions_rad: 兼容旧接口的 12 个腿位置目标；12-DOF 会忽略四个固定髋外展位。
            wheel_velocities_rad_s: FL、FR、RL、RR 四个轮的速度目标，单位 rad/s。
        """

        leg_positions = np.asarray(leg_positions_rad, dtype=np.float64)
        wheel_velocities = np.asarray(wheel_velocities_rad_s, dtype=np.float64)
        if leg_positions.shape != (12,):
            raise ValueError(
                f"leg_positions_rad must have shape (12,), got {leg_positions.shape}"
            )
        if wheel_velocities.shape != (4,):
            raise ValueError(
                "wheel_velocities_rad_s must have shape (4,), got "
                f"{wheel_velocities.shape}"
            )
        if not np.isfinite(leg_positions).all():
            raise ValueError("leg positions must all be finite")
        if not np.isfinite(wheel_velocities).all():
            raise ValueError("wheel velocities must all be finite")

        for reference_index, value in enumerate(leg_positions):
            actuator_id = int(self._leg_actuator_id_by_ref[reference_index])
            if actuator_id >= 0:
                self.data.ctrl[actuator_id] = value
        for actuator_id, value in zip(self._wheel_actuator_ids, wheel_velocities):
            self.data.ctrl[int(actuator_id)] = value

    def observe(self) -> WheelLegObservation:
        """读取当前状态但不推进物理；返回稳定的旧 16 布局以兼容现有控制器。"""

        # mj_step 积分后 data.contact 仍可能对应积分前的接触点；先做一次不推进时间/
        # 不积分的 mj_forward，让 xpos/接触/actuator_force 与当前 qpos/qvel 完全对齐。
        mujoco.mj_forward(self.model, self.data)
        base_quaternion = self.data.qpos[
            self._base_qpos_adr + 3:self._base_qpos_adr + 7
        ].copy()
        # Derive R from qpos rather than xmat: MuJoCo can leave xmat one step
        # behind after integrating the free joint.
        qw, qx, qy, qz = base_quaternion
        rotation = np.array(
            [
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),
                 2.0 * (qx * qz + qy * qw)],
                [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz),
                 2.0 * (qy * qz - qx * qw)],
                [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw),
                 1.0 - 2.0 * (qx * qx + qy * qy)],
            ]
        )
        roll = float(np.arctan2(rotation[2, 1], rotation[2, 2]))
        pitch = float(
            np.arcsin(float(np.clip(-rotation[2, 0], -1.0, 1.0)))
        )
        yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
        leg_positions = np.zeros(len(LEG_JOINT_NAMES), dtype=np.float64)
        leg_velocities = np.zeros(len(LEG_JOINT_NAMES), dtype=np.float64)
        active_leg_qpos = self._leg_qpos_adr >= 0
        active_leg_dof = self._leg_dof_adr >= 0
        leg_positions[active_leg_qpos] = self.data.qpos[
            self._leg_qpos_adr[active_leg_qpos]
        ]
        leg_velocities[active_leg_dof] = self.data.qvel[
            self._leg_dof_adr[active_leg_dof]
        ]

        joint_torques = np.zeros(len(ACTUATOR_NAMES), dtype=np.float64)
        saturated_mask = 0
        for active_order, reference_index in enumerate(self.reference_actuator_indices):
            actuator_id = self._actuator_ids[self.actuator_names[active_order]]
            torque = float(self.data.actuator_force[actuator_id])
            joint_torques[reference_index] = torque
            # 饱和阈值取编译后模型里该执行器实际的 forcerange，而不是全局 17 N·m。
            # 这样缩减某类电机的力矩上限后，饱和位图仍能反映真实硬件能力。
            lower = float(self.model.actuator_forcerange[actuator_id, 0])
            upper = float(self.model.actuator_forcerange[actuator_id, 1])
            tolerance = 1e-7 * max(1.0, abs(lower), abs(upper))
            if (
                bool(self.model.actuator_forcelimited[actuator_id])
                and upper > lower
                and (torque <= lower + tolerance or torque >= upper - tolerance)
            ):
                saturated_mask |= 1 << reference_index

        wheel_contact_mask = 0
        wheel_normal_forces = np.zeros(4, dtype=np.float64)
        wheel_vertical_support_forces = np.zeros(4, dtype=np.float64)
        wheel_contact_counts = np.zeros(4, dtype=np.int64)
        contact_position_sum = np.zeros((4, 3), dtype=np.float64)
        contact_weighted_position_sum = np.zeros((4, 3), dtype=np.float64)
        upward_contact_counts = np.zeros(4, dtype=np.int64)
        upward_position_sum = np.zeros((4, 3), dtype=np.float64)
        upward_weighted_position_sum = np.zeros((4, 3), dtype=np.float64)
        upward_vertical_weight_sum = np.zeros(4, dtype=np.float64)
        for contact_index in range(int(self.data.ncon)):
            contact = self.data.contact[contact_index]
            geom1 = int(contact.geom1)
            geom2 = int(contact.geom2)
            body1 = int(self.model.geom_bodyid[geom1])
            body2 = int(self.model.geom_bodyid[geom2])
            bit1 = self._wheel_contact_bit_by_body.get(body1, 0)
            bit2 = self._wheel_contact_bit_by_body.get(body2, 0)
            if bit1 and body2 not in self._robot_body_ids:
                wheel_contact_mask |= bit1
            if bit2 and body1 not in self._robot_body_ids:
                wheel_contact_mask |= bit2
            # D12.1仅累计轮碰撞圆柱与机器人外部环境(地面/平台/台阶等)的接触；
            # 排除机器人自碰及非轮部件碰地。同一轮多个接触点的法向力与位置都累加。
            wheel_index = self._wheel_collision_geom_to_index.get(geom1)
            if wheel_index is None:
                wheel_index = self._wheel_collision_geom_to_index.get(geom2)
            other_geom = geom2 if wheel_index is not None and (
                wheel_index == self._wheel_collision_geom_to_index.get(geom1)
            ) else geom1
            other_body_id = int(self.model.geom_bodyid[other_geom])
            if (wheel_index is not None and
                    other_body_id not in self._robot_body_ids):
                contact_force = np.zeros(6, dtype=np.float64)
                mujoco.mj_contactForce(
                    self.model, self.data, contact_index, contact_force
                )
                normal_force = abs(float(contact_force[0]))
                contact_frame = np.asarray(
                    contact.frame, dtype=np.float64
                ).reshape((3, 3))
                # mj_contactForce的6D力在接触系；frame各行是接触系轴在世界系
                # 的方向。MuJoCo力作用于geom2；若轮是geom1须取反得到轮受力。
                wheel_is_geom2 = (
                    self._wheel_collision_geom_to_index.get(geom2) == wheel_index
                )
                force_on_robot_world = contact_frame.T @ contact_force[:3]
                normal_on_robot_world = contact_frame[0].copy()
                if not wheel_is_geom2:
                    force_on_robot_world = -force_on_robot_world
                    normal_on_robot_world = -normal_on_robot_world
                vertical_component = float(force_on_robot_world[2])
                position = np.asarray(contact.pos, dtype=np.float64)
                wheel_normal_forces[wheel_index] += normal_force
                wheel_vertical_support_forces[wheel_index] += vertical_component
                wheel_contact_counts[wheel_index] += 1
                contact_position_sum[wheel_index] += position
                contact_weighted_position_sum[wheel_index] += (
                    normal_force * position
                )
                # 地面支撑候选必须同时具有指向机器人上方的法线和正竖直分力；
                # 水平墙面法线z≈0、天花板法线向下，均不会成为地表支撑点。
                if float(normal_on_robot_world[2]) > SUPPORT_NORMAL_MIN_UPWARD_Z:
                    upward_contact_counts[wheel_index] += 1
                    upward_position_sum[wheel_index] += position
                    upward_weight = max(0.0, vertical_component)
                    upward_vertical_weight_sum[wheel_index] += upward_weight
                    upward_weighted_position_sum[wheel_index] += (
                        upward_weight * position
                    )

        wheel_contact_center_world = np.zeros((4, 3), dtype=np.float64)
        for wheel_index in range(4):
            if wheel_contact_counts[wheel_index] <= 0:
                continue
            if wheel_normal_forces[wheel_index] > 0.0:
                wheel_contact_center_world[wheel_index] = (
                    contact_weighted_position_sum[wheel_index] /
                    wheel_normal_forces[wheel_index]
                )
            else:
                wheel_contact_center_world[wheel_index] = (
                    contact_position_sum[wheel_index] /
                    float(wheel_contact_counts[wheel_index])
                )
        total_normal_force = float(np.sum(wheel_normal_forces))
        wheel_support_contact_center_world = np.zeros((4, 3), dtype=np.float64)
        for wheel_index in range(4):
            if upward_contact_counts[wheel_index] <= 0:
                continue
            if upward_vertical_weight_sum[wheel_index] > 0.0:
                wheel_support_contact_center_world[wheel_index] = (
                    upward_weighted_position_sum[wheel_index] /
                    upward_vertical_weight_sum[wheel_index]
                )
            else:
                wheel_support_contact_center_world[wheel_index] = (
                    upward_position_sum[wheel_index] /
                    float(upward_contact_counts[wheel_index])
                )
        wheel_support_mask = compute_wheel_support_mask(
            upward_vertical_weight_sum,
            upward_contact_counts,
            SUPPORT_FORCE_THRESHOLD_N,
        )
        total_vertical_support_force = float(
            np.sum(wheel_vertical_support_forces)
        )
        wheel_ground_support_forces = upward_vertical_weight_sum.copy()
        total_ground_support_force = float(
            np.sum(wheel_ground_support_forces)
        )

        # D11路径A只对12-DOF固定髋外展模型成立：实际关节角→C++平面2-DOF FK
        # (含碰撞圆柱中心偏移)→当前机身位姿变换。16-DOF参考模型有活动髋外展，
        # 不能套用该FK；此时明确标记路径A不可用，避免返回错误的运动学预测。
        wheel_center_body = None
        wheel_center_world = None
        wheel_fk_available = self.profile == PROFILE_12DOF
        if wheel_fk_available:
            active_leg_angles = np.array(
                [
                    leg_positions[index]
                    for index in ACTIVE_16DOF_REFERENCE_INDICES[:8]
                ],
                dtype=np.float64,
            )
            # 一次批量8角度FK完成四腿，避免每帧4次ctypes调用的开销。
            if self._kinematics is None:
                self._kinematics = KinematicsAdapter()
            wheel_center_body = self._kinematics.forward(active_leg_angles)
            base_position = np.asarray(
                self.data.qpos[
                    self._base_qpos_adr:self._base_qpos_adr + 3
                ],
                dtype=np.float64,
            )
            wheel_center_world = base_position + (
                rotation @ wheel_center_body.T
            ).T
        # 路径B不依赖12-DOF FK，对16-DOF参考模型同样可用的MuJoCo几何真值。
        geom_ids = self._wheel_collision_geom_ids
        geom_center_world = np.asarray(
            self.data.geom_xpos[geom_ids], dtype=np.float64
        ).copy()
        geom_rotation = np.asarray(
            self.data.geom_xmat[geom_ids], dtype=np.float64
        ).reshape(4, 3, 3)
        # 圆柱局部z轴在世界系的方向；最低点=c_z-h*|a_z|-r*sqrt(1-a_z^2)。
        cylinder_axis_world = geom_rotation[:, :, 2]
        axis_z_abs = np.abs(cylinder_axis_world[:, 2])
        radius = np.asarray(self.model.geom_size[geom_ids, 0], dtype=np.float64)
        half_length = np.asarray(
            self.model.geom_size[geom_ids, 1], dtype=np.float64
        )
        vertical_extent = half_length * axis_z_abs + radius * np.sqrt(
            np.maximum(0.0, 1.0 - axis_z_abs * axis_z_abs)
        )
        ground_z = float(self.data.geom_xpos[self._floor_geom_id, 2])
        lowest_b = geom_center_world[:, 2] - vertical_extent
        geom_ground_gap = lowest_b - ground_z
        if wheel_center_world is not None:
            lowest_a = wheel_center_world[:, 2] - vertical_extent
            wheel_ground_gap = lowest_a - ground_z
            model_residual = np.linalg.norm(
                wheel_center_world - geom_center_world, axis=1
            )
        else:
            wheel_ground_gap = None
            model_residual = None
        wheel_contact_flags = np.array(
            [(int(wheel_contact_mask) >> index) & 1 for index in range(4)],
            dtype=np.int64,
        )
        # D12.2路径A：机器人所属刚体(排除floor/夹具/环境)的body_mass*xipos加权；
        # 路径B独立读取根节点base_link的subtree_com真值，两者数值交叉验证。
        robot_mass = float(self._robot_mass_kg)
        body_mass = np.asarray(
            self.model.body_mass[self._robot_body_ids_array], dtype=np.float64
        )
        body_com_world = (
            np.asarray(self.data.xipos[self._robot_body_ids_array], dtype=np.float64)
            * body_mass[:, None]
        ).sum(axis=0) / robot_mass
        subtree_com_world = np.asarray(
            self.data.subtree_com[self._base_body_id], dtype=np.float64
        ).copy()
        com_body = rotation.T @ (
            body_com_world - np.asarray(self.data.qpos[
                self._base_qpos_adr:self._base_qpos_adr + 3
            ], dtype=np.float64)
        )
        com_path_residual = float(np.linalg.norm(
            body_com_world - subtree_com_world
        ))

        return WheelLegObservation(
            time_s=float(self.data.time),
            base_position_m=self.data.qpos[
                self._base_qpos_adr:self._base_qpos_adr + 3
            ].copy(),
            base_quaternion_wxyz=base_quaternion,
            base_linear_velocity_mps=self.data.qvel[
                self._base_dof_adr:self._base_dof_adr + 3
            ].copy(),
            base_angular_velocity_rad_s=self.data.qvel[
                self._base_dof_adr + 3:self._base_dof_adr + 6
            ].copy(),
            leg_joint_positions_rad=leg_positions,
            leg_joint_velocities_rad_s=leg_velocities,
            wheel_positions_rad=self.data.qpos[self._wheel_qpos_adr].copy(),
            wheel_velocities_rad_s=self.data.qvel[self._wheel_dof_adr].copy(),
            roll_rad=roll,
            pitch_rad=pitch,
            yaw_rad=yaw,
            joint_torques_nm=joint_torques,
            wheel_contact_mask=int(wheel_contact_mask),
            motor_saturated_mask=int(saturated_mask),
            age_s=0.0,
            wheel_center_body_m=wheel_center_body,
            wheel_center_world_m=wheel_center_world,
            wheel_ground_gap_m=wheel_ground_gap,
            wheel_geom_center_world_m=geom_center_world,
            wheel_geom_ground_gap_m=geom_ground_gap,
            wheel_center_model_residual_m=model_residual,
            wheel_contact_flags=wheel_contact_flags,
            ground_z_m=ground_z,
            wheel_fk_available=wheel_fk_available,
            wheel_fk_profile="12dof" if wheel_fk_available else None,
            wheel_normal_force_n=wheel_normal_forces,
            wheel_contact_count=wheel_contact_counts,
            total_normal_force_n=total_normal_force,
            wheel_contact_center_world_m=wheel_contact_center_world,
            wheel_vertical_support_force_n=wheel_vertical_support_forces,
            total_vertical_support_force_n=total_vertical_support_force,
            wheel_ground_support_force_n=wheel_ground_support_forces,
            total_ground_support_force_n=total_ground_support_force,
            wheel_support_mask=int(wheel_support_mask),
            wheel_support_contact_center_world_m=(
                wheel_support_contact_center_world
            ),
            robot_mass_kg=robot_mass,
            com_world_m=body_com_world,
            com_subtree_world_m=subtree_com_world,
            com_body_m=com_body,
            com_projection_xy_m=np.array(
                [body_com_world[0], body_com_world[1]], dtype=np.float64
            ),
            com_path_residual_m=com_path_residual,
        )

    def policy_observation(
        self,
        command: Iterable[float] = (0.0, 0.0, 0.0),
        last_action: Iterable[float] | None = None,
    ) -> np.ndarray:
        """Build the current 53-D actor observation used by the upstream policy.

        Layout: base angular velocity (scaled), projected gravity, command,
        relative leg positions, leg velocities (scaled), wheel velocities
        (scaled), previous raw action.  Ordering follows the current training
        configuration, not MuJoCo's raw actuator array.

        参数：
            command: 3 维上层速度命令 (vx, vy, yaw_rate)，只用于旧策略观测拼接。
            last_action: 上一次 16 维原始策略动作；None 时使用全零。
        返回：
            53 维 float32 旧训练策略观测；不代表 12-DOF 新统一接口的输入。
        """

        state = self.observe()
        command_array = np.asarray(command, dtype=np.float32)
        if command_array.shape != (3,):
            raise ValueError(f"command must have shape (3,), got {command_array.shape}")
        if not np.isfinite(command_array).all():
            raise ValueError("command must be finite")

        if last_action is None:
            last_action_array = np.zeros(16, dtype=np.float32)
        else:
            last_action_array = np.asarray(last_action, dtype=np.float32)
            if last_action_array.shape != (16,):
                raise ValueError(
                    "last_action must have shape (16,), got "
                    f"{last_action_array.shape}"
                )
            if not np.isfinite(last_action_array).all():
                raise ValueError("last_action must be finite")

        qw, qx, qy, qz = state.base_quaternion_wxyz
        projected_gravity = np.array(
            [
                2.0 * (-qz * qx + qw * qy),
                -2.0 * (qz * qy + qw * qx),
                1.0 - 2.0 * (qw * qw + qz * qz),
            ],
            dtype=np.float32,
        )

        observation = np.concatenate(
            [
                (state.base_angular_velocity_rad_s * 0.25).astype(np.float32),
                projected_gravity,
                command_array,
                (
                    state.leg_joint_positions_rad - np.asarray(DEFAULT_LEG_POSITION_RAD)
                ).astype(np.float32),
                (state.leg_joint_velocities_rad_s * 0.05).astype(np.float32),
                (state.wheel_velocities_rad_s * 0.05).astype(np.float32),
                last_action_array,
            ]
        )
        if observation.shape != (POLICY_OBSERVATION_DIM,):
            raise AssertionError(f"unexpected observation shape {observation.shape}")
        return observation

    def describe(self) -> dict[str, object]:
        """Return the facts that are relevant to model/simulation consistency."""

        return {
            "scene_xml": str(self.scene_xml),
            "profile": self.profile,
            "dof": self.dof,
            "hip_abduction_actuated": self.profile == PROFILE_16DOF_REFERENCE,
            "total_mass_kg": self.total_mass_kg,
            "nq": int(self.model.nq),
            "nv": int(self.model.nv),
            "nu": int(self.model.nu),
            "timestep_s": self.physics_dt,
            "control_hz": POLICY_CONTROL_HZ,
            "leg_joint_names": list(self.leg_joint_names),
            "leg_observation_layout": list(LEG_JOINT_NAMES),
            "wheel_joint_names": list(WHEEL_JOINT_NAMES),
            "effort_limit_nm": EFFORT_LIMIT_NM,
            "leg_position_kp": LEG_POSITION_KP,
            "leg_position_kd": LEG_POSITION_KD,
            "wheel_velocity_kd": WHEEL_VELOCITY_KD,
            "leg_action_scale_rad": LEG_ACTION_SCALE_RAD,
            "wheel_action_scale_rad_s": WHEEL_ACTION_SCALE_RAD_S,
            "leg_action_cutoff_hz": LEG_ACTION_CUTOFF_HZ,
            "wheel_action_cutoff_hz": WHEEL_ACTION_CUTOFF_HZ,
        }
