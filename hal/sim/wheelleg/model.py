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
    ACTUATOR_NAMES,
    DEFAULT_BASE_POSITION_M,
    DEFAULT_LEG_POSITION_RAD,
    DEFAULT_WHEEL_VELOCITY_RAD_S,
    EFFORT_LIMIT_NM,
    LEG_ACTION_CUTOFF_HZ,
    LEG_ACTION_SCALE_RAD,
    LEG_JOINT_NAMES,
    LEG_POSITION_KD,
    LEG_POSITION_KP,
    POLICY_CONTROL_HZ,
    POLICY_OBSERVATION_DIM,
    SCENE_XML,
    WHEEL_ACTION_CUTOFF_HZ,
    WHEEL_ACTION_SCALE_RAD_S,
    WHEEL_JOINT_NAMES,
    WHEEL_VELOCITY_KD,
)


def _required_id(model: mujoco.MjModel, kind: mujoco.mjtObj, name: str) -> int:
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

    @property
    def tilt_rad(self) -> float:
        return float(np.hypot(self.roll_rad, self.pitch_rad))


class WheelLegModel:
    """Load, reset and step the upstream 16-DOF wheelleg MuJoCo model."""

    def __init__(self, scene_xml: Path | str = SCENE_XML) -> None:
        self.scene_xml = Path(scene_xml).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.scene_xml))
        self.data = mujoco.MjData(self.model)

        if self.model.nq != 23 or self.model.nv != 22 or self.model.nu != 16:
            raise ValueError(
                "unexpected wheelleg dimensions: "
                f"nq={self.model.nq}, nv={self.model.nv}, nu={self.model.nu}; "
                "expected nq=23, nv=22, nu=16"
            )
        self._base_body_id = _required_id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        self._joint_ids = {
            name: _required_id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in ACTUATOR_NAMES
        }
        self._actuator_ids = {
            name: _required_id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in ACTUATOR_NAMES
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

        self._leg_qpos_adr = np.array(
            [self.model.jnt_qposadr[self._joint_ids[name]] for name in LEG_JOINT_NAMES],
            dtype=np.int64,
        )
        self._leg_dof_adr = np.array(
            [self.model.jnt_dofadr[self._joint_ids[name]] for name in LEG_JOINT_NAMES],
            dtype=np.int64,
        )
        self._wheel_qpos_adr = np.array(
            [self.model.jnt_qposadr[self._joint_ids[name]] for name in WHEEL_JOINT_NAMES],
            dtype=np.int64,
        )
        self._wheel_dof_adr = np.array(
            [self.model.jnt_dofadr[self._joint_ids[name]] for name in WHEEL_JOINT_NAMES],
            dtype=np.int64,
        )

        self._verify_actuator_targets()
        self._apply_training_actuators()
        self.reset()

    @property
    def physics_dt(self) -> float:
        return float(self.model.opt.timestep)

    @property
    def total_mass_kg(self) -> float:
        return float(self.model.body_mass.sum())

    @property
    def actuator_ids(self) -> dict[str, int]:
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

        for name in LEG_JOINT_NAMES:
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
        """Reset to the current Rough training pose at 0.42 m base height."""

        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self._base_qpos_adr:self._base_qpos_adr + 3] = (
            DEFAULT_BASE_POSITION_M
        )
        self.data.qpos[self._base_qpos_adr + 3:self._base_qpos_adr + 7] = (
            1.0, 0.0, 0.0, 0.0
        )
        self.data.qpos[self._leg_qpos_adr] = DEFAULT_LEG_POSITION_RAD
        self.data.qpos[self._wheel_qpos_adr] = 0.0
        self.data.qvel[:] = 0.0
        self.set_action(DEFAULT_LEG_POSITION_RAD, DEFAULT_WHEEL_VELOCITY_RAD_S)
        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        mujoco.mj_step(self.model, self.data)

    def set_action(
        self,
        leg_positions_rad: Iterable[float],
        wheel_velocities_rad_s: Iterable[float],
    ) -> None:
        """Write position/velocity targets in the training action order."""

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

        for name, value in zip(LEG_JOINT_NAMES, leg_positions):
            self.data.ctrl[self._actuator_ids[name]] = value
        for name, value in zip(WHEEL_JOINT_NAMES, wheel_velocities):
            self.data.ctrl[self._actuator_ids[name]] = value

    def observe(self) -> WheelLegObservation:
        """Read the current state without advancing physics."""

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
            leg_joint_positions_rad=self.data.qpos[self._leg_qpos_adr].copy(),
            leg_joint_velocities_rad_s=self.data.qvel[self._leg_dof_adr].copy(),
            wheel_positions_rad=self.data.qpos[self._wheel_qpos_adr].copy(),
            wheel_velocities_rad_s=self.data.qvel[self._wheel_dof_adr].copy(),
            roll_rad=roll,
            pitch_rad=pitch,
            yaw_rad=yaw,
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
            "total_mass_kg": self.total_mass_kg,
            "nq": int(self.model.nq),
            "nv": int(self.model.nv),
            "nu": int(self.model.nu),
            "timestep_s": self.physics_dt,
            "control_hz": POLICY_CONTROL_HZ,
            "leg_joint_names": list(LEG_JOINT_NAMES),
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
