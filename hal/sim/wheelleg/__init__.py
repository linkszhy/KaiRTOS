"""RC_WheelLeg MuJoCo simulation package.

Importing this package does not require MuJoCo.  Load
``hal.sim.wheelleg.model.WheelLegModel`` or run
``python3 -m hal.sim.wheelleg`` when the simulation dependencies are present.
"""

from .constants import (
    ACTUATOR_NAMES,
    CONTROL_PERIOD_S,
    DEFAULT_BASE_POSITION_M,
    DEFAULT_LEG_POSITION_RAD,
    LEG_JOINT_NAMES,
    MANIFEST_JSON,
    MJCF_DIR,
    POLICY_OBSERVATION_DIM,
    SCENE_XML,
    WHEEL_JOINT_NAMES,
)

__all__ = [
    "ACTUATOR_NAMES",
    "CONTROL_PERIOD_S",
    "DEFAULT_BASE_POSITION_M",
    "DEFAULT_LEG_POSITION_RAD",
    "LEG_JOINT_NAMES",
    "MANIFEST_JSON",
    "MJCF_DIR",
    "POLICY_OBSERVATION_DIM",
    "SCENE_XML",
    "WHEEL_JOINT_NAMES",
]
