"""Names and legacy control constants for RC_WheelLeg; 12-DOF mapping lives here too.

The model files under ``mjcf/`` are kept byte-identical to the upstream
``RC_WheelLeg-main/05_software/train/rc_mjlab/mjcf`` tree.  The values below
describe the *control contract* used by the upstream training and sim2sim
code; they are not used to rewrite the MJCF geometry, inertia or limits.
"""

from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent
MJCF_DIR = PACKAGE_DIR / "mjcf"
SCENE_XML = MJCF_DIR / "scene.xml"
ROBOT_XML = MJCF_DIR / "wheelleg.xml"
MESH_DIR = MJCF_DIR / "meshes"
MANIFEST_JSON = MJCF_DIR / "MANIFEST.json"
# 12-DOF 是从同一上游 MJCF 生成的减配派生模型；原始 mjcf/ 文件保持逐字节不变。
MJCF_12DOF_DIR = PACKAGE_DIR / "mjcf_12dof"
WHEELLEG_12DOF_XML = MJCF_12DOF_DIR / "wheelleg_12dof.xml"
SCENE_12DOF_XML = MJCF_12DOF_DIR / "scene.xml"
PROFILE_12DOF = "12dof"
PROFILE_16DOF_REFERENCE = "16dof_reference"

LEG_NAMES = ("fl", "fr", "rl", "rr")
LEG_JOINT_NAMES = (
    "fl_hip_abduction_joint", "fl_hip_pitch_joint", "fl_knee_joint",
    "fr_hip_abduction_joint", "fr_hip_pitch_joint", "fr_knee_joint",
    "rl_hip_abduction_joint", "rl_hip_pitch_joint", "rl_knee_joint",
    "rr_hip_abduction_joint", "rr_hip_pitch_joint", "rr_knee_joint",
)
WHEEL_JOINT_NAMES = (
    "fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint",
)
ACTUATOR_NAMES = LEG_JOINT_NAMES + WHEEL_JOINT_NAMES

# 12-DOF 方案固定四条腿髋外展：每条腿保留髋俯仰、膝关节，再加一个驱动轮。
LEG_JOINT_NAMES_12DOF = tuple(
    LEG_JOINT_NAMES[index] for index in (1, 2, 4, 5, 7, 8, 10, 11)
)
ACTUATOR_NAMES_12DOF = LEG_JOINT_NAMES_12DOF + WHEEL_JOINT_NAMES
# 12-DOF 主动关节在旧 16-DOF 观测布局中的索引；最后四个是轮。
ACTIVE_16DOF_REFERENCE_INDICES = (1, 2, 4, 5, 7, 8, 10, 11, 12, 13, 14, 15)

# Legacy 16-DOF reference pose from upstream robot_cfg.py INIT_STATE.
# Order: [FL abduction, FL hip pitch, FL knee, FR..., RL..., RR...].
# The default 12-DOF model fixes abduction at 0 and reuses the same reference layout.
DEFAULT_LEG_POSITION_RAD = (0.0, 0.550, -1.125) * 4
DEFAULT_WHEEL_VELOCITY_RAD_S = (0.0, 0.0, 0.0, 0.0)
DEFAULT_BASE_POSITION_M = (0.0, 0.0, 0.42)

# Runtime actuator profile rebuilt from upstream robot_cfg.py.
LEG_POSITION_KP = 50.0
LEG_POSITION_KD = 1.5
WHEEL_VELOCITY_KD = 1.0
EFFORT_LIMIT_NM = 17.0

# Policy action scaling from env_cfgs.py.  The wheel entries are repeated for
# the four wheels; leg entries follow the same grouping as the action vector.
LEG_ACTION_SCALE_RAD = (0.125, 0.25, 0.25) * 4
WHEEL_ACTION_SCALE_RAD_S = (5.0, 5.0, 5.0, 5.0)
LEG_ACTION_CUTOFF_HZ = 5.0
WHEEL_ACTION_CUTOFF_HZ = 15.0
POLICY_CONTROL_HZ = 50.0

# Actor observation layout (53 dimensions) from env_cfgs.py.
POLICY_OBSERVATION_TERMS = (
    ("base_ang_vel", 3),
    ("projected_gravity", 3),
    ("command", 3),
    ("joint_pos_rel", 12),
    ("joint_vel", 12),
    ("wheel_vel", 4),
    ("last_action", 16),
)
POLICY_OBSERVATION_DIM = sum(dim for _, dim in POLICY_OBSERVATION_TERMS)

# Geometry constants from the upstream MJCF / mujoco_sim config.  The track
# is used only to convert a differential-drive command to wheel velocities.
WHEEL_RADIUS_M = 0.10
WHEEL_TRACK_M = 0.32
MAX_WHEEL_VELOCITY_RAD_S = 13.0

CONTROL_PERIOD_S = 0.02
MAX_OBSERVATION_AGE_S = 0.10
FALL_TILT_DEG = 30.0
FALL_HEIGHT_M = 0.20
