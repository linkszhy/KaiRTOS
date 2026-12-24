#ifndef KAIRTOS_WHEEL_LEG_KINEMATICS_H
#define KAIRTOS_WHEEL_LEG_KINEMATICS_H

#include <stdint.h>

/*
 * 12-DOF 轮腿正运动学的稳定 C ABI，供 Python/MuJoCo 交叉验证与后续固件使用。
 * 正运动学纯 C++17 核心不依赖 MuJoCo、Python 或动态内存。
 * 返回值 0 表示成功，非零表示输入/拓扑/几何非法，失败时输出保持不变。
 */

#if defined(_WIN32) && defined(WHEEL_LEG_KINEMATICS_BUILD_DLL)
#define WHEEL_LEG_KINEMATICS_API __declspec(dllexport)
#else
#define WHEEL_LEG_KINEMATICS_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_LEG_KINEMATICS_MAX_JOINTS 16
#define WHEEL_LEG_KINEMATICS_LEG_COUNT 4
#define WHEEL_LEG_KINEMATICS_IK_ABI_VERSION 2U

typedef struct WheelLegKinematicsVec3 {
    double x; /**< x 分量，单位 m。 */
    double y; /**< y 分量，单位 m。 */
    double z; /**< z 分量，单位 m。 */
} WheelLegKinematicsVec3;

typedef struct WheelLegKinematicsQuaternion {
    double w; /**< 四元数实部。 */
    double x; /**< 四元数 x 分量。 */
    double y; /**< 四元数 y 分量。 */
    double z; /**< 四元数 z 分量。 */
} WheelLegKinematicsQuaternion;

typedef struct WheelLegKinematicsLegGeometry {
    WheelLegKinematicsVec3 base_to_abduction;  /**< base_link 到固定髋外展 link 的偏移，单位 m。 */
    WheelLegKinematicsVec3 abduction_to_hip;   /**< 外展 link 到髋俯仰原点的偏移，单位 m。 */
    WheelLegKinematicsVec3 hip_to_knee;        /**< 髋俯仰原点到膝轴的固定偏移，单位 m。 */
    WheelLegKinematicsVec3 knee_to_wheel;      /**< 膝轴到轮轴的固定偏移，单位 m。 */
    WheelLegKinematicsVec3 wheel_to_center;    /**< 轮轴到轮碰撞圆柱几何中心的偏移，单位 m。 */
    WheelLegKinematicsQuaternion hip_rotation;  /**< 髋俯仰 link 固定安装旋转（wxyz）。 */
    WheelLegKinematicsQuaternion knee_rotation; /**< 膝关节 link 固定安装旋转（wxyz）。 */
} WheelLegKinematicsLegGeometry;

/* C ABI 只传递运动学需要的拓扑、四腿几何与时效阈值，不携带控制/惯量等无关字段。 */
typedef struct WheelLegKinematicsConfig {
    uint32_t joint_count;             /**< 主动关节数；当前只接受 12。 */
    uint32_t hip_abduction_actuated;  /**< 是否有主动髋外展；仅允许0/1，12-DOF必须为0。 */
    double observation_timeout_s;     /**< 允许的最大状态年龄，单位 s；必须有限且大于 0。 */
    WheelLegKinematicsLegGeometry legs[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< FL、FR、RL、RR 几何。 */
} WheelLegKinematicsConfig;

typedef struct WheelLegKinematicsState {
    uint32_t joint_count;             /**< 主动关节数；必须为 12。 */
    uint32_t valid;                   /**< 状态有效标志；仅允许0无效或1有效。 */
    double age_s;                     /**< 当前控制时刻减采样时刻的年龄，单位 s；须在 [0, observation_timeout_s]。 */
    double joint_positions_rad[WHEEL_LEG_KINEMATICS_MAX_JOINTS]; /**< 主动关节角，前 8 项为四腿髋/膝。 */
} WheelLegKinematicsState;

typedef struct WheelLegKinematicsWheelPosition {
    double x; /**< 相对 base_link 的机体系 x 坐标，单位 m。 */
    double y; /**< 相对 base_link 的机体系 y 坐标，单位 m。 */
    double z; /**< 相对 base_link 的机体系 z 坐标，单位 m。 */
} WheelLegKinematicsWheelPosition;

typedef struct WheelLegKinematicsResult {
    WheelLegKinematicsWheelPosition wheel_positions[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< FL、FR、RL、RR 轮心坐标。 */
} WheelLegKinematicsResult;

typedef struct WheelLegKinematicsLegJacobian {
    double data[3][2]; /**< data[坐标轴 x/y/z][关节列 髋/膝]，单位 m/rad。 */
} WheelLegKinematicsLegJacobian;

typedef struct WheelLegKinematicsWheelVelocity {
    double x; /**< 相对 base_link 的机体系 x 向速度，单位 m/s。 */
    double y; /**< 相对 base_link 的机体系 y 向速度，单位 m/s。 */
    double z; /**< 相对 base_link 的机体系 z 向速度，单位 m/s。 */
} WheelLegKinematicsWheelVelocity;

/* 新增类型而不是修改既有 WheelLegKinematicsState，保持 v2 现有结构体布局兼容。 */
typedef struct WheelLegKinematicsDifferentialState {
    uint32_t joint_count;             /**< 主动关节数；必须为 12。 */
    uint32_t valid;                   /**< 状态有效标志；仅允许0无效或1有效。 */
    double age_s;                     /**< 状态年龄，单位 s；须位于 [0, observation_timeout_s]。 */
    double joint_positions_rad[WHEEL_LEG_KINEMATICS_MAX_JOINTS]; /**< 主动关节角，前 8 项为四腿髋/膝。 */
    double joint_velocities_rad_s[WHEEL_LEG_KINEMATICS_MAX_JOINTS]; /**< 主动关节角速度，前 8 项为四腿髋/膝。 */
} WheelLegKinematicsDifferentialState;

typedef struct WheelLegKinematicsDifferentialResult {
    WheelLegKinematicsLegJacobian jacobians[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< FL、FR、RL、RR 的 3×2 几何雅可比。 */
    WheelLegKinematicsWheelVelocity wheel_velocities[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< 四轮心相对 base_link 的速度。 */
} WheelLegKinematicsDifferentialResult;

/* IK 状态码与 C++ kairtos::wheelleg::IKStatus 的数值一致。 */
#define WHEEL_LEG_IK_OK 0
#define WHEEL_LEG_IK_INVALID_ARGUMENT 1
#define WHEEL_LEG_IK_INVALID_CONFIG 2
#define WHEEL_LEG_IK_INVALID_STATE 3
#define WHEEL_LEG_IK_STALE_STATE 4
#define WHEEL_LEG_IK_TARGET_TOO_FAR 5
#define WHEEL_LEG_IK_UNREACHABLE 6
#define WHEEL_LEG_IK_JOINT_LIMIT 7
#define WHEEL_LEG_IK_NOT_CONVERGED 8
#define WHEEL_LEG_IK_NUMERIC_ERROR 9
#define WHEEL_LEG_IK_DISCONTINUOUS_SOLUTION 10

/* 自由轴掩码：置位表示对应坐标不参与残差，允许随机构自然变化。 */
#define WHEEL_LEG_IK_FREE_X 1U
#define WHEEL_LEG_IK_FREE_Y 2U
#define WHEEL_LEG_IK_FREE_Z 4U

/* 单腿 IK 目标轮心位置（相对 base_link，单位 m）与自由轴掩码。 */
typedef struct WheelLegKinematicsLegIKTarget {
    WheelLegKinematicsWheelPosition position_m; /**< 目标轮心位置，单位 m。 */
    uint8_t free_axes_mask; /**< bit0/1/2 置位分别忽略 x/y/z；三轴全自由非法。 */
} WheelLegKinematicsLegIKTarget;

/* IK 求解配置；先用 wheelleg_kinematics_default_ik_config() 获取默认值。 */
typedef struct WheelLegKinematicsIKSolverConfig {
    uint32_t max_iterations; /**< 每个种子最大 DLS 迭代次数，1..10000。 */
    double position_tolerance_m; /**< 约束轴位置误差容差，单位 m，默认 1e-6。 */
    double damping; /**< DLS 阻尼，必须 >0，默认 1e-4。 */
    double max_step_rad; /**< 每步每关节最大变化，单位 rad，默认 0.3。 */
} WheelLegKinematicsIKSolverConfig;

/*
 * 追加的连续性配置类型：不改变既有 IKSolverConfig 布局，旧 v2 调用方不受影响。
 * max_solution_delta_rad 约束最终解相对参考角的每关节最大变化；
 * branch_switch_allowed=0（默认）禁止跨分支大跳，非 0 允许独立全局求解。
 */
typedef struct WheelLegKinematicsIKContinuityConfig {
    uint32_t max_iterations; /**< 每个种子最大 DLS 迭代次数，1..10000。 */
    double position_tolerance_m; /**< 约束轴位置误差容差，单位 m，默认 1e-6。 */
    double damping; /**< DLS 阻尼，必须 >0，默认 1e-4。 */
    double max_step_rad; /**< 每步每关节最大变化，单位 rad，默认 0.3。 */
    double max_solution_delta_rad; /**< 最终解相对参考角的每关节最大变化，默认 0.05 rad。 */
    uint32_t branch_switch_allowed; /**< 仅允许0严格连续（默认）或1允许分支切换。 */
} WheelLegKinematicsIKContinuityConfig;

/* 单腿 IK 结果；只在返回 WHEEL_LEG_IK_OK 时被写入。 */
typedef struct WheelLegKinematicsLegIKResult {
    double hip_angle_rad; /**< 髋俯仰角，单位 rad。 */
    double knee_angle_rad; /**< 膝关节角，单位 rad。 */
    WheelLegKinematicsWheelPosition achieved_position_m; /**< FK 回代实际位置，单位 m。 */
    double position_error_m; /**< 受约束轴范数误差，单位 m。 */
    uint32_t iterations; /**< 所选分支 DLS 迭代次数。 */
    int32_t status; /**< 成功时为 WHEEL_LEG_IK_OK。 */
} WheelLegKinematicsLegIKResult;

/* 整机四腿 IK 结果，顺序 FL、FR、RL、RR；只有全部成功才一次性写入。 */
typedef struct WheelLegKinematicsInverseResult {
    WheelLegKinematicsLegIKResult legs[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< 四腿结果。 */
} WheelLegKinematicsInverseResult;

/* 返回正运动学 C ABI 版本；当前为 2（v2 起整机入口校验状态年龄与配置超时）。 */
WHEEL_LEG_KINEMATICS_API uint32_t wheelleg_kinematics_abi_version(void);

/*
 * 返回 IK 扩展 ABI 版本；带连续性约束的当前版本为 2。
 * 旧版 IK 动态库没有本函数，新 Python 适配器以此识别旧库并要求重建。
 */
WHEEL_LEG_KINEMATICS_API uint32_t wheelleg_kinematics_ik_abi_version(void);

/*
 * 填充分配给 12-DOF 机器人的四腿真实安装几何与 observation_timeout_s（来自 robot_config.hpp）。
 * 返回 0 成功；config 为空返回非零。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_default_config(
    WheelLegKinematicsConfig* config
);

/*
 * 计算单腿轮心相对 base_link 的坐标。
 * 输入几何或角度非有限、四元数无效时返回非零且不写 position。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_forward_leg(
    const WheelLegKinematicsLegGeometry* geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    WheelLegKinematicsWheelPosition* position
);

/*
 * 计算整机四轮心相对 base_link 的坐标。
 * 只接受 joint_count=12、髋外展固定、valid 非零、age_s/超时合法且未超时的状态；
 * 16-DOF、过期状态或任何非法输入返回非零且不写 result。单腿 forward_leg 不做时效检查。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_forward(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    WheelLegKinematicsResult* result
);

/*
 * 计算单腿 3×2 几何雅可比；几何/角度非法时返回非零且不写 jacobian。
 * 输出行顺序 x/y/z、列顺序 [髋, 膝]，单位 m/rad；y 向安装偏角保留。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_leg_jacobian(
    const WheelLegKinematicsLegGeometry* geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    WheelLegKinematicsLegJacobian* jacobian
);

/*
 * 计算轮心相对 base_link 的速度 v = J·qdot；非法输入返回非零且不写 velocity。
 * 允许降秩雅可比；不使用机身速度，也不包含驱动轮绕自身轴的自转。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_wheel_velocity(
    const WheelLegKinematicsLegJacobian* jacobian,
    double hip_velocity_rad_s,
    double knee_velocity_rad_s,
    WheelLegKinematicsWheelVelocity* velocity
);

/*
 * 12-DOF 整机微分运动学 C ABI 扩展入口；只接受 12-DOF 有效未超时状态。
 * 输出四腿几何雅可比与四轮心相对 base_link 速度；失败返回非零且不写 result。
 * 这是 v2 接口的向后兼容新增；既有函数和结构体布局保持不变。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_differential(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsDifferentialState* state,
    WheelLegKinematicsDifferentialResult* result
);

/*
 * 输出默认 IK 求解配置；config 为空返回非零。
 * 默认值：max_iterations=64、position_tolerance_m=1e-6、damping=1e-4、max_step_rad=0.3。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_default_ik_config(
    WheelLegKinematicsIKSolverConfig* config
);

/*
 * 输出带最终输出连续性约束的扩展 IK 配置。
 * 默认：上述四项 + max_solution_delta_rad=0.05、branch_switch_allowed=0。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_default_ik_continuity_config(
    WheelLegKinematicsIKContinuityConfig* config
);

/*
 * 单腿逆运动学 C ABI；leg_index=0..3 对应 FL、FR、RL、RR。
 * 使用配置中的真实几何与默认 RobotConfig 的关节限位；参考角用于多解连续性选择。
 * 旧 v2 兼容入口：保持此前允许分支切换的行为，不使用新增连续性门限。
 * 返回 WHEEL_LEG_IK_OK(0) 才写 result；任一失败状态不写 result。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_inverse_leg(
    const WheelLegKinematicsConfig* config,
    uint32_t leg_index,
    const WheelLegKinematicsLegIKTarget* target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const WheelLegKinematicsIKSolverConfig* solver,
    WheelLegKinematicsLegIKResult* result
);

/*
 * 整机四腿逆运动学 C ABI；state 提供当前位置参考、有效性与年龄，config 提供几何/超时。
 * 任一腿失败或状态过期/16-DOF 返回非零状态且不写 result；成功才一次性写入四腿结果。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_inverse(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    const WheelLegKinematicsLegIKTarget* targets,
    const WheelLegKinematicsIKSolverConfig* solver,
    WheelLegKinematicsInverseResult* result
);

/*
 * 带最终输出连续性约束的 C ABI 扩展入口；新 Python 适配器使用这些函数。
 * 语义同 inverse_leg/inverse，但接收 IKContinuityConfig，默认拒绝超门限分支跳变。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_inverse_leg_with_continuity(
    const WheelLegKinematicsConfig* config,
    uint32_t leg_index,
    const WheelLegKinematicsLegIKTarget* target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const WheelLegKinematicsIKContinuityConfig* solver,
    WheelLegKinematicsLegIKResult* result
);

WHEEL_LEG_KINEMATICS_API int wheelleg_kinematics_inverse_with_continuity(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    const WheelLegKinematicsLegIKTarget* targets,
    const WheelLegKinematicsIKContinuityConfig* solver,
    WheelLegKinematicsInverseResult* result
);

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_KINEMATICS_H */
