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
    uint32_t hip_abduction_actuated;  /**< 是否有主动髋外展；12-DOF 必须为 0。 */
    double observation_timeout_s;     /**< 允许的最大状态年龄，单位 s；必须有限且大于 0。 */
    WheelLegKinematicsLegGeometry legs[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< FL、FR、RL、RR 几何。 */
} WheelLegKinematicsConfig;

typedef struct WheelLegKinematicsState {
    uint32_t joint_count;             /**< 主动关节数；必须为 12。 */
    uint32_t valid;                   /**< 状态有效标志；0 无效，非 0 有效。 */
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
    uint32_t valid;                   /**< 状态有效标志；0 无效，非 0 有效。 */
    double age_s;                     /**< 状态年龄，单位 s；须位于 [0, observation_timeout_s]。 */
    double joint_positions_rad[WHEEL_LEG_KINEMATICS_MAX_JOINTS]; /**< 主动关节角，前 8 项为四腿髋/膝。 */
    double joint_velocities_rad_s[WHEEL_LEG_KINEMATICS_MAX_JOINTS]; /**< 主动关节角速度，前 8 项为四腿髋/膝。 */
} WheelLegKinematicsDifferentialState;

typedef struct WheelLegKinematicsDifferentialResult {
    WheelLegKinematicsLegJacobian jacobians[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< FL、FR、RL、RR 的 3×2 几何雅可比。 */
    WheelLegKinematicsWheelVelocity wheel_velocities[WHEEL_LEG_KINEMATICS_LEG_COUNT]; /**< 四轮心相对 base_link 的速度。 */
} WheelLegKinematicsDifferentialResult;

/* 返回正运动学 C ABI 版本；当前为 2（v2 起整机入口校验状态年龄与配置超时）。 */
WHEEL_LEG_KINEMATICS_API uint32_t wheelleg_kinematics_abi_version(void);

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

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_KINEMATICS_H */
