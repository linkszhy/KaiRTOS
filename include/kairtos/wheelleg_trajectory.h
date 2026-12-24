#ifndef KAIRTOS_WHEEL_LEG_TRAJECTORY_H
#define KAIRTOS_WHEEL_LEG_TRAJECTORY_H

#include <stdint.h>

#include "kairtos/wheelleg_kinematics.h"

/*
 * 12-DOF 轮腿末端五次多项式轨迹 C ABI。
 * 采样完全由调用者传入的时间驱动；内部无 sleep、无动态内存。
 * 返回值使用 WHEEL_LEG_TRAJECTORY_* 状态码；失败时输出保持原值。
 */

#if defined(_WIN32) && defined(WHEEL_LEG_KINEMATICS_BUILD_DLL)
#define WHEEL_LEG_TRAJECTORY_API __declspec(dllexport)
#else
#define WHEEL_LEG_TRAJECTORY_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_LEG_TRAJECTORY_ABI_VERSION 2U

#define WHEEL_LEG_TRAJECTORY_OK 0
#define WHEEL_LEG_TRAJECTORY_FINISHED 1
#define WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER 2
#define WHEEL_LEG_TRAJECTORY_INVALID_TIME 3
#define WHEEL_LEG_TRAJECTORY_INVALID_CONFIG 4
#define WHEEL_LEG_TRAJECTORY_LIMIT_EXCEEDED 5
#define WHEEL_LEG_TRAJECTORY_IK_FAILED 6
#define WHEEL_LEG_TRAJECTORY_JOINT_POSITION_LIMIT 7
#define WHEEL_LEG_TRAJECTORY_JOINT_VELOCITY_LIMIT 8
#define WHEEL_LEG_TRAJECTORY_ROUNDTRIP_ERROR 9
#define WHEEL_LEG_TRAJECTORY_NUMERIC_ERROR 10
#define WHEEL_LEG_TRAJECTORY_INITIAL_POSE_MISMATCH 11

typedef struct WheelLegTrajectoryAcceleration {
    double x; /**< 机体系 x 向加速度，单位 m/s²。 */
    double y; /**< 机体系 y 向加速度，单位 m/s²。 */
    double z; /**< 机体系 z 向加速度，单位 m/s²。 */
} WheelLegTrajectoryAcceleration;

typedef struct WheelLegTrajectorySegment {
    WheelLegKinematicsWheelPosition start_m; /**< 起始轮心位置，单位 m。 */
    WheelLegKinematicsWheelPosition end_m; /**< 目标轮心位置，单位 m。 */
    double duration_s; /**< 持续时间 T，必须有限且 >0，单位 s。 */
} WheelLegTrajectorySegment;

typedef struct WheelLegTrajectorySample {
    WheelLegKinematicsWheelPosition position_m; /**< 目标轮心位置，单位 m。 */
    WheelLegKinematicsWheelVelocity velocity_mps; /**< 目标轮心速度，单位 m/s。 */
    WheelLegTrajectoryAcceleration acceleration_mps2; /**< 目标轮心加速度，单位 m/s²。 */
    int32_t status; /**< WHEEL_LEG_TRAJECTORY_OK 或 FINISHED。 */
} WheelLegTrajectorySample;

typedef struct WheelLegTrajectoryConfig {
    double max_linear_speed_mps; /**< 峰值线速度上限，默认 0.25 m/s。 */
    double max_linear_acceleration_mps2; /**< 峰值线加速度上限，默认 1.0 m/s²。 */
    double control_period_s; /**< 标称控制周期，默认 0.02 s。 */
    double max_joint_speed_rad_s; /**< 任务允许的最大髋/膝角速度，默认 12 rad/s。 */
    double max_roundtrip_error_m; /**< 受约束轴 FK 回代误差上限，默认 1e-4 m。 */
    uint32_t free_axes_mask; /**< 原始uint32必须在0..6内再验证/窄化；7及其他值拒绝。 */
    WheelLegKinematicsIKContinuityConfig ik; /**< IK 迭代/连续性配置，由默认函数填充。 */
} WheelLegTrajectoryConfig;

typedef struct WheelLegTrajectoryExecutionState {
    double previous_hip_angle_rad; /**< 上一次成功髋角；首次调用前为初始参考角。 */
    double previous_knee_angle_rad; /**< 上一次成功膝角；首次调用前为初始参考角。 */
    double previous_success_time_s; /**< 上一次成功求解/提交新参考角的全局时间，单位 s。 */
    double previous_command_time_s; /**< 上一次实际控制时刻（成功新指令或失败保持旧指令），单位 s。 */
    uint32_t has_success; /**< 是否至少成功一次；仅允许0或1，0时首帧需通过初始姿态一致性。 */
    uint32_t has_command; /**< 是否已有实际控制基准；仅允许 0 或 1；失败保持旧指令也推进时刻。 */
    int32_t last_ik_status; /**< 最近一次 IK 返回的 IKStatus 数值；仅作诊断。 */
} WheelLegTrajectoryExecutionState;

typedef struct WheelLegTrajectoryStepResult {
    WheelLegTrajectorySample desired; /**< 本周期的期望位置/速度/加速度。 */
    WheelLegKinematicsLegIKResult ik; /**< IK 输出角、回代位置、误差、迭代、状态。 */
    WheelLegKinematicsWheelPosition achieved_position_m; /**< 独立 FK 回代位置，单位 m。 */
    double hip_velocity_rad_s; /**< 相邻成功采样髋角速度，单位 rad/s。 */
    double knee_velocity_rad_s; /**< 相邻成功采样膝角速度，单位 rad/s。 */
    double roundtrip_error_m; /**< 受约束轴 FK 回代误差，单位 m。 */
    int32_t status; /**< OK 或 FINISHED。 */
} WheelLegTrajectoryStepResult;

/* 返回轨迹 C ABI 版本。 */
WHEEL_LEG_TRAJECTORY_API uint32_t wheelleg_trajectory_abi_version(void);

/* 输出默认轨迹配置：0.25 m/s、1.0 m/s²、0.02 s、12 rad/s、1e-4 m、mask=0 与默认 IK。 */
WHEEL_LEG_TRAJECTORY_API int wheelleg_trajectory_default_config(
    WheelLegTrajectoryConfig* config
);

/* 校验轨迹段/配置；返回 WHEEL_LEG_TRAJECTORY_*，空指针返回 INVALID_PARAMETER。 */
WHEEL_LEG_TRAJECTORY_API int wheelleg_trajectory_validate(
    const WheelLegTrajectorySegment* segment,
    const WheelLegTrajectoryConfig* config
);

/* 在相对时间采样；成功（OK/FINISHED）才写 sample，失败保持原值。 */
WHEEL_LEG_TRAJECTORY_API int wheelleg_trajectory_sample(
    const WheelLegTrajectorySegment* segment,
    const WheelLegTrajectoryConfig* config,
    double relative_time_s,
    WheelLegTrajectorySample* sample
);

/*
 * 一个控制周期：采样→IK→关节位置/速度限位→FK 回代，全部通过才提交新参考角。
 * robot_config 复用 C ABI 真实几何/拓扑；state 是显式调用者状态，失败只更新
 * last_ik_status 诊断，保留上一有效参考角/成功时刻；失败保持旧指令会推进
 * previous_command_time_s 并置 has_command=1，禁止后续通过累积时间放宽速度检查。
 */
WHEEL_LEG_TRAJECTORY_API int wheelleg_trajectory_step(
    const WheelLegKinematicsConfig* robot_config,
    uint32_t leg_index,
    const WheelLegTrajectorySegment* segment,
    const WheelLegTrajectoryConfig* config,
    double relative_time_s,
    double control_time_s,
    WheelLegTrajectoryExecutionState* state,
    WheelLegTrajectoryStepResult* result
);

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_TRAJECTORY_H */
