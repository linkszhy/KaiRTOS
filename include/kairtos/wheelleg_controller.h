#ifndef KAIRTOS_WHEEL_LEG_CONTROLLER_H
#define KAIRTOS_WHEEL_LEG_CONTROLLER_H

#include <stdint.h>

/*
 * 统一轮腿控制器的 C ABI：C++17 Controller + StateEstimator 的跨语言桥。
 * 创建时一次性分配不透明句柄；实时 update 不分配堆内存、不阻塞、不抛异常。
 * 旧的 wheelleg_velocity.h 继续保留，用于对照 Phase-1 的原始实现。
 */

#if defined(_WIN32) && defined(WHEEL_LEG_VELOCITY_BUILD_DLL)
#define WHEEL_LEG_CONTROLLER_API __declspec(dllexport)
#else
#define WHEEL_LEG_CONTROLLER_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_LEG_CONTROLLER_MAX_JOINTS 16
#define WHEEL_LEG_CONTROLLER_WHEEL_COUNT 4

enum WheelLegControllerStatus {
    WHEEL_LEG_CONTROLLER_OK = 0,
    WHEEL_LEG_CONTROLLER_INVALID_CONFIG = 1,
    WHEEL_LEG_CONTROLLER_INVALID_STATE = 2,
    WHEEL_LEG_CONTROLLER_STALE_OBSERVATION = 3,
    WHEEL_LEG_CONTROLLER_INVALID_COMMAND = 4,
    WHEEL_LEG_CONTROLLER_UNSUPPORTED_COMMAND = 5,
    WHEEL_LEG_CONTROLLER_NUMERIC_ERROR = 6,
    WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT = 7
};

enum WheelLegControllerMode {
    WHEEL_LEG_CONTROLLER_IDLE = 0,
    WHEEL_LEG_CONTROLLER_BODY_VELOCITY = 1
};

/* 不透明句柄：由 wheelleg_controller_create 创建，由 destroy 释放。 */
typedef struct WheelLegController WheelLegController;

typedef struct WheelLegControllerObservation {
    uint64_t sequence;                       /**< 采样序号。 */
    uint32_t joint_count;                    /**< 主动关节数，12 或 16。 */
    uint32_t valid;                          /**< 0 表示传感器帧无效，非 0 表示有效。 */
    double sample_time_s;                    /**< 原始采样时刻，单位 s。 */
    double base_position_m[3];               /**< 浮动基世界系位置 xyz，单位 m。 */
    double base_quaternion_wxyz[4];          /**< 机身姿态四元数 wxyz。 */
    double base_linear_velocity_world_mps[3];/**< 世界系线速度 xyz，单位 m/s。 */
    double base_angular_velocity_rad_s[3];   /**< IMU/自由关节角速度 xyz，单位 rad/s。 */
    double joint_positions_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS];   /**< 主动关节位置，单位 rad。 */
    double joint_velocities_rad_s[WHEEL_LEG_CONTROLLER_MAX_JOINTS];/**< 主动关节速度，单位 rad/s。 */
    double joint_torques_nm[WHEEL_LEG_CONTROLLER_MAX_JOINTS];      /**< 主动关节实际力矩，单位 N·m。 */
    uint32_t wheel_contact_mask;              /**< 轮接地位图，bit0..3 = FL、FR、RL、RR。 */
    uint32_t motor_saturated_mask;            /**< 关节力矩饱和位图，bit i 对应主动关节 id i。 */
} WheelLegControllerObservation;

typedef struct WheelLegControllerState {
    uint64_t sequence;                        /**< 对应观测采样序号。 */
    uint32_t joint_count;                     /**< 主动关节数。 */
    uint32_t valid;                           /**< 状态是否有效：0 否，非 0 是。 */
    double sample_time_s;                     /**< 原始采样时刻，单位 s。 */
    double age_s;                             /**< 当前控制时刻减采样时刻，单位 s。 */
    double base_position_m[3];                /**< 世界系位置 xyz，单位 m。 */
    double base_quaternion_wxyz[4];           /**< 姿态四元数 wxyz。 */
    double base_linear_velocity_body_mps[3];  /**< 机体系线速度 xyz，单位 m/s。 */
    double base_angular_velocity_rad_s[3];    /**< 角速度 xyz，单位 rad/s。 */
    double roll_rad;                          /**< 横滚角，单位 rad。 */
    double pitch_rad;                         /**< 俯仰角，单位 rad。 */
    double yaw_rad;                           /**< 偏航角，单位 rad。 */
    double joint_positions_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS];   /**< 主动关节位置，单位 rad。 */
    double joint_velocities_rad_s[WHEEL_LEG_CONTROLLER_MAX_JOINTS];/**< 主动关节速度，单位 rad/s。 */
    double joint_torques_nm[WHEEL_LEG_CONTROLLER_MAX_JOINTS];      /**< 主动关节力矩，单位 N·m。 */
    uint32_t wheel_contact_mask;              /**< 轮接地位图，bit0..3 = FL、FR、RL、RR。 */
    uint32_t motor_saturated_mask;            /**< 关节力矩饱和位图，bit i 对应主动关节 id i。 */
} WheelLegControllerState;

typedef struct WheelLegControllerMotionCommand {
    uint64_t sequence;                        /**< 上层指令序号。 */
    uint32_t mode;                            /**< WheelLegControllerMode 数值。 */
    uint32_t emergency_stop;                  /**< 急停请求：0 否，非 0 是。 */
    double body_velocity_mps[3];              /**< 机体系目标速度 xyz，单位 m/s。 */
    double yaw_rate_rad_s;                    /**< 偏航角速度请求，单位 rad/s。 */
} WheelLegControllerMotionCommand;

typedef struct WheelLegControllerAction {
    uint64_t command_sequence;                /**< 产生该动作的指令序号。 */
    uint32_t joint_count;                     /**< 主动关节数。 */
    uint32_t reserved;                        /**< 对齐保留字段，调用者应置 0。 */
    double position_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS];   /**< 位置模式关节目标，单位 rad。 */
    double velocity_rad_s[WHEEL_LEG_CONTROLLER_MAX_JOINTS];/**< 速度模式关节目标，单位 rad/s。 */
    double torque_nm[WHEEL_LEG_CONTROLLER_MAX_JOINTS];      /**< 力矩目标/前馈，单位 N·m。 */
} WheelLegControllerAction;

typedef struct WheelLegControllerDiagnostics {
    double target_vx_mps;                     /**< 目标车身前进速度，单位 m/s。 */
    double observed_vx_mps;                   /**< 状态估计器提供的车身前进速度，单位 m/s。 */
    double feedforward_rad_s;                 /**< 前馈轮速，单位 rad/s。 */
    double feedback_rad_s;                    /**< 限幅后的比例反馈，单位 rad/s。 */
    double unsaturated_wheel_rad_s;           /**< 最终限幅前的轮速，单位 rad/s。 */
    uint32_t wheel_saturated;                 /**< 最终轮速是否饱和：0 否，非 0 是。 */
    uint32_t reserved;                        /**< 对齐保留字段，C ABI 写 0。 */
} WheelLegControllerDiagnostics;

typedef struct WheelLegControllerInfo {
    uint32_t dof;                             /**< 主动自由度数：12 或 16。 */
    uint32_t leg_joint_count;                 /**< 腿关节数：8（12-DOF）或 12（16-DOF）。 */
    uint32_t wheel_joint_count;               /**< 驱动轮数，当前为 4。 */
    uint32_t hip_abduction_actuated;          /**< 是否有主动髋外展：12-DOF 为 0，16-DOF 为 1。 */
    double control_period_s;                  /**< 控制周期，单位 s。 */
    double observation_timeout_s;             /**< 允许的最大观测年龄，单位 s。 */
    double wheel_radius_m;                    /**< 轮半径，单位 m。 */
    double velocity_kp;                       /**< 速度外环比例增益，单位 (rad/s)/(m/s)。 */
    double correction_limit_rad_s;            /**< 反馈修正上限，单位 rad/s。 */
    double wheel_speed_limit_rad_s;           /**< 轮速目标上限，单位 rad/s。 */
    double default_joint_positions_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS]; /**< 默认站姿主动关节角，单位 rad。 */
} WheelLegControllerInfo;

/* 返回统一控制器 C ABI 版本；当前为 1。 */
WHEEL_LEG_CONTROLLER_API uint32_t wheelleg_controller_abi_version(void);

/*
 * 创建一个具有 dof（12 或 16）主动自由度的速度控制器句柄。
 * 返回 NULL 表示 dof 不支持或一次性分配失败。
 */
WHEEL_LEG_CONTROLLER_API WheelLegController* wheelleg_controller_create(uint32_t dof);

/* 释放 create 返回的句柄；NULL 安全。 */
WHEEL_LEG_CONTROLLER_API void wheelleg_controller_destroy(WheelLegController* controller);

/* 清除控制器诊断/内部状态；成功或失败返回 WheelLegControllerStatus。 */
WHEEL_LEG_CONTROLLER_API int wheelleg_controller_reset(WheelLegController* controller);

/* 复制当前 dof、默认站姿、增益和控制周期等配置信息。 */
WHEEL_LEG_CONTROLLER_API int wheelleg_controller_get_info(
    const WheelLegController* controller,
    WheelLegControllerInfo* info
);

/*
 * 覆盖速度控制器的 kp、校正上限、轮速上限；参数非法时不修改原配置。
 * 仅用于实验/对比测试，实时控制周期内不会调用。
 */
WHEEL_LEG_CONTROLLER_API int wheelleg_controller_set_velocity_gains(
    WheelLegController* controller,
    double kp,
    double correction_limit_rad_s,
    double wheel_speed_limit_rad_s
);

/*
 * 原始观测入口：先调用 StateEstimator，再调用 Controller::update。
 * now_s 是当前控制时刻，age = now_s - observation.sample_time_s。
 * 成功时写 action（以及可选 diagnostics）；失败时输出保持不变。
 */
WHEEL_LEG_CONTROLLER_API int wheelleg_controller_update_observation(
    WheelLegController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegControllerMotionCommand* command,
    WheelLegControllerAction* action,
    WheelLegControllerDiagnostics* diagnostics
);

/* 仅运行估计器：将原始观测转成 RobotState，不调用控制器。 */
WHEEL_LEG_CONTROLLER_API int wheelleg_controller_estimate(
    const WheelLegController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    WheelLegControllerState* state
);

/* 已估计状态入口：直接调用 Controller::update，供算法对照和单元测试使用。 */
WHEEL_LEG_CONTROLLER_API int wheelleg_controller_update(
    WheelLegController* controller,
    const WheelLegControllerState* state,
    const WheelLegControllerMotionCommand* command,
    WheelLegControllerAction* action,
    WheelLegControllerDiagnostics* diagnostics
);

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_CONTROLLER_H */
