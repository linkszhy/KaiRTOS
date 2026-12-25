#ifndef KAIRTOS_WHEEL_LEG_JOINT_TRACKING_H
#define KAIRTOS_WHEEL_LEG_JOINT_TRACKING_H

#include <stdint.h>

#include "kairtos/wheelleg_controller.h"

/*
 * Day 7 关节轨迹跟踪 C ABI v1。
 * 与既有运动学/轨迹符号编入 libwheelleg_kinematics；复用统一控制器的
 * WheelLegControllerObservation 与 WheelLegControllerAction 内存布局。
 * C++ 只做目标/约束/状态/误差/保护管理，不叠加腿位置 PD；实际腿位置伺服
 * 仍由 MuJoCo 现有 Kp/Kd 执行器完成。
 */

#if defined(_WIN32) && defined(WHEEL_LEG_KINEMATICS_BUILD_DLL)
#define WHEEL_LEG_JOINT_TRACKING_API __declspec(dllexport)
#else
#define WHEEL_LEG_JOINT_TRACKING_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_LEG_JOINT_TRACKING_ABI_VERSION 3U

#define WHEEL_LEG_JOINT_TRACKING_OK 0
#define WHEEL_LEG_JOINT_TRACKING_INVALID_CONFIG 1
#define WHEEL_LEG_JOINT_TRACKING_INVALID_STATE 2
#define WHEEL_LEG_JOINT_TRACKING_STALE_OBSERVATION 3
#define WHEEL_LEG_JOINT_TRACKING_INVALID_REFERENCE 4
#define WHEEL_LEG_JOINT_TRACKING_REFERENCE_UNAVAILABLE 5
#define WHEEL_LEG_JOINT_TRACKING_JOINT_TARGET_OUT_OF_RANGE 6
#define WHEEL_LEG_JOINT_TRACKING_JOINT_VELOCITY_LIMIT_EXCEEDED 7
#define WHEEL_LEG_JOINT_TRACKING_WHEEL_VELOCITY_LIMIT_EXCEEDED 8
#define WHEEL_LEG_JOINT_TRACKING_COMMAND_RATE_EXCEEDED 9
#define WHEEL_LEG_JOINT_TRACKING_TRACKING_ERROR_EXCEEDED 10
#define WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP 11
#define WHEEL_LEG_JOINT_TRACKING_NUMERIC_ERROR 12
#define WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT 13
#define WHEEL_LEG_JOINT_TRACKING_PERSISTENT_REFERENCE_LOSS 14
#define WHEEL_LEG_JOINT_TRACKING_PERSISTENT_OBSERVATION_LOSS 15
#define WHEEL_LEG_JOINT_TRACKING_REARM_IN_PROGRESS 16

typedef struct WheelLegJointTrackingConfig {
    double max_joint_speed_rad_s; /**< 腿部参考角速度上限，还与RobotConfig取较小值。 */
    double max_wheel_speed_rad_s; /**< 轮速目标对称上限，还与RobotConfig取较小值。 */
    double max_command_rate_rad_s; /**< 腿部目标位置相对上一有效指令的最大变化率，rad/s。 */
    double max_tracking_position_error_rad; /**< 持续位置跟踪误差保护阈值，rad。 */
    double max_tracking_velocity_error_rad_s; /**< 持续速度跟踪误差保护阈值，rad/s。 */
    uint32_t max_tracking_error_cycles; /**< 连续超阈值周期数达到此值则保护；必须>=1。 */
    uint32_t max_reference_loss_cycles; /**< 连续参考丢失达到此周期数升级为锁存保护；必须>=1，默认5。 */
    uint32_t max_observation_loss_cycles; /**< 连续观测超时达到此周期数升级为锁存停车保护；必须>=1，默认5。 */
    uint32_t emergency_stop_requested; /**< 急停请求；仅允许0/1；1锁存并输出保持动作。 */
} WheelLegJointTrackingConfig;

typedef struct WheelLegJointTrackingReference {
    uint32_t joint_count; /**< 必须为12（8腿+4轮的活动布局）。 */
    uint32_t valid; /**< 仅允许0/1；0表示轨迹/IK失败→REFERENCE_UNAVAILABLE；>1→INVALID_REFERENCE并写保持/轮速0。 */
    double position_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS]; /**< 前8槽腿目标角，轮槽忽略但必须有限。 */
    double velocity_rad_s[WHEEL_LEG_CONTROLLER_MAX_JOINTS]; /**< 前8槽腿目标角速度，8..11槽轮目标速度。 */
} WheelLegJointTrackingReference;

typedef struct WheelLegJointTrackingDiagnostics {
    uint64_t update_count; /**< 调用update次数（含失败）。 */
    int32_t last_status; /**< 最近一次WHEEL_LEG_JOINT_TRACKING_*状态。 */
    uint32_t consecutive_tracking_error_cycles; /**< 当前连续超阈值周期数。 */
    uint32_t tracking_error_latched; /**< 跟踪误差保护是否锁存（0/1）。 */
    uint32_t emergency_stop_latched; /**< 急停是否锁存（0/1）。 */
    double max_position_error_rad; /**< 8腿最大绝对位置误差。 */
    double max_velocity_error_rad_s; /**< 12主动关节最大绝对速度误差。 */
    double max_reference_velocity_rad_s; /**< 12主动关节参考速度最大绝对值。 */
    double max_wheel_velocity_rad_s; /**< 4轮目标速度最大绝对值。 */
    double max_command_rate_rad_s; /**< 8腿指令最大变化率。 */
    double max_command_step_rad; /**< 8腿指令最大单周期变化。 */
    double position_error_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS]; /**< 位置误差；轮槽0。 */
    double velocity_error_rad_s[WHEEL_LEG_CONTROLLER_MAX_JOINTS]; /**< 12主动关节速度误差。 */
    uint32_t action_written; /**< C++本周期是否实际写入action（0/1）；不得按状态码推断。 */
    uint32_t reference_loss_latched; /**< 持续参考丢失保护是否锁存（0/1）。 */
    uint32_t consecutive_reference_loss_cycles; /**< 当前连续参考丢失周期数。 */
    uint32_t hold_target_latched; /**< 是否已锁存一次性保持目标（0/1）。 */
    uint32_t observation_loss_latched; /**< 持续观测丢失停车保护是否锁存（0/1）。 */
    uint32_t consecutive_observation_loss_cycles; /**< 当前连续观测超时周期数。 */
} WheelLegJointTrackingDiagnostics;

typedef struct WheelLegJointTrackingController WheelLegJointTrackingController;

/* 返回跟踪C ABI版本，当前3；request_emergency_stop为向后兼容追加符号。 */
WHEEL_LEG_JOINT_TRACKING_API uint32_t wheelleg_joint_tracking_abi_version(void);

/* 输出默认跟踪配置：腿12、轮13 rad/s，指令变化率3 rad/s，位置误差0.35 rad，
 * 速度误差20 rad/s，连续10周期，连续参考丢失5周期，连续观测丢失5周期，急停0。 */
WHEEL_LEG_JOINT_TRACKING_API int wheelleg_joint_tracking_default_config(
    WheelLegJointTrackingConfig* config
);

/* 创建/销毁不透明控制器；create 失败返回NULL，destroy NULL安全。 */
WHEEL_LEG_JOINT_TRACKING_API WheelLegJointTrackingController*
wheelleg_joint_tracking_create(void);
WHEEL_LEG_JOINT_TRACKING_API void wheelleg_joint_tracking_destroy(
    WheelLegJointTrackingController* controller
);

/* 清空参考历史、误差计数与保护/急停锁存；若reset前处于故障/保持/急停，
 * 下一有效观测须经三次平滑限速重使能(rearm_in_progress→ok)才恢复运动。
 * 非零返回INVALID_ARGUMENT。 */
WHEEL_LEG_JOINT_TRACKING_API int wheelleg_joint_tracking_reset(
    WheelLegJointTrackingController* controller
);

/* 独立急停入口：只锁存急停请求，不依赖普通跟踪配置或观测/参考有效性；
 * 下一周期update即使传入非法普通配置、无效状态或过期观测也会输出腿保持/轮速0。
 * controller为NULL返回INVALID_ARGUMENT；成功返回OK。 */
WHEEL_LEG_JOINT_TRACKING_API int wheelleg_joint_tracking_request_emergency_stop(
    WheelLegJointTrackingController* controller
);

/*
 * 原始观测入口：先用与统一控制器相同的 WheelLegStateEstimator 转RobotState，
 * 再执行配置/时效/参考/误差/限速/变化率/保护检查。now_s 为当前控制时刻。
 * 成功/参考或保护失败/观测超时或无效状态写动作并在diagnostics.action_written显式标记；
 * 无效状态也走观测故障保护：轮速0、腿保持最后可信指令/默认站姿并累计观测丢失计数；
 * 无效/过期观测优先于非法参考；原始参考标志>1不再提前返回，而写保持/轮速0并
 * 返回INVALID_REFERENCE(action_written=1)。仅无效普通配置不写动作(action_written=0)；
 * 无有效输出时HAL/执行器须独立停车。急停锁存后独立于配置/观测有效性，
 * 仍写腿保持/轮速0动作；内部request_emergency_stop锁存优先于原始非法参考/配置提前返回；
 * 故障reset后平滑限速重使能状态为REARM_IN_PROGRESS=16，每周期重新校验当前限速并可重规划；
 * 所有可定位的错误路径同步diagnostics.last_status与update_count。
 */
WHEEL_LEG_JOINT_TRACKING_API int wheelleg_joint_tracking_update_observation(
    WheelLegJointTrackingController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegJointTrackingReference* reference,
    const WheelLegJointTrackingConfig* config,
    WheelLegControllerAction* action,
    WheelLegJointTrackingDiagnostics* diagnostics
);

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_JOINT_TRACKING_H */
