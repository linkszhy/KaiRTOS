#ifndef KAIRTOS_WHEEL_LEG_BODY_HEIGHT_H
#define KAIRTOS_WHEEL_LEG_BODY_HEIGHT_H

#include <stdint.h>

#include "kairtos/wheelleg_controller.h"
#include "kairtos/wheelleg_joint_tracking.h"

/*
 * D15 自由机身高度 C ABI v1。
 * 与现有 FK/IK/五次轨迹/关节跟踪符号编入 libwheelleg_kinematics。
 * 输入复用 WheelLegControllerObservation（旧 16 槽稳定布局），由共享
 * WheelLegStateEstimator 转换为 RobotState；输出来自唯一的 JointTrackingController。
 * 所有时间由调用者传入，任何 update 都不读取墙钟、不做堆分配、不写动作除非
 * action_written=1。规划 reset 不解除跟踪器故障/急停锁存。
 */

#if defined(_WIN32) && defined(WHEEL_LEG_KINEMATICS_BUILD_DLL)
#define WHEEL_LEG_BODY_HEIGHT_API __declspec(dllexport)
#else
#define WHEEL_LEG_BODY_HEIGHT_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_LEG_BODY_HEIGHT_ABI_VERSION 1U

/* 与 controllers/wheelleg/body_height.hpp 的 BodyHeightStatus 数值一致。 */
#define WHEEL_LEG_BODY_HEIGHT_OK 0
#define WHEEL_LEG_BODY_HEIGHT_FINISHED 1
#define WHEEL_LEG_BODY_HEIGHT_BUSY 2
#define WHEEL_LEG_BODY_HEIGHT_NOT_INITIALIZED 3
#define WHEEL_LEG_BODY_HEIGHT_INVALID_CONFIG 4
#define WHEEL_LEG_BODY_HEIGHT_INVALID_COMMAND 5
#define WHEEL_LEG_BODY_HEIGHT_INVALID_STATE 6
#define WHEEL_LEG_BODY_HEIGHT_INVALID_TIME 7
#define WHEEL_LEG_BODY_HEIGHT_HEIGHT_LIMIT_EXCEEDED 8
#define WHEEL_LEG_BODY_HEIGHT_TRAJECTORY_LIMIT_EXCEEDED 9
#define WHEEL_LEG_BODY_HEIGHT_IK_FAILED 10
#define WHEEL_LEG_BODY_HEIGHT_JOINT_LIMIT_EXCEEDED 11
#define WHEEL_LEG_BODY_HEIGHT_JOINT_VELOCITY_EXCEEDED 12
#define WHEEL_LEG_BODY_HEIGHT_FK_ERROR_EXCEEDED 13
#define WHEEL_LEG_BODY_HEIGHT_TRACKING_FAILED 14
#define WHEEL_LEG_BODY_HEIGHT_EMERGENCY_STOP 15
#define WHEEL_LEG_BODY_HEIGHT_NUMERIC_ERROR 16
#define WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT 17

typedef struct WheelLegBodyHeightConfig {
    double max_up_offset_m;                 /**< 允许上升偏移上限，m；默认0.020。 */
    double max_down_offset_m;               /**< 允许下降偏移上限，m；默认0.020。 */
    double max_vertical_speed_mps;          /**< 五次轨迹峰值竖直速度上限，m/s；默认0.05。 */
    double max_vertical_acceleration_mps2;  /**< 峰值竖直加速度上限，m/s²；默认0.20。 */
    double control_period_s;                /**< 标称控制周期，s；默认0.020。 */
    double max_fk_error_m;                  /**< 独立FK回代XZ误差上限，m；默认1e-4。 */
} WheelLegBodyHeightConfig;

typedef struct WheelLegBodyHeightCommand {
    uint64_t sequence;        /**< 指令序号；同序同内容幂等，同序冲突/旧序拒绝。 */
    double height_offset_m;   /**< 相对冻结站姿的绝对高度偏移，m；正升负降。 */
    double duration_s;        /**< 五次轨迹时长，s；必须>0。 */
} WheelLegBodyHeightCommand;

typedef struct WheelLegBodyHeightOutput {
    int32_t status;                         /**< WHEEL_LEG_BODY_HEIGHT_*状态。 */
    uint32_t active;                        /**< 当前段仍执行中。 */
    uint32_t finished;                      /**< 当前段已到终点并保持。 */
    uint32_t segment_faulted;               /**< 规划失败冻结；须新序号start/reset。 */
    uint32_t action_written;                /**< 本周期是否真实写出action。 */
    uint64_t accepted_sequence;             /**< 最近接受指令序号。 */
    uint32_t failed_leg_mask;               /**< 失败/越限/回代超差轮位bit0..3=FL/FR/RL/RR。 */
    int32_t ik_status;                      /**< IKStatus数值。 */
    uint32_t ik_leg_status[4];              /**< 四腿IK探测状态。 */
    uint32_t ik_iterations[4];              /**< 四腿IK迭代次数。 */
    double desired_height_offset_m;         /**< 本周期规划高度偏移，m。 */
    double desired_vertical_speed_mps;      /**< 五次轨迹解析竖直速度，m/s。 */
    double desired_vertical_acceleration_mps2; /**< 五次轨迹解析竖直加速度，m/s²。 */
    double max_fk_error_m;                  /**< 四腿最大XZ回代误差，m。 */
    double max_y_offset_m;                  /**< 四腿最大自由Y偏移，m。 */
    double leg_fk_error_m[4];               /**< 逐腿XZ回代误差，m。 */
    double leg_y_offset_m[4];               /**< 逐腿自由Y偏移，m。 */
    double target_joint_rad[8];             /**< 四腿髋/膝目标角，FL/FR/RL/RR，rad。 */
    double target_joint_velocity_rad_s[8];  /**< 四腿髋/膝目标角速度，rad/s。 */
    double target_wheel_body_m[4][3];       /**< 机体系轮心目标xyz，m；FL/FR/RL/RR。 */
    double achieved_wheel_body_m[4][3];     /**< 独立FK回代的机体系轮心xyz，m。 */
    double initial_wheel_body_m[4][3];      /**< 初始化冻结的机体系轮心基准p0，m。 */
    uint32_t reference_valid;               /**< 传给跟踪器的JointReference.valid。 */
    uint32_t reference_joint_count;         /**< 参考活动关节数，固定12。 */
    double reference_position_rad[WHEEL_LEG_CONTROLLER_MAX_JOINTS];
    double reference_velocity_rad_s[WHEEL_LEG_CONTROLLER_MAX_JOINTS];
    int32_t tracking_status;                /**< JointTrackingStatus数值。 */
    WheelLegControllerAction action;        /**< 本周期实际保护/控制动作；action_written=0时全零。 */
    WheelLegJointTrackingDiagnostics tracking; /**< 跟踪器完整诊断（含锁存和误差）。 */
    double planned_elapsed_s;               /**< 本周期评估的段内时间，s。 */
} WheelLegBodyHeightOutput;

typedef struct WheelLegBodyHeightController WheelLegBodyHeightController;

/* 查询独立C ABI版本，当前1。 */
WHEEL_LEG_BODY_HEIGHT_API uint32_t wheelleg_body_height_abi_version(void);

/* 输出任务书默认配置；config为NULL返回INVALID_ARGUMENT。 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_default_config(
    WheelLegBodyHeightConfig* config
);

/* create只分配一次不透明状态；失败返回非零且*out=NULL。destroy(NULL)安全。 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_create(
    WheelLegBodyHeightController** out
);
WHEEL_LEG_BODY_HEIGHT_API void wheelleg_body_height_destroy(
    WheelLegBodyHeightController* controller
);

/* 仅清规划状态，保留跟踪器急停/故障锁存。 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_reset(
    WheelLegBodyHeightController* controller
);

/* 显式故障恢复：清规划状态并reset跟踪器；之后仍须有效观测initialize。 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_reset_for_recovery(
    WheelLegBodyHeightController* controller
);

/* 独立急停入口，只锁存请求；下一update即使其它输入非法也优先输出保护。 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_request_emergency_stop(
    WheelLegBodyHeightController* controller
);

/*
 * 冻结默认站姿控制基准与初始测量标签。观察经StateEstimator转换；无效/错误拓扑
 * 或过期状态返回非零，不改变规划状态。measured_height_m只保存为评价标签，不参与控制。
 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_initialize(
    WheelLegBodyHeightController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegBodyHeightConfig* config,
    double measured_height_m
);

/* 接受绝对高度偏移指令并在now_s锚定轨迹；不调用跟踪器、不推进任何时间。 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_start(
    WheelLegBodyHeightController* controller,
    const WheelLegBodyHeightCommand* command,
    double now_s,
    const WheelLegBodyHeightConfig* config
);

/*
 * 每周期入口：StateEstimator → 规划/IK/回代 → 唯一一次跟踪器更新。
 * 输出结构每次完整重写；仅action_written=1时action有效。空指针返回INVALID_ARGUMENT。
 */
WHEEL_LEG_BODY_HEIGHT_API int wheelleg_body_height_update(
    WheelLegBodyHeightController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegBodyHeightConfig* config,
    WheelLegBodyHeightOutput* output
);

/* 规划状态稳定英文名；未知值返回"unknown"。 */
WHEEL_LEG_BODY_HEIGHT_API const char* wheelleg_body_height_status_name(int status);

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_BODY_HEIGHT_H */
