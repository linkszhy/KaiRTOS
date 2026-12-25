#include "kairtos/wheelleg_joint_tracking.h"

#include "controllers/wheelleg/joint_tracking.hpp"
#include "controllers/wheelleg/state_estimator.hpp"

#include <cstddef>
#include <cstdint>
#include <new>

struct WheelLegJointTrackingController {
    kairtos::wheelleg::WheelLegStateEstimator estimator{}; ///< 原始观测→RobotState 的共享估计器。
    kairtos::wheelleg::JointTrackingController tracking{}; ///< 关节跟踪状态机。
};

namespace {

using kairtos::wheelleg::JointReference;
using kairtos::wheelleg::JointTrackingConfig;
using kairtos::wheelleg::JointTrackingStatus;
using kairtos::wheelleg::RobotAction;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotObservation;
using kairtos::wheelleg::RobotState;

/// @brief 把 C 原始观测布局复制为 C++ RobotObservation。
/// @param source C 原始观测（外部只读）。
/// @return 字段值相同的 C++ 结构。
RobotObservation to_cpp_observation(
    const WheelLegControllerObservation& source
) noexcept {
    RobotObservation target{};
    target.sequence = source.sequence;
    target.joint_count = source.joint_count;
    target.valid = source.valid != 0U;
    target.sample_time_s = source.sample_time_s;
    for (std::size_t i = 0; i < 3; ++i) {
        target.base_position_m[i] = source.base_position_m[i];
        target.base_linear_velocity_world_mps[i] =
            source.base_linear_velocity_world_mps[i];
        target.base_angular_velocity_rad_s[i] =
            source.base_angular_velocity_rad_s[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
        target.base_quaternion_wxyz[i] = source.base_quaternion_wxyz[i];
    }
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.joint_positions_rad[i] = source.joint_positions_rad[i];
        target.joint_velocities_rad_s[i] = source.joint_velocities_rad_s[i];
        target.joint_torques_nm[i] = source.joint_torques_nm[i];
    }
    target.wheel_contact_mask = source.wheel_contact_mask;
    target.motor_saturated_mask = source.motor_saturated_mask;
    return target;
}

/// @brief 把 C 跟踪参考复制为 C++ JointReference。
/// @param source 已校验原始标志的 C 参考。
/// @return 字段值相同的 C++ 参考。
JointReference to_cpp_reference(
    const WheelLegJointTrackingReference& source
) noexcept {
    JointReference target{};
    target.joint_count = source.joint_count;
    target.valid = source.valid == 1U;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.position_rad[i] = source.position_rad[i];
        target.velocity_rad_s[i] = source.velocity_rad_s[i];
    }
    return target;
}

/// @brief 把 C 跟踪配置复制为 C++ JointTrackingConfig。
/// @param source 已校验原始布尔标志的 C 配置。
/// @return 字段值相同的 C++ 配置。
JointTrackingConfig to_cpp_config(
    const WheelLegJointTrackingConfig& source
) noexcept {
    JointTrackingConfig target{};
    target.max_joint_speed_rad_s = source.max_joint_speed_rad_s;
    target.max_wheel_speed_rad_s = source.max_wheel_speed_rad_s;
    target.max_command_rate_rad_s = source.max_command_rate_rad_s;
    target.max_tracking_position_error_rad =
        source.max_tracking_position_error_rad;
    target.max_tracking_velocity_error_rad_s =
        source.max_tracking_velocity_error_rad_s;
    target.max_tracking_error_cycles = source.max_tracking_error_cycles;
    target.max_reference_loss_cycles = source.max_reference_loss_cycles;
    target.max_observation_loss_cycles = source.max_observation_loss_cycles;
    target.emergency_stop_requested = source.emergency_stop_requested == 1U;
    return target;
}

/// @brief 把 C++ RobotAction 复制到复用的统一动作 C 结构。
/// @param source 已生成的动作。
/// @param target 调用者输出。
void from_cpp_action(
    const RobotAction& source,
    WheelLegControllerAction& target
) noexcept {
    target = WheelLegControllerAction{};
    target.command_sequence = source.command_sequence;
    target.joint_count = source.joint_count;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.position_rad[i] = source.position_rad[i];
        target.velocity_rad_s[i] = source.velocity_rad_s[i];
        target.torque_nm[i] = source.torque_nm[i];
    }
}

/// @brief 把 C++ 跟踪诊断复制为 C ABI 诊断结构。
/// @param source C++ 最近一次更新诊断。
/// @param target 调用者输出。
void from_cpp_diagnostics(
    const kairtos::wheelleg::JointTrackingDiagnostics& source,
    WheelLegJointTrackingDiagnostics& target
) noexcept {
    target = WheelLegJointTrackingDiagnostics{};
    target.update_count = source.update_count;
    target.last_status = static_cast<int32_t>(source.last_status);
    target.consecutive_tracking_error_cycles =
        source.consecutive_tracking_error_cycles;
    target.tracking_error_latched = source.tracking_error_latched ? 1U : 0U;
    target.emergency_stop_latched = source.emergency_stop_latched ? 1U : 0U;
    target.max_position_error_rad = source.max_position_error_rad;
    target.max_velocity_error_rad_s = source.max_velocity_error_rad_s;
    target.max_reference_velocity_rad_s = source.max_reference_velocity_rad_s;
    target.max_wheel_velocity_rad_s = source.max_wheel_velocity_rad_s;
    target.max_command_rate_rad_s = source.max_command_rate_rad_s;
    target.max_command_step_rad = source.max_command_step_rad;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.position_error_rad[i] = source.position_error_rad[i];
        target.velocity_error_rad_s[i] = source.velocity_error_rad_s[i];
    }
    target.action_written = source.action_written ? 1U : 0U;
    target.reference_loss_latched = source.reference_loss_latched ? 1U : 0U;
    target.consecutive_reference_loss_cycles =
        source.consecutive_reference_loss_cycles;
    target.hold_target_latched = source.hold_target_latched ? 1U : 0U;
    target.observation_loss_latched = source.observation_loss_latched ? 1U : 0U;
    target.consecutive_observation_loss_cycles =
        source.consecutive_observation_loss_cycles;
}

/// @brief 把 C ABI 默认跟踪配置写入输出结构。
/// @param target 调用者输出。
void default_config(WheelLegJointTrackingConfig& target) noexcept {
    const JointTrackingConfig defaults{};
    target.max_joint_speed_rad_s = defaults.max_joint_speed_rad_s;
    target.max_wheel_speed_rad_s = defaults.max_wheel_speed_rad_s;
    target.max_command_rate_rad_s = defaults.max_command_rate_rad_s;
    target.max_tracking_position_error_rad =
        defaults.max_tracking_position_error_rad;
    target.max_tracking_velocity_error_rad_s =
        defaults.max_tracking_velocity_error_rad_s;
    target.max_tracking_error_cycles = defaults.max_tracking_error_cycles;
    target.max_reference_loss_cycles = defaults.max_reference_loss_cycles;
    target.max_observation_loss_cycles = defaults.max_observation_loss_cycles;
    target.emergency_stop_requested = defaults.emergency_stop_requested ? 1U : 0U;
}

}  // namespace

/// @brief 返回关节跟踪 C ABI 版本。
/// @return 当前版本 1。
uint32_t wheelleg_joint_tracking_abi_version(void) {
    return WHEEL_LEG_JOINT_TRACKING_ABI_VERSION;
}

/// @brief 输出默认跟踪约束/误差阈值/保护配置。
/// @param config 调用者输出指针，可为空触发错误。
/// @return 0成功；空指针返回 INVALID_ARGUMENT。
int wheelleg_joint_tracking_default_config(WheelLegJointTrackingConfig* config) {
    if (config == nullptr) {
        return WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT;
    }
    default_config(*config);
    return WHEEL_LEG_JOINT_TRACKING_OK;
}

/// @brief 创建不透明跟踪控制器；只在此分配一次固定状态对象。
/// @return 新对象或 nullptr。
WheelLegJointTrackingController* wheelleg_joint_tracking_create(void) {
    return new (std::nothrow) WheelLegJointTrackingController{};
}

/// @brief 释放不透明跟踪控制器；空指针安全。
/// @param controller create 返回的对象或 nullptr。
void wheelleg_joint_tracking_destroy(WheelLegJointTrackingController* controller) {
    delete controller;
}

/// @brief 清空跟踪历史/误差计数/保护与急停锁存。
/// @param controller 跟踪控制器。
/// @return 0成功；空指针返回 INVALID_ARGUMENT。
int wheelleg_joint_tracking_reset(WheelLegJointTrackingController* controller) {
    if (controller == nullptr) {
        return WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT;
    }
    controller->estimator.reset();
    controller->tracking.reset();
    return WHEEL_LEG_JOINT_TRACKING_OK;
}

/// @brief 独立锁存急停请求；不校验普通配置，下一周期必写腿保持/轮速0。
/// @param controller 跟踪控制器；NULL返回INVALID_ARGUMENT。
/// @return 成功返回OK，否则INVALID_ARGUMENT。
int wheelleg_joint_tracking_request_emergency_stop(
    WheelLegJointTrackingController* controller
) {
    if (controller == nullptr) {
        return WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT;
    }
    controller->tracking.request_emergency_stop();
    return WHEEL_LEG_JOINT_TRACKING_OK;
}

/// @brief 原始观测→估计器→JointTrackingController 的 C ABI 周期入口。
/// @param controller 跟踪控制器句柄。
/// @param observation 统一控制器 C 原始观测（16槽旧布局，按 joint_count=12填活动槽）。
/// @param now_s 当前控制时刻，单位s；用于观测年龄。
/// @param reference 12-DOF关节/轮参考。
/// @param config 跟踪约束/阈值/急停请求。
/// @param action 成功/参考或保护类失败、无效/过期观测和急停时写入；仅无效普通配置保持不变。
/// @param diagnostics 最近一次诊断输出。
/// @return WHEEL_LEG_JOINT_TRACKING_*状态。
int wheelleg_joint_tracking_update_observation(
    WheelLegJointTrackingController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegJointTrackingReference* reference,
    const WheelLegJointTrackingConfig* config,
    WheelLegControllerAction* action,
    WheelLegJointTrackingDiagnostics* diagnostics
) {
    if (controller == nullptr || observation == nullptr || reference == nullptr ||
        config == nullptr || action == nullptr || diagnostics == nullptr) {
        return WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT;
    }
    // 原始标志在转换 bool 之前严格校验，避免2/大整数伪装。
    const bool emergency_latched =
        controller->tracking.emergency_stop_latched();
    if (config->emergency_stop_requested > 1U && !emergency_latched) {
        (void)controller->tracking.record_rejected_update(
            JointTrackingStatus::invalid_config);
        from_cpp_diagnostics(controller->tracking.diagnostics(), *diagnostics);
        return WHEEL_LEG_JOINT_TRACKING_INVALID_CONFIG;
    }
    const bool emergency_requested =
        config->emergency_stop_requested == 1U || emergency_latched;
    // 原始无效观测不提前返回：转成无效RobotState送入同一观测故障停车路径。
    // 只有观测本身有效(valid<=1)但原始参考标志非法时才在映射前拒绝且不写动作。
    if (!emergency_requested && observation->valid <= 1U && reference->valid > 1U) {
        (void)controller->tracking.record_rejected_update(
            JointTrackingStatus::invalid_reference);
        from_cpp_diagnostics(controller->tracking.diagnostics(), *diagnostics);
        return WHEEL_LEG_JOINT_TRACKING_INVALID_REFERENCE;
    }
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotObservation raw = to_cpp_observation(*observation);
    RobotState state{};
    if (observation->valid != 1U ||
        !controller->estimator.estimate(raw, robot, now_s, state)) {
        // 构造失败状态以走同一状态机；estimator 失败时不给有效动作路径。
        state = RobotState{};
        state.sequence = observation->sequence;
    }
    RobotAction cpp_action{};
    const JointTrackingStatus status = controller->tracking.update(
        state, to_cpp_reference(*reference), robot, to_cpp_config(*config),
        cpp_action);
    if (controller->tracking.diagnostics().action_written) {
        from_cpp_action(cpp_action, *action);
    }
    from_cpp_diagnostics(controller->tracking.diagnostics(), *diagnostics);
    return static_cast<int>(status);
}
