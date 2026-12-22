#include "controllers/wheelleg/velocity_controller.hpp"

#include <algorithm>
#include <cmath>

namespace kairtos::wheelleg {
namespace {

/// 判断单个浮点量是否为有限值。
/// @param value 待检查数值。
/// @return 非 NaN 且非正负无穷时返回 true。
bool finite(double value) noexcept {
    return std::isfinite(value) != 0;
}

/// 检查速度模式所需的基本标量配置。
/// @param config 待检查机器人配置。
/// @return 半径、增益、限幅、周期与超时都合法时返回 true。
bool valid_scalar_config(const RobotConfig& config) noexcept {
    return finite(config.wheel_radius_m) && config.wheel_radius_m > 0.0 &&
        finite(config.velocity_kp) && config.velocity_kp >= 0.0 &&
        finite(config.correction_limit_rad_s) &&
        config.correction_limit_rad_s >= 0.0 &&
        finite(config.wheel_speed_limit_rad_s) &&
        config.wheel_speed_limit_rad_s > 0.0 &&
        finite(config.control_period_s) && config.control_period_s > 0.0 &&
        finite(config.observation_timeout_s) &&
        config.observation_timeout_s > 0.0;
}

/// 检查全部会影响状态估计和速度反馈的数值。
/// @param state 待检查状态。
/// @return 必用字段全部有限时返回 true。
bool finite_state(const RobotState& state) noexcept {
    if (!finite(state.sample_time_s) || !finite(state.age_s)) {
        return false;
    }
    for (double value : state.base_position_m) {
        if (!finite(value)) {
            return false;
        }
    }
    for (double value : state.base_quaternion_wxyz) {
        if (!finite(value)) {
            return false;
        }
    }
    for (double value : state.base_linear_velocity_body_mps) {
        if (!finite(value)) {
            return false;
        }
    }
    for (double value : state.base_angular_velocity_rad_s) {
        if (!finite(value)) {
            return false;
        }
    }
    if (!finite(state.roll_rad) || !finite(state.pitch_rad) ||
        !finite(state.yaw_rad)) {
        return false;
    }
    for (std::size_t i = 0; i < state.joint_count; ++i) {
        if (!finite(state.joint_positions_rad[i]) ||
            !finite(state.joint_velocities_rad_s[i]) ||
            !finite(state.joint_torques_nm[i])) {
            return false;
        }
    }
    return true;
}

/// 检查运动指令并提取当前速度控制器实际支持的前向目标。
/// @param command 上层运动指令。
/// @param target_vx_mps 成功时写入目标前向速度，单位 m/s。
/// @return ok、invalid_command 或 unsupported_command。
ControlStatus command_target_vx(
    const MotionCommand& command,
    double& target_vx_mps
) noexcept {
    for (double value : command.body_velocity_mps) {
        if (!finite(value)) {
            return ControlStatus::invalid_command;
        }
    }
    if (!finite(command.yaw_rate_rad_s)) {
        return ControlStatus::invalid_command;
    }
    if (command.mode == MotionMode::idle) {
        target_vx_mps = 0.0;
        return ControlStatus::ok;
    }
    if (command.mode != MotionMode::body_velocity) {
        return ControlStatus::unsupported_command;
    }
    // 当前阶段只做直线速度控制；横向/垂向速度和偏航请求不能被静默忽略。
    if (command.body_velocity_mps[1] != 0.0 ||
        command.body_velocity_mps[2] != 0.0 ||
        command.yaw_rate_rad_s != 0.0) {
        return ControlStatus::unsupported_command;
    }
    target_vx_mps = command.emergency_stop ? 0.0 : command.body_velocity_mps[0];
    return ControlStatus::ok;
}

}  // namespace

/// @brief 验证统一速度控制器所需的本体/执行器/控制配置。
/// @param config 待检查 RobotConfig。
/// @return 12 或 16 个主动关节、模式匹配且全部参数合法时返回 true。
bool valid_velocity_config(const RobotConfig& config) noexcept {
    if (!valid_scalar_config(config) ||
        (config.joint_count != kJointCount12 &&
         config.joint_count != kJointCount16)) {
        return false;
    }
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        const bool wheel = i >= config.joint_count - kRobotWheelCount;
        if (joint.id != i || joint.name == nullptr ||
            !finite(joint.zero_offset_rad) ||
            !finite(joint.max_torque_nm) || joint.max_torque_nm <= 0.0 ||
            !finite(joint.max_velocity_rad_s) ||
            joint.max_velocity_rad_s <= 0.0 ||
            !finite(config.default_joint_positions_rad[i])) {
            return false;
        }
        if (joint.direction != 1 && joint.direction != -1) {
            return false;
        }
        if (joint.has_position_limit &&
            (!finite(joint.lower_rad) || !finite(joint.upper_rad) ||
             joint.lower_rad > joint.upper_rad)) {
            return false;
        }
        if (wheel) {
            if (joint.role != JointRole::wheel ||
                joint.control_mode != ActuatorMode::velocity) {
                return false;
            }
        } else if (joint.control_mode != ActuatorMode::position) {
            return false;
        }
    }
    return true;
}

/// @brief 验证估计状态有效、数值有限且观测未超时。
/// @param state 待检查估计状态。
/// @param config 提供 joint_count 与 observation_timeout_s 的配置。
/// @return ok、invalid_state 或 stale_observation。
ControlStatus validate_velocity_state(
    const RobotState& state,
    const RobotConfig& config
) noexcept {
    if (!state.valid || state.joint_count != config.joint_count ||
        state.joint_count == 0 || state.joint_count > kMaxJointCount ||
        !finite_state(state) || state.age_s < 0.0) {
        return ControlStatus::invalid_state;
    }
    if (state.age_s > config.observation_timeout_s + 1e-12) {
        return ControlStatus::stale_observation;
    }
    return ControlStatus::ok;
}

/// @brief 清空最近一次速度控制诊断量。
void VelocityController::reset() noexcept {
    diagnostics_ = VelocityControlDiagnostics{};
}

/// @brief 用统一输入接口执行速度控制律，成功才写 action。
/// @param state 已估计状态，包含 age_s 和机体系前进速度。
/// @param command 运动命令；支持 idle、body_velocity 和急停。
/// @param config 本轮使用的 12/16-DOF 配置及增益。
/// @param action 成功时写入位置/速度目标；失败时保持不变。
/// @return 统一控制状态码。
ControlStatus VelocityController::update(
    const RobotState& state,
    const MotionCommand& command,
    const RobotConfig& config,
    RobotAction& action
) noexcept {
    diagnostics_ = VelocityControlDiagnostics{};
    if (!valid_velocity_config(config)) {
        return ControlStatus::invalid_config;
    }
    const ControlStatus state_status = validate_velocity_state(state, config);
    if (state_status != ControlStatus::ok) {
        return state_status;
    }

    double target_vx_mps = 0.0;
    const ControlStatus command_status =
        command_target_vx(command, target_vx_mps);
    if (command_status != ControlStatus::ok) {
        return command_status;
    }

    const double feedforward_rad_s =
        target_vx_mps / config.wheel_radius_m;
    const double observed_vx_mps = state.base_linear_velocity_body_mps[0];
    const double error_mps = target_vx_mps - observed_vx_mps;
    if (!finite(feedforward_rad_s) || !finite(error_mps)) {
        return ControlStatus::numeric_error;
    }
    const double raw_feedback_rad_s = config.velocity_kp * error_mps;
    if (!finite(raw_feedback_rad_s)) {
        return ControlStatus::numeric_error;
    }
    const double feedback_rad_s = std::clamp(
        raw_feedback_rad_s,
        -config.correction_limit_rad_s,
        config.correction_limit_rad_s
    );
    const double unsaturated_wheel_rad_s =
        feedforward_rad_s + feedback_rad_s;
    if (!finite(unsaturated_wheel_rad_s)) {
        return ControlStatus::numeric_error;
    }
    const double wheel_command_rad_s = std::clamp(
        unsaturated_wheel_rad_s,
        -config.wheel_speed_limit_rad_s,
        config.wheel_speed_limit_rad_s
    );
    if (!finite(wheel_command_rad_s)) {
        return ControlStatus::numeric_error;
    }

    RobotAction result{};
    result.command_sequence = command.sequence;
    result.joint_count = static_cast<std::uint32_t>(config.joint_count);
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        if (joint.control_mode == ActuatorMode::position) {
            result.position_rad[i] = config.default_joint_positions_rad[i];
        } else if (joint.control_mode == ActuatorMode::velocity) {
            result.velocity_rad_s[i] = wheel_command_rad_s;
        }
    }

    VelocityControlDiagnostics diagnostics{};
    diagnostics.target_vx_mps = target_vx_mps;
    diagnostics.observed_vx_mps = observed_vx_mps;
    diagnostics.feedforward_rad_s = feedforward_rad_s;
    diagnostics.feedback_rad_s = feedback_rad_s;
    diagnostics.unsaturated_wheel_rad_s = unsaturated_wheel_rad_s;
    diagnostics.wheel_saturated =
        unsaturated_wheel_rad_s < -config.wheel_speed_limit_rad_s ||
        unsaturated_wheel_rad_s > config.wheel_speed_limit_rad_s;

    action = result;
    diagnostics_ = diagnostics;
    return ControlStatus::ok;
}

}  // namespace kairtos::wheelleg
