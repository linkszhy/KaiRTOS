#include "controllers/wheelleg/joint_tracking.hpp"

#include "controllers/wheelleg/robot_topology.hpp"

#include <algorithm>
#include <cmath>

namespace kairtos::wheelleg {
namespace {

/// @brief 判断单精度输入是否为有限值。
/// @param value 待检查值。
/// @return 非NaN且非无穷时返回 true。
bool finite(double value) noexcept {
    return std::isfinite(value) != 0;
}

/// @brief 检查12-DOF RobotConfig的拓扑、执行器模式和约束是否适合轨迹跟踪。
/// @param config 待检查统一配置。
/// @return 8个位置模式腿关节、4个速度模式轮及全部数值合法时返回 true。
bool valid_tracking_robot_config(const RobotConfig& config) noexcept {
    if (config.joint_count != kJointCount12 || !valid_robot_topology(config) ||
        !finite(config.control_period_s) || config.control_period_s <= 0.0 ||
        !finite(config.observation_timeout_s) || config.observation_timeout_s <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        const bool wheel = i >= 2U * kLegCount;
        if (!finite(joint.zero_offset_rad) || !finite(joint.max_torque_nm) ||
            joint.max_torque_nm <= 0.0 || !finite(joint.max_velocity_rad_s) ||
            joint.max_velocity_rad_s <= 0.0 ||
            !finite(config.default_joint_positions_rad[i]) ||
            (joint.direction != 1 && joint.direction != -1)) {
            return false;
        }
        if (wheel) {
            if (joint.control_mode != ActuatorMode::velocity) {
                return false;
            }
        } else {
            if (joint.control_mode != ActuatorMode::position ||
                !joint.has_position_limit || !finite(joint.lower_rad) ||
                !finite(joint.upper_rad) || joint.lower_rad > joint.upper_rad) {
                return false;
            }
        }
    }
    return true;
}

/// @brief 检查 JointTrackingConfig 的标量阈值和保护周期数。
/// @param tracking 待检查跟踪配置。
/// @return 全部正有限且保护周期>=1时返回 true。
bool valid_tracking_parameters(const JointTrackingConfig& tracking) noexcept {
    return finite(tracking.max_joint_speed_rad_s) &&
        tracking.max_joint_speed_rad_s > 0.0 &&
        finite(tracking.max_wheel_speed_rad_s) &&
        tracking.max_wheel_speed_rad_s > 0.0 &&
        finite(tracking.max_command_rate_rad_s) &&
        tracking.max_command_rate_rad_s > 0.0 &&
        finite(tracking.max_tracking_position_error_rad) &&
        tracking.max_tracking_position_error_rad > 0.0 &&
        finite(tracking.max_tracking_velocity_error_rad_s) &&
        tracking.max_tracking_velocity_error_rad_s > 0.0 &&
        tracking.max_tracking_error_cycles >= 1U &&
        tracking.max_reference_loss_cycles >= 1U &&
        tracking.max_observation_loss_cycles >= 1U;
}

/// @brief 检查 RobotState 有效标志、12-DOF长度、全部数值有限且年龄非负。
/// @param state 待检查统一状态。
/// @return 可直接用于跟踪计算时返回 true。
bool finite_tracking_state(const RobotState& state) noexcept {
    if (!state.valid || state.joint_count != kJointCount12 ||
        !finite(state.sample_time_s) || !finite(state.age_s) ||
        state.age_s < -1e-9) {
        return false;
    }
    for (double value : state.base_position_m) {
        if (!finite(value)) {
            return false;
        }
    }
    double quaternion_norm2 = 0.0;
    for (double value : state.base_quaternion_wxyz) {
        if (!finite(value)) {
            return false;
        }
        quaternion_norm2 += value * value;
    }
    if (!finite(quaternion_norm2) || quaternion_norm2 < 1e-24) {
        return false;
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

}  // namespace

/// @brief 把跟踪状态码转换为固定生命周期英文名称。
/// @param status 待转换状态码。
/// @return 稳定英文名；未知数值返回 "unknown"。
const char* joint_tracking_status_name(JointTrackingStatus status) noexcept {
    switch (status) {
        case JointTrackingStatus::ok: return "ok";
        case JointTrackingStatus::invalid_config: return "invalid_config";
        case JointTrackingStatus::invalid_state: return "invalid_state";
        case JointTrackingStatus::stale_observation: return "stale_observation";
        case JointTrackingStatus::invalid_reference: return "invalid_reference";
        case JointTrackingStatus::reference_unavailable: return "reference_unavailable";
        case JointTrackingStatus::joint_target_out_of_range:
            return "joint_target_out_of_range";
        case JointTrackingStatus::joint_velocity_limit_exceeded:
            return "joint_velocity_limit_exceeded";
        case JointTrackingStatus::wheel_velocity_limit_exceeded:
            return "wheel_velocity_limit_exceeded";
        case JointTrackingStatus::command_rate_exceeded: return "command_rate_exceeded";
        case JointTrackingStatus::tracking_error_exceeded: return "tracking_error_exceeded";
        case JointTrackingStatus::emergency_stop: return "emergency_stop";
        case JointTrackingStatus::numeric_error: return "numeric_error";
        case JointTrackingStatus::invalid_argument: return "invalid_argument";
        case JointTrackingStatus::persistent_reference_loss:
            return "persistent_reference_loss";
        case JointTrackingStatus::persistent_observation_loss:
            return "persistent_observation_loss";
        case JointTrackingStatus::rearm_in_progress:
            return "rearm_in_progress";
    }
    return "unknown";
}

/// @brief 从单腿 TrajectoryStepResult 生成12-DOF关节参考。
/// @param config 12-DOF配置，提供默认站姿与固定轮/其他腿参考。
/// @param leg_index 0..3 对应FL/FR/RL/RR。
/// @param step 轨迹步骤结果；仅 ok/finished 且 IK ok 时参考有效。
/// @param reference 输出参考；无效时仍写入joint_count和valid=false。
/// @return 配置/腿号合法且参考可用的返回 true。
bool make_joint_reference_from_trajectory_step(
    const RobotConfig& config,
    std::uint32_t leg_index,
    const TrajectoryStepResult& step,
    JointReference& reference
) noexcept {
    reference = JointReference{};
    if (!valid_tracking_robot_config(config)) {
        return false;
    }
    reference.joint_count = static_cast<std::uint32_t>(config.joint_count);
    reference.valid = false;
    if (leg_index >= kLegCount) {
        return false;
    }
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        reference.position_rad[i] = config.default_joint_positions_rad[i];
    }
    const bool step_ok =
        step.status == TrajectoryStatus::ok ||
        step.status == TrajectoryStatus::finished;
    if (!step_ok || step.ik.status != IKStatus::ok) {
        return false;
    }
    const std::size_t hip_index = 2U * static_cast<std::size_t>(leg_index);
    const std::size_t knee_index = hip_index + 1U;
    reference.position_rad[hip_index] = step.ik.hip_angle_rad;
    reference.position_rad[knee_index] = step.ik.knee_angle_rad;
    reference.velocity_rad_s[hip_index] = step.hip_velocity_rad_s;
    reference.velocity_rad_s[knee_index] = step.knee_velocity_rad_s;
    reference.valid = true;
    return true;
}

/// @brief 清除跟踪历史、误差计数、急停/保护锁存与诊断。
void JointTrackingController::reset() noexcept {
    const bool needs_rearm = emergency_stop_latched_ ||
        tracking_error_latched_ || reference_loss_latched_ ||
        observation_loss_latched_ || has_held_target_ ||
        rearm_required_ || rearm_active_;
    diagnostics_ = JointTrackingDiagnostics{};
    last_command_position_rad_.fill(0.0);
    held_position_rad_.fill(0.0);
    rearm_start_position_rad_.fill(0.0);
    rearm_target_position_rad_.fill(0.0);
    consecutive_error_cycles_ = 0U;
    consecutive_reference_loss_cycles_ = 0U;
    consecutive_observation_loss_cycles_ = 0U;
    has_last_command_ = false;
    has_held_target_ = false;
    tracking_error_latched_ = false;
    emergency_stop_latched_ = false;
    reference_loss_latched_ = false;
    observation_loss_latched_ = false;
    rearm_elapsed_cycles_ = 0U;
    rearm_total_cycles_ = 0U;
    rearm_required_ = needs_rearm;
    rearm_active_ = false;
}

/// @brief 锁存急停请求；只由 reset 清除。
void JointTrackingController::request_emergency_stop() noexcept {
    emergency_stop_latched_ = true;
}

/// @return 急停是否锁存。
bool JointTrackingController::emergency_stop_latched() const noexcept {
    return emergency_stop_latched_;
}

/// @return 故障reset后是否需要显式平滑重使能。
bool JointTrackingController::rearm_required() const noexcept {
    return rearm_required_;
}

/// @return 最近一次更新的诊断只读引用。
const JointTrackingDiagnostics& JointTrackingController::diagnostics() const noexcept {
    return diagnostics_;
}

/// @brief 从有效实际位置锁存一次保持目标；已有锁存目标时保持原值不跟随重力漂移。
/// @param state 已校验有效且未过期的当前状态。
/// @param config 已校验的12-DOF配置。
void JointTrackingController::latch_hold_target(
    const RobotState& state,
    const RobotConfig& config
) noexcept {
    if (has_held_target_) {
        return;
    }
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        if (joint.control_mode == ActuatorMode::position) {
            held_position_rad_[i] = std::clamp(
                state.joint_positions_rad[i], joint.lower_rad, joint.upper_rad);
        }
    }
    has_held_target_ = true;
}

/// @brief 无可信当前观测时锁存上一有效指令或默认站姿作为一次保持目标。
/// @param config 已校验的12-DOF配置。
void JointTrackingController::latch_fallback_hold_target(
    const RobotConfig& config
) noexcept {
    if (has_held_target_) {
        return;
    }
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        if (joint.control_mode == ActuatorMode::position) {
            const double candidate = has_last_command_
                ? last_command_position_rad_[i]
                : config.default_joint_positions_rad[i];
            held_position_rad_[i] = std::clamp(
                candidate, joint.lower_rad, joint.upper_rad);
        }
    }
    has_held_target_ = true;
}

/// @brief 用一次性锁存的保持目标生成腿部位置保持、4轮速度0动作。
/// @param state 当前状态，仅用于动作sequence。
/// @param config 已校验的12-DOF配置。
/// @param action 写入的保持动作。
void JointTrackingController::write_hold_command(
    const RobotState& state,
    const RobotConfig& config,
    RobotAction& action
) noexcept {
    RobotAction hold{};
    hold.command_sequence = state.sequence;
    hold.joint_count = static_cast<std::uint32_t>(config.joint_count);
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        if (joint.control_mode == ActuatorMode::position) {
            hold.position_rad[i] = held_position_rad_[i];
            last_command_position_rad_[i] = held_position_rad_[i];
        } else if (joint.control_mode == ActuatorMode::velocity) {
            hold.velocity_rad_s[i] = 0.0;
        }
    }
    has_last_command_ = true;
    action = hold;
}

/// @brief 锁存/复用保持目标，写保持动作，设置action_written与一致诊断后返回状态。
/// @param diag 本周期局部诊断。
/// @param state 已校验有效的当前状态。
/// @param config 已校验的12-DOF配置。
/// @param action 写入安全保持动作。
/// @param status 明确失败状态。
/// @return 原样返回status。
JointTrackingStatus JointTrackingController::hold_and_return(
    JointTrackingDiagnostics& diag,
    const RobotState& state,
    const RobotConfig& config,
    RobotAction& action,
    JointTrackingStatus status
) noexcept {
    latch_hold_target(state, config);
    write_hold_command(state, config, action);
    diag.hold_target_latched = has_held_target_;
    diag.action_written = true;
    diag.last_status = status;
    diagnostics_ = diag;
    return status;
}

/// @brief 记录C ABI解析前拒绝的输入，递增计数并统一诊断状态，不写动作。
/// @param status C ABI返回的明确状态。
/// @return 原样返回status。
JointTrackingStatus JointTrackingController::record_rejected_update(
    JointTrackingStatus status
) noexcept {
    JointTrackingDiagnostics diag{};
    diag.update_count = diagnostics_.update_count + 1U;
    diag.last_status = status;
    diag.consecutive_tracking_error_cycles = consecutive_error_cycles_;
    diag.tracking_error_latched = tracking_error_latched_;
    diag.emergency_stop_latched = emergency_stop_latched_;
    diag.reference_loss_latched = reference_loss_latched_;
    diag.consecutive_reference_loss_cycles = consecutive_reference_loss_cycles_;
    diag.observation_loss_latched = observation_loss_latched_;
    diag.consecutive_observation_loss_cycles = consecutive_observation_loss_cycles_;
    diag.hold_target_latched = has_held_target_;
    diag.action_written = false;
    diagnostics_ = diag;
    return status;
}

/// @brief 执行一个控制周期的状态/参考校验、误差计算、保护和动作生成。
/// @param state 已估计的12-DOF RobotState。
/// @param reference 12-DOF关节/轮目标参考。
/// @param config 12-DOF RobotConfig。
/// @param tracking 跟踪约束/保护配置。
/// @param action 成功写目标；参考/限位/保护失败、观测超时与急停写锁存保持/轮速0；无效配置/状态不改动作。
/// @return ok 或明确 JointTrackingStatus。
JointTrackingStatus JointTrackingController::update(
    const RobotState& state,
    const JointReference& reference,
    const RobotConfig& config,
    const JointTrackingConfig& tracking,
    RobotAction& action
) noexcept {
    JointTrackingDiagnostics diag{};
    diag.update_count = diagnostics_.update_count + 1U;
    diag.last_status = JointTrackingStatus::invalid_config;
    diag.consecutive_tracking_error_cycles = consecutive_error_cycles_;
    diag.tracking_error_latched = tracking_error_latched_;
    diag.emergency_stop_latched = emergency_stop_latched_;
    diag.reference_loss_latched = reference_loss_latched_;
    diag.consecutive_reference_loss_cycles = consecutive_reference_loss_cycles_;
    diag.observation_loss_latched = observation_loss_latched_;
    diag.consecutive_observation_loss_cycles = consecutive_observation_loss_cycles_;
    diag.hold_target_latched = has_held_target_;
    diag.action_written = false;
    if (tracking.emergency_stop_requested) {
        emergency_stop_latched_ = true;
    }
    // 急停先于普通跟踪参数/机器人配置校验和观测valid/age处理；即使参数非法或观测失效，
    // 也用可信机器人默认布局、已锁存目标/上一有效指令/默认站姿三选一下发腿保持+四轮0。
    if (emergency_stop_latched_) {
        const RobotConfig emergency_robot = valid_tracking_robot_config(config)
            ? config
            : make_wheelleg_12dof_config();
        const bool state_usable = finite_tracking_state(state) &&
            state.age_s <= emergency_robot.observation_timeout_s + 1e-12;
        if (!has_held_target_) {
            if (state_usable) {
                latch_hold_target(state, emergency_robot);
            } else {
                latch_fallback_hold_target(emergency_robot);
            }
        }
        write_hold_command(state, emergency_robot, action);
        diag.emergency_stop_latched = true;
        diag.hold_target_latched = has_held_target_;
        diag.action_written = true;
        diag.last_status = JointTrackingStatus::emergency_stop;
        diagnostics_ = diag;
        return JointTrackingStatus::emergency_stop;
    }
    if (!valid_tracking_robot_config(config) ||
        !valid_tracking_parameters(tracking)) {
        diagnostics_ = diag;
        return JointTrackingStatus::invalid_config;
    }
    if (observation_loss_latched_) {
        if (!has_held_target_) {
            latch_fallback_hold_target(config);
        }
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::persistent_observation_loss);
    }
    const bool state_valid = finite_tracking_state(state);
    if (!state_valid || state.age_s > config.observation_timeout_s + 1e-12) {
        // 无效观测（valid=false/NaN/结构错误）和过期观测统一进入观测故障保护：
        // 停车目标只取最后有效指令/默认站姿，绝不取损坏或过期状态的关节位置。
        ++consecutive_observation_loss_cycles_;
        diag.consecutive_observation_loss_cycles = consecutive_observation_loss_cycles_;
        if (!has_held_target_) {
            latch_fallback_hold_target(config);
        }
        if (consecutive_observation_loss_cycles_ >= tracking.max_observation_loss_cycles) {
            observation_loss_latched_ = true;
            diag.observation_loss_latched = true;
            return hold_and_return(
                diag, state, config, action,
                JointTrackingStatus::persistent_observation_loss);
        }
        return hold_and_return(
            diag, state, config, action,
            state_valid
                ? JointTrackingStatus::stale_observation
                : JointTrackingStatus::invalid_state);
    }
    consecutive_observation_loss_cycles_ = 0U;
    diag.consecutive_observation_loss_cycles = 0U;
    if (tracking_error_latched_) {
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::tracking_error_exceeded);
    }
    if (reference_loss_latched_) {
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::persistent_reference_loss);
    }

    bool reference_finite =
        reference.joint_count == config.joint_count && reference.valid;
    if (reference_finite) {
        for (std::size_t i = 0; i < config.joint_count; ++i) {
            if (!finite(reference.position_rad[i]) ||
                !finite(reference.velocity_rad_s[i])) {
                reference_finite = false;
                break;
            }
        }
    }
    if (!reference_finite) {
        if (!has_held_target_) {
            // 参考丢失时最可信的保持目标是上一有效指令；没有历史指令才退回默认站姿。
            latch_fallback_hold_target(config);
        }
        const JointTrackingStatus short_status = !reference.valid
            ? JointTrackingStatus::reference_unavailable
            : JointTrackingStatus::invalid_reference;
        ++consecutive_reference_loss_cycles_;
        diag.consecutive_reference_loss_cycles = consecutive_reference_loss_cycles_;
        if (consecutive_reference_loss_cycles_ >= tracking.max_reference_loss_cycles) {
            reference_loss_latched_ = true;
            diag.reference_loss_latched = true;
            return hold_and_return(
                diag, state, config, action,
                JointTrackingStatus::persistent_reference_loss);
        }
        return hold_and_return(diag, state, config, action, short_status);
    }
    consecutive_reference_loss_cycles_ = 0U;
    diag.consecutive_reference_loss_cycles = 0U;

    bool joint_target_valid = true;
    bool joint_speed_valid = true;
    bool wheel_speed_valid = true;
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const double ref_velocity = reference.velocity_rad_s[i];
        const double ref_position = reference.position_rad[i];
        diag.max_reference_velocity_rad_s = std::max(
            diag.max_reference_velocity_rad_s, std::abs(ref_velocity));
        const double velocity_error =
            ref_velocity - state.joint_velocities_rad_s[i];
        diag.velocity_error_rad_s[i] = velocity_error;
        diag.max_velocity_error_rad_s = std::max(
            diag.max_velocity_error_rad_s, std::abs(velocity_error));
        const JointConfig& joint = config.joints[i];
        if (i < 2U * kLegCount) {
            const double position_error =
                ref_position - state.joint_positions_rad[i];
            diag.position_error_rad[i] = position_error;
            diag.max_position_error_rad = std::max(
                diag.max_position_error_rad, std::abs(position_error));
            if (ref_position < joint.lower_rad - 1e-12 ||
                ref_position > joint.upper_rad + 1e-12) {
                joint_target_valid = false;
            }
            const double speed_limit = std::min(
                tracking.max_joint_speed_rad_s, joint.max_velocity_rad_s);
            if (std::abs(ref_velocity) > speed_limit + 1e-12) {
                joint_speed_valid = false;
            }
        } else {
            const double speed_limit = std::min(
                tracking.max_wheel_speed_rad_s, joint.max_velocity_rad_s);
            diag.max_wheel_velocity_rad_s = std::max(
                diag.max_wheel_velocity_rad_s, std::abs(ref_velocity));
            if (std::abs(ref_velocity) > speed_limit + 1e-12) {
                wheel_speed_valid = false;
            }
        }
    }
    if (!finite(diag.max_position_error_rad) ||
        !finite(diag.max_velocity_error_rad_s) ||
        !finite(diag.max_reference_velocity_rad_s) ||
        !finite(diag.max_wheel_velocity_rad_s)) {
        return hold_and_return(
            diag, state, config, action, JointTrackingStatus::numeric_error);
    }
    if (!joint_target_valid) {
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::joint_target_out_of_range);
    }
    if (!joint_speed_valid) {
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::joint_velocity_limit_exceeded);
    }
    if (!wheel_speed_valid) {
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::wheel_velocity_limit_exceeded);
    }

    const bool error_exceeded =
        diag.max_position_error_rad > tracking.max_tracking_position_error_rad ||
        diag.max_velocity_error_rad_s > tracking.max_tracking_velocity_error_rad_s;
    if (rearm_required_) {
        if (!rearm_active_) {
            rearm_active_ = true;
            rearm_elapsed_cycles_ = 0U;
            double required_cycles = 1.0;
            for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
                const JointConfig& joint = config.joints[i];
                const double start = std::clamp(
                    state.joint_positions_rad[i], joint.lower_rad, joint.upper_rad);
                rearm_start_position_rad_[i] = start;
                rearm_target_position_rad_[i] = reference.position_rad[i];
                const double allowed_rate = std::min(
                    tracking.max_command_rate_rad_s,
                    std::min(tracking.max_joint_speed_rad_s, joint.max_velocity_rad_s));
                // 三次平滑插值s(u)=3u²−2u³的峰值斜率1.5；预留1.6余量保证
                // 所有离散周期命令变化率均不超过允许值。
                const double per_cycle_capacity =
                    allowed_rate * config.control_period_s / 1.6;
                const double delta = std::abs(
                    rearm_target_position_rad_[i] - rearm_start_position_rad_[i]);
                if (per_cycle_capacity > 0.0) {
                    required_cycles = std::max(
                        required_cycles, delta / per_cycle_capacity);
                }
            }
            rearm_total_cycles_ = static_cast<std::uint32_t>(
                std::ceil(required_cycles));
            if (rearm_total_cycles_ < 1U) {
                rearm_total_cycles_ = 1U;
            }
        }
        if (error_exceeded) {
            ++consecutive_error_cycles_;
        } else {
            consecutive_error_cycles_ = 0U;
        }
        diag.consecutive_tracking_error_cycles = consecutive_error_cycles_;
        if (consecutive_error_cycles_ >= tracking.max_tracking_error_cycles) {
            tracking_error_latched_ = true;
            diag.tracking_error_latched = true;
            return hold_and_return(
                diag, state, config, action,
                JointTrackingStatus::tracking_error_exceeded);
        }
        std::array<double, kMaxJointCount> candidate_positions{};
        auto compute_candidate = [&](double progress) noexcept {
            const double blend = progress * progress * (3.0 - 2.0 * progress);
            for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
                candidate_positions[i] = rearm_start_position_rad_[i] + blend *
                    (rearm_target_position_rad_[i] - rearm_start_position_rad_[i]);
            }
        };
        auto exceeds_current_rate = [&]() noexcept {
            for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
                const double previous = has_last_command_
                    ? last_command_position_rad_[i]
                    : rearm_start_position_rad_[i];
                const JointConfig& joint = config.joints[i];
                const double allowed_rate = std::min(
                    tracking.max_command_rate_rad_s,
                    std::min(tracking.max_joint_speed_rad_s, joint.max_velocity_rad_s));
                if (std::abs(candidate_positions[i] - previous) >
                    allowed_rate * config.control_period_s + 1e-12) {
                    return true;
                }
            }
            return false;
        };
        ++rearm_elapsed_cycles_;
        std::uint32_t elapsed_cycles =
            std::min(rearm_elapsed_cycles_, rearm_total_cycles_);
        compute_candidate(static_cast<double>(elapsed_cycles) /
            static_cast<double>(rearm_total_cycles_));
        if (exceeds_current_rate()) {
            // 恢复期间限速可能被外部动态收紧：以当前上一有效指令为新起点，
            // 用当前每关节允许率重新规划剩余三次平滑轨迹并校验本周期输出。
            for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
                rearm_start_position_rad_[i] = has_last_command_
                    ? last_command_position_rad_[i]
                    : rearm_start_position_rad_[i];
            }
            double required_cycles = 1.0;
            for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
                const JointConfig& joint = config.joints[i];
                const double allowed_rate = std::min(
                    tracking.max_command_rate_rad_s,
                    std::min(tracking.max_joint_speed_rad_s, joint.max_velocity_rad_s));
                const double per_cycle_capacity =
                    allowed_rate * config.control_period_s / 1.6;
                const double delta = std::abs(
                    rearm_target_position_rad_[i] - rearm_start_position_rad_[i]);
                if (per_cycle_capacity > 0.0) {
                    required_cycles = std::max(
                        required_cycles, delta / per_cycle_capacity);
                }
            }
            rearm_total_cycles_ = static_cast<std::uint32_t>(
                std::ceil(required_cycles));
            if (rearm_total_cycles_ < 1U) {
                rearm_total_cycles_ = 1U;
            }
            rearm_elapsed_cycles_ = 1U;
            elapsed_cycles = 1U;
            compute_candidate(1.0 / static_cast<double>(rearm_total_cycles_));
            if (exceeds_current_rate()) {
                diag.last_status = JointTrackingStatus::numeric_error;
                diagnostics_ = diag;
                return JointTrackingStatus::numeric_error;
            }
        }
        RobotAction result{};
        result.command_sequence = state.sequence;
        result.joint_count = static_cast<std::uint32_t>(config.joint_count);
        for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
            const double previous = has_last_command_
                ? last_command_position_rad_[i]
                : rearm_start_position_rad_[i];
            const double next = candidate_positions[i];
            result.position_rad[i] = next;
            last_command_position_rad_[i] = next;
            const double step = std::abs(next - previous);
            diag.max_command_step_rad = std::max(diag.max_command_step_rad, step);
            diag.max_command_rate_rad_s = std::max(
                diag.max_command_rate_rad_s, step / config.control_period_s);
        }
        for (std::size_t i = 2U * kLegCount; i < config.joint_count; ++i) {
            result.velocity_rad_s[i] = 0.0;
        }
        if (!finite(diag.max_command_step_rad) ||
            !finite(diag.max_command_rate_rad_s)) {
            return hold_and_return(
                diag, state, config, action, JointTrackingStatus::numeric_error);
        }
        action = result;
        has_last_command_ = true;
        has_held_target_ = false;
        held_position_rad_.fill(0.0);
        diag.hold_target_latched = false;
        diag.action_written = true;
        if (elapsed_cycles == rearm_total_cycles_ && !error_exceeded) {
            rearm_required_ = false;
            rearm_active_ = false;
            rearm_elapsed_cycles_ = 0U;
            rearm_total_cycles_ = 0U;
            diag.last_status = JointTrackingStatus::ok;
            diagnostics_ = diag;
            return JointTrackingStatus::ok;
        }
        diag.last_status = JointTrackingStatus::rearm_in_progress;
        diagnostics_ = diag;
        return JointTrackingStatus::rearm_in_progress;
    }

    bool command_rate_valid = true;
    for (std::size_t i = 0; i < 2U * kLegCount; ++i) {
        const double previous = has_last_command_
            ? last_command_position_rad_[i]
            : state.joint_positions_rad[i];
        const double step = std::abs(reference.position_rad[i] - previous);
        const double rate = step / config.control_period_s;
        diag.max_command_step_rad = std::max(diag.max_command_step_rad, step);
        diag.max_command_rate_rad_s = std::max(diag.max_command_rate_rad_s, rate);
        const JointConfig& joint = config.joints[i];
        const double allowed_rate = std::min(
            tracking.max_command_rate_rad_s,
            std::min(tracking.max_joint_speed_rad_s, joint.max_velocity_rad_s));
        if (rate > allowed_rate + 1e-12) {
            command_rate_valid = false;
        }
    }
    if (!finite(diag.max_command_step_rad) ||
        !finite(diag.max_command_rate_rad_s)) {
        return hold_and_return(
            diag, state, config, action, JointTrackingStatus::numeric_error);
    }
    if (!command_rate_valid) {
        return hold_and_return(
            diag, state, config, action, JointTrackingStatus::command_rate_exceeded);
    }

    if (error_exceeded) {
        ++consecutive_error_cycles_;
    } else {
        consecutive_error_cycles_ = 0U;
    }
    diag.consecutive_tracking_error_cycles = consecutive_error_cycles_;
    if (consecutive_error_cycles_ >= tracking.max_tracking_error_cycles) {
        tracking_error_latched_ = true;
        diag.tracking_error_latched = true;
        return hold_and_return(
            diag, state, config, action,
            JointTrackingStatus::tracking_error_exceeded);
    }

    RobotAction result{};
    result.command_sequence = state.sequence;
    result.joint_count = static_cast<std::uint32_t>(config.joint_count);
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        const JointConfig& joint = config.joints[i];
        if (joint.control_mode == ActuatorMode::position) {
            result.position_rad[i] = reference.position_rad[i];
            last_command_position_rad_[i] = reference.position_rad[i];
        } else if (joint.control_mode == ActuatorMode::velocity) {
            result.velocity_rad_s[i] = reference.velocity_rad_s[i];
        }
    }
    has_last_command_ = true;
    has_held_target_ = false;
    held_position_rad_.fill(0.0);
    action = result;
    diag.hold_target_latched = false;
    diag.action_written = true;
    diag.last_status = JointTrackingStatus::ok;
    diagnostics_ = diag;
    return JointTrackingStatus::ok;
}

/// @brief 从单腿轨迹步骤构造 JointReference 后执行同一个跟踪周期。
/// @param state 当前 RobotState。
/// @param leg_index 0..3 对应轨迹作用的腿。
/// @param step 轨迹执行器结果。
/// @param config 12-DOF RobotConfig。
/// @param tracking 跟踪配置。
/// @param action 成功写动作；轨迹/IK失败写当前位置保持动作。
/// @return ok 或明确状态（轨迹/IK无有效参考时为 reference_unavailable）。
JointTrackingStatus JointTrackingController::update_from_trajectory_step(
    const RobotState& state,
    std::uint32_t leg_index,
    const TrajectoryStepResult& step,
    const RobotConfig& config,
    const JointTrackingConfig& tracking,
    RobotAction& action
) noexcept {
    JointReference reference{};
    make_joint_reference_from_trajectory_step(config, leg_index, step, reference);
    return update(state, reference, config, tracking, action);
}

}  // namespace kairtos::wheelleg
