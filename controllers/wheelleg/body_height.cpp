#include "controllers/wheelleg/body_height.hpp"

#include "controllers/wheelleg/robot_topology.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kairtos::wheelleg {
namespace {

bool finite(double value) noexcept {
    return std::isfinite(value) != 0;
}

// 累计多次外部时刻差后，恰好等于段长的理论终点可能比 duration 小若干个 ULP。
// D15 在交给严格采样器前只消除这一量级的舍入误差；真实倒退仍由外部时钟检查拒绝。
inline constexpr double kTrajectoryEndpointToleranceUlps = 1024.0;

bool finite_position(const WheelPosition& position) noexcept {
    return finite(position.x) && finite(position.y) && finite(position.z);
}

bool valid_body_config(const BodyHeightConfig& c) noexcept {
    return finite(c.max_up_offset_m) && c.max_up_offset_m >= 0.0 &&
        finite(c.max_down_offset_m) && c.max_down_offset_m >= 0.0 &&
        finite(c.max_vertical_speed_mps) && c.max_vertical_speed_mps > 0.0 &&
        finite(c.max_vertical_acceleration_mps2) &&
        c.max_vertical_acceleration_mps2 > 0.0 &&
        finite(c.control_period_s) && c.control_period_s > 0.0 &&
        finite(c.max_fk_error_m) && c.max_fk_error_m > 0.0;
}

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

bool valid_body_robot_config(const RobotConfig& robot) noexcept {
    if (robot.joint_count != kJointCount12 || robot.hip_abduction_actuated ||
        !valid_robot_topology(robot) ||
        !finite(robot.control_period_s) || robot.control_period_s <= 0.0 ||
        !finite(robot.observation_timeout_s) ||
        robot.observation_timeout_s <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        const JointConfig& joint = robot.joints[i];
        if (!finite(joint.zero_offset_rad) || !finite(joint.max_torque_nm) ||
            joint.max_torque_nm <= 0.0 || !finite(joint.max_velocity_rad_s) ||
            joint.max_velocity_rad_s <= 0.0 ||
            !finite(robot.default_joint_positions_rad[i]) ||
            (joint.direction != 1 && joint.direction != -1)) {
            return false;
        }
        if (i < 2U * kLegCount) {
            if (joint.control_mode != ActuatorMode::position ||
                !joint.has_position_limit || !finite(joint.lower_rad) ||
                !finite(joint.upper_rad) || joint.lower_rad > joint.upper_rad) {
                return false;
            }
        } else if (joint.control_mode != ActuatorMode::velocity) {
            return false;
        }
    }
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        if (!valid_leg_geometry(robot.leg_geometry[leg])) {
            return false;
        }
    }
    return true;
}

bool finite_sample_time(const RobotState& state, const RobotConfig& robot) noexcept {
    return finite(state.sample_time_s) && finite(state.age_s) &&
        state.age_s >= -1e-9 &&
        state.age_s <= robot.observation_timeout_s + 1e-12;
}

/// 规划输入检查；不代替跟踪器对完整状态的校验，只决定本周期是否允许生成候选参考。
bool plausible_planning_state(
    const RobotState& state,
    const RobotConfig& robot
) noexcept {
    if (!state.valid || state.joint_count != kJointCount12 ||
        !finite_sample_time(state, robot)) {
        return false;
    }
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        if (!finite(state.joint_positions_rad[i]) ||
            !finite(state.joint_velocities_rad_s[i])) {
            return false;
        }
    }
    return true;
}

TrajectoryConfig trajectory_config(const BodyHeightConfig& c) noexcept {
    TrajectoryConfig t{};
    t.max_linear_speed_mps = c.max_vertical_speed_mps;
    t.max_linear_acceleration_mps2 = c.max_vertical_acceleration_mps2;
    t.control_period_s = c.control_period_s;
    t.max_joint_speed_rad_s = 12.0;
    t.max_roundtrip_error_m = c.max_fk_error_m;
    t.free_axes_mask = kIKFreeY;
    return t;
}

BodyHeightStatus map_trajectory_status(TrajectoryStatus status) noexcept {
    switch (status) {
        case TrajectoryStatus::ok:
        case TrajectoryStatus::finished:
            return BodyHeightStatus::ok;
        case TrajectoryStatus::limit_exceeded:
            return BodyHeightStatus::trajectory_limit_exceeded;
        case TrajectoryStatus::invalid_time:
            return BodyHeightStatus::invalid_time;
        case TrajectoryStatus::invalid_config:
            return BodyHeightStatus::invalid_config;
        case TrajectoryStatus::invalid_parameter:
            return BodyHeightStatus::invalid_command;
        case TrajectoryStatus::numeric_error:
            return BodyHeightStatus::numeric_error;
        case TrajectoryStatus::ik_failed:
        case TrajectoryStatus::joint_position_limit:
        case TrajectoryStatus::joint_velocity_limit:
        case TrajectoryStatus::roundtrip_error:
        case TrajectoryStatus::initial_pose_mismatch:
            return BodyHeightStatus::ik_failed;
    }
    return BodyHeightStatus::numeric_error;
}

BodyHeightStatus map_ik_status(IKStatus status) noexcept {
    switch (status) {
        case IKStatus::ok:
            return BodyHeightStatus::ok;
        case IKStatus::joint_limit:
            return BodyHeightStatus::joint_limit_exceeded;
        case IKStatus::invalid_config:
        case IKStatus::invalid_argument:
            return BodyHeightStatus::invalid_config;
        case IKStatus::invalid_state:
        case IKStatus::stale_state:
            return BodyHeightStatus::invalid_state;
        case IKStatus::numeric_error:
            return BodyHeightStatus::numeric_error;
        default:
            return BodyHeightStatus::ik_failed;
    }
}

struct CandidateResult {
    bool valid = false;
    BodyHeightStatus status = BodyHeightStatus::ok;
    std::array<double, 8> joint_rad{};
    std::array<double, 8> joint_velocity_rad_s{};
    std::array<std::uint8_t, 4> leg_status{};
    std::array<std::uint32_t, 4> iterations{};
    std::uint32_t failed_leg_mask = 0U;
    IKStatus ik_status = IKStatus::ok;
    std::array<WheelPosition, 4> achieved{};
    std::array<double, 4> leg_fk_error_m{};
    std::array<double, 4> leg_y_offset_m{};
    double max_fk_error_m = 0.0;
    double max_y_offset_m = 0.0;
};

BodyHeightStatus evaluate_candidate(
    const RobotState& seed_state,
    const RobotConfig& robot,
    const std::array<WheelPosition, 4>& target_wheels,
    double now_s,
    const BodyHeightConfig& config,
    const JointTrackingConfig& tracking,
    const std::array<double, 8>& previous_joint,
    double last_success_time_s,
    bool has_success,
    CandidateResult& candidate
) noexcept {
    candidate = CandidateResult{};
    std::array<LegIKTarget, 4> targets{};
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        targets[leg].position_m = target_wheels[leg];
        targets[leg].free_axes_mask = kIKFreeY;
    }

    const IKSolverConfig solver{};
    InverseKinematicsResult ik{};
    const IKStatus ik_status = inverse_kinematics(seed_state, robot, targets, solver, ik);
    candidate.ik_status = ik_status;
    if (ik_status != IKStatus::ok) {
        // 整机 IK 失败时不向调用者返回部分解；逐腿探测只填充诊断/失败轮位。
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
            LegIKResult leg_result{};
            const JointConfig& hip = robot.joints[2U * leg];
            const JointConfig& knee = robot.joints[2U * leg + 1U];
            const JointLimits hip_limits{hip.lower_rad, hip.upper_rad};
            const JointLimits knee_limits{knee.lower_rad, knee.upper_rad};
            const IKStatus leg_status = inverse_leg_kinematics(
                robot.leg_geometry[leg], hip_limits, knee_limits, targets[leg],
                previous_joint[2U * leg], previous_joint[2U * leg + 1U],
                solver, leg_result);
            candidate.leg_status[leg] = static_cast<std::uint8_t>(leg_status);
            candidate.iterations[leg] = leg_result.iterations;
            if (leg_status != IKStatus::ok) {
                candidate.failed_leg_mask |= 1U << leg;
            }
        }
        candidate.status = map_ik_status(ik_status);
        return candidate.status;
    }

    bool finite_candidate = true;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        candidate.leg_status[leg] = static_cast<std::uint8_t>(IKStatus::ok);
        candidate.iterations[leg] = ik.legs[leg].iterations;
        candidate.joint_rad[2U * leg] = ik.legs[leg].hip_angle_rad;
        candidate.joint_rad[2U * leg + 1U] = ik.legs[leg].knee_angle_rad;
        if (!finite(ik.legs[leg].hip_angle_rad) ||
            !finite(ik.legs[leg].knee_angle_rad)) {
            finite_candidate = false;
        }
    }
    if (!finite_candidate) {
        candidate.status = BodyHeightStatus::numeric_error;
        return candidate.status;
    }

    bool joint_limit_failed = false;
    bool velocity_failed = false;
    bool fk_failed = false;
    const double dt = has_success
        ? std::min(std::max(now_s - last_success_time_s, 0.0), config.control_period_s)
        : 0.0;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const std::size_t hip_index = 2U * leg;
        const std::size_t knee_index = hip_index + 1U;
        const JointConfig& hip = robot.joints[hip_index];
        const JointConfig& knee = robot.joints[knee_index];
        const double hip_angle = candidate.joint_rad[hip_index];
        const double knee_angle = candidate.joint_rad[knee_index];
        if (hip_angle < hip.lower_rad - 1e-12 ||
            hip_angle > hip.upper_rad + 1e-12 ||
            knee_angle < knee.lower_rad - 1e-12 ||
            knee_angle > knee.upper_rad + 1e-12) {
            joint_limit_failed = true;
            candidate.failed_leg_mask |= 1U << leg;
        }

        const double hip_delta = hip_angle - previous_joint[hip_index];
        const double knee_delta = knee_angle - previous_joint[knee_index];
        double hip_velocity = 0.0;
        double knee_velocity = 0.0;
        if (!finite(hip_delta) || !finite(knee_delta)) {
            candidate.status = BodyHeightStatus::numeric_error;
            return candidate.status;
        }
        if (dt > 0.0) {
            hip_velocity = hip_delta / dt;
            knee_velocity = knee_delta / dt;
        } else if (std::abs(hip_delta) > 1e-12 || std::abs(knee_delta) > 1e-12) {
            // 同一外部时刻或首次姿态不一致不允许制造无限差分速度。
            velocity_failed = true;
            candidate.failed_leg_mask |= 1U << leg;
        }
        if (!finite(hip_velocity) || !finite(knee_velocity)) {
            candidate.status = BodyHeightStatus::numeric_error;
            return candidate.status;
        }
        candidate.joint_velocity_rad_s[hip_index] = hip_velocity;
        candidate.joint_velocity_rad_s[knee_index] = knee_velocity;

        const double hip_speed_limit = std::min(
            hip.max_velocity_rad_s, tracking.max_joint_speed_rad_s);
        const double knee_speed_limit = std::min(
            knee.max_velocity_rad_s, tracking.max_joint_speed_rad_s);
        const double hip_rate_limit = std::min(
            hip_speed_limit, tracking.max_command_rate_rad_s);
        const double knee_rate_limit = std::min(
            knee_speed_limit, tracking.max_command_rate_rad_s);
        if (std::abs(hip_velocity) > hip_speed_limit + 1e-12 ||
            std::abs(knee_velocity) > knee_speed_limit + 1e-12 ||
            (dt > 0.0 &&
                (std::abs(hip_velocity) > hip_rate_limit + 1e-12 ||
                 std::abs(knee_velocity) > knee_rate_limit + 1e-12))) {
            velocity_failed = true;
            candidate.failed_leg_mask |= 1U << leg;
        }

        WheelPosition achieved{};
        if (!forward_leg_kinematics(
                robot.leg_geometry[leg], hip_angle, knee_angle, achieved) ||
            !finite_position(achieved)) {
            fk_failed = true;
            candidate.failed_leg_mask |= 1U << leg;
            continue;
        }
        candidate.achieved[leg] = achieved;
        const double xz_error = std::hypot(
            achieved.x - targets[leg].position_m.x,
            achieved.z - targets[leg].position_m.z);
        const double y_offset = std::abs(achieved.y - targets[leg].position_m.y);
        if (!finite(xz_error) || !finite(y_offset)) {
            candidate.status = BodyHeightStatus::numeric_error;
            return candidate.status;
        }
        candidate.leg_fk_error_m[leg] = xz_error;
        candidate.leg_y_offset_m[leg] = y_offset;
        candidate.max_fk_error_m = std::max(candidate.max_fk_error_m, xz_error);
        candidate.max_y_offset_m = std::max(candidate.max_y_offset_m, y_offset);
        if (xz_error > config.max_fk_error_m) {
            fk_failed = true;
            candidate.failed_leg_mask |= 1U << leg;
        }
    }

    if (joint_limit_failed) {
        candidate.status = BodyHeightStatus::joint_limit_exceeded;
        return candidate.status;
    }
    if (velocity_failed) {
        candidate.status = BodyHeightStatus::joint_velocity_exceeded;
        return candidate.status;
    }
    if (fk_failed) {
        candidate.status = BodyHeightStatus::fk_error_exceeded;
        return candidate.status;
    }
    candidate.valid = true;
    candidate.status = BodyHeightStatus::ok;
    return candidate.status;
}

JointReference candidate_reference(const CandidateResult& candidate) noexcept {
    JointReference ref{};
    ref.joint_count = static_cast<std::uint32_t>(kJointCount12);
    ref.valid = candidate.valid;
    for (std::size_t i = 0; i < 8U; ++i) {
        ref.position_rad[i] = candidate.joint_rad[i];
        ref.velocity_rad_s[i] = candidate.joint_velocity_rad_s[i];
    }
    for (std::size_t i = 8U; i < kJointCount12; ++i) {
        ref.velocity_rad_s[i] = 0.0;  // 四轮目标速度始终为零。
    }
    return ref;
}

void fill_candidate_diagnostics(
    const CandidateResult& candidate,
    const std::array<WheelPosition, 4>& targets,
    BodyHeightOutput& output
) noexcept {
    output.ik_status = candidate.ik_status;
    output.ik_leg_status = candidate.leg_status;
    output.ik_iterations = candidate.iterations;
    output.failed_leg_mask = candidate.failed_leg_mask;
    output.achieved_wheel_body_m = candidate.achieved;
    output.leg_fk_error_m = candidate.leg_fk_error_m;
    output.leg_y_offset_m = candidate.leg_y_offset_m;
    output.max_fk_error_m = candidate.max_fk_error_m;
    output.max_y_offset_m = candidate.max_y_offset_m;
    output.target_joint_rad = candidate.joint_rad;
    output.target_joint_velocity_rad_s = candidate.joint_velocity_rad_s;
    output.target_wheel_body_m = targets;
}

BodyHeightStatus status_after_tracker(
    BodyHeightStatus base,
    JointTrackingStatus tracking,
    const JointTrackingDiagnostics& diagnostics
) noexcept {
    if (diagnostics.emergency_stop_latched ||
        tracking == JointTrackingStatus::emergency_stop) {
        return BodyHeightStatus::emergency_stop;
    }
    if (tracking != JointTrackingStatus::ok || !diagnostics.action_written) {
        return (base == BodyHeightStatus::ok ||
                base == BodyHeightStatus::finished)
            ? BodyHeightStatus::tracking_failed
            : base;
    }
    return base;
}

}  // namespace

const char* body_height_status_name(BodyHeightStatus status) noexcept {
    switch (status) {
        case BodyHeightStatus::ok: return "ok";
        case BodyHeightStatus::finished: return "finished";
        case BodyHeightStatus::busy: return "busy";
        case BodyHeightStatus::not_initialized: return "not_initialized";
        case BodyHeightStatus::invalid_config: return "invalid_config";
        case BodyHeightStatus::invalid_command: return "invalid_command";
        case BodyHeightStatus::invalid_state: return "invalid_state";
        case BodyHeightStatus::invalid_time: return "invalid_time";
        case BodyHeightStatus::height_limit_exceeded:
            return "height_limit_exceeded";
        case BodyHeightStatus::trajectory_limit_exceeded:
            return "trajectory_limit_exceeded";
        case BodyHeightStatus::ik_failed: return "ik_failed";
        case BodyHeightStatus::joint_limit_exceeded:
            return "joint_limit_exceeded";
        case BodyHeightStatus::joint_velocity_exceeded:
            return "joint_velocity_exceeded";
        case BodyHeightStatus::fk_error_exceeded: return "fk_error_exceeded";
        case BodyHeightStatus::tracking_failed: return "tracking_failed";
        case BodyHeightStatus::emergency_stop: return "emergency_stop";
        case BodyHeightStatus::numeric_error: return "numeric_error";
        case BodyHeightStatus::invalid_argument: return "invalid_argument";
    }
    return "unknown";
}

void reset_body_height(BodyHeightController& controller) noexcept {
    controller.reset();
}

void BodyHeightController::reset() noexcept {
    initialized_ = false;
    active_ = false;
    finished_ = false;
    segment_faulted_ = false;
    has_accepted_ = false;
    has_update_time_ = false;
    update_allowed_at_same_time_ = false;
    has_success_ = false;
    accepted_sequence_ = 0U;
    target_offset_ = 0.0;
    planned_offset_ = 0.0;
    segment_start_offset_ = 0.0;
    duration_ = 1.0;
    segment_planned_elapsed_ = 0.0;
    segment_tick_time_ = 0.0;
    initialized_time_ = 0.0;
    last_update_time_ = 0.0;
    last_success_time_ = 0.0;
    measured_height_m_ = 0.0;
    last_failure_ = BodyHeightStatus::ok;
    initial_wheels_.fill(WheelPosition{});
    previous_joint_.fill(0.0);
    previous_velocity_.fill(0.0);
    last_reference_ = JointReference{};
}

void BodyHeightController::reset_for_recovery() noexcept {
    reset();
    tracker_.reset();
}

BodyHeightStatus BodyHeightController::initialize(
    const RobotState& state,
    const RobotConfig& robot,
    double now_s,
    const BodyHeightConfig& config,
    double measured_height_m
) noexcept {
    reset();
    if (!valid_body_config(config) || !valid_body_robot_config(robot)) {
        return BodyHeightStatus::invalid_config;
    }
    if (!finite(now_s) || !finite(measured_height_m)) {
        return BodyHeightStatus::invalid_time;
    }
    if (!state.valid || state.joint_count != kJointCount12 ||
        !finite_sample_time(state, robot)) {
        return BodyHeightStatus::invalid_state;
    }
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        // 控制基准只取初始化配置的默认站姿（已由调用方成功下发），不取负载下实际角。
        const double hip_angle = robot.default_joint_positions_rad[2U * leg];
        const double knee_angle = robot.default_joint_positions_rad[2U * leg + 1U];
        const JointConfig& hip = robot.joints[2U * leg];
        const JointConfig& knee = robot.joints[2U * leg + 1U];
        if (!finite(hip_angle) || !finite(knee_angle) ||
            hip_angle < hip.lower_rad || hip_angle > hip.upper_rad ||
            knee_angle < knee.lower_rad || knee_angle > knee.upper_rad) {
            return BodyHeightStatus::invalid_config;
        }
        WheelPosition wheel{};
        if (!forward_leg_kinematics(
                robot.leg_geometry[leg], hip_angle, knee_angle, wheel) ||
            !finite_position(wheel)) {
            return BodyHeightStatus::invalid_config;
        }
        initial_wheels_[leg] = wheel;
        previous_joint_[2U * leg] = hip_angle;
        previous_joint_[2U * leg + 1U] = knee_angle;
    }
    previous_velocity_.fill(0.0);
    initialized_ = true;
    measured_height_m_ = measured_height_m;
    initialized_time_ = now_s;
    last_update_time_ = now_s;
    last_success_time_ = now_s;
    segment_tick_time_ = now_s;
    last_reference_ = JointReference{};
    last_reference_.joint_count = static_cast<std::uint32_t>(kJointCount12);
    last_reference_.valid = true;
    for (std::size_t i = 0; i < 8U; ++i) {
        last_reference_.position_rad[i] = previous_joint_[i];
        last_reference_.velocity_rad_s[i] = 0.0;
    }
    for (std::size_t i = 8U; i < kJointCount12; ++i) {
        last_reference_.velocity_rad_s[i] = 0.0;
    }
    return BodyHeightStatus::ok;
}

BodyHeightStatus BodyHeightController::start(
    const BodyHeightCommand& command,
    double now_s,
    const BodyHeightConfig& config
) noexcept {
    if (!initialized_) {
        return BodyHeightStatus::not_initialized;
    }
    if (!finite(now_s)) {
        return BodyHeightStatus::invalid_time;
    }
    if (now_s < initialized_time_ ||
        (has_update_time_ && now_s < last_update_time_)) {
        return BodyHeightStatus::invalid_time;
    }
    if (!valid_body_config(config)) {
        return BodyHeightStatus::invalid_config;
    }
    if (!finite(command.height_offset_m) || !finite(command.duration_s) ||
        command.duration_s <= 0.0) {
        return BodyHeightStatus::invalid_command;
    }
    // 同序幂等必须发生在忙碌/限幅之前：重复包只确认，绝不以新序号之外的方式重置时间。
    if (has_accepted_ && command.sequence == accepted_sequence_) {
        if (command.height_offset_m == target_offset_ &&
            command.duration_s == duration_) {
            return BodyHeightStatus::ok;
        }
        return BodyHeightStatus::invalid_command;
    }
    if (has_accepted_ && command.sequence < accepted_sequence_) {
        return BodyHeightStatus::invalid_command;
    }
    if (command.height_offset_m > config.max_up_offset_m ||
        command.height_offset_m < -config.max_down_offset_m) {
        return BodyHeightStatus::height_limit_exceeded;
    }
    if (active_) {
        return BodyHeightStatus::busy;
    }

    TrajectorySegment segment{};
    segment.start_m.z = -planned_offset_;
    segment.end_m.z = -command.height_offset_m;
    segment.duration_s = command.duration_s;
    const TrajectoryStatus trajectory_status =
        validate_trajectory(segment, trajectory_config(config));
    if (trajectory_status == TrajectoryStatus::limit_exceeded) {
        return BodyHeightStatus::trajectory_limit_exceeded;
    }
    if (trajectory_status != TrajectoryStatus::ok) {
        return map_trajectory_status(trajectory_status);
    }

    accepted_sequence_ = command.sequence;
    has_accepted_ = true;
    target_offset_ = command.height_offset_m;
    segment_start_offset_ = planned_offset_;
    duration_ = command.duration_s;
    segment_planned_elapsed_ = 0.0;
    segment_tick_time_ = now_s;
    active_ = true;
    finished_ = false;
    segment_faulted_ = false;
    last_failure_ = BodyHeightStatus::ok;
    update_allowed_at_same_time_ = true;
    return BodyHeightStatus::ok;
}

BodyHeightStatus BodyHeightController::update(
    const RobotState& state,
    const RobotConfig& robot,
    double now_s,
    const BodyHeightConfig& config,
    const JointTrackingConfig& tracking,
    BodyHeightOutput& output
) noexcept {
    output = BodyHeightOutput{};
    if (!initialized_) {
        output.status = BodyHeightStatus::not_initialized;
        return output.status;
    }

    bool clock_ok = finite(now_s);
    if (clock_ok && now_s < initialized_time_) {
        clock_ok = false;
    }
    if (clock_ok && has_update_time_) {
        if (now_s < last_update_time_) {
            clock_ok = false;
        } else if (now_s == last_update_time_ &&
                   !update_allowed_at_same_time_) {
            clock_ok = false;
        }
    }

    const bool body_config_ok = valid_body_config(config);
    const bool tracking_ok = valid_tracking_parameters(tracking);
    const bool robot_ok = valid_body_robot_config(robot);
    const bool state_ok = robot_ok && plausible_planning_state(state, robot);

    JointReference reference = last_reference_;
    reference.joint_count = static_cast<std::uint32_t>(kJointCount12);
    reference.valid = false;
    for (std::size_t i = 8U; i < kJointCount12; ++i) {
        reference.velocity_rad_s[i] = 0.0;
    }

    BodyHeightStatus base_status = BodyHeightStatus::ok;
    bool planning_failed = false;
    bool skip_planning = false;
    bool is_fault_hold = false;
    bool candidate_ok = false;
    bool sample_finished = false;
    double desired_offset = planned_offset_;
    double desired_velocity = 0.0;
    double desired_acceleration = 0.0;
    double candidate_elapsed = segment_planned_elapsed_;
    CandidateResult candidate{};
    std::array<WheelPosition, 4> target_wheels{};

    if (!clock_ok) {
        base_status = BodyHeightStatus::invalid_time;
        skip_planning = true;
    } else if (!body_config_ok || !robot_ok) {
        base_status = BodyHeightStatus::invalid_config;
        skip_planning = true;
    } else if (!tracking_ok) {
        base_status = BodyHeightStatus::invalid_config;
        skip_planning = true;
    } else if (!state_ok) {
        // 观测故障由现有跟踪器统一锁存/保持；规划器本周期不生成新参考。
        base_status = BodyHeightStatus::tracking_failed;
        skip_planning = true;
    } else {
        if (active_) {
            const double tick_delta = now_s - segment_tick_time_;
            if (!finite(tick_delta) || tick_delta < 0.0) {
                base_status = BodyHeightStatus::invalid_time;
                skip_planning = true;
            } else {
                candidate_elapsed = segment_planned_elapsed_ + tick_delta;
                // 容差只随相对段内时间/段长增长，不随绝对控制时钟增长；
                // 长时间运行后“提前 1 ns”仍必须保持未完成。
                const double endpoint_scale = std::max({
                    1.0, duration_, candidate_elapsed, segment_planned_elapsed_,
                });
                const double endpoint_tolerance =
                    kTrajectoryEndpointToleranceUlps *
                    std::numeric_limits<double>::epsilon() * endpoint_scale;
                if (candidate_elapsed < duration_ &&
                    duration_ - candidate_elapsed <= endpoint_tolerance) {
                    candidate_elapsed = duration_;
                }
                TrajectorySegment segment{};
                segment.start_m.z = -segment_start_offset_;
                segment.end_m.z = -target_offset_;
                segment.duration_s = duration_;
                TrajectorySample sample{};
                const TrajectoryStatus sample_status = sample_trajectory(
                    segment, trajectory_config(config), candidate_elapsed, sample);
                if (sample_status != TrajectoryStatus::ok &&
                    sample_status != TrajectoryStatus::finished) {
                    base_status = map_trajectory_status(sample_status);
                    planning_failed = true;
                    segment_faulted_ = true;
                    last_failure_ = base_status;
                    active_ = false;
                    finished_ = false;
                    candidate.valid = false;
                    candidate.status = base_status;
                    reference.valid = false;
                } else {
                    desired_offset = -sample.position_m.z;
                    desired_velocity = -sample.velocity_mps.z;
                    desired_acceleration = -sample.acceleration_mps2.z;
                    sample_finished = sample_status == TrajectoryStatus::finished;
                    if (!finite(desired_offset) || !finite(desired_velocity) ||
                        !finite(desired_acceleration)) {
                        base_status = BodyHeightStatus::numeric_error;
                        planning_failed = true;
                        segment_faulted_ = true;
                        last_failure_ = base_status;
                        active_ = false;
                        finished_ = false;
                        candidate.valid = false;
                        candidate.status = base_status;
                        reference.valid = false;
                    }
                }
            }
        } else {
            // 空闲保持和规划冻结后的安全保持都使用最近成功提交的偏移。
            is_fault_hold = segment_faulted_;
            base_status = is_fault_hold ? last_failure_
                : (finished_ ? BodyHeightStatus::finished : BodyHeightStatus::ok);
        }

        if (!skip_planning && !planning_failed) {
            for (std::size_t leg = 0; leg < kLegCount; ++leg) {
                target_wheels[leg] = initial_wheels_[leg];
                target_wheels[leg].z -= desired_offset;
            }
            RobotState seed_state = state;
            seed_state.valid = true;
            // 外部时钟 now 与 MuJoCo 采样时刻的二进制舍入可产生 −1e-18 s 级别年龄；
            // 仅在容差内归零，避免底层 IK 的 age_s<0 检查误拒绝正常帧。
            if (seed_state.age_s < 0.0) {
                seed_state.age_s = 0.0;
            }
            for (std::size_t i = 0; i < 8U; ++i) {
                seed_state.joint_positions_rad[i] = previous_joint_[i];
                seed_state.joint_velocities_rad_s[i] = previous_velocity_[i];
            }
            const BodyHeightStatus candidate_status = evaluate_candidate(
                seed_state, robot, target_wheels, now_s,
                config, tracking, previous_joint_,
                last_success_time_, has_success_, candidate);
            fill_candidate_diagnostics(candidate, target_wheels, output);
            if (candidate_status != BodyHeightStatus::ok || !candidate.valid) {
                planning_failed = true;
                base_status = candidate_status;
                segment_faulted_ = true;
                last_failure_ = candidate_status;
                active_ = false;
                finished_ = false;
                reference = last_reference_;
                reference.joint_count = static_cast<std::uint32_t>(kJointCount12);
                reference.valid = false;
                for (std::size_t i = 8U; i < kJointCount12; ++i) {
                    reference.velocity_rad_s[i] = 0.0;
                }
            } else {
                reference = candidate_reference(candidate);
                candidate_ok = true;
            }
        }
    }

    // 唯一一次跟踪器仲裁：急停/观测保护总是优先于本周期规划结果。
    RobotAction action{};
    const JointTrackingStatus tracking_status = tracker_.update(
        state, reference, robot, tracking, action);
    const JointTrackingDiagnostics diagnostics = tracker_.diagnostics();
    output.reference = reference;
    output.tracking_status = tracking_status;
    output.tracking = diagnostics;
    output.action_written = diagnostics.action_written;
    output.action = diagnostics.action_written ? action : RobotAction{};
    output.desired_height_offset_m = desired_offset;
    output.desired_vertical_speed_mps = desired_velocity;
    output.desired_vertical_acceleration_mps2 = desired_acceleration;
    output.planned_elapsed_s = candidate_elapsed;
    output.accepted_sequence = accepted_sequence_;
    output.active = active_;
    output.finished = finished_;
    output.segment_faulted = segment_faulted_;

    const bool can_commit = clock_ok && !skip_planning && !planning_failed &&
        candidate_ok && tracking_status == JointTrackingStatus::ok &&
        diagnostics.action_written && !diagnostics.emergency_stop_latched;
    if (can_commit) {
        previous_joint_ = candidate.joint_rad;
        previous_velocity_ = candidate.joint_velocity_rad_s;
        last_reference_ = reference;
        last_success_time_ = now_s;
        has_success_ = true;
        if (active_) {
            planned_offset_ = desired_offset;
            if (sample_finished) {
                active_ = false;
                finished_ = true;
                segment_faulted_ = false;
                last_failure_ = BodyHeightStatus::ok;
                segment_planned_elapsed_ = duration_;
            } else {
                finished_ = false;
                segment_planned_elapsed_ = candidate_elapsed;
            }
        } else {
            // 空闲保持成功：只刷新连续参考；规划冻结标志保持到显式 start/reset。
            planned_offset_ = desired_offset;
        }
    }

    if (clock_ok) {
        has_update_time_ = true;
        last_update_time_ = now_s;
        update_allowed_at_same_time_ = false;
        segment_tick_time_ = now_s;
    }

    // 状态优先级：急停 > 规划/参数/时间失败 > 跟踪器保护 > 正常完成/保持。
    if (!clock_ok) {
        output.status = status_after_tracker(
            BodyHeightStatus::invalid_time, tracking_status, diagnostics);
    } else if (planning_failed) {
        output.status = status_after_tracker(
            base_status, tracking_status, diagnostics);
    } else if (skip_planning) {
        output.status = status_after_tracker(
            base_status, tracking_status, diagnostics);
    } else if (can_commit) {
        if (diagnostics.emergency_stop_latched) {
            output.status = BodyHeightStatus::emergency_stop;
        } else if (active_) {
            output.status = BodyHeightStatus::ok;
        } else if (segment_faulted_) {
            output.status = last_failure_;
        } else if (finished_) {
            output.status = BodyHeightStatus::finished;
        } else {
            output.status = BodyHeightStatus::ok;
        }
    } else {
        output.status = status_after_tracker(
            base_status, tracking_status, diagnostics);
    }

    output.action_written = diagnostics.action_written;
    output.tracking = diagnostics;
    output.tracking_status = tracking_status;
    output.active = active_;
    output.finished = finished_;
    output.segment_faulted = segment_faulted_;
    return output.status;
}

void BodyHeightController::request_emergency_stop() noexcept {
    tracker_.request_emergency_stop();
}

BodyHeightCommand BodyHeightController::accepted_command() const noexcept {
    BodyHeightCommand command{};
    command.sequence = accepted_sequence_;
    command.height_offset_m = target_offset_;
    command.duration_s = duration_;
    return command;
}

const std::array<WheelPosition, 4>& BodyHeightController::initial_wheels() const noexcept {
    return initial_wheels_;
}

double BodyHeightController::initial_height_m() const noexcept {
    return measured_height_m_;
}

bool BodyHeightController::initialized() const noexcept {
    return initialized_;
}

bool BodyHeightController::segment_faulted() const noexcept {
    return segment_faulted_;
}

}  // namespace kairtos::wheelleg
