#include "controllers/wheelleg/trajectory.hpp"

#include "controllers/wheelleg/robot_topology.hpp"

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

/// 检查轮心位置三个分量均为有限值。
/// @param position 待检查位置。
/// @return x/y/z 有限时返回 true。
bool finite_position(const WheelPosition& position) noexcept {
    return finite(position.x) && finite(position.y) && finite(position.z);
}

/// 检查 IKSolverConfig 的整数与浮点约束是否合法。
/// @param config 待检查 IK 配置。
/// @return 迭代次数字段、容差、阻尼、步长和连续性门限均合法时返回 true。
bool valid_ik_config(const IKSolverConfig& config) noexcept {
    return config.max_iterations >= 1U && config.max_iterations <= 10000U &&
        finite(config.position_tolerance_m) && config.position_tolerance_m > 0.0 &&
        finite(config.damping) && config.damping > 0.0 &&
        finite(config.max_step_rad) && config.max_step_rad > 0.0 &&
        config.max_step_rad <= 1.0 &&
        finite(config.max_solution_delta_rad) &&
        config.max_solution_delta_rad > 0.0 &&
        config.max_solution_delta_rad <= 6.283185307179586;
}

/// 检查轨迹配置的标量约束、自由轴掩码和 IK 配置。
/// @param config 待检查轨迹配置。
/// @return 速度/加速度/周期/关节限速/回代误差合法、mask 为0..6且 IK 配置合法时返回 true。
bool valid_trajectory_config(const TrajectoryConfig& config) noexcept {
    if (!finite(config.max_linear_speed_mps) || config.max_linear_speed_mps <= 0.0 ||
        !finite(config.max_linear_acceleration_mps2) ||
        config.max_linear_acceleration_mps2 <= 0.0 ||
        !finite(config.control_period_s) || config.control_period_s <= 0.0 ||
        !finite(config.max_joint_speed_rad_s) || config.max_joint_speed_rad_s <= 0.0 ||
        !finite(config.max_roundtrip_error_m) || config.max_roundtrip_error_m <= 0.0 ||
        (config.free_axes_mask & static_cast<std::uint8_t>(~kIKFreeAll)) != 0U ||
        config.free_axes_mask == kIKFreeAll || !valid_ik_config(config.ik)) {
        return false;
    }
    return true;
}

/// 检查单个轨迹段的位置与持续时间是否有效。
/// @param segment 待检查轨迹段。
/// @return 起终点有限且 duration_s 有限为正时返回 true。
bool valid_segment(const TrajectorySegment& segment) noexcept {
    return finite_position(segment.start_m) && finite_position(segment.end_m) &&
        finite(segment.duration_s) && segment.duration_s > 0.0;
}

/// 记录一个已通过输入校验的实际控制时刻：失败时这条指令是保持上一有效关节角。
/// @param state 显式执行状态。
/// @param control_time_s 当前全局控制时刻，单位 s。
/// 只推进实际指令时刻，不改变有效参考角、成功时刻或 has_success。
void remember_command_time(
    TrajectoryExecutionState& state,
    double control_time_s
) noexcept {
    state.previous_command_time_s = control_time_s;
    state.has_command = true;
}

}  // namespace

/// @brief 把轨迹状态码映射为静态诊断字符串。
/// @param status 待转换状态码。
/// @return 固定生命周期英文名称；未知值返回 "unknown"。
const char* trajectory_status_name(TrajectoryStatus status) noexcept {
    switch (status) {
        case TrajectoryStatus::ok: return "ok";
        case TrajectoryStatus::finished: return "finished";
        case TrajectoryStatus::invalid_parameter: return "invalid_parameter";
        case TrajectoryStatus::invalid_time: return "invalid_time";
        case TrajectoryStatus::invalid_config: return "invalid_config";
        case TrajectoryStatus::limit_exceeded: return "limit_exceeded";
        case TrajectoryStatus::ik_failed: return "ik_failed";
        case TrajectoryStatus::joint_position_limit: return "joint_position_limit";
        case TrajectoryStatus::joint_velocity_limit: return "joint_velocity_limit";
        case TrajectoryStatus::roundtrip_error: return "roundtrip_error";
        case TrajectoryStatus::numeric_error: return "numeric_error";
        case TrajectoryStatus::initial_pose_mismatch: return "initial_pose_mismatch";
    }
    return "unknown";
}

/// @brief 验证轨迹段与配置是否满足有限、限幅和峰值可达性约束。
/// @param segment 起点、终点和持续时间。
/// @param config 轨迹参数与约束。
/// @return ok，或 invalid_config/invalid_parameter/limit_exceeded。
TrajectoryStatus validate_trajectory(
    const TrajectorySegment& segment,
    const TrajectoryConfig& config
) noexcept {
    if (!valid_trajectory_config(config)) {
        return TrajectoryStatus::invalid_config;
    }
    if (!valid_segment(segment)) {
        return TrajectoryStatus::invalid_parameter;
    }
    const double dx = segment.end_m.x - segment.start_m.x;
    const double dy = segment.end_m.y - segment.start_m.y;
    const double dz = segment.end_m.z - segment.start_m.z;
    const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!finite(distance)) {
        return TrajectoryStatus::invalid_parameter;
    }
    constexpr double kMaxQuinticVelocityShape = 1.875;
    constexpr double kMaxQuinticAccelerationShape = 5.773502691896258;
    const double peak_velocity =
        distance * kMaxQuinticVelocityShape / segment.duration_s;
    const double peak_acceleration =
        distance * kMaxQuinticAccelerationShape /
        (segment.duration_s * segment.duration_s);
    if (!finite(peak_velocity) || !finite(peak_acceleration)) {
        return TrajectoryStatus::invalid_parameter;
    }
    if (peak_velocity > config.max_linear_speed_mps + 1e-12 ||
        peak_acceleration > config.max_linear_acceleration_mps2 + 1e-12) {
        return TrajectoryStatus::limit_exceeded;
    }
    return TrajectoryStatus::ok;
}

/// @brief 用归一化五次多项式 s(u)=10u³−15u⁴+6u⁵ 计算位置、速度、加速度。
/// @param segment 起点、终点和持续时间。
/// @param config 轨迹约束；不合法或峰值超限时拒绝。
/// @param relative_time_s 外部相对时间 t，单位 s；t≥T 返回终点且状态 finished。
/// @param sample 成功时写入采样并保持不 partial update；失败保持原值。
/// @return ok、finished 或明确失败状态；内部不 sleep，不读取系统时钟。
TrajectoryStatus sample_trajectory(
    const TrajectorySegment& segment,
    const TrajectoryConfig& config,
    double relative_time_s,
    TrajectorySample& sample
) noexcept {
    const TrajectoryStatus validation = validate_trajectory(segment, config);
    if (validation != TrajectoryStatus::ok) {
        return validation;
    }
    if (!finite(relative_time_s) || relative_time_s < 0.0) {
        return TrajectoryStatus::invalid_time;
    }
    TrajectorySample computed{};
    if (relative_time_s >= segment.duration_s) {
        computed.position_m = segment.end_m;
        computed.velocity_mps = {0.0, 0.0, 0.0};
        computed.acceleration_mps2 = {0.0, 0.0, 0.0};
        computed.status = TrajectoryStatus::finished;
        sample = computed;
        return TrajectoryStatus::finished;
    }
    const double duration = segment.duration_s;
    const double u = relative_time_s / duration;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u3 * u;
    const double u5 = u4 * u;
    const double interpolation = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    const double velocity_shape = 30.0 * u2 * (1.0 - u) * (1.0 - u);
    const double acceleration_shape = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u);
    const double delta_x = segment.end_m.x - segment.start_m.x;
    const double delta_y = segment.end_m.y - segment.start_m.y;
    const double delta_z = segment.end_m.z - segment.start_m.z;
    computed.position_m = {
        segment.start_m.x + delta_x * interpolation,
        segment.start_m.y + delta_y * interpolation,
        segment.start_m.z + delta_z * interpolation,
    };
    computed.velocity_mps = {
        delta_x * velocity_shape / duration,
        delta_y * velocity_shape / duration,
        delta_z * velocity_shape / duration,
    };
    computed.acceleration_mps2 = {
        delta_x * acceleration_shape / (duration * duration),
        delta_y * acceleration_shape / (duration * duration),
        delta_z * acceleration_shape / (duration * duration),
    };
    computed.status = TrajectoryStatus::ok;
    if (!finite_position(computed.position_m) ||
        !finite(computed.velocity_mps.x) || !finite(computed.velocity_mps.y) ||
        !finite(computed.velocity_mps.z) ||
        !finite(computed.acceleration_mps2.x) ||
        !finite(computed.acceleration_mps2.y) ||
        !finite(computed.acceleration_mps2.z)) {
        return TrajectoryStatus::numeric_error;
    }
    sample = computed;
    return TrajectoryStatus::ok;
}

/// @brief 执行一个周期的轨迹采样、IK、限位/限速与 FK 回代，成功后提交新参考角。
/// @param robot_config 12-DOF 机器人配置，提供真实几何与关节限位/限速。
/// @param leg_index 0..3 对应 FL、FR、RL、RR。
/// @param segment 当前轨迹段，起点/终点/持续时间均有限且满足约束。
/// @param config 轨迹配置、自由轴掩码和 IK 连续性与迭代配置。
/// @param relative_time_s 相对当前段起点的时间，单位 s。
/// @param control_time_s 全局单调时刻，单位 s；用于 Δq/Δt 关节速度检查。
/// @param state 显式状态；只有全部检查成功才更新参考角和上一成功时刻。
/// @param result 成功时写入完整结果；失败时保持原值。
/// @return ok/finished 或明确失败状态；IK 失败时具体原因为 state.last_ik_status。
TrajectoryStatus execute_trajectory_step(
    const RobotConfig& robot_config,
    std::size_t leg_index,
    const TrajectorySegment& segment,
    const TrajectoryConfig& config,
    double relative_time_s,
    double control_time_s,
    TrajectoryExecutionState& state,
    TrajectoryStepResult& result
) noexcept {
    if (!valid_trajectory_config(config)) {
        return TrajectoryStatus::invalid_config;
    }
    if (robot_config.joint_count != kJointCount12 ||
        robot_config.hip_abduction_actuated ||
        !valid_robot_topology(robot_config) || leg_index >= kLegCount ||
        !valid_leg_geometry(robot_config.leg_geometry[leg_index])) {
        return TrajectoryStatus::invalid_config;
    }
    if (!finite(state.previous_hip_angle_rad) ||
        !finite(state.previous_knee_angle_rad) ||
        !finite(state.previous_success_time_s) ||
        !finite(state.previous_command_time_s) || !finite(control_time_s)) {
        return TrajectoryStatus::invalid_parameter;
    }
    if (state.has_command && control_time_s <= state.previous_command_time_s) {
        return TrajectoryStatus::invalid_time;
    }

    TrajectorySample desired{};
    const TrajectoryStatus sample_status =
        sample_trajectory(segment, config, relative_time_s, desired);
    if (sample_status != TrajectoryStatus::ok &&
        sample_status != TrajectoryStatus::finished) {
        if (sample_status == TrajectoryStatus::limit_exceeded) {
            remember_command_time(state, control_time_s);
        }
        return sample_status;
    }

    const LegGeometry& geometry = robot_config.leg_geometry[leg_index];
    const JointConfig& hip_joint = robot_config.joints[2 * leg_index];
    const JointConfig& knee_joint = robot_config.joints[2 * leg_index + 1];
    if (!finite(hip_joint.lower_rad) || !finite(hip_joint.upper_rad) ||
        !finite(knee_joint.lower_rad) || !finite(knee_joint.upper_rad) ||
        hip_joint.lower_rad > hip_joint.upper_rad ||
        knee_joint.lower_rad > knee_joint.upper_rad ||
        !finite(hip_joint.max_velocity_rad_s) ||
        hip_joint.max_velocity_rad_s <= 0.0 ||
        !finite(knee_joint.max_velocity_rad_s) ||
        knee_joint.max_velocity_rad_s <= 0.0) {
        return TrajectoryStatus::invalid_config;
    }
    const JointLimits hip_limits{hip_joint.lower_rad, hip_joint.upper_rad};
    const JointLimits knee_limits{knee_joint.lower_rad, knee_joint.upper_rad};
    // 初始化阶段不允许“首帧直接偏离初始姿态却被接受并报告零速度”。
    // 受约束轴目标必须与初始参考角的正解一致；自由轴仍不参与比较。
    if (!state.has_success) {
        WheelPosition initial_position{};
        if (!forward_leg_kinematics(
                geometry, state.previous_hip_angle_rad,
                state.previous_knee_angle_rad, initial_position)) {
            remember_command_time(state, control_time_s);
            return TrajectoryStatus::numeric_error;
        }
        const double initial_error_x = (config.free_axes_mask & kIKFreeX) != 0U
            ? 0.0 : initial_position.x - desired.position_m.x;
        const double initial_error_y = (config.free_axes_mask & kIKFreeY) != 0U
            ? 0.0 : initial_position.y - desired.position_m.y;
        const double initial_error_z = (config.free_axes_mask & kIKFreeZ) != 0U
            ? 0.0 : initial_position.z - desired.position_m.z;
        const double initial_error = std::sqrt(
            initial_error_x * initial_error_x +
            initial_error_y * initial_error_y +
            initial_error_z * initial_error_z);
        if (!finite(initial_error)) {
            remember_command_time(state, control_time_s);
            return TrajectoryStatus::numeric_error;
        }
        if (initial_error > config.ik.position_tolerance_m + 1e-15) {
            remember_command_time(state, control_time_s);
            return TrajectoryStatus::initial_pose_mismatch;
        }
    }
    const LegIKTarget target{desired.position_m, config.free_axes_mask};
    LegIKResult ik{};
    const IKStatus ik_status = inverse_leg_kinematics(
        geometry, hip_limits, knee_limits, target,
        state.previous_hip_angle_rad, state.previous_knee_angle_rad,
        config.ik, ik);
    state.last_ik_status = ik_status;
    if (ik_status != IKStatus::ok) {
        if (ik_status == IKStatus::invalid_config) {
            return TrajectoryStatus::invalid_config;
        }
        if (ik_status == IKStatus::numeric_error) {
            remember_command_time(state, control_time_s);
            return TrajectoryStatus::numeric_error;
        }
        remember_command_time(state, control_time_s);
        return TrajectoryStatus::ik_failed;
    }
    if (ik.hip_angle_rad < hip_limits.lower_rad ||
        ik.hip_angle_rad > hip_limits.upper_rad ||
        ik.knee_angle_rad < knee_limits.lower_rad ||
        ik.knee_angle_rad > knee_limits.upper_rad) {
        remember_command_time(state, control_time_s);
        return TrajectoryStatus::joint_position_limit;
    }
    double hip_velocity_rad_s = 0.0;
    double knee_velocity_rad_s = 0.0;
    if (state.has_command) {
        const double command_delta_time_s =
            control_time_s - state.previous_command_time_s;
        if (!finite(command_delta_time_s) || command_delta_time_s <= 0.0) {
            return TrajectoryStatus::invalid_time;
        }
        // 暂停/失败期间不能累积速度额度：最多按一个标称周期给位移额度。
        const double delta_time_s =
            std::min(command_delta_time_s, config.control_period_s);
        hip_velocity_rad_s =
            (ik.hip_angle_rad - state.previous_hip_angle_rad) / delta_time_s;
        knee_velocity_rad_s =
            (ik.knee_angle_rad - state.previous_knee_angle_rad) / delta_time_s;
        if (!finite(hip_velocity_rad_s) || !finite(knee_velocity_rad_s)) {
            return TrajectoryStatus::numeric_error;
        }
        const double hip_limit = std::min(
            config.max_joint_speed_rad_s, hip_joint.max_velocity_rad_s);
        const double knee_limit = std::min(
            config.max_joint_speed_rad_s, knee_joint.max_velocity_rad_s);
        if (std::abs(hip_velocity_rad_s) > hip_limit + 1e-12 ||
            std::abs(knee_velocity_rad_s) > knee_limit + 1e-12) {
            remember_command_time(state, control_time_s);
            return TrajectoryStatus::joint_velocity_limit;
        }
    }
    WheelPosition achieved{};
    if (!forward_leg_kinematics(
            geometry, ik.hip_angle_rad, ik.knee_angle_rad, achieved)) {
        remember_command_time(state, control_time_s);
        return TrajectoryStatus::numeric_error;
    }
    const double error_x = (config.free_axes_mask & kIKFreeX) != 0U
        ? 0.0 : achieved.x - desired.position_m.x;
    const double error_y = (config.free_axes_mask & kIKFreeY) != 0U
        ? 0.0 : achieved.y - desired.position_m.y;
    const double error_z = (config.free_axes_mask & kIKFreeZ) != 0U
        ? 0.0 : achieved.z - desired.position_m.z;
    const double roundtrip_error_m = std::sqrt(
        error_x * error_x + error_y * error_y + error_z * error_z);
    if (!finite(roundtrip_error_m)) {
        remember_command_time(state, control_time_s);
        return TrajectoryStatus::numeric_error;
    }
    if (roundtrip_error_m > config.max_roundtrip_error_m) {
        remember_command_time(state, control_time_s);
        return TrajectoryStatus::roundtrip_error;
    }

    TrajectoryStepResult computed{};
    computed.desired = desired;
    computed.ik = ik;
    computed.achieved_position_m = achieved;
    computed.hip_velocity_rad_s = hip_velocity_rad_s;
    computed.knee_velocity_rad_s = knee_velocity_rad_s;
    computed.roundtrip_error_m = roundtrip_error_m;
    computed.status = sample_status;
    result = computed;
    state.previous_hip_angle_rad = ik.hip_angle_rad;
    state.previous_knee_angle_rad = ik.knee_angle_rad;
    state.previous_success_time_s = control_time_s;
    remember_command_time(state, control_time_s);
    state.has_success = true;
    return sample_status;
}

}  // namespace kairtos::wheelleg
