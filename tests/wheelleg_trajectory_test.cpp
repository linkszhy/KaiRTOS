#include "kairtos/wheelleg_trajectory.h"

#include "controllers/wheelleg/trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>

namespace {

using kairtos::wheelleg::IKStatus;
using kairtos::wheelleg::JointLimits;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::WheelPosition;
using kairtos::wheelleg::TrajectoryConfig;
using kairtos::wheelleg::TrajectoryExecutionState;
using kairtos::wheelleg::TrajectorySample;
using kairtos::wheelleg::TrajectorySegment;
using kairtos::wheelleg::TrajectoryStatus;
using kairtos::wheelleg::TrajectoryStepResult;

int failures = 0;
bool count_allocations = false;
std::size_t allocation_count = 0;

/// @brief 记录断言失败，便于一次看完所有轨迹测试项。
/// @param condition 期望为真的条件。
/// @param message 失败时输出的说明。
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/// @brief 比较两个浮点数是否在容差内相等。
/// @param actual 实际值。
/// @param expected 期望值。
/// @param tolerance 绝对误差容差。
/// @return 误差不超过容差返回 true。
bool close(double actual, double expected, double tolerance = 1e-12) {
    return std::abs(actual - expected) <= tolerance;
}

/// @brief 构造默认 FL 站姿轮心位置。
/// @param config 默认 12-DOF 配置。
/// @return FL 默认轮心相对 base_link 的位置。
WheelPosition default_fl_position(const RobotConfig& config) {
    WheelPosition position{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              config.leg_geometry[0], config.default_joint_positions_rad[0],
              config.default_joint_positions_rad[1], position),
          "default FL FK must solve");
    return position;
}

/// @brief 构造一次 1 s 抬高 100 mm 的五次多项式轨迹段。
/// @param config 默认机器人配置。
/// @param duration_s 持续时间，单位 s。
/// @return 起点为默认 FL、终点 Z 增加 100 mm 的轨迹段。
TrajectorySegment lift_segment(const RobotConfig& config, double duration_s) {
    TrajectorySegment segment{};
    segment.start_m = default_fl_position(config);
    segment.end_m = segment.start_m;
    segment.end_m.z += 0.1;
    segment.duration_s = duration_s;
    return segment;
}

/// @brief 用 1 s 抬升 100 mm 的标准表验证五次多项式位置/速度/加速度。
void test_quintic_reference_table() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const TrajectorySegment segment = lift_segment(config, 1.0);
    const TrajectoryConfig trajectory{};
    const double times[5] = {0.0, 0.25, 0.5, 0.75, 1.0};
    const double height_mm[5] = {0.0, 10.3515625, 50.0, 89.6484375, 100.0};
    const double speed_mm_s[5] = {0.0, 105.46875, 187.5, 105.46875, 0.0};
    const double acceleration_mps2[5] = {0.0, 0.5625, 0.0, -0.5625, 0.0};
    for (std::size_t i = 0; i < 5; ++i) {
        TrajectorySample sample{};
        const TrajectoryStatus status = kairtos::wheelleg::sample_trajectory(
            segment, trajectory, times[i], sample);
        check(status == (i == 4U ? TrajectoryStatus::finished : TrajectoryStatus::ok),
              "quintic table sample status");
        check(sample.status == status, "TrajectorySample carries same status");
        check(close((sample.position_m.z - segment.start_m.z) * 1000.0,
                    height_mm[i], 1e-9),
              "quintic reference height row");
        check(close(sample.position_m.x, segment.start_m.x) &&
              close(sample.position_m.y, segment.start_m.y),
              "pure Z motion keeps X/Y fixed");
        check(close(sample.velocity_mps.z * 1000.0, speed_mm_s[i], 1e-9),
              "quintic reference velocity row");
        check(close(sample.velocity_mps.x, 0.0) && close(sample.velocity_mps.y, 0.0),
              "quintic velocity X/Y zero");
        check(close(sample.acceleration_mps2.z, acceleration_mps2[i], 1e-12),
              "quintic reference acceleration row");
    }
    TrajectorySample beyond{};
    const TrajectoryStatus beyond_status = kairtos::wheelleg::sample_trajectory(
        segment, trajectory, 1.5, beyond);
    check(beyond_status == TrajectoryStatus::finished &&
          beyond.status == TrajectoryStatus::finished,
          "time beyond end returns finished");
    check(close(beyond.position_m.z, segment.end_m.z) &&
          close(beyond.velocity_mps.z, 0.0) &&
          close(beyond.acceleration_mps2.z, 0.0),
          "time beyond end clamps to endpoint with zero velocity/acceleration");
}

/// @brief 验证轨迹参数、NaN/Inf、时间、峰值限幅与失败输出保护。
void test_trajectory_validation_and_errors() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const TrajectorySegment good_segment = lift_segment(robot, 1.0);
    const TrajectoryConfig good_config{};
    check(kairtos::wheelleg::validate_trajectory(good_segment, good_config) ==
              TrajectoryStatus::ok,
          "standard 100 mm / 1 s lift must be feasible");

    TrajectorySample sentinel{};
    sentinel.position_m = {11.0, 22.0, 33.0};
    sentinel.velocity_mps = {44.0, 55.0, 66.0};
    sentinel.acceleration_mps2 = {77.0, 88.0, 99.0};
    sentinel.status = TrajectoryStatus::numeric_error;
    const TrajectorySample expected = sentinel;
    TrajectorySample sample = sentinel;

    TrajectorySegment bad_segment = good_segment;
    bad_segment.duration_s = 0.0;
    check(kairtos::wheelleg::validate_trajectory(bad_segment, good_config) ==
              TrajectoryStatus::invalid_parameter,
          "zero duration rejected");
    bad_segment.duration_s = -0.1;
    check(kairtos::wheelleg::validate_trajectory(bad_segment, good_config) ==
              TrajectoryStatus::invalid_parameter,
          "negative duration rejected");
    bad_segment = good_segment;
    bad_segment.start_m.x = std::numeric_limits<double>::quiet_NaN();
    check(kairtos::wheelleg::validate_trajectory(bad_segment, good_config) ==
              TrajectoryStatus::invalid_parameter,
          "NaN start rejected");
    bad_segment = good_segment;
    bad_segment.end_m.z = std::numeric_limits<double>::infinity();
    check(kairtos::wheelleg::validate_trajectory(bad_segment, good_config) ==
              TrajectoryStatus::invalid_parameter,
          "Inf end rejected");

    TrajectoryConfig bad_config = good_config;
    bad_config.max_linear_speed_mps = 0.0;
    check(kairtos::wheelleg::validate_trajectory(good_segment, bad_config) ==
              TrajectoryStatus::invalid_config,
          "zero max linear speed rejected");
    bad_config = good_config;
    bad_config.max_linear_acceleration_mps2 =
        std::numeric_limits<double>::quiet_NaN();
    check(kairtos::wheelleg::validate_trajectory(good_segment, bad_config) ==
              TrajectoryStatus::invalid_config,
          "NaN max acceleration rejected");
    bad_config = good_config;
    bad_config.control_period_s = 0.0;
    check(kairtos::wheelleg::validate_trajectory(good_segment, bad_config) ==
              TrajectoryStatus::invalid_config,
          "zero control period rejected");
    bad_config = good_config;
    bad_config.free_axes_mask = 7U;
    check(kairtos::wheelleg::validate_trajectory(good_segment, bad_config) ==
              TrajectoryStatus::invalid_config,
          "all-free mask rejected by trajectory config");
    bad_config = good_config;
    bad_config.ik.max_iterations = 0U;
    check(kairtos::wheelleg::validate_trajectory(good_segment, bad_config) ==
              TrajectoryStatus::invalid_config,
          "invalid embedded IK config rejected");

    TrajectoryStatus status = kairtos::wheelleg::sample_trajectory(
        good_segment, good_config, -0.01, sample);
    check(status == TrajectoryStatus::invalid_time &&
          sample.position_m.x == expected.position_m.x &&
          sample.position_m.y == expected.position_m.y &&
          sample.position_m.z == expected.position_m.z &&
          sample.velocity_mps.x == expected.velocity_mps.x &&
          sample.acceleration_mps2.x == expected.acceleration_mps2.x &&
          sample.status == expected.status,
          "negative sample time rejected without modifying sample");
    check(kairtos::wheelleg::sample_trajectory(
              good_segment, good_config,
              std::numeric_limits<double>::quiet_NaN(), sample) ==
              TrajectoryStatus::invalid_time,
          "NaN sample time rejected");
    check(kairtos::wheelleg::sample_trajectory(
              good_segment, good_config,
              std::numeric_limits<double>::infinity(), sample) ==
              TrajectoryStatus::invalid_time,
          "Inf sample time rejected");

    const TrajectorySegment too_fast = lift_segment(robot, 0.1);
    check(kairtos::wheelleg::sample_trajectory(
              too_fast, good_config, 0.05, sample) ==
              TrajectoryStatus::limit_exceeded,
          "too-short lift is rejected by peak linear speed/acceleration limits");
    const TrajectorySegment hold = [&] {
        TrajectorySegment value{};
        value.start_m = default_fl_position(robot);
        value.end_m = value.start_m;
        value.duration_s = 0.5;
        return value;
    }();
    TrajectorySample hold_sample{};
    check(kairtos::wheelleg::sample_trajectory(
              hold, good_config, 0.25, hold_sample) == TrajectoryStatus::ok &&
          close(hold_sample.velocity_mps.z, 0.0) &&
          close(hold_sample.acceleration_mps2.z, 0.0),
          "zero-distance hold is valid and stationary");
}

/// @brief 运行完整 3.5 s FL Lift & Return 序列并验证连续性、重复一致性和 C ABI。
void test_lift_and_return_sequence() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const WheelPosition start = default_fl_position(robot);
    WheelPosition lifted = start;
    lifted.z += 0.1;
    const TrajectorySegment phases[5] = {
        {start, start, 0.5},
        {start, lifted, 1.0},
        {lifted, lifted, 0.5},
        {lifted, start, 1.0},
        {start, start, 0.5},
    };
    const double phase_start[5] = {0.0, 0.5, 1.5, 2.0, 3.0};
    TrajectoryConfig config{};
    config.free_axes_mask = 2U;
    TrajectoryExecutionState state{};
    state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    std::array<double, 176> first_hip{};
    std::array<double, 176> first_knee{};
    std::array<double, 176> target_velocity{};
    double max_error = 0.0;
    double max_hip_speed = 0.0;
    double max_knee_speed = 0.0;
    TrajectoryStepResult result{};
    for (int index = 0; index < 176; ++index) {
        const double time = 0.02 * static_cast<double>(index);
        std::size_t phase = 0;
        for (std::size_t candidate = 1; candidate < 5; ++candidate) {
            if (time >= phase_start[candidate]) {
                phase = candidate;
            }
        }
        const double local_time = time - phase_start[phase];
        const TrajectoryStatus status = kairtos::wheelleg::execute_trajectory_step(
            robot, 0U, phases[phase], config, local_time, time, state, result);
        check(status == TrajectoryStatus::ok || status == TrajectoryStatus::finished,
              "standard Lift & Return sequence must execute every sample");
        if (status != TrajectoryStatus::ok && status != TrajectoryStatus::finished) {
            break;
        }
        check(result.status == status, "step result status equals return status");
        WheelPosition check_position{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  robot.leg_geometry[0], result.ik.hip_angle_rad,
                  result.ik.knee_angle_rad, check_position),
              "independent FK for step result must solve");
        check(close(check_position.x, result.achieved_position_m.x) &&
              close(check_position.y, result.achieved_position_m.y) &&
              close(check_position.z, result.achieved_position_m.z),
              "step achieved_position equals independent FK");
        const double constrained_x =
            result.achieved_position_m.x - result.desired.position_m.x;
        const double constrained_z =
            result.achieved_position_m.z - result.desired.position_m.z;
        const double error = std::sqrt(constrained_x * constrained_x +
                                       constrained_z * constrained_z);
        if (error > max_error) {
            max_error = error;
        }
        check(error < 0.1e-3, "Lift & Return XZ FK error must be <0.1 mm");
        max_hip_speed = std::max(
            max_hip_speed, std::abs(result.hip_velocity_rad_s));
        max_knee_speed = std::max(
            max_knee_speed, std::abs(result.knee_velocity_rad_s));
        check(result.ik.hip_angle_rad >= robot.joints[0].lower_rad &&
              result.ik.hip_angle_rad <= robot.joints[0].upper_rad &&
              result.ik.knee_angle_rad >= robot.joints[1].lower_rad &&
              result.ik.knee_angle_rad <= robot.joints[1].upper_rad,
              "Lift & Return angles must stay in mechanical limits");
        check(std::abs(result.hip_velocity_rad_s) <=
                  std::min(config.max_joint_speed_rad_s,
                           robot.joints[0].max_velocity_rad_s) + 1e-12 &&
              std::abs(result.knee_velocity_rad_s) <=
                  std::min(config.max_joint_speed_rad_s,
                           robot.joints[1].max_velocity_rad_s) + 1e-12,
              "Lift & Return joint speeds must stay within limits");
        first_hip[index] = result.ik.hip_angle_rad;
        first_knee[index] = result.ik.knee_angle_rad;
        target_velocity[index] = result.desired.velocity_mps.z;
    }
    check(state.has_previous, "sequence must commit a successful reference");
    check(close(state.previous_hip_angle_rad,
                robot.default_joint_positions_rad[0], 1e-3) &&
          close(state.previous_knee_angle_rad,
                robot.default_joint_positions_rad[1], 1e-3),
          "Lift & Return returns near default stance");
    check(max_error < 0.1e-3, "sequence max XZ FK error <0.1 mm");

    // 重复执行同一时间序列，必须逐样本完全一致。
    TrajectoryExecutionState repeat_state{};
    repeat_state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    repeat_state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    TrajectoryStepResult repeat_result{};
    int repeated_samples = 0;
    for (int index = 0; index < 176; ++index) {
        const double time = 0.02 * static_cast<double>(index);
        std::size_t phase = 0;
        for (std::size_t candidate = 1; candidate < 5; ++candidate) {
            if (time >= phase_start[candidate]) {
                phase = candidate;
            }
        }
        const TrajectoryStatus status = kairtos::wheelleg::execute_trajectory_step(
            robot, 0U, phases[phase], config, time - phase_start[phase],
            time, repeat_state, repeat_result);
        if (status != TrajectoryStatus::ok && status != TrajectoryStatus::finished) {
            break;
        }
        if (repeat_result.ik.hip_angle_rad == first_hip[index] &&
            repeat_result.ik.knee_angle_rad == first_knee[index]) {
            ++repeated_samples;
        }
    }
    check(repeated_samples == 176,
          "repeating the trajectory produces identical results");
    check(close(target_velocity[0], 0.0) && close(target_velocity[175], 0.0),
          "trajectory endpoint target velocities are zero");

    // C ABI 采样与 C++ 实现一致；默认配置填充正确。
    WheelLegTrajectoryConfig c_config{};
    check(wheelleg_trajectory_default_config(&c_config) ==
              WHEEL_LEG_TRAJECTORY_OK,
          "C ABI trajectory default config");
    check(close(c_config.max_linear_speed_mps, 0.25) &&
          close(c_config.max_linear_acceleration_mps2, 1.0) &&
          close(c_config.control_period_s, 0.02) &&
          close(c_config.max_joint_speed_rad_s, 12.0) &&
          close(c_config.max_roundtrip_error_m, 1e-4) &&
          c_config.free_axes_mask == 0U &&
          close(c_config.ik.max_solution_delta_rad, 0.05) &&
          c_config.ik.branch_switch_allowed == 0U,
          "C ABI trajectory default values");
    check(wheelleg_trajectory_abi_version() == 1U, "trajectory C ABI version");
    WheelLegTrajectorySegment c_segment{};
    c_segment.start_m = {start.x, start.y, start.z};
    c_segment.end_m = {lifted.x, lifted.y, lifted.z};
    c_segment.duration_s = 1.0;
    WheelLegTrajectorySample c_sample{};
    check(wheelleg_trajectory_sample(
              &c_segment, &c_config, 0.5, &c_sample) ==
              WHEEL_LEG_TRAJECTORY_OK,
          "C ABI quintic sample");
    check(close(c_sample.position_m.z - c_segment.start_m.z, 0.05) &&
          close(c_sample.velocity_mps.z, 0.1875) &&
          close(c_sample.acceleration_mps2.z, 0.0),
          "C ABI sample equals quintic reference");
    WheelLegTrajectoryConfig c_hold_config{};
    wheelleg_trajectory_default_config(&c_hold_config);
    c_hold_config.free_axes_mask = 2U;
    WheelLegTrajectoryExecutionState c_state{};
    c_state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    c_state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    WheelLegTrajectoryStepResult c_step{};
    check(wheelleg_trajectory_step(
              nullptr, 0U, &c_segment, &c_hold_config, 0.0, 0.0,
              &c_state, &c_step) == WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER,
          "C ABI trajectory step null config rejected");
    c_state.previous_hip_angle_rad = 0.0;
    c_state.previous_knee_angle_rad = 0.0;
    check(wheelleg_trajectory_step(
              nullptr, 0U, &c_segment, &c_hold_config, 0.0, 0.0,
              &c_state, &c_step) == WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER,
          "C ABI trajectory null config still rejected");
    WheelLegKinematicsConfig c_robot{};
    check(wheelleg_kinematics_default_config(&c_robot) == 0,
          "C ABI robot config for trajectory step");
    c_state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    c_state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    check(wheelleg_trajectory_step(
              &c_robot, 0U, &c_segment, &c_hold_config, 0.0, 0.0,
              &c_state, &c_step) == WHEEL_LEG_TRAJECTORY_OK,
          "C ABI trajectory step succeeds");
    check(c_step.ik.status == 0 && c_step.status == WHEEL_LEG_TRAJECTORY_OK &&
          c_state.has_previous != 0U &&
          c_step.roundtrip_error_m < 1e-4 &&
          c_step.desired.position_m.z == c_segment.start_m.z,
          "C ABI trajectory step fills result and commits reference");
    std::printf(
        "PASS Lift & Return sequence / 176 samples / max_XZ_error=%.3e mm / "
        "max_hip_speed=%.4f rad/s / max_knee_speed=%.4f rad/s / repeated=176\n",
        max_error * 1000.0, max_hip_speed, max_knee_speed);
}

/// @brief 验证执行器失败时保留上一有效参考角/结果，并返回明确原因。
void test_execution_atomic_failures() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const TrajectorySegment lift = lift_segment(robot, 1.0);
    TrajectoryExecutionState state{};
    state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    TrajectoryStepResult result{};
    TrajectoryConfig config{};
    config.free_axes_mask = 2U;

    const TrajectoryStatus first = kairtos::wheelleg::execute_trajectory_step(
        robot, 0U, lift, config, 0.0, 0.0, state, result);
    check(first == TrajectoryStatus::ok, "initial lift sample must succeed");
    const TrajectoryExecutionState saved_state = state;
    const TrajectoryStepResult saved_result = result;

    // 关节速度独立限制：正常 1 s 运动但 max_joint_speed 收紧。
    TrajectoryConfig slow_config = config;
    slow_config.max_joint_speed_rad_s = 0.03;
    TrajectoryExecutionState slow_state{};
    slow_state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    slow_state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    TrajectoryStepResult slow_result{};
    check(kairtos::wheelleg::execute_trajectory_step(
              robot, 0U, lift, slow_config, 0.0, 0.0, slow_state, slow_result) ==
              TrajectoryStatus::ok,
          "slow-limit initial static sample succeeds");
    TrajectoryStatus slow_status = TrajectoryStatus::ok;
    TrajectoryExecutionState before_slow_failure = slow_state;
    TrajectoryStepResult slow_previous = slow_result;
    for (int i = 1; i < 51; ++i) {
        before_slow_failure = slow_state;
        slow_previous = slow_result;
        slow_status = kairtos::wheelleg::execute_trajectory_step(
            robot, 0U, lift, slow_config, i * 0.02, i * 0.02,
            slow_state, slow_result);
        if (slow_status != TrajectoryStatus::ok) {
            break;
        }
    }
    check(slow_status == TrajectoryStatus::joint_velocity_limit,
          "tightened joint speed limit rejects fast motion");
    check(slow_state.previous_hip_angle_rad == before_slow_failure.previous_hip_angle_rad &&
          slow_state.previous_knee_angle_rad == before_slow_failure.previous_knee_angle_rad &&
          slow_state.previous_time_s == before_slow_failure.previous_time_s &&
          slow_state.has_previous == before_slow_failure.has_previous &&
          slow_state.last_ik_status == IKStatus::ok,
          "joint-speed failure does not advance reference or time");
    check(slow_result.ik.hip_angle_rad == slow_previous.ik.hip_angle_rad &&
          slow_result.ik.knee_angle_rad == slow_previous.ik.knee_angle_rad &&
          slow_result.status == slow_previous.status,
          "joint-speed failure leaves previous result unchanged");

    // 不可达目标：线性限幅足够宽，但 IK 在轨迹中途失败。
    TrajectorySegment far_segment = lift;
    far_segment.end_m = {10.0, 0.0, 0.0};
    far_segment.duration_s = 10.0;
    TrajectoryConfig far_config{};
    far_config.max_linear_speed_mps = 2.0;
    far_config.max_linear_acceleration_mps2 = 10.0;
    TrajectoryExecutionState far_state{};
    far_state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
    far_state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
    TrajectoryStepResult far_result{};
    TrajectoryStatus far_status = TrajectoryStatus::ok;
    int far_steps_ok = 0;
    for (int i = 0; i <= 500; ++i) {
        const double time = static_cast<double>(i) * 0.02;
        const TrajectoryExecutionState before_failure = far_state;
        const TrajectoryStepResult previous_result = far_result;
        far_status = kairtos::wheelleg::execute_trajectory_step(
            robot, 0U, far_segment, far_config, time, time, far_state, far_result);
        if (far_status != TrajectoryStatus::ok) {
            check(far_state.previous_hip_angle_rad ==
                      before_failure.previous_hip_angle_rad &&
                  far_state.previous_knee_angle_rad ==
                      before_failure.previous_knee_angle_rad &&
                  far_state.previous_time_s == before_failure.previous_time_s &&
                  far_state.has_previous == before_failure.has_previous,
                  "mid-trajectory IK failure keeps last valid reference/time");
            check(far_result.ik.hip_angle_rad == previous_result.ik.hip_angle_rad &&
                  far_result.ik.knee_angle_rad == previous_result.ik.knee_angle_rad &&
                  far_result.status == previous_result.status,
                  "mid-trajectory IK failure keeps previous valid result");
            break;
        }
        ++far_steps_ok;
    }
    check(far_steps_ok > 0 && far_status == TrajectoryStatus::ik_failed,
          "unreachable mid-trajectory target returns ik_failed after valid steps");
    check(far_state.last_ik_status != IKStatus::ok,
          "ik_failed records explicit IK cause in state.last_ik_status");
    check(far_state.has_previous && far_state.previous_time_s > 0.0,
          "failed far trajectory kept its last successful reference");

    // 执行器对 NaN/非递增时间/非法配置给出明确失败，原结果不变。
    TrajectoryExecutionState guard_state = saved_state;
    TrajectoryStepResult guard_result = saved_result;
    check(kairtos::wheelleg::execute_trajectory_step(
              robot, 0U, lift, config, 0.02, 0.0, guard_state, guard_result) ==
              TrajectoryStatus::invalid_time,
          "non-increasing control time rejected");
    TrajectoryConfig invalid_config = config;
    invalid_config.max_roundtrip_error_m = std::numeric_limits<double>::quiet_NaN();
    check(kairtos::wheelleg::execute_trajectory_step(
              robot, 0U, lift, invalid_config, 0.02, 0.02,
              guard_state, guard_result) == TrajectoryStatus::invalid_config,
          "NaN executor config rejected");
    check(guard_state.previous_hip_angle_rad == saved_state.previous_hip_angle_rad &&
          guard_state.previous_knee_angle_rad == saved_state.previous_knee_angle_rad &&
          guard_state.previous_time_s == saved_state.previous_time_s &&
          guard_result.ik.hip_angle_rad == saved_result.ik.hip_angle_rad &&
          guard_result.status == saved_result.status,
          "failed execution leaves state reference and result unchanged");
}

/// @brief 统计轨迹采样与完整执行路径的全局 new 次数，确认核心零动态分配。
void test_trajectory_zero_allocation() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const TrajectorySegment segment = lift_segment(robot, 1.0);
    TrajectoryConfig config{};
    config.free_axes_mask = 2U;
    TrajectorySample sample{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 10000; ++i) {
        kairtos::wheelleg::sample_trajectory(segment, config, 0.5, sample);
    }
    count_allocations = false;
    check(allocation_count == 0, "sample_trajectory allocated heap memory");

    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 1000; ++i) {
        TrajectoryExecutionState state{};
        state.previous_hip_angle_rad = robot.default_joint_positions_rad[0];
        state.previous_knee_angle_rad = robot.default_joint_positions_rad[1];
        TrajectoryStepResult result{};
        kairtos::wheelleg::execute_trajectory_step(
            robot, 0U, segment, config, 0.5, 0.5, state, result);
    }
    count_allocations = false;
    check(allocation_count == 0,
          "execute_trajectory_step allocated heap memory");
}

}  // namespace

/// @brief 分配内存时按测试开关计数，用于检测轨迹实时路径的堆分配。
/// @param size 请求分配的字节数。
/// @return 分配成功的内存指针；失败时抛出 std::bad_alloc。
void* operator new(std::size_t size) {
    if (count_allocations) {
        ++allocation_count;
    }
    void* pointer = std::malloc(size == 0 ? 1 : size);
    if (pointer == nullptr) {
        throw std::bad_alloc();
    }
    return pointer;
}

/// @brief 释放全局 operator new 分配的内存。
/// @param pointer 待释放指针，可为 nullptr。
void operator delete(void* pointer) noexcept {
    std::free(pointer);
}

/// @brief 带大小的全局 operator delete。
/// @param pointer 待释放指针，可为 nullptr。
/// @param ignored_size 分配大小；本实现不使用。
void operator delete(void* pointer, std::size_t ignored_size) noexcept {
    (void)ignored_size;
    std::free(pointer);
}

/// @brief 运行全部轨迹原生测试并返回退出码。
/// @return 全部通过返回 0，否则返回 1。
int main() {
    test_quintic_reference_table();
    test_trajectory_validation_and_errors();
    test_lift_and_return_sequence();
    test_execution_atomic_failures();
    test_trajectory_zero_allocation();
    if (failures != 0) {
        std::fprintf(stderr, "FAIL: %d wheelleg trajectory assertions\n", failures);
        return 1;
    }
    std::printf(
        "PASS wheelleg trajectory / quintic table, validation errors, "
        "Lift & Return 176 samples, atomic state failures, zero allocation\n"
    );
    return 0;
}
