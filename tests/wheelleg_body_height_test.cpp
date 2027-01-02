// D15 机身高度原生回归：G01–G16、事务失败、时间/观测保护与 C ABI。
// 仅测试桩注入限位/回代阈值；不修改生产代码的关节或模型限制。
#include "controllers/wheelleg/body_height.hpp"
#include "kairtos/wheelleg_body_height.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using namespace kairtos::wheelleg;

namespace {

int failures = 0;
int checks = 0;
unsigned long long sequence_counter = 0;

struct GroupSummary {
    std::string name;
    int checks = 0;
    int failures = 0;
};

std::vector<GroupSummary> groups;

void check(bool condition, const char* group, const char* message) {
    ++checks;
    GroupSummary* summary = nullptr;
    for (auto& item : groups) {
        if (item.name == group) {
            summary = &item;
            break;
        }
    }
    if (summary == nullptr) {
        groups.push_back(GroupSummary{group, 0, 0});
        summary = &groups.back();
    }
    ++summary->checks;
    if (!condition) {
        ++failures;
        ++summary->failures;
        std::fprintf(stderr, "FAIL [%s] %s\n", group, message);
    }
}

RobotState default_state(double time_s = 0.0, double age_s = 0.0) {
    RobotState state{};
    RobotConfig robot = make_wheelleg_12dof_config();
    state.sequence = ++sequence_counter;
    state.joint_count = 12;
    state.valid = true;
    state.sample_time_s = time_s;
    state.age_s = age_s;
    state.base_position_m[2] = 0.42;
    state.base_quaternion_wxyz[0] = 1.0;
    state.base_linear_velocity_body_mps[2] = 0.0;
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        state.joint_positions_rad[i] = robot.default_joint_positions_rad[i];
        state.joint_velocities_rad_s[i] = 0.0;
        state.joint_torques_nm[i] = 0.0;
    }
    state.wheel_contact_mask = 0xFU;
    return state;
}

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

BodyHeightStatus update_at(
    BodyHeightController& controller,
    const RobotConfig& robot,
    double time_s,
    const BodyHeightConfig& config,
    const JointTrackingConfig& tracking,
    BodyHeightOutput& output,
    RobotState* state_out = nullptr,
    double age_s = 0.0
) {
    RobotState state = default_state(time_s, age_s);
    if (state_out != nullptr) {
        *state_out = state;
    }
    return controller.update(state, robot, time_s, config, tracking, output);
}

BodyHeightStatus initialize_default(
    BodyHeightController& controller,
    RobotConfig& robot,
    double now_s,
    const BodyHeightConfig& config,
    double* time_s = nullptr
) {
    const RobotState state = default_state(now_s, 0.0);
    if (time_s != nullptr) {
        *time_s = now_s;
    }
    return controller.initialize(state, robot, now_s, config, 0.4177);
}

bool all_zero_wheel_action(const RobotAction& action) {
    for (std::size_t i = 8U; i < kJointCount12; ++i) {
        if (action.velocity_rad_s[i] != 0.0) {
            return false;
        }
    }
    return action.joint_count == 12U;
}

BodyHeightStatus run_interval(
    BodyHeightController& controller,
    const RobotConfig& robot,
    const BodyHeightConfig& config,
    const JointTrackingConfig& tracking,
    BodyHeightOutput& output,
    double from_s,
    double to_s
) {
    BodyHeightStatus status = BodyHeightStatus::ok;
    const int steps = static_cast<int>(
        std::llround((to_s - from_s) / 0.02));
    for (int i = 1; i <= steps; ++i) {
        status = update_at(
            controller, robot, from_s + i * 0.02, config, tracking, output);
    }
    return status;
}

WheelLegControllerObservation to_c_observation(
    const RobotState& state,
    uint64_t sequence
) {
    WheelLegControllerObservation observation{};
    observation.sequence = sequence;
    observation.joint_count = 12;
    observation.valid = 1;
    observation.sample_time_s = state.sample_time_s;
    for (std::size_t i = 0; i < 3; ++i) {
        observation.base_position_m[i] = state.base_position_m[i];
        observation.base_linear_velocity_world_mps[i] =
            state.base_linear_velocity_body_mps[i];
        observation.base_angular_velocity_rad_s[i] =
            state.base_angular_velocity_rad_s[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
        observation.base_quaternion_wxyz[i] = state.base_quaternion_wxyz[i];
    }
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        observation.joint_positions_rad[i] = state.joint_positions_rad[i];
        observation.joint_velocities_rad_s[i] = state.joint_velocities_rad_s[i];
        observation.joint_torques_nm[i] = state.joint_torques_nm[i];
    }
    observation.wheel_contact_mask = state.wheel_contact_mask;
    return observation;
}

void test_g01_to_g03() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};

    // G01 zero offset: all eight targets stay exactly at the frozen stance.
    {
        BodyHeightController ctl{};
        BodyHeightOutput out{};
        check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
            "G01", "initialize");
        BodyHeightStatus status = update_at(ctl, robot, 0.0, config, tracking, out);
        check(status == BodyHeightStatus::ok && out.action_written,
            "G01", "idle zero frame");
        for (std::size_t i = 0; i < 8U; ++i) {
            check(near(out.target_joint_rad[i],
                    robot.default_joint_positions_rad[i], 1e-12),
                "G01", "zero target joint equals default");
            check(out.reference.velocity_rad_s[i] == 0.0,
                "G01", "zero differential velocity");
        }
        check(all_zero_wheel_action(out.action), "G01", "four wheel targets zero");
        check(ctl.start({1, 0.0, 1.0}, 0.02, config) == BodyHeightStatus::ok,
            "G01", "zero command accepted");
        for (int k = 1; k <= 50; ++k) {
            status = update_at(ctl, robot, 0.02 + k * 0.02, config, tracking, out);
            check(status == BodyHeightStatus::ok ||
                    status == BodyHeightStatus::finished,
                "G01", "zero trajectory status");
            check(near(out.desired_height_offset_m, 0.0, 1e-12),
                "G01", "zero trajectory stays zero");
        }
        check(status == BodyHeightStatus::finished, "G01", "zero trajectory finishes");
    }

    // G02 positive offset: wheel centres move down in body Z by the same amount.
    {
        BodyHeightController ctl{};
        BodyHeightOutput out{};
        check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
            "G02", "initialize");
        BodyHeightStatus status = update_at(ctl, robot, 0.0, config, tracking, out);
        check(status == BodyHeightStatus::ok, "G02", "baseline update");
        const auto initial = ctl.initial_wheels();
        check(near(initial[0].z, -0.327529, 2e-6), "G02", "FL FK baseline");
        check(near(initial[1].z, -0.325167, 2e-6), "G02", "FR FK baseline");
        check(near(initial[2].z, -0.328097, 2e-6), "G02", "RL FK baseline");
        check(near(initial[3].z, -0.327813, 2e-6), "G02", "RR FK baseline");
        check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
            "G02", "start +20 mm");
        status = run_interval(ctl, robot, config, tracking, out, 0.0, 1.0);
        check(status == BodyHeightStatus::finished, "G02", "finish");
        check(near(out.desired_height_offset_m, 0.02, 1e-12),
            "G02", "desired +20 mm");
        for (std::size_t leg = 0; leg < 4U; ++leg) {
            check(near(out.target_wheel_body_m[leg].z,
                    initial[leg].z - 0.02, 1e-12),
                "G02", "target wheel Z shifted down 20 mm");
            check(out.achieved_wheel_body_m[leg].z <
                    initial[leg].z - 0.0199,
                "G02", "FK achieves downward wheel target");
            check(out.leg_fk_error_m[leg] <= config.max_fk_error_m,
                "G02", "FK XZ error within bound");
        }
        check(all_zero_wheel_action(out.action), "G02", "wheels remain zero");
    }

    // G03 negative offset: wheel centres move up in body Z.
    {
        BodyHeightController ctl{};
        BodyHeightOutput out{};
        check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
            "G03", "initialize");
        update_at(ctl, robot, 0.0, config, tracking, out);
        const auto initial = ctl.initial_wheels();
        check(ctl.start({1, -0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
            "G03", "start -20 mm");
        const BodyHeightStatus status = run_interval(
            ctl, robot, config, tracking, out, 0.0, 1.0);
        check(status == BodyHeightStatus::finished, "G03", "finish");
        check(near(out.desired_height_offset_m, -0.02, 1e-12),
            "G03", "desired -20 mm");
        for (std::size_t leg = 0; leg < 4U; ++leg) {
            check(near(out.target_wheel_body_m[leg].z,
                    initial[leg].z + 0.02, 1e-12),
                "G03", "target wheel Z shifted up 20 mm");
            check(out.achieved_wheel_body_m[leg].z >
                    initial[leg].z + 0.0199,
                "G03", "FK achieves upward wheel target");
        }
    }
}

void test_g04_different_starts() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G04", "initialize");
    update_at(ctl, robot, 0.0, config, tracking, out);
    const double targets[] = {0.008, -0.004, 0.012, 0.0};
    double start_offset = 0.0;
    double time_s = 0.0;
    unsigned long long sequence = 1;
    for (double target : targets) {
        time_s += 0.02;
        check(ctl.start({sequence++, target, 1.0}, time_s, config) ==
                BodyHeightStatus::ok,
            "G04", "chain start accepted");
        check(update_at(ctl, robot, time_s, config, tracking, out) ==
                BodyHeightStatus::ok,
            "G04", "segment start update");
        check(near(out.desired_height_offset_m, start_offset, 1e-12),
            "G04", "segment starts from previous accepted endpoint");
        const double segment_start = time_s;
        time_s += 1.0;
        check(run_interval(ctl, robot, config, tracking, out,
                segment_start, time_s) ==
                BodyHeightStatus::finished, "G04", "segment endpoint finished");
        check(near(out.desired_height_offset_m, target, 1e-12),
            "G04", "segment endpoint reaches absolute target");
        start_offset = target;
    }
    check(near(out.desired_height_offset_m, 0.0, 1e-12),
        "G04", "fourth segment returns to zero");
}

void test_g05_quintic_boundaries() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G05", "initialize");
    check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G05", "start");
    check(update_at(ctl, robot, 0.0, config, tracking, out) == BodyHeightStatus::ok,
        "G05", "start sample");
    check(near(out.desired_height_offset_m, 0.0, 1e-15) &&
            near(out.desired_vertical_speed_mps, 0.0, 1e-15) &&
            near(out.desired_vertical_acceleration_mps2, 0.0, 1e-15),
        "G05", "analytic start is zero position/velocity/acceleration");
    check(run_interval(ctl, robot, config, tracking, out, 0.0, 0.5) ==
            BodyHeightStatus::ok, "G05", "half sample status");
    check(near(out.desired_height_offset_m, 0.01, 1e-15),
        "G05", "midpoint is half offset");
    check(near(out.desired_vertical_speed_mps, 0.0375, 1e-12),
        "G05", "peak velocity analytic");
    check(near(out.desired_vertical_acceleration_mps2, 0.0, 1e-12),
        "G05", "midpoint acceleration zero");
    check(run_interval(ctl, robot, config, tracking, out, 0.5, 1.0) ==
            BodyHeightStatus::finished, "G05", "finish sample");
    check(near(out.desired_height_offset_m, 0.02, 1e-15) &&
            near(out.desired_vertical_speed_mps, 0.0, 1e-15) &&
            near(out.desired_vertical_acceleration_mps2, 0.0, 1e-15),
        "G05", "analytic endpoint is zero velocity/acceleration");
}

void test_g06_to_g09_commands() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G06-G09", "initialize");
    update_at(ctl, robot, 0.0, config, tracking, out);
    check(ctl.start({1, 0.01, 1.0}, 0.02, config) == BodyHeightStatus::ok,
        "G06-G09", "seed accepted command");
    update_at(ctl, robot, 0.02, config, tracking, out);
    run_interval(ctl, robot, config, tracking, out, 0.02, 1.02);
    check(out.status == BodyHeightStatus::finished, "G06-G09", "seed finished");
    const BodyHeightCommand before = ctl.accepted_command();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    check(ctl.start({2, nan, 1.0}, 1.05, config) ==
            BodyHeightStatus::invalid_command,
        "G06", "NaN offset rejected");
    check(ctl.start({2, 0.0, inf}, 1.05, config) ==
            BodyHeightStatus::invalid_command,
        "G06", "Inf duration rejected");
    check(ctl.start({2, inf, 1.0}, 1.05, config) ==
            BodyHeightStatus::invalid_command,
        "G06", "Inf offset rejected");
    check(ctl.start({2, 0.0, nan}, 1.05, config) ==
            BodyHeightStatus::invalid_command,
        "G06", "NaN duration rejected");
    check(ctl.start({2, 0.0, 0.0}, 1.05, config) ==
            BodyHeightStatus::invalid_command,
        "G07", "zero duration rejected");
    check(ctl.start({2, 0.0, -1.0}, 1.05, config) ==
            BodyHeightStatus::invalid_command,
        "G07", "negative duration rejected");
    check(ctl.start({2, 0.0201, 1.0}, 1.05, config) ==
            BodyHeightStatus::height_limit_exceeded,
        "G08", "up height limit rejected");
    check(ctl.start({2, -0.0201, 1.0}, 1.05, config) ==
            BodyHeightStatus::height_limit_exceeded,
        "G08", "down height limit rejected");
    check(ctl.start({2, 0.0, 0.2}, 1.05, config) ==
            BodyHeightStatus::trajectory_limit_exceeded,
        "G09", "20 mm / 0.2 s peak limits rejected");
    check(ctl.start({2, -0.02, 5.0}, 1.05, config) == BodyHeightStatus::ok,
        "G09", "long return accepted for next seed");
    update_at(ctl, robot, 1.05, config, tracking, out);
    run_interval(ctl, robot, config, tracking, out, 1.05, 6.05);
    check(out.status == BodyHeightStatus::finished, "G09", "return finished");
    const BodyHeightCommand at_minus = ctl.accepted_command();
    check(ctl.start({3, 0.02, 1.0}, 6.10, config) ==
            BodyHeightStatus::trajectory_limit_exceeded,
        "G09", "40 mm / 1 s segment peak acceleration rejected");
    const BodyHeightCommand after = ctl.accepted_command();
    check(after.sequence == at_minus.sequence &&
            after.height_offset_m == at_minus.height_offset_m &&
            after.duration_s == at_minus.duration_s,
        "G06-G09", "rejected commands never change accepted target");
    (void)before;
}

void test_g09_endpoint_roundoff() {
    // 复现 Linux/GCC 与不同起点下累计时间恰好等于段长时少若干 ULP 的问题。
    // 只允许在终点 ULP 容差内吸附；1 ns 早到必须仍为未完成，且不得多等一个周期。
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    for (double duration : {1.0, 5.0}) {
        const int frames = static_cast<int>(std::llround(duration / 0.02));
        int failed_integer = 0;
        int failed_relative = 0;
        for (int index = 0; index < 300; ++index) {
            const double start = index * 0.01;
            {
                BodyHeightController ctl{};
                BodyHeightOutput out{};
                initialize_default(ctl, robot, start, config);
                ctl.start({1, 0.0, duration}, start, config);
                update_at(ctl, robot, start, config, tracking, out);
                BodyHeightStatus status = BodyHeightStatus::ok;
                for (int k = 1; k <= frames; ++k) {
                    const double now = start + k * 0.02;
                    status = update_at(ctl, robot, now, config, tracking, out);
                }
                if (status != BodyHeightStatus::finished) {
                    ++failed_integer;
                }
            }
            {
                BodyHeightController ctl{};
                BodyHeightOutput out{};
                initialize_default(ctl, robot, start, config);
                ctl.start({1, 0.0, duration}, start, config);
                double now = start;
                update_at(ctl, robot, now, config, tracking, out);
                BodyHeightStatus status = BodyHeightStatus::ok;
                for (int k = 1; k <= frames; ++k) {
                    now += 0.02;
                    status = update_at(ctl, robot, now, config, tracking, out);
                }
                if (status != BodyHeightStatus::finished) {
                    ++failed_relative;
                }
            }
        }
        char message[96]{};
        std::snprintf(message, sizeof(message),
            "integer-frame endpoint exact finish duration=%.0f s", duration);
        check(failed_integer == 0, "G09-ENDPOINT", message);
        std::snprintf(message, sizeof(message),
            "relative-clock endpoint exact finish duration=%.0f s", duration);
        check(failed_relative == 0, "G09-ENDPOINT", message);
    }
    {
        BodyHeightController ctl{};
        BodyHeightOutput out{};
        initialize_default(ctl, robot, 0.0, config);
        ctl.start({1, 0.0, 1.0}, 0.0, config);
        update_at(ctl, robot, 0.0, config, tracking, out);
        const BodyHeightStatus early = update_at(
            ctl, robot, 1.0 - 1e-9, config, tracking, out);
        check(early == BodyHeightStatus::ok, "G09-ENDPOINT",
            "1 ns early must not be snapped to finished");
        const BodyHeightStatus exact = update_at(
            ctl, robot, 1.0, config, tracking, out);
        check(exact == BodyHeightStatus::finished, "G09-ENDPOINT",
            "exact endpoint must finish without an extra cycle");
    }
    // 长时间运行：容差不得随绝对时钟增长而把“提前 1 ns”吸附为 finished；
    // 1.8e9 s 处仅验证可表示的大约 100 us 提前量。
    const double clock_starts[] = {0.0, 5000.0, 86400.0, 1800000000.0};
    for (double duration : {1.0, 5.0}) {
        const int frames = static_cast<int>(std::llround(duration / 0.02));
        for (double start : clock_starts) {
            for (int early = 0; early < 2; ++early) {
                BodyHeightController ctl{};
                BodyHeightOutput out{};
                initialize_default(ctl, robot, start, config);
                ctl.start({1, 0.0, duration}, start, config);
                update_at(ctl, robot, start, config, tracking, out);
                BodyHeightStatus status = BodyHeightStatus::ok;
                for (int k = 1; k <= frames; ++k) {
                    double now = start + k * 0.02;
                    if (early != 0 && k == frames) {
                        const double margin = start > 1.0e6 ? 1.0e-4 : 1.0e-9;
                        now = start + duration - margin;
                    }
                    status = update_at(ctl, robot, now, config, tracking, out);
                }
                char message[128]{};
                std::snprintf(
                    message, sizeof(message),
                    "start=%.0f s duration=%.0f s %s endpoint", start,
                    duration, early != 0 ? "early" : "exact");
                check(
                    early != 0
                        ? status == BodyHeightStatus::ok
                        : status == BodyHeightStatus::finished,
                    "G09-ENDPOINT", message);
            }
        }
    }
}

void test_g10_topology() {
    RobotConfig robot = make_wheelleg_12dof_config();
    BodyHeightController ctl{};
    const BodyHeightConfig config{};
    RobotConfig robot16 = make_wheelleg_16dof_config();
    RobotState state16 = default_state(0.0);
    state16.joint_count = 16;
    check(ctl.initialize(state16, robot16, 0.0, config) ==
            BodyHeightStatus::invalid_config,
        "G10", "16-DOF rejected");
    RobotConfig robot_abd = robot;
    robot_abd.hip_abduction_actuated = true;
    RobotState state12 = default_state(0.0);
    check(ctl.initialize(state12, robot_abd, 0.0, config) ==
            BodyHeightStatus::invalid_config,
        "G10", "actuated hip abduction rejected");
    RobotState wrong_count = default_state(0.0);
    wrong_count.joint_count = 11;
    check(ctl.initialize(wrong_count, robot, 0.0, config) ==
            BodyHeightStatus::invalid_state,
        "G10", "wrong state topology rejected");
}

void test_g11_rr_only_failure() {
    RobotConfig robot = make_wheelleg_12dof_config();
    // 生产限制不放宽；仅在测试配置中把 RR 髋限位锁在默认角，使上升需要 RR 髋运动时失败。
    robot.joints[6].lower_rad = robot.default_joint_positions_rad[6];
    robot.joints[6].upper_rad = robot.default_joint_positions_rad[6];
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G11", "initialize with fault-injection limits");
    update_at(ctl, robot, 0.0, config, tracking, out);
    check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G11", "start");
    const double last_committed_offset = 0.0;
    BodyHeightStatus status = update_at(
        ctl, robot, 0.02, config, tracking, out);
    check(status == BodyHeightStatus::joint_limit_exceeded ||
            status == BodyHeightStatus::ik_failed,
        "G11", "only RR joint-limit failure detected");
    check((out.failed_leg_mask & 8U) == 8U, "G11", "failed mask includes RR");
    check(!out.reference.valid, "G11", "failure reference is invalid");
    check(out.segment_faulted && !out.active, "G11", "segment frozen after failure");
    check(ctl.accepted_command().sequence == 1 &&
            near(ctl.accepted_command().height_offset_m, 0.02, 1e-12),
        "G11", "accepted target preserved on failure");
    check(out.desired_height_offset_m < 0.02 &&
            out.desired_height_offset_m >= last_committed_offset - 1e-12,
        "G11", "no partial eight-joint candidate committed at failure");
    // 冻结段不自动推进；重新起段必须新序号显式处理。
    update_at(ctl, robot, 1.02, config, tracking, out);
    check(near(out.desired_height_offset_m, last_committed_offset, 1e-12) &&
            out.segment_faulted,
        "G11", "frozen segment holds last committed offset");
    check(ctl.start({2, 0.0, 1.0}, 1.04, config) == BodyHeightStatus::ok,
        "G11", "explicit new sequence restarts from frozen offset");
}

void test_g12_fk_threshold() {
    RobotConfig robot = make_wheelleg_12dof_config();
    BodyHeightConfig config{};
    config.max_fk_error_m = 1e-12;
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G12", "initialize with tiny FK threshold");
    check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G12", "start");
    BodyHeightStatus status = update_at(ctl, robot, 0.0, config, tracking, out);
    bool saw = status == BodyHeightStatus::fk_error_exceeded;
    if (!saw) {
        for (int k = 1; k <= 10; ++k) {
            status = update_at(ctl, robot, k * 0.02, config, tracking, out);
            if (status == BodyHeightStatus::fk_error_exceeded) {
                saw = true;
                break;
            }
        }
    }
    check(saw, "G12", "FK error threshold rejected");
    check(out.max_fk_error_m > config.max_fk_error_m && !out.reference.valid,
        "G12", "FK diagnostic and invalid reference");
    check(out.failed_leg_mask != 0U && out.segment_faulted,
        "G12", "failed legs visible and segment frozen");
    check(ctl.accepted_command().sequence == 1,
        "G12", "accepted command preserved");
}

void test_g13_clock() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G13", "initialize");
    update_at(ctl, robot, 0.0, config, tracking, out);
    check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G13", "start");
    check(update_at(ctl, robot, 0.0, config, tracking, out) == BodyHeightStatus::ok,
        "G13", "first update at start time allowed");
    check(update_at(ctl, robot, 0.0, config, tracking, out) ==
            BodyHeightStatus::invalid_time,
        "G13", "duplicate clock rejected");
    check(update_at(ctl, robot, -0.02, config, tracking, out) ==
            BodyHeightStatus::invalid_time,
        "G13", "backward clock rejected");
    check(out.action_written && all_zero_wheel_action(out.action),
        "G13", "time rejection still writes zero-wheel hold action");
    const double frozen_elapsed = out.planned_elapsed_s;
    check(update_at(ctl, robot, 0.02, config, tracking, out) == BodyHeightStatus::ok,
        "G13", "clock recovers after rejected frames");
    check(out.planned_elapsed_s > frozen_elapsed,
        "G13", "trajectory did not advance during invalid clocks");
}

void test_g14_stale_observation() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G14", "initialize");
    check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G14", "start");
    update_at(ctl, robot, 0.0, config, tracking, out);
    RobotState stale = default_state(0.0, 0.11);
    BodyHeightStatus status = BodyHeightStatus::ok;
    for (int i = 0; i < 5; ++i) {
        stale.sequence = ++sequence_counter;
        status = ctl.update(stale, robot, 0.02 * (i + 1), config, tracking, out);
    }
    check(out.tracking_status == JointTrackingStatus::persistent_observation_loss,
        "G14", "persistent observation loss returned");
    check(out.tracking.observation_loss_latched &&
            out.action_written && all_zero_wheel_action(out.action),
        "G14", "observation loss latched with safe action");
    check(out.status == BodyHeightStatus::tracking_failed,
        "G14", "top status reports tracking failure");
    check(!out.reference.valid, "G14", "stale frame never submits new reference");
    RobotState valid = default_state(0.20, 0.0);
    status = ctl.update(valid, robot, 0.20, config, tracking, out);
    check(status == BodyHeightStatus::tracking_failed &&
            out.tracking.observation_loss_latched,
        "G14", "latched observation protection persists without reset");
}

void test_g15_idempotency() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G15", "initialize");
    update_at(ctl, robot, 0.0, config, tracking, out);
    check(ctl.start({7, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G15", "start");
    update_at(ctl, robot, 0.0, config, tracking, out);
    run_interval(ctl, robot, config, tracking, out, 0.0, 0.5);
    check(near(out.desired_height_offset_m, 0.01, 1e-12),
        "G15", "half trajectory reached");
    check(ctl.start({7, 0.02, 1.0}, 0.5, config) == BodyHeightStatus::ok,
        "G15", "duplicate command idempotent while active");
    run_interval(ctl, robot, config, tracking, out, 0.5, 0.6);
    const double expected = 0.02 * (10 * 0.6 * 0.6 * 0.6 -
        15 * 0.6 * 0.6 * 0.6 * 0.6 + 6 * 0.6 * 0.6 * 0.6 * 0.6 * 0.6);
    check(near(out.desired_height_offset_m, expected, 1e-12),
        "G15", "duplicate command did not reset trajectory clock");
    check(ctl.start({7, 0.01, 1.0}, 0.6, config) ==
            BodyHeightStatus::invalid_command,
        "G15", "same sequence conflicting content rejected");
    run_interval(ctl, robot, config, tracking, out, 0.6, 1.6);
    check(out.status == BodyHeightStatus::finished &&
            near(out.desired_height_offset_m, 0.02, 1e-12),
        "G15", "trajectory finishes once without accumulation");
}

void test_g16_reset_and_rearm() {
    RobotConfig robot = make_wheelleg_12dof_config();
    const BodyHeightConfig config{};
    const JointTrackingConfig tracking{};
    BodyHeightController ctl{};
    BodyHeightOutput out{};
    check(initialize_default(ctl, robot, 0.0, config) == BodyHeightStatus::ok,
        "G16", "initialize");
    update_at(ctl, robot, 0.0, config, tracking, out);
    check(ctl.start({1, 0.02, 1.0}, 0.0, config) == BodyHeightStatus::ok,
        "G16", "start");
    update_at(ctl, robot, 0.0, config, tracking, out);
    run_interval(ctl, robot, config, tracking, out, 0.0, 1.0);
    const auto moved = out.target_joint_rad;
    // 用成功参考作为“实际姿态”，确保 reset_for_recovery 后确有非零 rearm 距离。
    RobotState actual = default_state(1.0);
    for (std::size_t i = 0; i < 8U; ++i) {
        actual.joint_positions_rad[i] = moved[i];
    }
    ctl.request_emergency_stop();
    BodyHeightStatus status = update_at(ctl, robot, 1.02, config, tracking, out);
    check(status == BodyHeightStatus::emergency_stop &&
            out.tracking.emergency_stop_latched &&
            out.action_written && all_zero_wheel_action(out.action),
        "G16", "emergency latched and safe action written");

    // 普通规划 reset 不解除跟踪器锁存。
    ctl.reset();
    check(!ctl.initialized(), "G16", "reset clears planning");
    check(ctl.initialize(default_state(1.04), robot, 1.04, config, 0.4177) ==
            BodyHeightStatus::ok,
        "G16", "reinitialize planning only");
    status = update_at(ctl, robot, 1.04, config, tracking, out);
    check(status == BodyHeightStatus::emergency_stop &&
            out.tracking.emergency_stop_latched,
        "G16", "planning reset preserves emergency latch");

    // 显式恢复：规划清空、跟踪器 reset→rearm；旧轨迹不得残留。
    ctl.reset_for_recovery();
    check(ctl.initialize(actual, robot, 1.06, config, 0.4177) == BodyHeightStatus::ok,
        "G16", "reinitialize after recovery");
    check(ctl.accepted_command().sequence == 0U &&
            near(ctl.accepted_command().height_offset_m, 0.0, 1e-12),
        "G16", "old trajectory cleared");
    status = ctl.update(actual, robot, 1.06, config, tracking, out);
    check((status == BodyHeightStatus::tracking_failed) &&
            out.tracking_status == JointTrackingStatus::rearm_in_progress &&
            out.action_written && all_zero_wheel_action(out.action),
        "G16", "rearm starts with safe zero-wheel action");
    bool reached_ok = false;
    for (int i = 1; i <= 200; ++i) {
        actual.sequence = ++sequence_counter;
        actual.sample_time_s = 1.06 + i * 0.02;
        status = ctl.update(actual, robot, 1.06 + i * 0.02, config, tracking, out);
        check(out.tracking.max_command_rate_rad_s <=
                tracking.max_command_rate_rad_s + 1e-9,
            "G16", "rearm command rate bounded");
        if (status == BodyHeightStatus::ok &&
            out.tracking_status == JointTrackingStatus::ok) {
            reached_ok = true;
            break;
        }
    }
    check(reached_ok, "G16", "rearm completes to ok");
    reset_body_height(ctl);
    (void)status;
}

void test_c_abi() {
    WheelLegBodyHeightController* handle = nullptr;
    check(wheelleg_body_height_abi_version() ==
            WHEEL_LEG_BODY_HEIGHT_ABI_VERSION,
        "ABI", "version");
    check(wheelleg_body_height_create(nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "create null out");
    check(wheelleg_body_height_create(&handle) == WHEEL_LEG_BODY_HEIGHT_OK &&
            handle != nullptr,
        "ABI", "create handle");
    WheelLegBodyHeightConfig config{};
    check(wheelleg_body_height_default_config(&config) ==
            WHEEL_LEG_BODY_HEIGHT_OK &&
            near(config.max_up_offset_m, 0.020, 0.0) &&
            near(config.max_down_offset_m, 0.020, 0.0) &&
            near(config.max_vertical_speed_mps, 0.05, 0.0) &&
            near(config.max_vertical_acceleration_mps2, 0.20, 0.0) &&
            near(config.control_period_s, 0.020, 0.0) &&
            near(config.max_fk_error_m, 1e-4, 0.0),
        "ABI", "default config");
    check(wheelleg_body_height_default_config(nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "default config null");
    check(wheelleg_body_height_reset(nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "reset null");
    check(wheelleg_body_height_reset_for_recovery(nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "reset recovery null");
    check(wheelleg_body_height_request_emergency_stop(nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "emergency null");
    check(wheelleg_body_height_initialize(
            nullptr, nullptr, 0.0, nullptr, 0.0) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "initialize null");
    check(wheelleg_body_height_start(
            nullptr, nullptr, 0.0, nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "start null");
    WheelLegBodyHeightOutput output{};
    check(wheelleg_body_height_update(
            nullptr, nullptr, 0.0, nullptr, &output) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT &&
            output.status == WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "update null");
    check(wheelleg_body_height_update(
            handle, nullptr, 0.0, &config, &output) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "update null observation");
    check(wheelleg_body_height_update(
            handle, nullptr, 0.0, &config, nullptr) ==
            WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT,
        "ABI", "update null output");

    RobotState state = default_state(0.0);
    WheelLegControllerObservation observation = to_c_observation(state, 1);
    check(wheelleg_body_height_initialize(
            handle, &observation, 0.0, &config, 0.42) ==
            WHEEL_LEG_BODY_HEIGHT_OK,
        "ABI", "initialize valid observation");
    check(wheelleg_body_height_update(
            handle, &observation, 0.0, &config, &output) ==
            WHEEL_LEG_BODY_HEIGHT_OK &&
            output.status == WHEEL_LEG_BODY_HEIGHT_OK &&
            output.action_written == 1U &&
            output.reference_joint_count == 12U &&
            output.tracking.update_count == 1U,
        "ABI", "update mapping and zero-motion output");
    for (double value : output.initial_wheel_body_m[0]) {
        check(std::isfinite(value), "ABI", "initial wheel finite");
    }
    WheelLegBodyHeightCommand command{2, 0.02, 1.0};
    check(wheelleg_body_height_start(handle, &command, 0.02, &config) ==
            WHEEL_LEG_BODY_HEIGHT_OK,
        "ABI", "start valid");
    state.sequence = 2;
    state.sample_time_s = 0.02;
    observation = to_c_observation(state, 2);
    check(wheelleg_body_height_update(
            handle, &observation, 0.02, &config, &output) ==
            WHEEL_LEG_BODY_HEIGHT_OK,
        "ABI", "first motion update");
    int abi_motion_status = WHEEL_LEG_BODY_HEIGHT_OK;
    for (int step = 2; step <= 51; ++step) {
        state.sequence = 2U + static_cast<unsigned long long>(step);
        state.sample_time_s = 0.02 * step;
        observation = to_c_observation(state, state.sequence);
        abi_motion_status = wheelleg_body_height_update(
            handle, &observation, 0.02 * step, &config, &output);
    }
    check(abi_motion_status == WHEEL_LEG_BODY_HEIGHT_FINISHED,
        "ABI", "motion finish");
    check(near(output.desired_height_offset_m, 0.02, 1e-12) &&
            output.ik_status == 0 &&
            output.reference_valid == 1U,
        "ABI", "finish mapping");

    // valid 整数范围异常进入观测故障保护，不伪装正常帧。
    observation.valid = 2U;
    observation.sequence = 4;
    observation.sample_time_s = 1.04;
    const int invalid_integer_status = wheelleg_body_height_update(
        handle, &observation, 1.04, &config, &output);
    check(invalid_integer_status == WHEEL_LEG_BODY_HEIGHT_TRACKING_FAILED &&
            output.status == WHEEL_LEG_BODY_HEIGHT_TRACKING_FAILED &&
            output.tracking.last_status ==
                static_cast<int32_t>(
                    JointTrackingStatus::invalid_state) &&
            output.action_written == 1U,
        "ABI", "valid integer >1 rejected into observation protection");

    check(std::strcmp(
            wheelleg_body_height_status_name(
                static_cast<int>(BodyHeightStatus::height_limit_exceeded)),
            "height_limit_exceeded") == 0,
        "ABI", "status name");
    wheelleg_body_height_destroy(handle);
    wheelleg_body_height_destroy(nullptr);
}

}  // namespace

int main(int argc, char** argv) {
    test_g01_to_g03();
    test_g04_different_starts();
    test_g05_quintic_boundaries();
    test_g06_to_g09_commands();
    test_g09_endpoint_roundoff();
    test_g10_topology();
    test_g11_rr_only_failure();
    test_g12_fk_threshold();
    test_g13_clock();
    test_g14_stale_observation();
    test_g15_idempotency();
    test_g16_reset_and_rearm();
    test_c_abi();
    if (argc > 1) {
        std::ofstream report(argv[1]);
        if (!report) {
            std::fprintf(stderr, "cannot write native report %s\n", argv[1]);
            return 2;
        }
        report << "{\n"
               << "  \"schema\": \"d15_native_test_v1\",\n"
               << "  \"experiment_run_id\": ";
        if (argc > 2) {
            report << "\"" << argv[2] << "\"";
        } else {
            report << "null";
        }
        report << ",\n  \"git_commit\": ";
        if (argc > 3 && argv[3][0] != '\0') {
            report << "\"" << argv[3] << "\"";
        } else {
            report << "null";
        }
        report << ",\n"
               << "  \"checks\": " << checks << ",\n"
               << "  \"failures\": " << failures << ",\n"
               << "  \"status\": \"" << (failures == 0 ? "PASS" : "FAIL") << "\",\n"
               << "  \"groups\": {\n";
        for (std::size_t i = 0; i < groups.size(); ++i) {
            const auto& group = groups[i];
            report << "    \"" << group.name << "\": {"
                   << "\"checks\": " << group.checks << ", "
                   << "\"failures\": " << group.failures << ", "
                   << "\"PASS\": " << (group.failures == 0 ? "true" : "false")
                   << "}" << (i + 1U == groups.size() ? "\n" : ",\n");
        }
        report << "  }\n}\n";
    }
    if (failures != 0) {
        std::fprintf(stderr, "D15 native failures=%d checks=%d\n", failures, checks);
        return 1;
    }
    std::printf(
        "PASS D15 native G01-G16, C ABI and reset/rearm "
        "(%d checks)\n", checks);
    return 0;
}
