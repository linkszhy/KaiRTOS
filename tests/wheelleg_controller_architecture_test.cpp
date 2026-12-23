#include "kairtos/wheelleg_controller.h"

#include "controllers/wheelleg/velocity.hpp"
#include "controllers/wheelleg/velocity_controller.hpp"
#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_topology.hpp"
#include "controllers/wheelleg/state_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>
#include <utility>

namespace {

using kairtos::wheelleg::ControlStatus;
using kairtos::wheelleg::MotionCommand;
using kairtos::wheelleg::MotionMode;
using kairtos::wheelleg::RobotAction;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotObservation;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::VelocityController;
using kairtos::wheelleg::WheelLegStateEstimator;

int failures = 0;
bool count_allocations = false;
std::size_t allocation_count = 0;

/// @brief 记录断言失败但不立即退出，便于一次看完所有回归项。
/// @param condition 期望为真的条件。
/// @param message 失败说明。
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/// @brief 比较两个有限浮点数是否在容差内相等。
/// @param actual 实际值。
/// @param expected 期望值。
/// @param tolerance 绝对误差容差，默认 1e-12。
/// @return 误差不超过容差返回 true。
bool close(double actual, double expected, double tolerance = 1e-12) {
    return std::abs(actual - expected) <= tolerance;
}

/// @brief 构造一个有效且速度、姿态默认为直立的 12-DOF 估计状态。
/// @param config 12-DOF 机器人配置。
/// @param vx_body 机体系前进速度，单位 m/s。
/// @param age_s 观测年龄，单位 s。
/// @return 所有关节字段有限、valid=true 的状态。
RobotState make_state(const RobotConfig& config, double vx_body, double age_s = 0.02) {
    RobotState state{};
    state.valid = true;
    state.joint_count = static_cast<std::uint32_t>(config.joint_count);
    state.sample_time_s = 10.0;
    state.age_s = age_s;
    state.base_position_m[2] = 0.42;
    state.base_quaternion_wxyz[0] = 1.0;
    state.base_linear_velocity_body_mps[0] = vx_body;
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        state.joint_positions_rad[i] = config.default_joint_positions_rad[i];
    }
    return state;
}

/// @brief 用 RobotConfig 构造旧 Phase-1 速度核心所需的 Config。
/// @param robot 12-DOF 或 16-DOF 配置。
/// @return 参数同步、12 腿布局中固定外展补 0 的旧 Config。
kairtos::wheelleg::Config make_legacy_config(const RobotConfig& robot) {
    kairtos::wheelleg::Config legacy{};
    legacy.radius_m = robot.wheel_radius_m;
    legacy.kp = robot.velocity_kp;
    legacy.correction_limit_rad_s = robot.correction_limit_rad_s;
    legacy.wheel_limit_rad_s = robot.wheel_speed_limit_rad_s;
    if (robot.joint_count == kairtos::wheelleg::kJointCount12) {
        for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
            legacy.stance_rad[3 * leg] = 0.0;
            legacy.stance_rad[3 * leg + 1] = robot.default_joint_positions_rad[2 * leg];
            legacy.stance_rad[3 * leg + 2] = robot.default_joint_positions_rad[2 * leg + 1];
        }
    } else {
        for (std::size_t i = 0; i < 12; ++i) {
            legacy.stance_rad[i] = robot.default_joint_positions_rad[i];
        }
    }
    return legacy;
}

/// @brief 比较统一控制器动作与旧核心动作在物理上相同的腿/轮目标。
/// @param robot 本次使用的机器人配置。
/// @param next 新统一控制器输出的 RobotAction。
/// @param legacy 旧 velocity.hpp compute 输出的 Action。
/// @return 所有有效关节目标一致返回 true。
bool same_physical_action(
    const RobotConfig& robot,
    const RobotAction& next,
    const kairtos::wheelleg::Action& legacy
) {
    if (robot.joint_count == kairtos::wheelleg::kJointCount12) {
        for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
            if (!close(next.position_rad[2 * leg], legacy.leg_rad[3 * leg + 1]) ||
                !close(next.position_rad[2 * leg + 1], legacy.leg_rad[3 * leg + 2]) ||
                !close(next.velocity_rad_s[8 + leg], legacy.wheel_rad_s[leg])) {
                return false;
            }
        }
        return true;
    }
    for (std::size_t i = 0; i < 12; ++i) {
        if (!close(next.position_rad[i], legacy.leg_rad[i])) {
            return false;
        }
    }
    for (std::size_t i = 0; i < 4; ++i) {
        if (!close(next.velocity_rad_s[12 + i], legacy.wheel_rad_s[i])) {
            return false;
        }
    }
    return true;
}

/// @brief 验证 12/16-DOF 配置、整机质量、关节限制和控制模式。
void test_robot_config() {
    const RobotConfig config12 = kairtos::wheelleg::make_wheelleg_12dof_config();
    check(config12.joint_count == 12 && config12.link_count == 17, "12-DOF config counts");
    check(!config12.hip_abduction_actuated, "12-DOF must fix abduction");
    check(close(config12.total_mass_kg, 18.0377), "12-DOF total mass");
    check(close(config12.wheel_radius_m, 0.10), "wheel radius in robot config");
    check(config12.observation_timeout_s > 0.0 && config12.control_period_s == 0.02,
          "control timing in robot config");
    double mass_sum = 0.0;
    for (std::size_t i = 0; i < config12.link_count; ++i) {
        mass_sum += config12.links[i].mass_kg;
        check(config12.links[i].name != nullptr, "link name");
        check(config12.links[i].mass_kg >= 0.0, "link mass");
        check(std::isfinite(config12.links[i].inertia_kg_m2[0]), "link inertia");
    }
    check(close(mass_sum, config12.total_mass_kg, 1e-9), "link masses sum to total");
    for (std::size_t i = 0; i < 8; ++i) {
        const auto& joint = config12.joints[i];
        check(joint.control_mode == kairtos::wheelleg::ActuatorMode::position, "leg position mode");
        check(joint.role == kairtos::wheelleg::JointRole::hip_pitch ||
              joint.role == kairtos::wheelleg::JointRole::knee, "only hip pitch/knee active");
        check(joint.max_torque_nm == 17.0 && joint.direction == 1, "leg actuator props");
    }
    for (std::size_t i = 8; i < 12; ++i) {
        const auto& joint = config12.joints[i];
        check(joint.role == kairtos::wheelleg::JointRole::wheel, "wheel role");
        check(joint.control_mode == kairtos::wheelleg::ActuatorMode::velocity, "wheel velocity mode");
        check(!joint.has_position_limit, "continuous wheel has no position limit");
    }
    check(close(config12.default_joint_positions_rad[0], 0.550), "default stance hip");
    check(close(config12.default_joint_positions_rad[1], -1.125), "default stance knee");
    check(kairtos::wheelleg::valid_velocity_config(config12), "default 12-DOF config must be valid");

    const RobotConfig config16 = kairtos::wheelleg::make_wheelleg_16dof_config();
    check(config16.joint_count == 16 && config16.hip_abduction_actuated, "16-DOF reference");
    check(config16.joints[0].role == kairtos::wheelleg::JointRole::hip_abduction,
          "legacy first joint is abduction");
    check(close(config16.joints[0].lower_rad, -0.436) &&
          close(config16.joints[0].upper_rad, 0.611), "legacy abduction range");
    check(kairtos::wheelleg::valid_robot_topology(config12) &&
          kairtos::wheelleg::valid_robot_topology(config16),
          "both default topologies pass the shared validator");

    RobotConfig swapped = config12;
    std::swap(swapped.joints[0], swapped.joints[2]);
    std::swap(swapped.joints[1], swapped.joints[3]);
    check(!kairtos::wheelleg::valid_robot_topology(swapped),
          "swapping FL/FR joint configs must fail shared topology validation");
    check(!kairtos::wheelleg::valid_velocity_config(swapped),
          "velocity controller must use the shared topology validator");

    RobotConfig bad_id = config12;
    bad_id.joints[0].id = 2;
    RobotConfig bad_leg = config12;
    bad_leg.joints[0].leg = kairtos::wheelleg::LegId::front_right;
    RobotConfig bad_name = config12;
    bad_name.joints[3].name = "fl_knee_joint";
    check(!kairtos::wheelleg::valid_velocity_config(bad_id) &&
          !kairtos::wheelleg::valid_velocity_config(bad_leg) &&
          !kairtos::wheelleg::valid_velocity_config(bad_name),
          "velocity controller rejects id, leg and name mismatches");
    RobotConfig unsupported{};
    check(!kairtos::wheelleg::make_robot_config(13, unsupported), "unsupported DOF rejected");
}

/// @brief 验证原始观测估计器的四元数、速度投影、年龄和失败保护。
void test_state_estimator() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotObservation raw{};
    raw.joint_count = 12;
    raw.sample_time_s = 10.0;
    raw.base_position_m[2] = 0.42;
    const double half = std::sqrt(0.5);
    raw.base_quaternion_wxyz[0] = half;
    raw.base_quaternion_wxyz[3] = half;  // 绕 z 轴偏航 90°。
    raw.base_linear_velocity_world_mps[1] = 0.2;
    raw.wheel_contact_mask = 0b1011;
    raw.motor_saturated_mask = 0b100000000001;
    raw.joint_torques_nm[10] = 17.0;
    RobotState estimated{};
    const WheelLegStateEstimator estimator;
    check(estimator.estimate(raw, config, 10.04, estimated), "valid observation estimate");
    check(estimated.valid && estimated.joint_count == 12, "estimated state validity");
    check(close(estimated.age_s, 0.04), "estimated observation age");
    check(close(estimated.base_linear_velocity_body_mps[0], 0.2, 1e-12),
          "world y velocity rotated to body x");
    check(close(estimated.yaw_rad, 1.5707963267948966, 1e-12), "yaw extraction");
    check(estimated.wheel_contact_mask == raw.wheel_contact_mask, "contact mask preserved");
    check(estimated.motor_saturated_mask == raw.motor_saturated_mask, "saturation mask preserved");
    check(close(estimated.joint_torques_nm[10], 17.0), "joint torque preserved");

    RobotObservation invalid = raw;
    invalid.valid = false;
    RobotState untouched = estimated;
    check(!estimator.estimate(invalid, config, 10.04, untouched), "invalid raw rejected");
    check(untouched.valid && close(untouched.age_s, estimated.age_s), "estimate failure keeps output");
    invalid = raw;
    invalid.base_quaternion_wxyz[0] = 0.0;
    invalid.base_quaternion_wxyz[3] = 0.0;
    check(!estimator.estimate(invalid, config, 10.04, untouched), "zero quaternion rejected");
    check(!estimator.estimate(raw, config, 9.99, untouched), "future sample timestamp rejected");
}

/// @brief 在相同 12/16-DOF 输入上逐项比较新 VelocityController 与旧 compute。
void test_old_new_equivalence() {
    for (const std::size_t dof : {kairtos::wheelleg::kJointCount12,
                                  kairtos::wheelleg::kJointCount16}) {
        RobotConfig robot{};
        check(kairtos::wheelleg::make_robot_config(dof, robot), "make comparison config");
        const double cases[][2] = {{0.2, 0.1}, {0.2, 0.5}, {-0.4, 0.0}, {2.0, 2.0}};
        for (const auto& item : cases) {
            const double target = item[0];
            const double observed = item[1];
            RobotState state = make_state(robot, observed);
            MotionCommand command = kairtos::wheelleg::make_body_velocity_command(target, 7);
            RobotAction next{};
            VelocityController controller;
            check(controller.update(state, command, robot, next) == ControlStatus::ok,
                  "new controller accepts comparison input");
            const auto legacy_cfg = make_legacy_config(robot);
            const kairtos::wheelleg::Observation legacy_obs{observed};
            kairtos::wheelleg::Action legacy_action{};
            check(kairtos::wheelleg::compute(
                      legacy_cfg, legacy_obs, target, legacy_action),
                  "old controller accepts comparison input");
            check(same_physical_action(robot, next, legacy_action),
                  "old and new controller physical outputs differ");
            const double expected_feedback = std::clamp(
                robot.velocity_kp * (target - observed),
                -robot.correction_limit_rad_s,
                robot.correction_limit_rad_s
            );
            check(close(controller.diagnostics().feedback_rad_s,
                        expected_feedback, 1e-12),
                  "new diagnostics feedback");
        }
    }
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_state(robot, 0.1);
    MotionCommand stop = kairtos::wheelleg::make_body_velocity_command(0.2, 9);
    stop.emergency_stop = true;
    RobotAction action{};
    VelocityController controller;
    check(controller.update(state, stop, robot, action) == ControlStatus::ok,
          "emergency stop accepted");
    check(close(action.velocity_rad_s[8], -0.2, 1e-12) &&
          close(controller.diagnostics().target_vx_mps, 0.0),
          "emergency stop targets zero velocity");
    check(action.command_sequence == 9, "action command sequence preserved");
}

/// @brief 验证非法状态、过期观测、非法/不支持指令均失败且不修改动作。
void test_rejections() {
    RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_state(robot, 0.1);
    MotionCommand command = kairtos::wheelleg::make_body_velocity_command(0.2, 3);
    VelocityController controller;
    RobotAction sentinel{};
    sentinel.position_rad[0] = 123.0;
    sentinel.velocity_rad_s[8] = 456.0;
    const RobotAction unchanged = sentinel;
    RobotAction action = sentinel;

    state.valid = false;
    check(controller.update(state, command, robot, action) == ControlStatus::invalid_state,
          "valid=false rejected");
    check(action.position_rad[0] == unchanged.position_rad[0] &&
          action.velocity_rad_s[8] == unchanged.velocity_rad_s[8],
          "invalid state keeps action");
    state = make_state(robot, 0.1);
    state.base_linear_velocity_body_mps[0] = std::numeric_limits<double>::quiet_NaN();
    check(controller.update(state, command, robot, action) == ControlStatus::invalid_state,
          "NaN state rejected");
    state = make_state(robot, 0.1);
    state.age_s = robot.observation_timeout_s + 0.001;
    check(controller.update(state, command, robot, action) == ControlStatus::stale_observation,
          "stale observation rejected");
    state = make_state(robot, 0.1);
    state.age_s = -0.001;
    check(controller.update(state, command, robot, action) == ControlStatus::invalid_state,
          "negative age rejected");
    state = make_state(robot, 0.1);
    state.joint_count = 8;
    check(controller.update(state, command, robot, action) == ControlStatus::invalid_state,
          "joint count mismatch rejected");

    state = make_state(robot, 0.1);
    MotionCommand bad_command = command;
    bad_command.body_velocity_mps[0] = std::numeric_limits<double>::infinity();
    check(controller.update(state, bad_command, robot, action) == ControlStatus::invalid_command,
          "non-finite command rejected");
    bad_command = command;
    bad_command.body_velocity_mps[1] = 0.1;
    check(controller.update(state, bad_command, robot, action) == ControlStatus::unsupported_command,
          "lateral command rejected");
    bad_command = command;
    bad_command.yaw_rate_rad_s = 0.2;
    check(controller.update(state, bad_command, robot, action) == ControlStatus::unsupported_command,
          "yaw command rejected");
    bad_command = command;
    bad_command.mode = static_cast<MotionMode>(99);
    check(controller.update(state, bad_command, robot, action) == ControlStatus::unsupported_command,
          "unknown mode rejected");
    check(action.position_rad[0] == unchanged.position_rad[0] &&
          action.velocity_rad_s[8] == unchanged.velocity_rad_s[8],
          "failed command keeps action");
    robot.wheel_radius_m = 0.0;
    check(controller.update(state, command, robot, action) == ControlStatus::invalid_config,
          "invalid config rejected");
    check(controller.diagnostics().observed_vx_mps == 0.0,
          "failed update clears diagnostics");
}

/// @brief 用全局 new 计数确认实时 update 路径不进行动态分配。
void test_no_allocation_in_update() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_state(robot, 0.1);
    const MotionCommand command = kairtos::wheelleg::make_body_velocity_command(0.2, 2);
    VelocityController controller;
    RobotAction action{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 10000; ++i) {
        controller.update(state, command, robot, action);
    }
    count_allocations = false;
    check(allocation_count == 0, "VelocityController::update allocated heap memory");

    WheelLegController* handle = wheelleg_controller_create(12);
    check(handle != nullptr, "C ABI handle for allocation test");
    if (handle != nullptr) {
        WheelLegControllerState c_state{};
        c_state.joint_count = 12;
        c_state.valid = 1;
        c_state.age_s = 0.02;
        c_state.base_quaternion_wxyz[0] = 1.0;
        c_state.base_linear_velocity_body_mps[0] = 0.1;
        for (std::size_t i = 0; i < 12; ++i) {
            c_state.joint_positions_rad[i] = robot.default_joint_positions_rad[i];
        }
        WheelLegControllerMotionCommand c_command{};
        c_command.mode = WHEEL_LEG_CONTROLLER_BODY_VELOCITY;
        c_command.body_velocity_mps[0] = 0.2;
        WheelLegControllerAction c_action{};
        allocation_count = 0;
        count_allocations = true;
        for (int i = 0; i < 1000; ++i) {
            wheelleg_controller_update(
                handle, &c_state, &c_command, &c_action, nullptr);
        }
        count_allocations = false;
        check(allocation_count == 0, "C ABI update allocated heap memory");
        wheelleg_controller_destroy(handle);
    }
}

/// @brief 验证统一 C ABI 的创建、信息、估计、更新、错误码和输出保护。
void test_unified_c_abi() {
    check(wheelleg_controller_abi_version() == 1U, "unified C ABI version");
    WheelLegController* controller12 = wheelleg_controller_create(12);
    WheelLegController* controller16 = wheelleg_controller_create(16);
    check(controller12 != nullptr && controller16 != nullptr, "C ABI create 12/16");
    check(wheelleg_controller_create(13) == nullptr, "C ABI unsupported DOF");
    WheelLegControllerInfo info{};
    check(wheelleg_controller_get_info(controller12, &info) == 0, "C ABI get info");
    check(info.dof == 12 && info.leg_joint_count == 8 && info.wheel_joint_count == 4 &&
          info.hip_abduction_actuated == 0, "C ABI 12-DOF info");
    check(close(info.default_joint_positions_rad[0], 0.550), "C ABI default stance");
    check(wheelleg_controller_get_info(controller16, &info) == 0 &&
          info.dof == 16 && info.hip_abduction_actuated == 1, "C ABI 16-DOF info");
    check(wheelleg_controller_get_info(controller12, nullptr) == 7, "C ABI null info");

    WheelLegControllerObservation raw{};
    raw.joint_count = 12;
    raw.valid = 1;
    raw.sample_time_s = 20.0;
    raw.base_position_m[2] = 0.42;
    raw.base_quaternion_wxyz[0] = 1.0;
    raw.base_linear_velocity_world_mps[0] = 0.1;
    for (std::size_t i = 0; i < 12; ++i) {
        raw.joint_positions_rad[i] = 0.0;
    }
    WheelLegControllerState state{};
    check(wheelleg_controller_estimate(controller12, &raw, 20.04, &state) == 0,
          "C ABI estimate original observation");
    check(state.valid == 1 && state.joint_count == 12 && close(state.age_s, 0.04),
          "C ABI estimated state");
    check(close(state.base_linear_velocity_body_mps[0], 0.1), "C ABI estimated body vx");

    WheelLegControllerMotionCommand command{};
    command.sequence = 42;
    command.mode = WHEEL_LEG_CONTROLLER_BODY_VELOCITY;
    command.body_velocity_mps[0] = 0.2;
    WheelLegControllerAction action{};
    WheelLegControllerDiagnostics diagnostics{};
    check(wheelleg_controller_update_observation(
              controller12, &raw, 20.04, &command, &action, &diagnostics) == 0,
          "C ABI observation update");
    check(action.command_sequence == 42 && action.joint_count == 12,
          "C ABI action sequence/count");
    check(close(action.velocity_rad_s[8], 2.2), "C ABI wheel target new interface");
    check(close(action.position_rad[0], 0.550), "C ABI leg target new interface");
    check(close(diagnostics.observed_vx_mps, 0.1) &&
          close(diagnostics.feedback_rad_s, 0.2), "C ABI diagnostics new interface");

    WheelLegControllerAction sentinel{};
    sentinel.position_rad[0] = 321.0;
    WheelLegControllerAction untouched = sentinel;
    check(wheelleg_controller_update_observation(
              controller12, &raw, 20.24, &command, &untouched, nullptr) ==
              WHEEL_LEG_CONTROLLER_STALE_OBSERVATION,
          "C ABI stale observation status");
    check(untouched.position_rad[0] == 321.0, "C ABI failure keeps action");
    check(wheelleg_controller_update_observation(
              nullptr, &raw, 20.04, &command, &untouched, nullptr) == 7,
          "C ABI null handle");
    check(wheelleg_controller_update(
              controller12, &state, &command, &untouched, nullptr) == 0,
          "C ABI direct state update");
    check(close(untouched.velocity_rad_s[8], 2.2), "C ABI direct state output");

    // C 字段是 uint32_t，内部 enum class 也必须保留完整宽度。否则 256/257 会被
    // 截成 0/1，把非法模式误当成 idle/body_velocity 并输出轮速。
    check(sizeof(MotionMode) == sizeof(std::uint32_t), "MotionMode width matches C ABI");
    for (const std::uint32_t invalid_mode : {256U, 257U, 0xFFFFFFFFU}) {
        WheelLegControllerMotionCommand invalid_command = command;
        invalid_command.mode = invalid_mode;
        WheelLegControllerAction guarded{};
        guarded.position_rad[0] = 789.0;
        guarded.velocity_rad_s[8] = 987.0;
        check(wheelleg_controller_update(
                  controller12, &state, &invalid_command, &guarded, nullptr) ==
                  WHEEL_LEG_CONTROLLER_UNSUPPORTED_COMMAND,
              "C ABI high-bit mode must be rejected, not narrowed");
        check(guarded.position_rad[0] == 789.0 && guarded.velocity_rad_s[8] == 987.0,
              "invalid C ABI mode keeps action unchanged");
        check(wheelleg_controller_update_observation(
                  controller12, &raw, 20.04, &invalid_command, &guarded, nullptr) ==
                  WHEEL_LEG_CONTROLLER_UNSUPPORTED_COMMAND,
              "C ABI observation entry rejects high-bit mode");
        check(guarded.position_rad[0] == 789.0 && guarded.velocity_rad_s[8] == 987.0,
              "invalid observation-entry mode keeps action unchanged");
    }

    check(wheelleg_controller_set_velocity_gains(controller12, -1.0, 2.0, 13.0) == 1,
          "C ABI invalid gains rejected");
    check(wheelleg_controller_get_info(controller12, &info) == 0 &&
          close(info.velocity_kp, 2.0), "C ABI invalid gains keep old config");
    check(wheelleg_controller_set_velocity_gains(controller12, 0.0, 0.0, 13.0) == 0,
          "C ABI valid gain override");
    check(wheelleg_controller_get_info(controller12, &info) == 0 &&
          close(info.velocity_kp, 0.0), "C ABI gain override visible");
    check(wheelleg_controller_reset(controller12) == 0, "C ABI reset");
    check(wheelleg_controller_reset(nullptr) == 7, "C ABI reset null");
    wheelleg_controller_destroy(controller12);
    wheelleg_controller_destroy(controller16);
    wheelleg_controller_destroy(nullptr);
}

}  // namespace

/// @brief 分配内存时按测试开关累计次数，用于检测实时 update 路径的堆分配。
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

/// @brief 对应全局 operator new 的释放函数。
/// @param pointer 待释放内存；允许为 nullptr。
void operator delete(void* pointer) noexcept {
    std::free(pointer);
}

/// @brief 对应带大小的全局 operator delete，兼容 C++17 分配释放。
/// @param pointer 待释放内存；允许为 nullptr。
/// @param ignored_size 分配大小，本实现不使用。
void operator delete(void* pointer, std::size_t ignored_size) noexcept {
    (void)ignored_size;
    std::free(pointer);
}

/// @brief 运行统一架构的全部原生测试并返回进程退出码。
/// @return 全部断言通过返回 0，否则返回 1。
int main() {
    test_robot_config();
    test_state_estimator();
    test_old_new_equivalence();
    test_rejections();
    test_no_allocation_in_update();
    test_unified_c_abi();
    if (failures != 0) {
        std::fprintf(stderr, "FAIL: %d unified controller architecture assertion(s)\n", failures);
        return 1;
    }
    std::printf(
        "PASS unified controller architecture / config, estimator, old-new equivalence, "
        "rejections, zero-allocation update, C ABI\n"
    );
    return 0;
}
