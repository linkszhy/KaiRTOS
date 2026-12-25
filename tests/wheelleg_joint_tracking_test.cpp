#include "kairtos/wheelleg_joint_tracking.h"

#include "controllers/wheelleg/joint_tracking.hpp"
#include "controllers/wheelleg/robot_topology.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>

namespace {

using kairtos::wheelleg::IKStatus;
using kairtos::wheelleg::JointReference;
using kairtos::wheelleg::JointTrackingConfig;
using kairtos::wheelleg::JointTrackingController;
using kairtos::wheelleg::JointTrackingDiagnostics;
using kairtos::wheelleg::JointTrackingStatus;
using kairtos::wheelleg::RobotAction;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::TrajectoryStatus;
using kairtos::wheelleg::TrajectoryStepResult;

int failures = 0;
bool count_allocations = false;
std::size_t allocation_count = 0;

/// @brief 记录断言失败。
/// @param condition 期望为真的条件。
/// @param message 失败说明。
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/// @brief 构造默认12-DOF有效RobotState。
/// @param robot 默认配置。
/// @return valid=true、age=0、姿态四元数单位、关节为默认站姿的状态。
RobotState make_state(const RobotConfig& robot) {
    RobotState state{};
    state.sequence = 7U;
    state.joint_count = 12U;
    state.valid = true;
    state.sample_time_s = 0.0;
    state.age_s = 0.0;
    state.base_position_m[0] = 0.0;
    state.base_position_m[1] = 0.0;
    state.base_position_m[2] = 0.42;
    state.base_quaternion_wxyz[0] = 1.0;
    for (std::size_t i = 0; i < 12U; ++i) {
        state.joint_positions_rad[i] = robot.default_joint_positions_rad[i];
    }
    return state;
}

/// @brief 构造所有活动腿默认位置、速度/轮目标为0的JointReference。
/// @param robot 默认配置。
/// @return joint_count=12、valid=true的默认参考。
JointReference default_reference(const RobotConfig& robot) {
    JointReference reference{};
    reference.joint_count = 12U;
    reference.valid = true;
    for (std::size_t i = 0; i < 12U; ++i) {
        reference.position_rad[i] = robot.default_joint_positions_rad[i];
    }
    return reference;
}

/// @brief 验证默认参考生成目标动作、保留4轮速度目标并正确计算误差。
void test_tracking_success_and_errors() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_state(robot);
    JointReference reference = default_reference(robot);
    JointTrackingController controller{};
    JointTrackingConfig tracking{};
    RobotAction action{};
    JointTrackingStatus status = controller.update(
        state, reference, robot, tracking, action);
    check(status == JointTrackingStatus::ok, "default tracking update succeeds");
    check(action.command_sequence == state.sequence &&
          action.joint_count == 12U, "action sequence/count");
    for (std::size_t i = 0; i < 8U; ++i) {
        check(action.position_rad[i] == reference.position_rad[i],
              "leg action equals reference target position");
        check(action.velocity_rad_s[i] == 0.0,
              "leg velocity command stays zero under position servo");
    }
    for (std::size_t i = 8; i < 12U; ++i) {
        check(action.velocity_rad_s[i] == 0.0 &&
              action.position_rad[i] == 0.0,
              "default zero wheel velocity targets are preserved");
    }
    const JointTrackingDiagnostics& diagnostics = controller.diagnostics();
    check(diagnostics.last_status == JointTrackingStatus::ok &&
          diagnostics.update_count == 1U &&
          diagnostics.action_written &&
          diagnostics.max_position_error_rad == 0.0 &&
          diagnostics.max_velocity_error_rad_s == 0.0 &&
          diagnostics.max_command_rate_rad_s == 0.0,
          "initial diagnostics zero errors and one update");

    reference.velocity_rad_s[8] = 1.0;
    reference.velocity_rad_s[9] = -2.0;
    reference.velocity_rad_s[10] = 3.0;
    reference.velocity_rad_s[11] = -4.0;
    status = controller.update(state, reference, robot, tracking, action);
    check(status == JointTrackingStatus::ok &&
          diagnostics.max_velocity_error_rad_s == 4.0 &&
          diagnostics.velocity_error_rad_s[8] == 1.0 &&
          diagnostics.max_wheel_velocity_rad_s == 4.0,
          "nonzero wheel velocity targets contribute velocity error diagnostics");
    for (std::size_t i = 8; i < 12U; ++i) {
        check(action.velocity_rad_s[i] == reference.velocity_rad_s[i],
              "4 wheel velocity targets are preserved");
        check(action.position_rad[i] == 0.0,
              "wheel position command is unused zero");
    }
    reference.velocity_rad_s[8] = 0.0;
    reference.velocity_rad_s[9] = 0.0;
    reference.velocity_rad_s[10] = 0.0;
    reference.velocity_rad_s[11] = 0.0;

    // 小误差可观察：首指令相对实际位置 Δq=0.01 小于 rate*period=0.06。
    controller.reset();
    RobotState offset_state = state;
    offset_state.joint_positions_rad[0] += 0.01;
    offset_state.joint_velocities_rad_s[1] = 0.4;
    offset_state.joint_velocities_rad_s[8] = 0.5;
    RobotAction offset_action{};
    status = controller.update(
        offset_state, reference, robot, tracking, offset_action);
    const JointTrackingDiagnostics& offset_diagnostics = controller.diagnostics();
    check(status == JointTrackingStatus::ok,
          "small initial offset within rate limit succeeds");
    check(std::abs(offset_diagnostics.position_error_rad[0] + 0.01) < 1e-12 &&
          std::abs(offset_diagnostics.velocity_error_rad_s[1] + 0.4) < 1e-12 &&
          std::abs(offset_diagnostics.velocity_error_rad_s[8] + 0.5) < 1e-12,
          "e_q=q_ref-q_actual and e_qdot=qdot_ref-qdot_actual");
    check(offset_diagnostics.max_position_error_rad > 0.009999 &&
          offset_diagnostics.max_velocity_error_rad_s > 0.499999 &&
          offset_diagnostics.max_wheel_velocity_rad_s == 0.0,
          "diagnostics report max errors and wheel target speed");
    check(offset_action.position_rad[0] == reference.position_rad[0],
          "C++ does not add a second position PD correction");
}

/// @brief 验证目标角/参考速度/轮速/变化率异常均明确返回并写安全保持动作。
void test_tracking_limit_faults_hold_action() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_state(robot);

    JointTrackingController range_controller{};
    JointReference bad_position = default_reference(robot);
    bad_position.position_rad[0] = robot.joints[0].lower_rad - 0.1;
    RobotAction range_action{};
    range_action.position_rad[0] = 99.0;
    JointTrackingConfig tracking{};
    check(range_controller.update(
              state, bad_position, robot, tracking, range_action) ==
              JointTrackingStatus::joint_target_out_of_range,
          "target outside position range returns explicit status");
    check(range_action.position_rad[0] == state.joint_positions_rad[0] &&
          range_action.position_rad[1] == state.joint_positions_rad[1] &&
          range_action.velocity_rad_s[8] == 0.0 &&
          range_action.position_rad[0] != 99.0,
          "limit fault writes measured-position hold action with zero wheels");

    JointTrackingController joint_speed_controller{};
    JointReference fast_joint = default_reference(robot);
    fast_joint.velocity_rad_s[2] = 12.5;
    RobotAction joint_speed_action{};
    check(joint_speed_controller.update(
              state, fast_joint, robot, tracking, joint_speed_action) ==
              JointTrackingStatus::joint_velocity_limit_exceeded,
          "leg reference speed beyond configured/robot limit rejected");
    check(joint_speed_action.velocity_rad_s[2] == 0.0,
          "joint speed fault writes zero wheel velocity hold");

    JointTrackingController wheel_speed_controller{};
    JointReference fast_wheel = default_reference(robot);
    fast_wheel.velocity_rad_s[8] = 13.5;
    RobotAction wheel_speed_action{};
    check(wheel_speed_controller.update(
              state, fast_wheel, robot, tracking, wheel_speed_action) ==
              JointTrackingStatus::wheel_velocity_limit_exceeded,
          "wheel speed target beyond limit rejected");
    check(wheel_speed_action.velocity_rad_s[8] == 0.0,
          "wheel speed fault outputs zero wheel hold");

    JointTrackingController rate_controller{};
    JointReference jump = default_reference(robot);
    jump.position_rad[0] += 0.10;
    RobotAction rate_action{};
    check(rate_controller.update(
              state, jump, robot, tracking, rate_action) ==
              JointTrackingStatus::command_rate_exceeded,
          "first command above rate limit rejected");
    check(rate_controller.diagnostics().max_command_rate_rad_s > 4.999 &&
          rate_action.position_rad[0] == state.joint_positions_rad[0],
          "rate fault reports actual rate and holds measured position");

    JointTrackingController nan_controller{};
    JointReference nan_reference = default_reference(robot);
    nan_reference.position_rad[3] =
        std::numeric_limits<double>::quiet_NaN();
    RobotAction nan_action{};
    nan_action.position_rad[0] = 42.0;
    check(nan_controller.update(
              state, nan_reference, robot, tracking, nan_action) ==
              JointTrackingStatus::invalid_reference,
          "NaN reference rejected");
    check(nan_action.position_rad[0] == state.joint_positions_rad[0],
          "invalid reference writes safe hold action");
}

/// @brief 验证无效状态/配置不改动作，观测超时写轮速0停车动作，保护与急停锁存、reset 可恢复。
void test_tracking_state_persistence_and_protection() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_state(robot);
    JointReference reference = default_reference(robot);
    JointTrackingConfig tracking{};
    RobotAction action{};
    action.position_rad[0] = 77.0;
    JointTrackingController controller{};

    RobotState invalid = state;
    invalid.valid = false;
    check(controller.update(invalid, reference, robot, tracking, action) ==
              JointTrackingStatus::invalid_state &&
          controller.diagnostics().action_written &&
          controller.diagnostics().consecutive_observation_loss_cycles == 1U &&
          action.position_rad[0] == robot.default_joint_positions_rad[0] &&
          action.velocity_rad_s[8] == 0.0,
          "invalid state enters observation fault, writes trusted hold and zero wheels");
    controller.reset();
    action.position_rad[0] = 77.0;
    RobotState stale = state;
    stale.age_s = robot.observation_timeout_s + 0.01;
    check(controller.update(stale, reference, robot, tracking, action) ==
              JointTrackingStatus::stale_observation &&
          controller.diagnostics().action_written &&
          controller.diagnostics().consecutive_observation_loss_cycles == 1U &&
          action.position_rad[0] == robot.default_joint_positions_rad[0] &&
          action.velocity_rad_s[8] == 0.0 &&
          action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 &&
          action.velocity_rad_s[11] == 0.0,
          "stale state explicitly writes trusted hold + zero wheel speeds");
    controller.reset();
    action.position_rad[0] = 77.0;
    JointTrackingConfig bad_config = tracking;
    bad_config.max_command_rate_rad_s = 0.0;
    check(controller.update(state, reference, robot, bad_config, action) ==
              JointTrackingStatus::invalid_config && action.position_rad[0] == 77.0,
          "invalid tracking config does not modify action");
    check(controller.diagnostics().last_status == JointTrackingStatus::invalid_config,
          "diagnostics latest status records invalid config");
    check(!controller.diagnostics().action_written,
          "invalid config explicitly reports action_written=false");

    // 连续3周期位置误差0.05 >0.02：前两次ok但计数，第三次锁存保护并保持。
    JointTrackingController protection_controller{};
    JointTrackingConfig protection{};
    protection.max_tracking_position_error_rad = 0.02;
    protection.max_tracking_error_cycles = 3U;
    JointReference offset = reference;
    offset.position_rad[0] += 0.05;
    RobotAction protected_action{};
    check(protection_controller.update(
              state, offset, robot, protection, protected_action) ==
              JointTrackingStatus::ok &&
          protection_controller.diagnostics().consecutive_tracking_error_cycles == 1U,
          "tracking error cycle 1 counts but remains ok");
    check(protection_controller.update(
              state, offset, robot, protection, protected_action) ==
              JointTrackingStatus::ok &&
          protection_controller.diagnostics().consecutive_tracking_error_cycles == 2U,
          "tracking error cycle 2 counts but remains ok");
    check(protection_controller.update(
              state, offset, robot, protection, protected_action) ==
              JointTrackingStatus::tracking_error_exceeded &&
          protection_controller.diagnostics().tracking_error_latched &&
          protected_action.position_rad[0] == state.joint_positions_rad[0],
          "third consecutive error latches protection and outputs hold action");
    check(protection_controller.update(
              state, reference, robot, protection, protected_action) ==
              JointTrackingStatus::tracking_error_exceeded &&
          protection_controller.diagnostics().tracking_error_latched,
          "protection remains latched until reset");
    protection_controller.reset();
    check(protection_controller.diagnostics().update_count == 0U &&
          protection_controller.update(
              state, reference, robot, protection, protected_action) ==
              JointTrackingStatus::ok,
          "reset clears protection latch/history and allows recovery");

    // 速度误差持续过大也可保护。
    JointTrackingController velocity_error_controller{};
    JointTrackingConfig velocity_protection{};
    velocity_protection.max_tracking_velocity_error_rad_s = 0.2;
    velocity_protection.max_tracking_error_cycles = 2U;
    JointReference velocity_reference = reference;
    velocity_reference.velocity_rad_s[0] = 1.0;
    RobotAction velocity_action{};
    check(velocity_error_controller.update(
              state, velocity_reference, robot, velocity_protection, velocity_action) ==
              JointTrackingStatus::ok,
          "velocity error first cycle remains ok");
    check(velocity_error_controller.update(
              state, velocity_reference, robot, velocity_protection, velocity_action) ==
              JointTrackingStatus::tracking_error_exceeded &&
          velocity_error_controller.diagnostics().tracking_error_latched,
          "persistent velocity tracking error latches protection");

    // 急停锁存，输出当前位置保持、轮速0；reset可清除。
    JointTrackingController emergency_controller{};
    JointTrackingConfig emergency{};
    emergency.emergency_stop_requested = true;
    RobotAction emergency_action{};
    check(emergency_controller.update(
              state, reference, robot, emergency, emergency_action) ==
              JointTrackingStatus::emergency_stop &&
          emergency_controller.emergency_stop_latched() &&
          emergency_action.position_rad[0] == state.joint_positions_rad[0] &&
          emergency_action.velocity_rad_s[8] == 0.0 &&
          emergency_controller.diagnostics().emergency_stop_latched,
          "emergency request latches and outputs position hold/zero wheel speed");
    emergency.emergency_stop_requested = false;
    check(emergency_controller.update(
              state, reference, robot, emergency, emergency_action) ==
              JointTrackingStatus::emergency_stop,
          "emergency latch persists after request flag cleared");
    emergency_controller.reset();
    check(!emergency_controller.emergency_stop_latched() &&
          emergency_controller.update(
              state, reference, robot, emergency, emergency_action) ==
              JointTrackingStatus::ok,
          "reset clears emergency latch");
}

/// @brief 验证TrajectoryStepResult复用、轨迹/IK失败时安全保持动作。
void test_trajectory_step_reference_and_ik_failure() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_state(robot);
    TrajectoryStepResult step{};
    step.status = TrajectoryStatus::ok;
    step.ik.status = IKStatus::ok;
    step.ik.hip_angle_rad = robot.default_joint_positions_rad[0] + 0.01;
    step.ik.knee_angle_rad = robot.default_joint_positions_rad[1] - 0.005;
    step.hip_velocity_rad_s = 0.5;
    step.knee_velocity_rad_s = -0.25;
    JointReference reference{};
    check(kairtos::wheelleg::make_joint_reference_from_trajectory_step(
              robot, 0U, step, reference) &&
          reference.valid && reference.joint_count == 12U &&
          reference.position_rad[0] == step.ik.hip_angle_rad &&
          reference.position_rad[1] == step.ik.knee_angle_rad &&
          reference.velocity_rad_s[0] == 0.5 &&
          reference.velocity_rad_s[1] == -0.25,
          "trajectory step maps FL hip/knee target and velocity to reference");
    for (std::size_t i = 0; i < 4U; ++i) {
        check(reference.position_rad[2U * i + 2U] ==
                  robot.default_joint_positions_rad[2U * i + 2U] &&
              reference.velocity_rad_s[8U + i] == 0.0,
              "unmoved legs keep default stance and wheel targets zero");
    }
    JointTrackingController controller{};
    JointTrackingConfig tracking{};
    RobotAction action{};
    check(controller.update_from_trajectory_step(
              state, 0U, step, robot, tracking, action) ==
              JointTrackingStatus::ok &&
          action.position_rad[0] == step.ik.hip_angle_rad,
          "update_from_trajectory_step succeeds with valid result");

    TrajectoryStepResult failed{};
    failed.status = TrajectoryStatus::ik_failed;
    failed.ik.status = IKStatus::target_too_far;
    RobotAction failed_action{};
    failed_action.position_rad[0] = 99.0;
    check(controller.update_from_trajectory_step(
              state, 0U, failed, robot, tracking, failed_action) ==
              JointTrackingStatus::reference_unavailable &&
          controller.diagnostics().action_written &&
          controller.diagnostics().hold_target_latched &&
          failed_action.position_rad[0] == step.ik.hip_angle_rad &&
          failed_action.position_rad[1] == step.ik.knee_angle_rad &&
          failed_action.velocity_rad_s[8] == 0.0,
          "IK failure locks last valid command target as hold and zeroes wheel speeds");
}

/// @brief 验证直接C ABI默认配置、原始标志校验、急停、reset和动作/诊断映射。
void test_joint_tracking_c_abi() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_state(robot);
    WheelLegControllerObservation observation{};
    observation.sequence = 3U;
    observation.joint_count = 12U;
    observation.valid = 1U;
    observation.sample_time_s = 0.0;
    observation.base_position_m[2] = 0.42;
    observation.base_quaternion_wxyz[0] = 1.0;
    for (std::size_t i = 0; i < 12U; ++i) {
        observation.joint_positions_rad[i] = state.joint_positions_rad[i];
    }
    WheelLegJointTrackingConfig config{};
    check(wheelleg_joint_tracking_abi_version() == 3U &&
          wheelleg_joint_tracking_default_config(&config) == 0,
          "tracking C ABI version 3 and default config");
    check(config.max_joint_speed_rad_s == 12.0 &&
          config.max_wheel_speed_rad_s == 13.0 &&
          config.max_command_rate_rad_s == 3.0 &&
          config.max_tracking_position_error_rad == 0.35 &&
          config.max_tracking_velocity_error_rad_s == 20.0 &&
          config.max_tracking_error_cycles == 10U &&
          config.max_reference_loss_cycles == 5U &&
          config.max_observation_loss_cycles == 5U &&
          config.emergency_stop_requested == 0U,
          "tracking C ABI defaults match C++");
    WheelLegJointTrackingReference reference{};
    reference.joint_count = 12U;
    reference.valid = 1U;
    for (std::size_t i = 0; i < 12U; ++i) {
        reference.position_rad[i] = robot.default_joint_positions_rad[i];
    }
    WheelLegJointTrackingController* handle = wheelleg_joint_tracking_create();
    check(handle != nullptr, "tracking C ABI handle created");
    if (handle == nullptr) {
        return;
    }
    WheelLegControllerAction action{};
    WheelLegJointTrackingDiagnostics diagnostics{};
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_OK &&
          diagnostics.update_count == 1U && action.joint_count == 12U,
          "tracking C ABI raw observation update succeeds and maps diagnostics");
    check(wheelleg_joint_tracking_update_observation(
              nullptr, &observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT,
          "tracking C ABI null handle rejected");

    // 原始标志截断/伪装检查：2不与1等价。
    WheelLegControllerObservation bad_observation = observation;
    bad_observation.valid = 2U;
    action.position_rad[0] = 55.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &bad_observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_INVALID_STATE &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_INVALID_STATE &&
          diagnostics.action_written == 1U &&
          diagnostics.consecutive_observation_loss_cycles == 1U &&
          action.velocity_rad_s[8] == 0.0 && action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 && action.velocity_rad_s[11] == 0.0,
          "C ABI raw invalid observation enters stop protection, zero wheels and diagnostic consistent");
    const double stopped_position = action.position_rad[0];
    WheelLegJointTrackingReference bad_reference = reference;
    bad_reference.valid = 2U;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &bad_reference, &config,
              &action, &diagnostics) ==
              WHEEL_LEG_JOINT_TRACKING_INVALID_REFERENCE &&
          action.position_rad[0] == stopped_position &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_INVALID_REFERENCE &&
          diagnostics.action_written == 1U &&
          action.velocity_rad_s[8] == 0.0 && action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 && action.velocity_rad_s[11] == 0.0,
          "C ABI raw invalid reference now writes hold stop and reports action_written=true");
    // 无主动急停的组合故障：观测故障必须优先于参考故障，不能保留旧轮速3rad/s。
    wheelleg_joint_tracking_reset(handle);
    WheelLegControllerObservation nan_observation = observation;
    nan_observation.joint_positions_rad[0] = std::numeric_limits<double>::quiet_NaN();
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &nan_observation, 0.0, &bad_reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_INVALID_STATE &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_INVALID_STATE &&
          diagnostics.action_written == 1U &&
          diagnostics.consecutive_observation_loss_cycles == 1U &&
          diagnostics.consecutive_reference_loss_cycles == 0U &&
          action.velocity_rad_s[8] == 0.0 && action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 && action.velocity_rad_s[11] == 0.0,
          "NaN observation + raw invalid reference prioritizes observation fault and writes wheel stop");
    wheelleg_joint_tracking_reset(handle);
    WheelLegControllerObservation stale_observation = observation;
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &stale_observation, 0.2, &bad_reference, &config,
              &action, &diagnostics) ==
              WHEEL_LEG_JOINT_TRACKING_STALE_OBSERVATION &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_STALE_OBSERVATION &&
          diagnostics.action_written == 1U &&
          diagnostics.consecutive_observation_loss_cycles == 1U &&
          diagnostics.consecutive_reference_loss_cycles == 0U &&
          action.velocity_rad_s[8] == 0.0 && action.velocity_rad_s[11] == 0.0,
          "stale observation + raw invalid reference prioritizes observation fault and writes wheel stop");
    wheelleg_joint_tracking_reset(handle);
    WheelLegJointTrackingConfig bad_config = config;
    bad_config.emergency_stop_requested = 2U;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &bad_config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_INVALID_CONFIG,
          "C ABI emergency_stop_requested raw must be 0/1");
    check(diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_INVALID_CONFIG &&
          diagnostics.action_written == 0U,
          "invalid config raw diagnostic has explicit action_written=false");
    // 独立急停C ABI：不传普通配置，只锁存急停。
    check(wheelleg_joint_tracking_request_emergency_stop(nullptr) ==
              WHEEL_LEG_JOINT_TRACKING_INVALID_ARGUMENT &&
          wheelleg_joint_tracking_request_emergency_stop(handle) ==
              WHEEL_LEG_JOINT_TRACKING_OK,
          "independent C ABI emergency request accepts handle and rejects NULL");
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.action_written == 1U &&
          diagnostics.emergency_stop_latched == 1U &&
          action.velocity_rad_s[8] == 0.0,
          "independent emergency request latches and next update writes wheel stop");
    // 内部已锁存急停必须优先于原始非法参考/非法配置的提前返回。
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &bad_reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.action_written == 1U &&
          diagnostics.emergency_stop_latched == 1U &&
          action.velocity_rad_s[8] == 0.0,
          "internally latched emergency bypasses raw invalid reference early return");
    WheelLegJointTrackingConfig invalid_while_latched = config;
    invalid_while_latched.emergency_stop_requested = 2U;
    invalid_while_latched.max_command_rate_rad_s = 0.0;
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference,
              &invalid_while_latched, &action, &diagnostics) ==
              WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.action_written == 1U &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          action.velocity_rad_s[8] == 0.0,
          "internally latched emergency bypasses invalid config early return and stops");
    wheelleg_joint_tracking_reset(handle);

    // 急停请求：输出安全保持；reset 后恢复。
    WheelLegJointTrackingConfig emergency = config;
    emergency.emergency_stop_requested = 1U;
    action.position_rad[0] = 99.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &emergency,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.emergency_stop_latched == 1U &&
          diagnostics.action_written == 1U &&
          action.position_rad[0] == observation.joint_positions_rad[0] &&
          action.velocity_rad_s[8] == 0.0,
          "C ABI emergency stop latches and emits safe hold");
    check(wheelleg_joint_tracking_reset(handle) == 0 &&
          wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_OK &&
          diagnostics.emergency_stop_latched == 0U,
          "C ABI reset clears emergency latch");
    // 同周期原始参考标志非法 + 合法急停请求：急停优先，仍锁存并下发停止动作。
    bad_reference.valid = 2U;
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &bad_reference, &emergency,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.action_written == 1U &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.emergency_stop_latched == 1U &&
          action.velocity_rad_s[8] == 0.0,
          "emergency request takes priority over invalid reference and explicitly writes stop hold");
    wheelleg_joint_tracking_reset(handle);
    // 非法普通跟踪参数不能吞掉同周期合法急停：使用独立可信机器人配置生成停车动作。
    WheelLegJointTrackingConfig invalid_with_emergency = config;
    invalid_with_emergency.max_command_rate_rad_s = 0.0;
    invalid_with_emergency.emergency_stop_requested = 1U;
    action.velocity_rad_s[8] = 3.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference,
              &invalid_with_emergency, &action, &diagnostics) ==
              WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.action_written == 1U &&
          diagnostics.last_status == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.emergency_stop_latched == 1U &&
          action.velocity_rad_s[8] == 0.0 &&
          action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 &&
          action.velocity_rad_s[11] == 0.0,
          "invalid tracking config plus emergency still latches and writes zero-wheel stop");
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.action_written == 1U &&
          diagnostics.emergency_stop_latched == 1U,
          "emergency survives next cycle with normal config until explicit reset");
    wheelleg_joint_tracking_reset(handle);
    wheelleg_joint_tracking_destroy(handle);
}

/// @brief 验证一次性锁存保持目标、急停观测超时独立路径、短/持续参考丢失区分和指令变化率统一。
void test_hold_latch_emergency_stale_reference_and_rate() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState base = make_state(robot);
    const JointReference valid_reference = default_reference(robot);
    JointReference invalid_reference = valid_reference;
    invalid_reference.valid = false;
    const JointTrackingConfig tracking{};

    // 短时参考丢失：锁存一次目标，不跟随实际位置漂移；恢复后清空。
    JointTrackingController short_controller{};
    RobotAction short_action{};
    RobotState drift_state = base;
    for (std::size_t i = 0; i < 8U; ++i) {
        drift_state.joint_positions_rad[i] += 0.03;
    }
    check(short_controller.update(
              base, invalid_reference, robot, tracking, short_action) ==
              JointTrackingStatus::reference_unavailable &&
          short_controller.diagnostics().action_written &&
          short_controller.diagnostics().hold_target_latched &&
          short_action.position_rad[0] == base.joint_positions_rad[0],
          "short reference loss locks first hold target once and action is explicitly written");
    check(short_controller.update(
              drift_state, invalid_reference, robot, tracking, short_action) ==
              JointTrackingStatus::reference_unavailable &&
          short_controller.diagnostics().consecutive_reference_loss_cycles == 2U &&
          !short_controller.diagnostics().reference_loss_latched &&
          short_action.position_rad[0] == base.joint_positions_rad[0],
          "second reference-loss hold reuses first target, does not follow gravity drift");
    check(short_controller.update(
              drift_state, valid_reference, robot, tracking, short_action) ==
              JointTrackingStatus::ok &&
          short_controller.diagnostics().action_written &&
          !short_controller.diagnostics().hold_target_latched &&
          !short_controller.diagnostics().reference_loss_latched,
          "valid reference recovers short loss and clears hold latch");

    // 持续参考丢失超过阈值：升级为持续锁存，之后有效参考也不能自行解除。
    JointTrackingController persistent_controller{};
    RobotAction persistent_action{};
    const uint32_t max_cycles = tracking.max_reference_loss_cycles;
    for (uint32_t cycle = 1U; cycle <= max_cycles; ++cycle) {
        RobotState drifting = base;
        for (std::size_t i = 0; i < 8U; ++i) {
            drifting.joint_positions_rad[i] += 0.01 * static_cast<double>(cycle);
        }
        const JointTrackingStatus expected = cycle < max_cycles
            ? JointTrackingStatus::reference_unavailable
            : JointTrackingStatus::persistent_reference_loss;
        check(persistent_controller.update(
                  drifting, invalid_reference, robot, tracking, persistent_action) ==
                  expected &&
              persistent_controller.diagnostics().action_written &&
              persistent_action.position_rad[0] == base.joint_positions_rad[0],
              "short vs persistent reference loss transitions at configured cycle");
    }
    check(persistent_controller.diagnostics().reference_loss_latched &&
          persistent_controller.diagnostics().consecutive_reference_loss_cycles == max_cycles,
          "persistent reference loss flag latches at threshold");
    RobotState later_state = base;
    later_state.joint_positions_rad[0] += 0.04;
    check(persistent_controller.update(
              later_state, valid_reference, robot, tracking, persistent_action) ==
              JointTrackingStatus::persistent_reference_loss &&
          persistent_action.position_rad[0] == base.joint_positions_rad[0] &&
          persistent_controller.diagnostics().reference_loss_latched,
          "persistent reference loss stays latched and target constant even after valid ref");
    persistent_controller.reset();
    check(persistent_controller.update(
              base, valid_reference, robot, tracking, persistent_action) ==
              JointTrackingStatus::ok &&
          !persistent_controller.diagnostics().reference_loss_latched,
          "reset clears persistent reference loss latch");

    // 有效状态急停：在进入保持时锁存一次实际目标，后续关节继续偏移也不再跟随。
    JointTrackingController emergency_controller{};
    RobotAction emergency_action{};
    check(emergency_controller.update(
              base, valid_reference, robot, tracking, emergency_action) ==
              JointTrackingStatus::ok,
          "pre-emergency normal tracking succeeds");
    RobotState trigger_state = base;
    trigger_state.joint_positions_rad[0] -= 0.01;
    JointTrackingConfig emergency{};
    emergency.emergency_stop_requested = true;
    check(emergency_controller.update(
              trigger_state, valid_reference, robot, emergency, emergency_action) ==
              JointTrackingStatus::emergency_stop &&
          emergency_controller.diagnostics().action_written &&
          emergency_controller.diagnostics().hold_target_latched &&
          emergency_action.position_rad[0] == trigger_state.joint_positions_rad[0],
          "emergency entry locks one valid hold target from current state");
    RobotState drifted_emergency = trigger_state;
    drifted_emergency.joint_positions_rad[0] -= 0.05;
    emergency.emergency_stop_requested = false;
    check(emergency_controller.update(
              drifted_emergency, valid_reference, robot, emergency, emergency_action) ==
              JointTrackingStatus::emergency_stop &&
          emergency_controller.diagnostics().action_written &&
          emergency_action.position_rad[0] == trigger_state.joint_positions_rad[0] &&
          emergency_action.velocity_rad_s[8] == 0.0,
          "emergency hold target stays constant while actual joints drift");
    emergency_controller.reset();
    check(!emergency_controller.diagnostics().hold_target_latched,
          "reset clears latched hold target flag");

    // 急停与观测超时同周期：即使观测过期仍下发0轮速保持动作，且不采用过期观测锁目标。
    JointTrackingController emergency_stale_controller{};
    JointReference wheel_reference = valid_reference;
    for (std::size_t i = 8; i < 12U; ++i) {
        wheel_reference.velocity_rad_s[i] = 3.0;
    }
    RobotAction emergency_stale_action{};
    check(emergency_stale_controller.update(
              base, wheel_reference, robot, tracking, emergency_stale_action) ==
              JointTrackingStatus::ok &&
          emergency_stale_action.velocity_rad_s[8] == 3.0,
          "pre-emergency wheel speed target 3 rad/s");
    RobotState stale_state = base;
    stale_state.age_s = robot.observation_timeout_s + 0.05;
    JointTrackingConfig emergency_stale{};
    emergency_stale.emergency_stop_requested = true;
    check(emergency_stale_controller.update(
              stale_state, wheel_reference, robot, emergency_stale,
              emergency_stale_action) == JointTrackingStatus::emergency_stop &&
          emergency_stale_controller.diagnostics().action_written &&
          emergency_stale_action.velocity_rad_s[8] == 0.0 &&
          emergency_stale_action.velocity_rad_s[9] == 0.0 &&
          emergency_stale_action.velocity_rad_s[10] == 0.0 &&
          emergency_stale_action.velocity_rad_s[11] == 0.0 &&
          emergency_stale_action.position_rad[0] ==
              robot.default_joint_positions_rad[0],
          "emergency with stale observation bypasses stale gate and stops all wheels");

    // P1: command rate must be bounded by min(v_command, v_tracking, v_joint).
    JointTrackingController rate_controller{};
    JointTrackingConfig rate_config{};
    rate_config.max_command_rate_rad_s = 15.0;
    rate_config.max_joint_speed_rad_s = 12.0;
    JointReference fast_position = valid_reference;
    fast_position.position_rad[0] += 0.26;
    RobotAction rate_action{};
    const JointTrackingStatus rate_status = rate_controller.update(
        base, fast_position, robot, rate_config, rate_action);
    check(rate_status == JointTrackingStatus::command_rate_exceeded &&
          rate_controller.diagnostics().max_command_rate_rad_s > 12.999 &&
          rate_controller.diagnostics().max_command_rate_rad_s < 13.001 &&
          rate_action.position_rad[0] == base.joint_positions_rad[0],
          "command rate 13 rad/s rejected when v_command=15 but v_tracking=12/v_joint=12");
}

/// @brief 验证行驶中仅观测超时也自动轮速0、短时可恢复、持续丢失锁存至reset。
void test_observation_loss_moving_stop_latch_and_recovery() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState base = make_state(robot);
    const JointTrackingConfig tracking{};
    JointReference wheel_reference = default_reference(robot);
    for (std::size_t i = 8U; i < 12U; ++i) {
        wheel_reference.velocity_rad_s[i] = 3.0;
    }
    RobotAction action{};
    JointTrackingController controller{};
    check(controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::ok &&
          action.velocity_rad_s[8] == 3.0 &&
          action.velocity_rad_s[9] == 3.0 &&
          action.velocity_rad_s[10] == 3.0 &&
          action.velocity_rad_s[11] == 3.0,
          "moving precondition: all wheel velocity targets 3 rad/s");
    RobotState stale = base;
    stale.age_s = robot.observation_timeout_s + 0.05;
    check(controller.update(stale, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::stale_observation &&
          controller.diagnostics().action_written &&
          !controller.diagnostics().observation_loss_latched &&
          controller.diagnostics().consecutive_observation_loss_cycles == 1U &&
          action.velocity_rad_s[8] == 0.0 &&
          action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 &&
          action.velocity_rad_s[11] == 0.0,
          "observation timeout alone writes zero wheel stop and trusted leg hold");
    const double first_hold = action.position_rad[0];
    RobotState stale_drift = stale;
    for (std::size_t i = 0; i < 8U; ++i) {
        stale_drift.joint_positions_rad[i] += 0.04;
    }
    check(controller.update(
              stale_drift, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::stale_observation &&
          controller.diagnostics().consecutive_observation_loss_cycles == 2U &&
          action.position_rad[0] == first_hold &&
          action.velocity_rad_s[8] == 0.0,
          "repeated stale uses latched hold target, never re-locks drifted stale state");
    check(controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::ok &&
          controller.diagnostics().consecutive_observation_loss_cycles == 0U &&
          !controller.diagnostics().hold_target_latched &&
          action.velocity_rad_s[8] == 3.0,
          "fresh valid observation before threshold clears counter and re-enables normal control");
    for (uint32_t cycle = 1U; cycle <= tracking.max_observation_loss_cycles; ++cycle) {
        const JointTrackingStatus expected = cycle < tracking.max_observation_loss_cycles
            ? JointTrackingStatus::stale_observation
            : JointTrackingStatus::persistent_observation_loss;
        check(controller.update(
                  stale, wheel_reference, robot, tracking, action) == expected &&
              controller.diagnostics().action_written &&
              action.velocity_rad_s[8] == 0.0 &&
              action.velocity_rad_s[11] == 0.0,
              "observation loss transitions from stale timeout to persistent fault latch at threshold");
    }
    check(controller.diagnostics().observation_loss_latched &&
          controller.diagnostics().consecutive_observation_loss_cycles ==
              tracking.max_observation_loss_cycles,
          "persistent observation loss latch diagnostic set at threshold");
    check(controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::persistent_observation_loss &&
          controller.diagnostics().observation_loss_latched &&
          controller.diagnostics().action_written &&
          action.velocity_rad_s[8] == 0.0 &&
          action.velocity_rad_s[9] == 0.0,
          "persistent observation-loss fault keeps wheel stop latched even after fresh observation");
    controller.reset();
    check(controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::ok &&
          !controller.diagnostics().observation_loss_latched &&
          controller.diagnostics().consecutive_observation_loss_cycles == 0U &&
          !controller.rearm_required() &&
          action.velocity_rad_s[8] == 0.0 &&
          controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::ok &&
          action.velocity_rad_s[8] == 3.0,
          "explicit reset completes same-pose rearm, keeps this cycle wheels0 then re-enables drive");
}

/// @brief 验证NaN无效观测同样自动停车，以及reset后限速平滑重使能而非永久command_rate_exceeded。
void test_invalid_state_nan_and_smooth_rearm() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState base = make_state(robot);
    const JointTrackingConfig tracking{};
    JointReference wheel_reference = default_reference(robot);
    for (std::size_t i = 8U; i < 12U; ++i) {
        wheel_reference.velocity_rad_s[i] = 3.0;
    }
    RobotAction action{};
    JointTrackingController controller{};
    check(controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::ok &&
          action.velocity_rad_s[8] == 3.0,
          "precondition drive target 3 rad/s before NaN sensor injection");
    RobotState nan_state = base;
    nan_state.joint_positions_rad[1] =
        std::numeric_limits<double>::quiet_NaN();
    check(controller.update(nan_state, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::invalid_state &&
          controller.diagnostics().action_written &&
          controller.diagnostics().consecutive_observation_loss_cycles == 1U &&
          action.velocity_rad_s[8] == 0.0 && action.velocity_rad_s[9] == 0.0 &&
          action.velocity_rad_s[10] == 0.0 && action.velocity_rad_s[11] == 0.0 &&
          action.position_rad[0] == base.joint_positions_rad[0],
          "NaN leg encoder invalid_state writes trusted hold/zero wheel stop");
    for (uint32_t cycle = 2U; cycle <= tracking.max_observation_loss_cycles; ++cycle) {
        const JointTrackingStatus expected = cycle < tracking.max_observation_loss_cycles
            ? JointTrackingStatus::invalid_state
            : JointTrackingStatus::persistent_observation_loss;
        check(controller.update(
                  nan_state, wheel_reference, robot, tracking, action) == expected &&
              controller.diagnostics().action_written &&
              action.velocity_rad_s[8] == 0.0 && action.velocity_rad_s[11] == 0.0,
              "continuous NaN invalid observations escalate to persistent observation fault");
    }
    check(controller.diagnostics().observation_loss_latched &&
          controller.diagnostics().consecutive_observation_loss_cycles ==
              tracking.max_observation_loss_cycles,
          "NaN invalid-state sequence shares observation-loss latch and count");
    check(controller.update(
              base, wheel_reference, robot, tracking, action) ==
              JointTrackingStatus::persistent_observation_loss &&
          action.velocity_rad_s[8] == 0.0,
          "observation fault stays latched after fresh good observation until reset");

    controller.reset();
    check(controller.rearm_required(),
          "fault reset requires smooth rearm rather than immediately accepting motion");
    RobotState sagged = base;
    for (std::size_t i = 0; i < 8U; ++i) {
        sagged.joint_positions_rad[i] += 0.12;
    }
    RobotAction rearm_action{};
    JointTrackingStatus rearm_status = JointTrackingStatus::invalid_state;
    int rearm_cycles = 0;
    for (int step = 0; step < 20; ++step) {
        rearm_status = controller.update(
            sagged, wheel_reference, robot, tracking, rearm_action);
        if (rearm_status == JointTrackingStatus::ok) {
            break;
        }
        check(rearm_status == JointTrackingStatus::rearm_in_progress &&
              controller.rearm_required() &&
              controller.diagnostics().action_written &&
              rearm_action.velocity_rad_s[8] == 0.0 &&
              rearm_action.position_rad[0] > base.joint_positions_rad[0] &&
              rearm_action.position_rad[0] <
                  robot.default_joint_positions_rad[0] + 0.12 + 1e-9 &&
              controller.diagnostics().max_command_rate_rad_s <=
                  tracking.max_command_rate_rad_s + 1e-9,
              "reset rearm emits smooth bounded command with wheels0 until target");
        ++rearm_cycles;
    }
    check(rearm_status == JointTrackingStatus::ok &&
          rearm_cycles >= 1 && !controller.rearm_required() &&
          std::abs(rearm_action.position_rad[0] -
                   robot.default_joint_positions_rad[0]) < 1e-12 &&
          rearm_action.velocity_rad_s[8] == 0.0,
          "rearm reaches requested stand target with allowed rate and only then enables");
    check(controller.update(
              sagged, wheel_reference, robot, tracking, rearm_action) ==
              JointTrackingStatus::ok &&
          rearm_action.velocity_rad_s[8] == 3.0,
          "normal motion succeeds immediately after completed rearm");
    // 重使能期间动态收紧限速：每个恢复周期都必须按当前限速校验并重规划剩余轨迹。
    controller.request_emergency_stop();
    check(controller.update(
              sagged, wheel_reference, robot, tracking, rearm_action) ==
              JointTrackingStatus::emergency_stop,
          "emergency latches before second reset-rearm test");
    controller.reset();
    check(controller.update(
              sagged, wheel_reference, robot, tracking, rearm_action) ==
              JointTrackingStatus::rearm_in_progress &&
          controller.diagnostics().max_command_rate_rad_s <=
              tracking.max_command_rate_rad_s + 1e-9,
          "second rearm starts under original 3 rad/s limit");
    JointTrackingConfig tightened = tracking;
    tightened.max_command_rate_rad_s = 0.5;
    int tightened_cycles = 0;
    JointTrackingStatus tightened_status = JointTrackingStatus::invalid_state;
    for (int step = 0; step < 100; ++step) {
        tightened_status = controller.update(
            sagged, wheel_reference, robot, tightened, rearm_action);
        if (tightened_status == JointTrackingStatus::ok) {
            break;
        }
        check(tightened_status == JointTrackingStatus::rearm_in_progress &&
              controller.diagnostics().action_written &&
              rearm_action.velocity_rad_s[8] == 0.0 &&
              controller.diagnostics().max_command_rate_rad_s <=
                  tightened.max_command_rate_rad_s + 1e-9,
              "tightened rearm limit is revalidated each cycle and replans remaining path");
        ++tightened_cycles;
    }
    check(tightened_status == JointTrackingStatus::ok &&
          tightened_cycles >= 1 &&
          std::abs(rearm_action.position_rad[0] -
                   robot.default_joint_positions_rad[0]) < 1e-12 &&
          !controller.rearm_required() &&
          controller.diagnostics().max_command_rate_rad_s <=
              tightened.max_command_rate_rad_s + 1e-9,
          "adaptive rearm converges under dynamically narrowed rate limit");
}

/// @brief 统计跟踪update的全局new次数，确认核心实时路径零动态分配。
void test_tracking_zero_allocation() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_state(robot);
    const JointReference reference = default_reference(robot);
    const JointTrackingConfig tracking{};
    JointTrackingController controller{};
    RobotAction action{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 10000; ++i) {
        const JointTrackingStatus status =
            controller.update(state, reference, robot, tracking, action);
        (void)status;
    }
    count_allocations = false;
    check(allocation_count == 0, "joint tracking update allocated heap memory");
    check(controller.diagnostics().update_count == 10000U,
          "zero-allocation tracking update count");
}

}  // namespace

/// @brief 分配内存时按测试开关计数，用于检测跟踪实时路径堆分配。
/// @param size 请求字节数。
/// @return 分配到的内存指针；失败抛 std::bad_alloc。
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

/// @brief 释放全局operator new分配的内存。
/// @param pointer 待释放指针。
void operator delete(void* pointer) noexcept {
    std::free(pointer);
}

/// @brief 带大小全局operator delete。
/// @param pointer 待释放指针。
/// @param ignored_size 未使用大小。
void operator delete(void* pointer, std::size_t ignored_size) noexcept {
    (void)ignored_size;
    std::free(pointer);
}

/// @brief 运行全部关节跟踪原生测试。
/// @return 全部通过返回0，否则返回1。
int main() {
    test_tracking_success_and_errors();
    test_tracking_limit_faults_hold_action();
    test_tracking_state_persistence_and_protection();
    test_trajectory_step_reference_and_ik_failure();
    test_joint_tracking_c_abi();
    test_hold_latch_emergency_stale_reference_and_rate();
    test_observation_loss_moving_stop_latch_and_recovery();
    test_invalid_state_nan_and_smooth_rearm();
    test_tracking_zero_allocation();
    if (failures != 0) {
        std::fprintf(stderr, "FAIL: %d joint tracking assertions\n", failures);
        return 1;
    }
    std::printf(
        "PASS wheelleg joint tracking / reference/limits/error/rate/"
        "protection/emergency/IK failure/C ABI/zero allocation\n"
    );
    return 0;
}
