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

/// @brief 验证状态/时效/配置错误不写动作，保护与急停锁存、reset 可恢复。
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
              JointTrackingStatus::invalid_state && action.position_rad[0] == 77.0,
          "invalid state returns nonzero without modifying action");
    RobotState stale = state;
    stale.age_s = robot.observation_timeout_s + 0.01;
    check(controller.update(stale, reference, robot, tracking, action) ==
              JointTrackingStatus::stale_observation && action.position_rad[0] == 77.0,
          "stale state returns explicit status without modifying action");
    JointTrackingConfig bad_config = tracking;
    bad_config.max_command_rate_rad_s = 0.0;
    check(controller.update(state, reference, robot, bad_config, action) ==
              JointTrackingStatus::invalid_config && action.position_rad[0] == 77.0,
          "invalid tracking config does not modify action");
    check(controller.diagnostics().last_status == JointTrackingStatus::invalid_config,
          "diagnostics latest status records invalid config");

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
          failed_action.position_rad[0] == state.joint_positions_rad[0],
          "IK failure returns reference_unavailable and holds current position");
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
    check(wheelleg_joint_tracking_abi_version() == 1U &&
          wheelleg_joint_tracking_default_config(&config) == 0,
          "tracking C ABI version 1 and default config");
    check(config.max_joint_speed_rad_s == 12.0 &&
          config.max_wheel_speed_rad_s == 13.0 &&
          config.max_command_rate_rad_s == 3.0 &&
          config.max_tracking_position_error_rad == 0.35 &&
          config.max_tracking_velocity_error_rad_s == 20.0 &&
          config.max_tracking_error_cycles == 10U &&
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
          action.position_rad[0] == 55.0,
          "C ABI observation.valid raw must be 0/1 and action unchanged");
    WheelLegJointTrackingReference bad_reference = reference;
    bad_reference.valid = 2U;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &bad_reference, &config,
              &action, &diagnostics) ==
              WHEEL_LEG_JOINT_TRACKING_INVALID_REFERENCE &&
          action.position_rad[0] == 55.0,
          "C ABI reference.valid raw must be 0/1 and action unchanged");
    WheelLegJointTrackingConfig bad_config = config;
    bad_config.emergency_stop_requested = 2U;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &bad_config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_INVALID_CONFIG,
          "C ABI emergency_stop_requested raw must be 0/1");

    // 急停请求：输出安全保持；reset 后恢复。
    WheelLegJointTrackingConfig emergency = config;
    emergency.emergency_stop_requested = 1U;
    action.position_rad[0] = 99.0;
    check(wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &emergency,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_EMERGENCY_STOP &&
          diagnostics.emergency_stop_latched == 1U &&
          action.position_rad[0] == observation.joint_positions_rad[0] &&
          action.velocity_rad_s[8] == 0.0,
          "C ABI emergency stop latches and emits safe hold");
    check(wheelleg_joint_tracking_reset(handle) == 0 &&
          wheelleg_joint_tracking_update_observation(
              handle, &observation, 0.0, &reference, &config,
              &action, &diagnostics) == WHEEL_LEG_JOINT_TRACKING_OK &&
          diagnostics.emergency_stop_latched == 0U,
          "C ABI reset clears emergency latch");
    wheelleg_joint_tracking_destroy(handle);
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
