#include "kairtos/wheelleg_controller.h"

#include "controllers/wheelleg/state_estimator.hpp"
#include "controllers/wheelleg/velocity_controller.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>

struct WheelLegController {
    kairtos::wheelleg::RobotConfig config{};                 // 当前本体/增益/控制周期配置。
    kairtos::wheelleg::WheelLegStateEstimator estimator{};   // 原始观测 -> RobotState。
    kairtos::wheelleg::VelocityController velocity{};        // 统一接口下的速度控制器。
};

namespace {

using kairtos::wheelleg::ControlStatus;
using kairtos::wheelleg::MotionCommand;
using kairtos::wheelleg::MotionMode;
using kairtos::wheelleg::RobotAction;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotObservation;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::VelocityControlDiagnostics;

/// 把 C ABI 原始观测复制为 C++ RobotObservation。
/// @param source 调用者传入的 C 观测结构体，不会被修改。
/// @return 字段值相同的 C++ 原始观测。
RobotObservation to_cpp_observation(const WheelLegControllerObservation& source) noexcept {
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

/// 把 C ABI 状态复制为 C++ RobotState。
/// @param source 调用者传入的 C 状态结构体，不会被修改。
/// @return 字段值相同的 C++ 估计状态。
RobotState to_cpp_state(const WheelLegControllerState& source) noexcept {
    RobotState target{};
    target.sequence = source.sequence;
    target.joint_count = source.joint_count;
    target.valid = source.valid != 0U;
    target.sample_time_s = source.sample_time_s;
    target.age_s = source.age_s;
    for (std::size_t i = 0; i < 3; ++i) {
        target.base_position_m[i] = source.base_position_m[i];
        target.base_linear_velocity_body_mps[i] =
            source.base_linear_velocity_body_mps[i];
        target.base_angular_velocity_rad_s[i] =
            source.base_angular_velocity_rad_s[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
        target.base_quaternion_wxyz[i] = source.base_quaternion_wxyz[i];
    }
    target.roll_rad = source.roll_rad;
    target.pitch_rad = source.pitch_rad;
    target.yaw_rad = source.yaw_rad;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.joint_positions_rad[i] = source.joint_positions_rad[i];
        target.joint_velocities_rad_s[i] = source.joint_velocities_rad_s[i];
        target.joint_torques_nm[i] = source.joint_torques_nm[i];
    }
    target.wheel_contact_mask = source.wheel_contact_mask;
    target.motor_saturated_mask = source.motor_saturated_mask;
    return target;
}

/// 把 C++ RobotState 复制到 C ABI 输出结构体。
/// @param source 已由估计器生成的估计状态。
/// @param target 调用者提供的状态输出缓冲区。
void from_cpp_state(const RobotState& source, WheelLegControllerState& target) noexcept {
    target = WheelLegControllerState{};
    target.sequence = source.sequence;
    target.joint_count = source.joint_count;
    target.valid = source.valid ? 1U : 0U;
    target.sample_time_s = source.sample_time_s;
    target.age_s = source.age_s;
    for (std::size_t i = 0; i < 3; ++i) {
        target.base_position_m[i] = source.base_position_m[i];
        target.base_linear_velocity_body_mps[i] =
            source.base_linear_velocity_body_mps[i];
        target.base_angular_velocity_rad_s[i] =
            source.base_angular_velocity_rad_s[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
        target.base_quaternion_wxyz[i] = source.base_quaternion_wxyz[i];
    }
    target.roll_rad = source.roll_rad;
    target.pitch_rad = source.pitch_rad;
    target.yaw_rad = source.yaw_rad;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.joint_positions_rad[i] = source.joint_positions_rad[i];
        target.joint_velocities_rad_s[i] = source.joint_velocities_rad_s[i];
        target.joint_torques_nm[i] = source.joint_torques_nm[i];
    }
    target.wheel_contact_mask = source.wheel_contact_mask;
    target.motor_saturated_mask = source.motor_saturated_mask;
}

/// 把 C ABI 运动指令复制为 C++ MotionCommand。
/// @param source 调用者传入的 C 运动指令。
/// @return 字段值相同的 C++ 指令；枚举值直接由 mode 数值转换。
MotionCommand to_cpp_command(
    const WheelLegControllerMotionCommand& source
) noexcept {
    MotionCommand target{};
    target.sequence = source.sequence;
    target.mode = static_cast<MotionMode>(source.mode);
    target.emergency_stop = source.emergency_stop != 0U;
    for (std::size_t i = 0; i < 3; ++i) {
        target.body_velocity_mps[i] = source.body_velocity_mps[i];
    }
    target.yaw_rate_rad_s = source.yaw_rate_rad_s;
    return target;
}

/// @brief 检查 C ABI 的 uint32 mode 是否为已定义的 MotionMode 数值。
/// @param mode 调用者传入的 C 枚举数值。
/// @return 已知模式返回 ok，未知/高位异常值返回 unsupported_command。
ControlStatus validate_c_mode(std::uint32_t mode) noexcept {
    if (mode == static_cast<std::uint32_t>(WHEEL_LEG_CONTROLLER_IDLE) ||
        mode == static_cast<std::uint32_t>(WHEEL_LEG_CONTROLLER_BODY_VELOCITY)) {
        return ControlStatus::ok;
    }
    return ControlStatus::unsupported_command;
}

/// 把 C++ RobotAction 复制到 C ABI 输出结构体。
/// @param source 控制器成功计算出的动作。
/// @param target 调用者提供的动作输出缓冲区。
void from_cpp_action(const RobotAction& source, WheelLegControllerAction& target) noexcept {
    target = WheelLegControllerAction{};
    target.command_sequence = source.command_sequence;
    target.joint_count = source.joint_count;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.position_rad[i] = source.position_rad[i];
        target.velocity_rad_s[i] = source.velocity_rad_s[i];
        target.torque_nm[i] = source.torque_nm[i];
    }
}

/// 复制速度控制器诊断量到 C ABI 结构体。
/// @param source 最近一次成功更新产生的诊断量。
/// @param target 调用者提供的诊断输出缓冲区。
void from_cpp_diagnostics(
    const VelocityControlDiagnostics& source,
    WheelLegControllerDiagnostics& target
) noexcept {
    target = WheelLegControllerDiagnostics{};
    target.target_vx_mps = source.target_vx_mps;
    target.observed_vx_mps = source.observed_vx_mps;
    target.feedforward_rad_s = source.feedforward_rad_s;
    target.feedback_rad_s = source.feedback_rad_s;
    target.unsaturated_wheel_rad_s = source.unsaturated_wheel_rad_s;
    target.wheel_saturated = source.wheel_saturated ? 1U : 0U;
}

/// 在已估计状态上执行控制器，并只在成功时写调用者输出。
/// @param impl 统一控制器句柄。
/// @param state 已校验入口指针后的 C++ 状态。
/// @param command 已转换为 C++ 的运动指令。
/// @param action 可选动作输出指针。
/// @param diagnostics 可选诊断输出指针。
/// @return 与 ControlStatus 数值一致的 C ABI 状态码。
int update_from_state(
    WheelLegController& impl,
    const RobotState& state,
    const MotionCommand& command,
    WheelLegControllerAction* action,
    WheelLegControllerDiagnostics* diagnostics
) noexcept {
    if (action == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    RobotAction cpp_action{};
    const ControlStatus status =
        impl.velocity.update(state, command, impl.config, cpp_action);
    if (status != ControlStatus::ok) {
        return static_cast<int>(status);
    }
    from_cpp_action(cpp_action, *action);
    if (diagnostics != nullptr) {
        from_cpp_diagnostics(impl.velocity.diagnostics(), *diagnostics);
    }
    return WHEEL_LEG_CONTROLLER_OK;
}

}  // namespace

extern "C" {

/// @brief 返回统一控制器 C ABI 版本号。
/// @return 当前接口版本 1。
uint32_t wheelleg_controller_abi_version(void) {
    return 1U;
}

/// @brief 按主动自由度数创建统一 C ABI 句柄，句柄只在此处分配一次。
/// @param dof 主动关节数，支持 12 或 16。
/// @return 成功返回非空句柄；不支持的 dof 或分配失败返回 nullptr。
WheelLegController* wheelleg_controller_create(uint32_t dof) {
    RobotConfig config{};
    if (!kairtos::wheelleg::make_robot_config(dof, config)) {
        return nullptr;
    }
    // 不使用全局 operator new：MinGW 的 libstdc++ 异常/分配器静态代码进入 DLL
    // 后会干扰同进程 MuJoCo 的模型加载。malloc + placement new 仍只在 create 时
    // 分配一次，实时 update 路径完全无分配，并保持构造函数/销毁语义正确。
    void* memory = std::malloc(sizeof(WheelLegController));
    if (memory == nullptr) {
        return nullptr;
    }
    WheelLegController* impl = new (memory) WheelLegController{};
    impl->config = config;
    return impl;
}

/// @brief 释放 create 创建的句柄；空指针安全。
/// @param controller 待销毁句柄，可为 nullptr。
void wheelleg_controller_destroy(WheelLegController* controller) {
    if (controller == nullptr) {
        return;
    }
    controller->~WheelLegController();
    std::free(controller);
}

/// @brief 重置控制器内部诊断/状态，不重新分配句柄。
/// @param controller 统一控制器句柄。
/// @return OK；空指针返回 INVALID_ARGUMENT。
int wheelleg_controller_reset(WheelLegController* controller) {
    if (controller == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    controller->velocity.reset();
    controller->estimator.reset();
    return WHEEL_LEG_CONTROLLER_OK;
}

/// @brief 把当前自由度数、默认站姿、增益和时序参数复制到 C 信息结构体。
/// @param controller 统一控制器句柄。
/// @param info 调用者提供的输出指针。
/// @return OK；空指针返回 INVALID_ARGUMENT。
int wheelleg_controller_get_info(
    const WheelLegController* controller,
    WheelLegControllerInfo* info
) {
    if (controller == nullptr || info == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    WheelLegControllerInfo result{};
    const RobotConfig& config = controller->config;
    result.dof = static_cast<uint32_t>(config.joint_count);
    result.leg_joint_count =
        static_cast<uint32_t>(config.joint_count - kairtos::wheelleg::kRobotWheelCount);
    result.wheel_joint_count =
        static_cast<uint32_t>(kairtos::wheelleg::kRobotWheelCount);
    result.hip_abduction_actuated = config.hip_abduction_actuated ? 1U : 0U;
    result.control_period_s = config.control_period_s;
    result.observation_timeout_s = config.observation_timeout_s;
    result.wheel_radius_m = config.wheel_radius_m;
    result.velocity_kp = config.velocity_kp;
    result.correction_limit_rad_s = config.correction_limit_rad_s;
    result.wheel_speed_limit_rad_s = config.wheel_speed_limit_rad_s;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        result.default_joint_positions_rad[i] =
            config.default_joint_positions_rad[i];
    }
    *info = result;
    return WHEEL_LEG_CONTROLLER_OK;
}

/// @brief 更新速度控制增益；先验证候选配置，成功后才写回句柄。
/// @param controller 统一控制器句柄。
/// @param kp 新速度外环比例增益，单位 (rad/s)/(m/s)。
/// @param correction_limit_rad_s 新反馈校正上限，单位 rad/s。
/// @param wheel_speed_limit_rad_s 新轮速目标上限，单位 rad/s。
/// @return OK、空指针错误或 INVALID_CONFIG。
int wheelleg_controller_set_velocity_gains(
    WheelLegController* controller,
    double kp,
    double correction_limit_rad_s,
    double wheel_speed_limit_rad_s
) {
    if (controller == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    if (!std::isfinite(kp) || !std::isfinite(correction_limit_rad_s) ||
        !std::isfinite(wheel_speed_limit_rad_s)) {
        return WHEEL_LEG_CONTROLLER_INVALID_CONFIG;
    }
    RobotConfig candidate = controller->config;
    candidate.velocity_kp = kp;
    candidate.correction_limit_rad_s = correction_limit_rad_s;
    candidate.wheel_speed_limit_rad_s = wheel_speed_limit_rad_s;
    if (!kairtos::wheelleg::valid_velocity_config(candidate)) {
        return WHEEL_LEG_CONTROLLER_INVALID_CONFIG;
    }
    controller->config = candidate;
    controller->velocity.reset();
    return WHEEL_LEG_CONTROLLER_OK;
}

/// @brief 仅运行状态估计器，把原始观测转换为 C ABI RobotState。
/// @param controller 统一控制器句柄，用于提供关节数和配置。
/// @param observation 原始观测指针。
/// @param now_s 当前控制时刻，单位 s。
/// @param state 调用者提供的状态输出指针；失败时保持不变。
/// @return OK 或状态错误码。
int wheelleg_controller_estimate(
    const WheelLegController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    WheelLegControllerState* state
) {
    if (controller == nullptr || observation == nullptr || state == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    const RobotObservation raw = to_cpp_observation(*observation);
    RobotState cpp_state{};
    if (!controller->estimator.estimate(raw, controller->config, now_s, cpp_state)) {
        return WHEEL_LEG_CONTROLLER_INVALID_STATE;
    }
    from_cpp_state(cpp_state, *state);
    return WHEEL_LEG_CONTROLLER_OK;
}

/// @brief 原始观测入口：估计状态后调用统一 Controller，成功才写输出。
/// @param controller 统一控制器句柄。
/// @param observation 原始观测指针。
/// @param now_s 当前控制时刻，单位 s。
/// @param command 上层运动指令指针。
/// @param action 调用者提供的动作输出缓冲区。
/// @param diagnostics 可选诊断输出；失败时保持不变。
/// @return OK 或非零状态码。
int wheelleg_controller_update_observation(
    WheelLegController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegControllerMotionCommand* command,
    WheelLegControllerAction* action,
    WheelLegControllerDiagnostics* diagnostics
) {
    if (controller == nullptr || observation == nullptr || command == nullptr ||
        action == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    const ControlStatus mode_status = validate_c_mode(command->mode);
    if (mode_status != ControlStatus::ok) {
        return static_cast<int>(mode_status);
    }
    const RobotObservation raw = to_cpp_observation(*observation);
    RobotState state{};
    if (!controller->estimator.estimate(raw, controller->config, now_s, state)) {
        return WHEEL_LEG_CONTROLLER_INVALID_STATE;
    }
    return update_from_state(
        *controller,
        state,
        to_cpp_command(*command),
        action,
        diagnostics
    );
}

/// @brief 已估计状态入口：直接调用 Controller::update。
/// @param controller 统一控制器句柄。
/// @param state 已估计状态指针。
/// @param command 上层运动指令指针。
/// @param action 调用者提供的动作输出缓冲区。
/// @param diagnostics 可选诊断输出。
/// @return OK 或非零状态码。
int wheelleg_controller_update(
    WheelLegController* controller,
    const WheelLegControllerState* state,
    const WheelLegControllerMotionCommand* command,
    WheelLegControllerAction* action,
    WheelLegControllerDiagnostics* diagnostics
) {
    if (controller == nullptr || state == nullptr || command == nullptr ||
        action == nullptr) {
        return WHEEL_LEG_CONTROLLER_INVALID_ARGUMENT;
    }
    const ControlStatus mode_status = validate_c_mode(command->mode);
    if (mode_status != ControlStatus::ok) {
        return static_cast<int>(mode_status);
    }
    return update_from_state(
        *controller,
        to_cpp_state(*state),
        to_cpp_command(*command),
        action,
        diagnostics
    );
}

}  // extern "C"
