#include "kairtos/wheelleg_kinematics.h"
#include "kairtos/wheelleg_trajectory.h"

#include "controllers/wheelleg/kinematics.hpp"
#include "controllers/wheelleg/trajectory.hpp"

#include <cstddef>

namespace {

using kairtos::wheelleg::DifferentialKinematicsResult;
using kairtos::wheelleg::IKStatus;
using kairtos::wheelleg::InverseKinematicsResult;
using kairtos::wheelleg::IKSolverConfig;
using kairtos::wheelleg::JointLimits;
using kairtos::wheelleg::KinematicsResult;
using kairtos::wheelleg::LegGeometry;
using kairtos::wheelleg::LegIKResult;
using kairtos::wheelleg::LegIKTarget;
using kairtos::wheelleg::LegJacobian;
using kairtos::wheelleg::Quaternion;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::TrajectoryConfig;
using kairtos::wheelleg::TrajectoryExecutionState;
using kairtos::wheelleg::TrajectorySample;
using kairtos::wheelleg::TrajectorySegment;
using kairtos::wheelleg::TrajectoryStatus;
using kairtos::wheelleg::TrajectoryStepResult;
using kairtos::wheelleg::Vec3;
using kairtos::wheelleg::WheelPosition;
using kairtos::wheelleg::WheelVelocity;

/// @brief 把 C ABI 单腿几何复制为 C++ LegGeometry。
/// @param source 调用者传入的 C 几何结构体。
/// @return 字段值相同的 C++ LegGeometry。
LegGeometry to_cpp_geometry(const WheelLegKinematicsLegGeometry& source) noexcept {
    LegGeometry geometry{};
    geometry.base_to_abduction = {
        source.base_to_abduction.x, source.base_to_abduction.y,
        source.base_to_abduction.z
    };
    geometry.abduction_to_hip = {
        source.abduction_to_hip.x, source.abduction_to_hip.y,
        source.abduction_to_hip.z
    };
    geometry.hip_to_knee = {
        source.hip_to_knee.x, source.hip_to_knee.y, source.hip_to_knee.z
    };
    geometry.knee_to_wheel = {
        source.knee_to_wheel.x, source.knee_to_wheel.y,
        source.knee_to_wheel.z
    };
    geometry.wheel_to_center = {
        source.wheel_to_center.x, source.wheel_to_center.y,
        source.wheel_to_center.z
    };
    geometry.hip_rotation = {
        source.hip_rotation.w, source.hip_rotation.x,
        source.hip_rotation.y, source.hip_rotation.z
    };
    geometry.knee_rotation = {
        source.knee_rotation.w, source.knee_rotation.x,
        source.knee_rotation.y, source.knee_rotation.z
    };
    return geometry;
}

/// @brief 把 C++ LegGeometry 复制为 C ABI 结构体。
/// @param source C++ 单腿真实几何。
/// @param target 调用者提供的 C 输出结构体。
void from_cpp_geometry(
    const LegGeometry& source,
    WheelLegKinematicsLegGeometry& target
) noexcept {
    target.base_to_abduction = {
        source.base_to_abduction.x, source.base_to_abduction.y,
        source.base_to_abduction.z
    };
    target.abduction_to_hip = {
        source.abduction_to_hip.x, source.abduction_to_hip.y,
        source.abduction_to_hip.z
    };
    target.hip_to_knee = {
        source.hip_to_knee.x, source.hip_to_knee.y, source.hip_to_knee.z
    };
    target.knee_to_wheel = {
        source.knee_to_wheel.x, source.knee_to_wheel.y,
        source.knee_to_wheel.z
    };
    target.wheel_to_center = {
        source.wheel_to_center.x, source.wheel_to_center.y,
        source.wheel_to_center.z
    };
    target.hip_rotation = {
        source.hip_rotation.w, source.hip_rotation.x,
        source.hip_rotation.y, source.hip_rotation.z
    };
    target.knee_rotation = {
        source.knee_rotation.w, source.knee_rotation.x,
        source.knee_rotation.y, source.knee_rotation.z
    };
}

/// @brief 把 C++ 轮心位置复制到 C ABI 输出结构体。
/// @param source C++ 轮心位置。
/// @param target 调用者提供的输出结构体。
void from_cpp_position(
    const WheelPosition& source,
    WheelLegKinematicsWheelPosition& target
) noexcept {
    target.x = source.x;
    target.y = source.y;
    target.z = source.z;
}

/// @brief 把 C ABI 单腿 IK 目标复制为 C++ LegIKTarget。
/// @param source 调用者传入的目标位置与自由轴掩码。
/// @return 字段值相同的 C++ 目标。
LegIKTarget to_cpp_ik_target(const WheelLegKinematicsLegIKTarget& source) noexcept {
    LegIKTarget target{};
    target.position_m = {
        source.position_m.x, source.position_m.y, source.position_m.z};
    target.free_axes_mask = source.free_axes_mask;
    return target;
}

/// @brief 把旧 v2 IKSolverConfig 转为 C++ 配置，保持原允许分支切换的兼容行为。
/// @param source 调用者提供的最大迭代、容差、阻尼与步长。
/// @return 映射后的 C++ 配置；branch_switch_allowed=true 以保留旧接口行为。
IKSolverConfig to_cpp_ik_config(const WheelLegKinematicsIKSolverConfig& source) noexcept {
    IKSolverConfig config{};
    config.max_iterations = source.max_iterations;
    config.position_tolerance_m = source.position_tolerance_m;
    config.damping = source.damping;
    config.max_step_rad = source.max_step_rad;
    config.branch_switch_allowed = true;
    return config;
}

/// @brief 把带连续性约束的扩展 C ABI IK 配置复制为 C++ 配置。
/// @param source 调用者提供的六项求解与最终输出连续性字段。
/// @return 字段值相同的 C++ 求解配置。
IKSolverConfig to_cpp_ik_continuity_config(
    const WheelLegKinematicsIKContinuityConfig& source
) noexcept {
    IKSolverConfig config{};
    config.max_iterations = source.max_iterations;
    config.position_tolerance_m = source.position_tolerance_m;
    config.damping = source.damping;
    config.max_step_rad = source.max_step_rad;
    config.max_solution_delta_rad = source.max_solution_delta_rad;
    config.branch_switch_allowed = source.branch_switch_allowed != 0U;
    return config;
}

/// @brief 检查 C ABI 布尔字段原始值是否严格为 0 或 1。
/// @param value 调用者传入的原始 uint32 标志。
/// @return 仅 value==0 或 value==1 时返回 true。
bool valid_flag_01(uint32_t value) noexcept {
    return value <= 1U;
}

/// @brief 在窄化/映射前检查 C ABI 轨迹配置的原始整数约束。
/// @param source 调用者提供的原始轨迹配置。
/// @return free_axes_mask 原值在0..6且 ik.branch_switch_allowed 原值为0/1时返回 true。
bool valid_raw_trajectory_config(
    const WheelLegTrajectoryConfig& source
) noexcept {
    return source.free_axes_mask <= 6U &&
        valid_flag_01(source.ik.branch_switch_allowed);
}

/// @brief 把 C++ LegIKResult 复制为 C ABI 输出结构体。
/// @param source 成功求解的 C++ 单腿结果。
/// @param target 调用者提供的 C 输出结构体。
void from_cpp_ik_result(
    const LegIKResult& source,
    WheelLegKinematicsLegIKResult& target
) noexcept {
    target.hip_angle_rad = source.hip_angle_rad;
    target.knee_angle_rad = source.knee_angle_rad;
    from_cpp_position(source.achieved_position_m, target.achieved_position_m);
    target.position_error_m = source.position_error_m;
    target.iterations = source.iterations;
    target.status = static_cast<int32_t>(source.status);
}

/// @brief C ABI 单腿 IK 的共享实现：转换 C 配置/目标后调用 C++ 核心。
/// @param config C ABI 真实几何与拓扑配置，必须为 12-DOF。
/// @param leg_index 0..3 对应 FL、FR、RL、RR。
/// @param target 目标轮心位置与自由轴掩码。
/// @param reference_hip_angle_rad 当前/上一次髋角，用于连续性分支选择。
/// @param reference_knee_angle_rad 当前/上一次膝角，用于连续性分支选择。
/// @param solver 已转换的 C++ IK 配置（含连续性字段）。
/// @param result 成功时写入 C 结果；失败保持原值。
/// @return WHEEL_LEG_IK_OK 或 C++ 核心的明确失败状态。
int inverse_leg_impl(
    const WheelLegKinematicsConfig* config,
    uint32_t leg_index,
    const WheelLegKinematicsLegIKTarget* target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const IKSolverConfig& solver,
    WheelLegKinematicsLegIKResult* result
) {
    if (config == nullptr || target == nullptr || result == nullptr) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    if (leg_index >= WHEEL_LEG_KINEMATICS_LEG_COUNT) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    if (config->joint_count != 12U || config->hip_abduction_actuated != 0U) {
        return WHEEL_LEG_IK_INVALID_CONFIG;
    }
    RobotConfig cpp_config = kairtos::wheelleg::make_wheelleg_12dof_config();
    cpp_config.observation_timeout_s = config->observation_timeout_s;
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        cpp_config.leg_geometry[leg] = to_cpp_geometry(config->legs[leg]);
    }
    const std::size_t index = static_cast<std::size_t>(leg_index);
    const JointLimits hip_limits{
        cpp_config.joints[2 * index].lower_rad,
        cpp_config.joints[2 * index].upper_rad,
    };
    const JointLimits knee_limits{
        cpp_config.joints[2 * index + 1].lower_rad,
        cpp_config.joints[2 * index + 1].upper_rad,
    };
    LegIKResult cpp_result{};
    const IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
        cpp_config.leg_geometry[index], hip_limits, knee_limits,
        to_cpp_ik_target(*target), reference_hip_angle_rad,
        reference_knee_angle_rad, solver, cpp_result);
    if (status != IKStatus::ok) {
        return static_cast<int>(status);
    }
    from_cpp_ik_result(cpp_result, *result);
    return WHEEL_LEG_IK_OK;
}

/// @brief C ABI 整机 IK 的共享实现：转换状态/四目标后调用 C++ 核心。
/// @param config C ABI 几何、拓扑与超时配置。
/// @param state 提供当前参考角、有效标志与年龄的 C 状态。
/// @param targets 指向 FL、FR、RL、RR 四个目标的数组。
/// @param solver 已转换的 C++ IK 配置（含连续性字段）。
/// @param result 四腿全部成功时一次性写入；失败保持原值。
/// @return WHEEL_LEG_IK_OK 或 C++ 核心的明确失败状态。
int inverse_impl(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    const WheelLegKinematicsLegIKTarget* targets,
    const IKSolverConfig& solver,
    WheelLegKinematicsInverseResult* result
) {
    if (config == nullptr || state == nullptr || targets == nullptr || result == nullptr) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    if (!valid_flag_01(config->hip_abduction_actuated)) {
        return WHEEL_LEG_IK_INVALID_CONFIG;
    }
    if (!valid_flag_01(state->valid)) {
        return WHEEL_LEG_IK_INVALID_STATE;
    }
    RobotConfig cpp_config = kairtos::wheelleg::make_wheelleg_12dof_config();
    cpp_config.joint_count = config->joint_count;
    cpp_config.hip_abduction_actuated = config->hip_abduction_actuated != 0U;
    cpp_config.observation_timeout_s = config->observation_timeout_s;
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        cpp_config.leg_geometry[leg] = to_cpp_geometry(config->legs[leg]);
    }
    RobotState cpp_state{};
    cpp_state.joint_count = state->joint_count;
    cpp_state.valid = state->valid != 0U;
    cpp_state.age_s = state->age_s;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        cpp_state.joint_positions_rad[i] = state->joint_positions_rad[i];
    }
    std::array<LegIKTarget, kairtos::wheelleg::kLegCount> cpp_targets{};
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        cpp_targets[leg] = to_cpp_ik_target(targets[leg]);
    }
    InverseKinematicsResult cpp_result{};
    const IKStatus status = kairtos::wheelleg::inverse_kinematics(
        cpp_state, cpp_config, cpp_targets, solver, cpp_result);
    if (status != IKStatus::ok) {
        return static_cast<int>(status);
    }
    WheelLegKinematicsInverseResult converted{};
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        from_cpp_ik_result(cpp_result.legs[leg], converted.legs[leg]);
    }
    *result = converted;
    return WHEEL_LEG_IK_OK;
}

/// @brief 把 C ABI 轨迹段复制为 C++ TrajectorySegment。
/// @param source 起点、终点与持续时间。
/// @return 字段值相同的 C++ 轨迹段。
TrajectorySegment to_cpp_trajectory_segment(
    const WheelLegTrajectorySegment& source
) noexcept {
    TrajectorySegment segment{};
    segment.start_m = {source.start_m.x, source.start_m.y, source.start_m.z};
    segment.end_m = {source.end_m.x, source.end_m.y, source.end_m.z};
    segment.duration_s = source.duration_s;
    return segment;
}

/// @brief 把 C ABI 轨迹配置与连续性 IK 配置复制为 C++ TrajectoryConfig。
/// @param source C 轨迹速度/加速度/周期/关节限速/回代误差/自由轴/IK配置。
/// @return 字段值相同的 C++ 轨迹配置。
TrajectoryConfig to_cpp_trajectory_config(
    const WheelLegTrajectoryConfig& source
) noexcept {
    TrajectoryConfig config{};
    config.max_linear_speed_mps = source.max_linear_speed_mps;
    config.max_linear_acceleration_mps2 = source.max_linear_acceleration_mps2;
    config.control_period_s = source.control_period_s;
    config.max_joint_speed_rad_s = source.max_joint_speed_rad_s;
    config.max_roundtrip_error_m = source.max_roundtrip_error_m;
    config.free_axes_mask = static_cast<std::uint8_t>(source.free_axes_mask);
    config.ik = to_cpp_ik_continuity_config(source.ik);
    return config;
}

/// @brief 把 C++ TrajectorySample 复制到 C ABI 采样结构体。
/// @param source C++ 采样结果。
/// @param target 调用者提供的 C 输出结构体。
void from_cpp_trajectory_sample(
    const TrajectorySample& source,
    WheelLegTrajectorySample& target
) noexcept {
    target.position_m = {source.position_m.x, source.position_m.y, source.position_m.z};
    target.velocity_mps = {
        source.velocity_mps.x, source.velocity_mps.y, source.velocity_mps.z};
    target.acceleration_mps2 = {
        source.acceleration_mps2.x, source.acceleration_mps2.y,
        source.acceleration_mps2.z};
    target.status = static_cast<int32_t>(source.status);
}

/// @brief 把 C ABI 执行状态复制为 C++ TrajectoryExecutionState。
/// @param source C 状态；last_ik_status 仅作为诊断保留。
/// @return 字段值相同的 C++ 状态。
TrajectoryExecutionState to_cpp_trajectory_state(
    const WheelLegTrajectoryExecutionState& source
) noexcept {
    TrajectoryExecutionState state{};
    state.previous_hip_angle_rad = source.previous_hip_angle_rad;
    state.previous_knee_angle_rad = source.previous_knee_angle_rad;
    state.previous_success_time_s = source.previous_success_time_s;
    state.previous_command_time_s = source.previous_command_time_s;
    state.has_success = source.has_success != 0U;
    state.has_command = source.has_command != 0U;
    state.last_ik_status = static_cast<IKStatus>(source.last_ik_status);
    return state;
}

/// @brief 把 C++ 轨迹执行状态复制回 C ABI 状态结构体。
/// @param source C++ 状态。
/// @param target 调用者提供的 C 状态。
void from_cpp_trajectory_state(
    const TrajectoryExecutionState& source,
    WheelLegTrajectoryExecutionState& target
) noexcept {
    target.previous_hip_angle_rad = source.previous_hip_angle_rad;
    target.previous_knee_angle_rad = source.previous_knee_angle_rad;
    target.previous_success_time_s = source.previous_success_time_s;
    target.previous_command_time_s = source.previous_command_time_s;
    target.has_success = source.has_success ? 1U : 0U;
    target.has_command = source.has_command ? 1U : 0U;
    target.last_ik_status = static_cast<int32_t>(source.last_ik_status);
}

/// @brief 把 C++ 轨迹步骤结果复制为 C ABI 结果结构体。
/// @param source C++ 成功步骤结果。
/// @param target 调用者提供的 C 输出结构体。
void from_cpp_trajectory_step_result(
    const TrajectoryStepResult& source,
    WheelLegTrajectoryStepResult& target
) noexcept {
    WheelLegTrajectoryStepResult converted{};
    from_cpp_trajectory_sample(source.desired, converted.desired);
    from_cpp_ik_result(source.ik, converted.ik);
    converted.achieved_position_m = {
        source.achieved_position_m.x, source.achieved_position_m.y,
        source.achieved_position_m.z};
    converted.hip_velocity_rad_s = source.hip_velocity_rad_s;
    converted.knee_velocity_rad_s = source.knee_velocity_rad_s;
    converted.roundtrip_error_m = source.roundtrip_error_m;
    converted.status = static_cast<int32_t>(source.status);
    target = converted;
}

/// @brief 把 C++ 默认轨迹配置复制到 C ABI 结构体（含连续性 IK 默认值）。
/// @param source C++ 默认 TrajectoryConfig。
/// @param target 调用者提供的 C 输出结构体。
void from_cpp_trajectory_config(
    const TrajectoryConfig& source,
    WheelLegTrajectoryConfig& target
) noexcept {
    WheelLegTrajectoryConfig converted{};
    converted.max_linear_speed_mps = source.max_linear_speed_mps;
    converted.max_linear_acceleration_mps2 = source.max_linear_acceleration_mps2;
    converted.control_period_s = source.control_period_s;
    converted.max_joint_speed_rad_s = source.max_joint_speed_rad_s;
    converted.max_roundtrip_error_m = source.max_roundtrip_error_m;
    converted.free_axes_mask = source.free_axes_mask;
    converted.ik = WheelLegKinematicsIKContinuityConfig{
        source.ik.max_iterations,
        source.ik.position_tolerance_m,
        source.ik.damping,
        source.ik.max_step_rad,
        source.ik.max_solution_delta_rad,
        source.ik.branch_switch_allowed ? 1U : 0U,
    };
    target = converted;
}

}  // namespace

extern "C" {

/// @brief 返回正运动学 C ABI 版本号。
/// @return 当前版本 1。
uint32_t wheelleg_kinematics_abi_version(void) {
    return 2U;
}

/// @brief 返回带连续性约束的 IK 扩展 ABI 版本。
/// @return 当前版本 2；旧版无此函数也不包含新增连续性字段。
uint32_t wheelleg_kinematics_ik_abi_version(void) {
    return WHEEL_LEG_KINEMATICS_IK_ABI_VERSION;
}

/// @brief 把编译进 C++ 的默认 12-DOF 四腿真实几何复制到 C 配置结构体。
/// @param config 调用者提供的输出指针，可为空以触发错误。
/// @return 0 成功；空指针返回 1。
int wheelleg_kinematics_default_config(WheelLegKinematicsConfig* config) {
    if (config == nullptr) {
        return 1;
    }
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    WheelLegKinematicsConfig result{};
    result.joint_count = static_cast<uint32_t>(robot.joint_count);
    result.hip_abduction_actuated = robot.hip_abduction_actuated ? 1U : 0U;
    result.observation_timeout_s = robot.observation_timeout_s;
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        from_cpp_geometry(robot.leg_geometry[leg], result.legs[leg]);
    }
    *config = result;
    return 0;
}

/// @brief C ABI 单腿正运动学入口，把 C 几何/角度转换后调用 C++ 核心。
/// @param geometry 单腿真实几何指针。
/// @param hip_angle_rad 髋俯仰角，单位 rad。
/// @param knee_angle_rad 膝关节角，单位 rad。
/// @param position 成功时写入轮心坐标，失败时保持不变。
/// @return 0 成功；空指针、非法几何或数值错误返回 1。
int wheelleg_kinematics_forward_leg(
    const WheelLegKinematicsLegGeometry* geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    WheelLegKinematicsWheelPosition* position
) {
    if (geometry == nullptr || position == nullptr) {
        return 1;
    }
    const LegGeometry cpp_geometry = to_cpp_geometry(*geometry);
    WheelPosition cpp_position{};
    if (!kairtos::wheelleg::forward_leg_kinematics(
            cpp_geometry, hip_angle_rad, knee_angle_rad, cpp_position)) {
        return 1;
    }
    from_cpp_position(cpp_position, *position);
    return 0;
}

/// @brief C ABI 整机正运动学入口，仅接受 12-DOF 固定髋外展拓扑。
/// @param config C ABI 拓扑与四腿几何。
/// @param state C ABI 状态与关节角，要求 valid=1、joint_count=12。
/// @param result 成功时写入四个轮心坐标，失败时保持不变。
/// @return 0 成功；空指针、非法状态、16-DOF 或其他失败返回 1。
int wheelleg_kinematics_forward(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    WheelLegKinematicsResult* result
) {
    if (config == nullptr || state == nullptr || result == nullptr) {
        return 1;
    }
    if (!valid_flag_01(config->hip_abduction_actuated) ||
        !valid_flag_01(state->valid)) {
        return 1;
    }
    RobotConfig cpp_config = kairtos::wheelleg::make_wheelleg_12dof_config();
    cpp_config.joint_count = config->joint_count;
    cpp_config.hip_abduction_actuated = config->hip_abduction_actuated != 0U;
    cpp_config.observation_timeout_s = config->observation_timeout_s;
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        cpp_config.leg_geometry[leg] = to_cpp_geometry(config->legs[leg]);
    }
    RobotState cpp_state{};
    cpp_state.joint_count = state->joint_count;
    cpp_state.valid = state->valid != 0U;
    cpp_state.age_s = state->age_s;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        cpp_state.joint_positions_rad[i] = state->joint_positions_rad[i];
    }
    KinematicsResult cpp_result{};
    if (!kairtos::wheelleg::forward_kinematics(
            cpp_state, cpp_config, cpp_result)) {
        return 1;
    }
    WheelLegKinematicsResult converted{};
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        from_cpp_position(
            cpp_result.wheel_positions[leg], converted.wheel_positions[leg]);
    }
    *result = converted;
    return 0;
}

/// @brief C ABI 单腿几何雅可比入口，输出行 x/y/z、列 [髋,膝] 的 3×2 矩阵。
/// @param geometry 单腿真实三维几何指针。
/// @param hip_angle_rad 髋俯仰角，单位 rad。
/// @param knee_angle_rad 膝关节角，单位 rad。
/// @param jacobian 成功时写入雅可比（m/rad）；失败时保持不变。
/// @return 0 成功；空指针、非法几何/角度或非有限结果返回 1。
int wheelleg_kinematics_leg_jacobian(
    const WheelLegKinematicsLegGeometry* geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    WheelLegKinematicsLegJacobian* jacobian
) {
    if (geometry == nullptr || jacobian == nullptr) {
        return 1;
    }
    const LegGeometry cpp_geometry = to_cpp_geometry(*geometry);
    LegJacobian cpp_jacobian{};
    if (!kairtos::wheelleg::compute_leg_jacobian(
            cpp_geometry, hip_angle_rad, knee_angle_rad, cpp_jacobian)) {
        return 1;
    }
    WheelLegKinematicsLegJacobian converted{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            converted.data[row][column] = cpp_jacobian.data[row][column];
        }
    }
    *jacobian = converted;
    return 0;
}

/// @brief C ABI 轮心相对速度入口，执行 v = J·qdot。
/// @param jacobian 单腿 3×2 几何雅可比指针。
/// @param hip_velocity_rad_s 髋俯仰角速度，单位 rad/s。
/// @param knee_velocity_rad_s 膝关节角速度，单位 rad/s。
/// @param velocity 成功时写入机体系相对线速度（m/s）；失败时保持不变。
/// @return 0 成功；空指针、非有限输入/结果返回 1。
int wheelleg_kinematics_wheel_velocity(
    const WheelLegKinematicsLegJacobian* jacobian,
    double hip_velocity_rad_s,
    double knee_velocity_rad_s,
    WheelLegKinematicsWheelVelocity* velocity
) {
    if (jacobian == nullptr || velocity == nullptr) {
        return 1;
    }
    LegJacobian cpp_jacobian{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            cpp_jacobian.data[row][column] = jacobian->data[row][column];
        }
    }
    WheelVelocity cpp_velocity{};
    if (!kairtos::wheelleg::compute_wheel_velocity(
            cpp_jacobian, hip_velocity_rad_s, knee_velocity_rad_s, cpp_velocity)) {
        return 1;
    }
    *velocity = WheelLegKinematicsWheelVelocity{
        cpp_velocity.x, cpp_velocity.y, cpp_velocity.z};
    return 0;
}

/// @brief C ABI 12-DOF 整机微分运动学入口，返回四腿雅可比与四轮心相对速度。
/// @param config C ABI 拓扑、超时与四腿真实几何。
/// @param state 含关节位置/速度、有效标志与年龄的微分状态。
/// @param result 成功时写入完整雅可比与速度；失败时保持不变。
/// @return 0 成功；空指针、非法/过期状态、16-DOF 或非有限结果返回 1。
int wheelleg_kinematics_differential(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsDifferentialState* state,
    WheelLegKinematicsDifferentialResult* result
) {
    if (config == nullptr || state == nullptr || result == nullptr) {
        return 1;
    }
    if (!valid_flag_01(config->hip_abduction_actuated) ||
        !valid_flag_01(state->valid)) {
        return 1;
    }
    RobotConfig cpp_config = kairtos::wheelleg::make_wheelleg_12dof_config();
    cpp_config.joint_count = config->joint_count;
    cpp_config.hip_abduction_actuated = config->hip_abduction_actuated != 0U;
    cpp_config.observation_timeout_s = config->observation_timeout_s;
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        cpp_config.leg_geometry[leg] = to_cpp_geometry(config->legs[leg]);
    }
    RobotState cpp_state{};
    cpp_state.joint_count = state->joint_count;
    cpp_state.valid = state->valid != 0U;
    cpp_state.age_s = state->age_s;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        cpp_state.joint_positions_rad[i] = state->joint_positions_rad[i];
        cpp_state.joint_velocities_rad_s[i] = state->joint_velocities_rad_s[i];
    }
    DifferentialKinematicsResult cpp_result{};
    if (!kairtos::wheelleg::differential_kinematics(
            cpp_state, cpp_config, cpp_result)) {
        return 1;
    }
    WheelLegKinematicsDifferentialResult converted{};
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 2; ++column) {
                converted.jacobians[leg].data[row][column] =
                    cpp_result.jacobians[leg].data[row][column];
            }
        }
        converted.wheel_velocities[leg].x = cpp_result.wheel_velocities[leg].x;
        converted.wheel_velocities[leg].y = cpp_result.wheel_velocities[leg].y;
        converted.wheel_velocities[leg].z = cpp_result.wheel_velocities[leg].z;
    }
    *result = converted;
    return 0;
}

/// @brief 输出旧 v2 IK 兼容配置（64 次迭代、1e-6 m 容差、1e-4 阻尼、0.3 rad 步长）。
/// @param config 调用者提供的输出指针，可为空以触发错误。
/// @return 0 成功；空指针返回 1。
int wheelleg_kinematics_default_ik_config(WheelLegKinematicsIKSolverConfig* config) {
    if (config == nullptr) {
        return 1;
    }
    const IKSolverConfig defaults{};
    *config = WheelLegKinematicsIKSolverConfig{
        defaults.max_iterations,
        defaults.position_tolerance_m,
        defaults.damping,
        defaults.max_step_rad,
    };
    return 0;
}

/// @brief 输出带最终输出连续性约束的扩展 IK 默认配置。
/// @param config 调用者提供的输出指针，可为空以触发错误。
/// @return 0 成功；空指针返回 1。
int wheelleg_kinematics_default_ik_continuity_config(
    WheelLegKinematicsIKContinuityConfig* config
) {
    if (config == nullptr) {
        return 1;
    }
    const IKSolverConfig defaults{};
    *config = WheelLegKinematicsIKContinuityConfig{
        defaults.max_iterations,
        defaults.position_tolerance_m,
        defaults.damping,
        defaults.max_step_rad,
        defaults.max_solution_delta_rad,
        defaults.branch_switch_allowed ? 1U : 0U,
    };
    return 0;
}

/// @brief 旧 v2 C ABI 单腿 IK 入口；保持原允许分支切换行为以向后兼容。
/// @param config C ABI 真实几何与拓扑配置，必须为 12-DOF。
/// @param leg_index 0..3 对应 FL、FR、RL、RR。
/// @param target 目标轮心位置与自由轴掩码。
/// @param reference_hip_angle_rad 当前/上一次髋角，用于分支连续性选择。
/// @param reference_knee_angle_rad 当前/上一次膝角，用于分支连续性选择。
/// @param solver IK 迭代配置。
/// @param result 成功时写入关节角、回代位置、误差、迭代次数和状态；失败时保持不变。
/// @return WHEEL_LEG_IK_OK 或明确失败状态码。
int wheelleg_kinematics_inverse_leg(
    const WheelLegKinematicsConfig* config,
    uint32_t leg_index,
    const WheelLegKinematicsLegIKTarget* target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const WheelLegKinematicsIKSolverConfig* solver,
    WheelLegKinematicsLegIKResult* result
) {
    if (solver == nullptr) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    return inverse_leg_impl(
        config, leg_index, target, reference_hip_angle_rad,
        reference_knee_angle_rad, to_cpp_ik_config(*solver), result);
}

/// @brief 旧 v2 C ABI 整机 IK 入口；保持原允许分支切换行为以向后兼容。
/// @param config C ABI 几何、拓扑与超时配置。
/// @param state 提供当前参考角、有效标志与年龄的 C 状态。
/// @param targets 指向 FL、FR、RL、RR 四个目标的数组。
/// @param solver IK 迭代配置。
/// @param result 四腿全部成功时一次性写入；失败时保持不变。
/// @return WHEEL_LEG_IK_OK 或明确失败状态码。
int wheelleg_kinematics_inverse(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    const WheelLegKinematicsLegIKTarget* targets,
    const WheelLegKinematicsIKSolverConfig* solver,
    WheelLegKinematicsInverseResult* result
) {
    if (solver == nullptr) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    return inverse_impl(
        config, state, targets, to_cpp_ik_config(*solver), result);
}

/// @brief 带最终输出连续性约束的单腿 IK C ABI 扩展入口。
/// @param config C ABI 真实几何与拓扑配置，必须为 12-DOF。
/// @param leg_index 0..3 对应 FL、FR、RL、RR。
/// @param target 目标轮心位置与自由轴掩码。
/// @param reference_hip_angle_rad 当前/上一次髋角，用于连续性选择。
/// @param reference_knee_angle_rad 当前/上一次膝角，用于连续性选择。
/// @param solver 带 max_solution_delta_rad/branch_switch_allowed 的配置。
/// @param result 成功时写入单腿结果；失败保持不变。
/// @return WHEEL_LEG_IK_OK 或明确失败状态（含 DISCONTINUOUS_SOLUTION）。
int wheelleg_kinematics_inverse_leg_with_continuity(
    const WheelLegKinematicsConfig* config,
    uint32_t leg_index,
    const WheelLegKinematicsLegIKTarget* target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const WheelLegKinematicsIKContinuityConfig* solver,
    WheelLegKinematicsLegIKResult* result
) {
    if (solver == nullptr) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    if (!valid_flag_01(solver->branch_switch_allowed)) {
        return WHEEL_LEG_IK_INVALID_CONFIG;
    }
    return inverse_leg_impl(
        config, leg_index, target, reference_hip_angle_rad,
        reference_knee_angle_rad, to_cpp_ik_continuity_config(*solver), result);
}

/// @brief 带最终输出连续性约束的整机四腿 IK C ABI 扩展入口。
/// @param config C ABI 几何、拓扑与超时配置。
/// @param state 提供当前参考角、有效标志与年龄的 C 状态。
/// @param targets FL、FR、RL、RR 四个目标数组。
/// @param solver 带 max_solution_delta_rad/branch_switch_allowed 的配置。
/// @param result 四腿全部成功时写入；任一失败保持原值。
/// @return WHEEL_LEG_IK_OK 或明确失败状态（含 DISCONTINUOUS_SOLUTION）。
int wheelleg_kinematics_inverse_with_continuity(
    const WheelLegKinematicsConfig* config,
    const WheelLegKinematicsState* state,
    const WheelLegKinematicsLegIKTarget* targets,
    const WheelLegKinematicsIKContinuityConfig* solver,
    WheelLegKinematicsInverseResult* result
) {
    if (solver == nullptr) {
        return WHEEL_LEG_IK_INVALID_ARGUMENT;
    }
    if (!valid_flag_01(solver->branch_switch_allowed)) {
        return WHEEL_LEG_IK_INVALID_CONFIG;
    }
    return inverse_impl(
        config, state, targets, to_cpp_ik_continuity_config(*solver), result);
}

/// @brief 返回轨迹 C ABI 版本号。
/// @return 当前轨迹 ABI 版本 2（区分成功时刻/指令时刻并带首帧姿态校验）。
uint32_t wheelleg_trajectory_abi_version(void) {
    return WHEEL_LEG_TRAJECTORY_ABI_VERSION;
}

/// @brief 输出默认五次多项式轨迹配置（含默认连续性 IK 配置）。
/// @param config 调用者提供的输出指针，可为空以触发错误。
/// @return WHEEL_LEG_TRAJECTORY_OK；空指针返回 INVALID_PARAMETER。
int wheelleg_trajectory_default_config(WheelLegTrajectoryConfig* config) {
    if (config == nullptr) {
        return WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER;
    }
    from_cpp_trajectory_config(TrajectoryConfig{}, *config);
    return WHEEL_LEG_TRAJECTORY_OK;
}

/// @brief 验证 C ABI 轨迹段与配置的数值、峰值速度和加速度约束。
/// @param segment 轨迹段指针。
/// @param config 轨迹配置指针。
/// @return WHEEL_LEG_TRAJECTORY_*；空指针返回 INVALID_PARAMETER。
int wheelleg_trajectory_validate(
    const WheelLegTrajectorySegment* segment,
    const WheelLegTrajectoryConfig* config
) {
    if (segment == nullptr || config == nullptr) {
        return WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER;
    }
    if (!valid_raw_trajectory_config(*config)) {
        return WHEEL_LEG_TRAJECTORY_INVALID_CONFIG;
    }
    return static_cast<int>(kairtos::wheelleg::validate_trajectory(
        to_cpp_trajectory_segment(*segment), to_cpp_trajectory_config(*config)));
}

/// @brief C ABI 五次多项式轨迹采样入口；时间完全由调用者驱动。
/// @param segment 轨迹段指针。
/// @param config 轨迹配置指针。
/// @param relative_time_s 相对时间，单位 s。
/// @param sample 成功（OK/FINISHED）时写入的采样指针。
/// @return WHEEL_LEG_TRAJECTORY_*；失败不写 sample。
int wheelleg_trajectory_sample(
    const WheelLegTrajectorySegment* segment,
    const WheelLegTrajectoryConfig* config,
    double relative_time_s,
    WheelLegTrajectorySample* sample
) {
    if (segment == nullptr || config == nullptr || sample == nullptr) {
        return WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER;
    }
    if (!valid_raw_trajectory_config(*config)) {
        return WHEEL_LEG_TRAJECTORY_INVALID_CONFIG;
    }
    TrajectorySample cpp_sample{};
    const TrajectoryStatus status = kairtos::wheelleg::sample_trajectory(
        to_cpp_trajectory_segment(*segment), to_cpp_trajectory_config(*config),
        relative_time_s, cpp_sample);
    if (status != TrajectoryStatus::ok && status != TrajectoryStatus::finished) {
        return static_cast<int>(status);
    }
    from_cpp_trajectory_sample(cpp_sample, *sample);
    return static_cast<int>(status);
}

/// @brief C ABI 周期执行入口：采样→IK→位置/速度限位→FK 回代，成功才提交参考角。
/// @param robot_config C ABI 真实机器人几何/拓扑配置。
/// @param leg_index 0..3 对应 FL、FR、RL、RR。
/// @param segment 轨迹段指针。
/// @param config 轨迹/约束/IK 配置指针。
/// @param relative_time_s 相对当前段起点的时间，单位 s。
/// @param control_time_s 全局单调控制时刻，单位 s。
/// @param state 调用者显式状态；失败保留参考角/成功时刻，推进实际指令时刻。
/// @param result 成功（OK/FINISHED）时写入的步骤结果指针。
/// @return WHEEL_LEG_TRAJECTORY_*；失败不写 result、不提交新参考角。
int wheelleg_trajectory_step(
    const WheelLegKinematicsConfig* robot_config,
    uint32_t leg_index,
    const WheelLegTrajectorySegment* segment,
    const WheelLegTrajectoryConfig* config,
    double relative_time_s,
    double control_time_s,
    WheelLegTrajectoryExecutionState* state,
    WheelLegTrajectoryStepResult* result
) {
    if (robot_config == nullptr || segment == nullptr || config == nullptr ||
        state == nullptr || result == nullptr) {
        return WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER;
    }
    if (!valid_raw_trajectory_config(*config) ||
        !valid_flag_01(robot_config->hip_abduction_actuated)) {
        return WHEEL_LEG_TRAJECTORY_INVALID_CONFIG;
    }
    if (!valid_flag_01(state->has_success) || !valid_flag_01(state->has_command)) {
        return WHEEL_LEG_TRAJECTORY_INVALID_PARAMETER;
    }
    RobotConfig cpp_robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    cpp_robot.joint_count = robot_config->joint_count;
    cpp_robot.hip_abduction_actuated = robot_config->hip_abduction_actuated != 0U;
    cpp_robot.observation_timeout_s = robot_config->observation_timeout_s;
    for (std::size_t leg = 0; leg < kairtos::wheelleg::kLegCount; ++leg) {
        cpp_robot.leg_geometry[leg] = to_cpp_geometry(robot_config->legs[leg]);
    }
    TrajectoryExecutionState cpp_state = to_cpp_trajectory_state(*state);
    TrajectoryStepResult cpp_result{};
    const TrajectoryStatus status = kairtos::wheelleg::execute_trajectory_step(
        cpp_robot, static_cast<std::size_t>(leg_index),
        to_cpp_trajectory_segment(*segment), to_cpp_trajectory_config(*config),
        relative_time_s, control_time_s, cpp_state, cpp_result);
    from_cpp_trajectory_state(cpp_state, *state);
    if (status != TrajectoryStatus::ok && status != TrajectoryStatus::finished) {
        return static_cast<int>(status);
    }
    from_cpp_trajectory_step_result(cpp_result, *result);
    return static_cast<int>(status);
}

}  // extern "C"
