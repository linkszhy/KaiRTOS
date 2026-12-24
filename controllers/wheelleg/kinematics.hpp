#pragma once

// 12-DOF 轮腿正运动学：纯 C++17，只依赖机器人本体描述，不依赖 MuJoCo/Python。
// 输入 8 个腿关节角（每腿髋俯仰、膝），输出四个轮心相对 base_link 的三维坐标。

#include <array>

#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_state.hpp"

namespace kairtos::wheelleg {

/// 一个轮心相对 base_link 原点的三维位置，单位 m；轴为机体系 X 前、Y 左、Z 上。
struct WheelPosition {
    double x = 0.0;  ///< 机体系 x 坐标，单位 m。
    double y = 0.0;  ///< 机体系 y 坐标，单位 m。
    double z = 0.0;  ///< 机体系 z 坐标，单位 m。
};

/// 四轮正运动学结果，顺序固定为 FL、FR、RL、RR。
struct KinematicsResult {
    std::array<WheelPosition, kLegCount> wheel_positions{};  ///< FL、FR、RL、RR 四个轮心机体系位置。
};

/// 单腿 3×2 几何雅可比，行顺序 x/y/z，列顺序 [髋俯仰, 膝]，单位 m/rad。
struct LegJacobian {
    double data[3][2]{};  ///< data[坐标轴][关节列]；列 0 为髋，列 1 为膝。
};

/// 轮心相对机身的线速度，单位 m/s；不含机身运动，也不含驱动轮自转。
struct WheelVelocity {
    double x = 0.0;  ///< 机体系 x 向相对速度，单位 m/s。
    double y = 0.0;  ///< 机体系 y 向相对速度，单位 m/s。
    double z = 0.0;  ///< 机体系 z 向相对速度，单位 m/s。
};

/// 整机微分运动学结果：四腿雅可比与四轮心相对速度，顺序均为 FL、FR、RL、RR。
struct DifferentialKinematicsResult {
    std::array<LegJacobian, kLegCount> jacobians{};           ///< 每条腿的 3×2 几何雅可比。
    std::array<WheelVelocity, kLegCount> wheel_velocities{};  ///< 每个轮心相对 base_link 的线速度。
};

/// 逆运动学返回状态码；非零均为失败，且失败不修改调用者输出结果。
enum class IKStatus : std::uint8_t {
    ok = 0,                 ///< 求解成功。
    invalid_argument = 1,   ///< 目标、参考角、自由轴掩码或限位非法。
    invalid_config = 2,     ///< 几何/拓扑/求解器配置非法。
    invalid_state = 3,      ///< 整机状态无效、关节数不符或含非有限量。
    stale_state = 4,        ///< 状态年龄超过 observation_timeout_s。
    target_too_far = 5,     ///< 目标距髋原点超过最大可能腿长。
    unreachable = 6,        ///< 目标位于径向工作空间不可达区域。
    joint_limit = 7,        ///< 目标需要越过关节机械限位。
    not_converged = 8,      ///< 在最大迭代次数内未达到位置容差。
    numeric_error = 9,      ///< 求解产生非有限值或法方程数值奇异。
    discontinuous_solution = 10,  ///< 最终解相对参考角的关节变化超过连续性门限。
};

/// 自由轴掩码的位定义：置位表示该坐标不参与目标残差，允许随机构自然变化。
inline constexpr std::uint8_t kIKFreeX = 1U << 0;  ///< 忽略目标 x。
inline constexpr std::uint8_t kIKFreeY = 1U << 1;  ///< 忽略目标 y。
inline constexpr std::uint8_t kIKFreeZ = 1U << 2;  ///< 忽略目标 z。
inline constexpr std::uint8_t kIKFreeAll = kIKFreeX | kIKFreeY | kIKFreeZ;  ///< 不允许三轴全自由。

/// 单腿目标：轮心目标位置（相对 base_link，单位 m）及自由轴掩码。
struct LegIKTarget {
    WheelPosition position_m{};                 ///< 目标轮心位置；自由轴分量也必须有限。
    std::uint8_t free_axes_mask = 0U;           ///< bit0/1/2=1 分别表示 x/y/z 自由。
};

/// 单个关节的机械限位，单位 rad，下界不大于上界。
struct JointLimits {
    double lower_rad = 0.0;  ///< 关节下限，单位 rad。
    double upper_rad = 0.0;  ///< 关节上限，单位 rad。
};

/// 逆运动学迭代配置；固定次数的解析种子 + 阻尼最小二乘（DLS）修正。
struct IKSolverConfig {
    std::uint32_t max_iterations = 64U;         ///< 每个种子最多 DLS 更新次数，必须 >=1。
    double position_tolerance_m = 1e-6;         ///< 约束轴位置误差阈值，单位 m（默认 0.001 mm）。
    double damping = 1e-4;                      ///< DLS 阻尼 λ，要求有限且 >0；单位 m/rad。
    double max_step_rad = 0.3;                  ///< 单次迭代每关节步长上限，单位 rad，必须 >0。
    double max_solution_delta_rad = 0.05;       ///< 最终解相对参考角的每关节最大变化，单位 rad。
    bool branch_switch_allowed = false;         ///< true 允许跨分支/大变化，默认 false 强制连续性。
};

/// 单腿逆解结果；成功时写入，失败时调用者提供的原结果保持不变。
struct LegIKResult {
    double hip_angle_rad = 0.0;                 ///< 髋俯仰角，单位 rad。
    double knee_angle_rad = 0.0;                ///< 膝关节角，单位 rad。
    WheelPosition achieved_position_m{};        ///< FK 回代得到的实际轮心位置，单位 m。
    double position_error_m = 0.0;              ///< 约束轴的范数误差，单位 m。
    std::uint32_t iterations = 0U;              ///< 所选分支的 DLS 迭代次数。
    IKStatus status = IKStatus::invalid_argument; ///< 成功结果的求解状态；成功必为 ok。
};

/// 整机四腿逆解结果，顺序固定为 FL、FR、RL、RR。
struct InverseKinematicsResult {
    std::array<LegIKResult, kLegCount> legs{};  ///< 四条腿各自的逆解结果。
};

/// 检查单腿几何参数是否完整、有限且四元数范数非零。
/// @param geometry 单腿固定偏移与安装旋转。
/// @return 所有分量有限且两个四元数范数大于 1e-12 时返回 true。
[[nodiscard]] bool valid_leg_geometry(const LegGeometry& geometry) noexcept;

/// 计算一条腿在指定髋俯仰角、膝角下的轮心位置（相对 base_link）。
/// @param geometry 单腿真实三维安装几何。
/// @param hip_angle_rad 髋俯仰角，单位 rad，正方向为右手绕 +Y。
/// @param knee_angle_rad 膝关节角，单位 rad，正方向为右手绕 +Y。
/// @param position 成功时写入轮心位置；失败时保持不变。
/// @return 输入/几何合法且结果有限时返回 true；否则返回 false。
[[nodiscard]] bool forward_leg_kinematics(
    const LegGeometry& geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    WheelPosition& position
) noexcept;

/// 计算 12-DOF 机器人四个轮心在 base_link 坐标系下的三维位置。
/// @param state 估计/传感器状态；要求 valid=true、joint_count=12、时间/年龄有限、年龄不超过配置超时且 12 个关节角有限。
/// @param config 机器人配置；要求 12-DOF、共享拓扑校验通过、髋外展固定、超时为正且四条腿几何合法。
/// @param result 成功时写入 4 个轮心；失败时保持不变。
/// @return 输入、年龄时效、拓扑与几何全部合法且结果有限时返回 true；过期或 16-DOF 返回 false。
[[nodiscard]] bool forward_kinematics(
    const RobotState& state,
    const RobotConfig& config,
    KinematicsResult& result
) noexcept;

/// 计算单条腿在指定髋/膝角下的 3×2 几何雅可比 J = [a_h×(p_c-p_h), a_k×(p_c-p_k)]。
/// @param geometry 单腿真实三维安装几何。
/// @param hip_angle_rad 髋俯仰角，单位 rad，正方向为右手绕 +Y。
/// @param knee_angle_rad 膝关节角，单位 rad，正方向为右手绕 +Y。
/// @param jacobian 成功时写入 3×2 雅可比（m/rad）；失败时保持不变。
/// @return 几何/角度合法且全部雅可比元素有限时返回 true。
[[nodiscard]] bool compute_leg_jacobian(
    const LegGeometry& geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    LegJacobian& jacobian
) noexcept;

/// 用单腿雅可比和两个关节角速度计算轮心相对 base_link 的线速度 v = J·qdot。
/// @param jacobian 单腿 3×2 几何雅可比，单位 m/rad。
/// @param hip_velocity_rad_s 髋俯仰角速度，单位 rad/s。
/// @param knee_velocity_rad_s 膝关节角速度，单位 rad/s。
/// @param velocity 成功时写入机体系相对线速度（m/s）；失败时保持不变。
/// @return 雅可比/角速度/结果均有限时返回 true；允许奇异（降秩）矩阵。
[[nodiscard]] bool compute_wheel_velocity(
    const LegJacobian& jacobian,
    double hip_velocity_rad_s,
    double knee_velocity_rad_s,
    WheelVelocity& velocity
) noexcept;

/// 计算 12-DOF 机器人四条腿的几何雅可比及四个轮心相对 base_link 的速度。
/// @param state 有效且未超时的 12-DOF 状态，前 8 个关节位置/速度对应四腿髋、膝。
/// @param config 含四腿真实几何的配置，要求共享拓扑校验通过且只支持 12-DOF。
/// @param result 成功时写入四条腿 J 与 v；任何失败都不修改。
/// @return 状态/配置/关节量合法且所有结果有限时返回 true；轮自转和机身速度不参与。
[[nodiscard]] bool differential_kinematics(
    const RobotState& state,
    const RobotConfig& config,
    DifferentialKinematicsResult& result
) noexcept;

/// 把 IKStatus 转成静态英文诊断名称。
/// @param status 状态码。
/// @return 固定生命周期的状态名称；未知值返回 "unknown"。
const char* ik_status_name(IKStatus status) noexcept;

/// 对单条腿求逆运动学：解析双分支初值 + 阻尼最小二乘，多解优先选靠近参考姿态者。
/// @param geometry 单腿真实三维安装几何。
/// @param hip_limits 髋俯仰机械限位（rad）。
/// @param knee_limits 膝关节机械限位（rad）。
/// @param target 目标轮心位置与自由轴掩码（置位轴不参与残差）。
/// @param reference_hip_angle_rad 当前/上一次髋角，单位 rad，用于连续性分支选择。
/// @param reference_knee_angle_rad 当前/上一次膝角，单位 rad，用于连续性分支选择。
/// @param config 最大迭代次数、位置容差、DLS 阻尼与最大步长。
/// @param result 成功时写入关节角、FK 回代位置、误差、迭代次数与状态；失败时保持不变。
/// @return ok 或明确失败状态；不输出越过关节限位的结果。
[[nodiscard]] IKStatus inverse_leg_kinematics(
    const LegGeometry& geometry,
    const JointLimits& hip_limits,
    const JointLimits& knee_limits,
    const LegIKTarget& target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const IKSolverConfig& config,
    LegIKResult& result
) noexcept;

/// 对 12-DOF 整机按四条腿目标求逆解；任一腿失败则不更新整机输出。
/// @param state 有效且未超时的 12-DOF 状态，同时提供当前关节角作为连续性参考。
/// @param config 复用真实逐腿几何、关节限位、拓扑与 observation_timeout_s。
/// @param targets FL、FR、RL、RR 的目标轮心位置与自由轴掩码。
/// @param solver IK 迭代配置。
/// @param result 四条腿全部成功时一次性写入所有结果；失败时保持不变。
/// @return ok 或失败腿/配置/状态对应的状态码；16-DOF、过期状态均拒绝。
[[nodiscard]] IKStatus inverse_kinematics(
    const RobotState& state,
    const RobotConfig& config,
    const std::array<LegIKTarget, kLegCount>& targets,
    const IKSolverConfig& solver,
    InverseKinematicsResult& result
) noexcept;

}  // namespace kairtos::wheelleg
