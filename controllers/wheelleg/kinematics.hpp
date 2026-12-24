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

}  // namespace kairtos::wheelleg
