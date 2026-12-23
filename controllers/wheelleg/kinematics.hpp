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

}  // namespace kairtos::wheelleg
