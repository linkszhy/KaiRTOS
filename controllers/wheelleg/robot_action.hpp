#pragma once

// 统一执行器指令：具体哪个字段生效由对应 JointConfig::control_mode 决定。
#include <array>
#include <cstdint>

#include "controllers/wheelleg/robot_config.hpp"

namespace kairtos::wheelleg {

/// 控制器输出的执行器级指令；未使用的字段保持 0，便于静态检查与 ABI 传递。
struct RobotAction {
    std::uint64_t command_sequence = 0;  ///< 产生该动作的 MotionCommand 序号。
    std::uint32_t joint_count = 0;       ///< 主动关节数，与对应 RobotConfig/RobotState 相同。
    std::array<double, kMaxJointCount> position_rad{};  ///< 位置模式关节的目标角，单位 rad。
    std::array<double, kMaxJointCount> velocity_rad_s{};  ///< 速度模式关节的目标角速度，单位 rad/s。
    std::array<double, kMaxJointCount> torque_nm{};  ///< 力矩前馈/力矩模式目标，单位 N·m；当前阶段为 0。
};

}  // namespace kairtos::wheelleg
