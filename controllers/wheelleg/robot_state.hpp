#pragma once

// 控制器输入状态：由状态估计器从 RobotObservation 得到，已统一坐标系与有效性标记。
#include <array>
#include <cstdint>

#include "controllers/wheelleg/robot_config.hpp"

namespace kairtos::wheelleg {

/// 一个控制周期使用的估计状态；控制器只依赖此结构和 RobotConfig，不依赖 MuJoCo。
struct RobotState {
    std::uint64_t sequence = 0;       ///< 对应观测的采样序号。
    std::uint32_t joint_count = 0;    ///< 主动关节数，必须与 RobotConfig::joint_count 相同。
    bool valid = false;               ///< 状态估计是否有效；false 时控制器必须拒绝控制。
    double sample_time_s = 0.0;       ///< 原始观测采样时刻，单位 s。
    double age_s = 0.0;               ///< 当前控制时刻减去采样时刻，单位 s；用于超时判定。
    double base_position_m[3] = {0.0, 0.0, 0.0};  ///< 浮动基世界系位置 xyz，单位 m。
    double base_quaternion_wxyz[4] = {1.0, 0.0, 0.0, 0.0};  ///< 机身姿态四元数 wxyz。
    double base_linear_velocity_body_mps[3] = {0.0, 0.0, 0.0};  ///< 已投影到机体系的线速度 xyz，单位 m/s。
    double base_angular_velocity_rad_s[3] = {0.0, 0.0, 0.0};  ///< 机身角速度 xyz，单位 rad/s。
    double roll_rad = 0.0;            ///< 估计横滚角，单位 rad。
    double pitch_rad = 0.0;           ///< 估计俯仰角，单位 rad。
    double yaw_rad = 0.0;             ///< 估计偏航角，单位 rad。
    std::array<double, kMaxJointCount> joint_positions_rad{};  ///< 主动关节位置，单位 rad。
    std::array<double, kMaxJointCount> joint_velocities_rad_s{};  ///< 主动关节速度，单位 rad/s。
    std::array<double, kMaxJointCount> joint_torques_nm{};  ///< 主动关节实际力矩，单位 N·m。
    std::uint32_t wheel_contact_mask = 0;  ///< 轮接地位图：bit0..3 对应 FL、FR、RL、RR。
    std::uint32_t motor_saturated_mask = 0;  ///< 达到力矩上限的主动关节位图：bit i 对应关节 id i。
};

}  // namespace kairtos::wheelleg
