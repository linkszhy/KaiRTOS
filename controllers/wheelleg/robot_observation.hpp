#pragma once

// 原始观测：仿真传感器或实物传感器给出的数据，尚未做坐标/状态估计。
#include <array>
#include <cstdint>

#include "controllers/wheelleg/robot_config.hpp"

namespace kairtos::wheelleg {

/// 一个采样时刻的原始机器人观测，所有量均为 SI 单位。
struct RobotObservation {
    std::uint64_t sequence = 0;       ///< 采样递增序号，便于检测丢帧/重复。
    std::uint32_t joint_count = 0;    ///< 主动关节数与 RobotConfig::joint_count 对齐。
    bool valid = true;                ///< 传感器自检结果；false 表示这一帧不能使用。
    double sample_time_s = 0.0;       ///< 采样时刻，单位 s；用于计算观测年龄。
    double base_position_m[3] = {0.0, 0.0, 0.0};  ///< 浮动基位置 xyz（世界系），单位 m。
    double base_quaternion_wxyz[4] = {1.0, 0.0, 0.0, 0.0};  ///< 机身姿态四元数 wxyz。
    double base_linear_velocity_world_mps[3] = {0.0, 0.0, 0.0};  ///< 世界系线速度 xyz，单位 m/s。
    double base_angular_velocity_rad_s[3] = {0.0, 0.0, 0.0};  ///< IMU/自由关节角速度 xyz，单位 rad/s。
    std::array<double, kMaxJointCount> joint_positions_rad{};  ///< 主动关节位置，单位 rad，按逻辑关节编号排列。
    std::array<double, kMaxJointCount> joint_velocities_rad_s{};  ///< 主动关节速度，单位 rad/s。
    std::array<double, kMaxJointCount> joint_torques_nm{};  ///< 主动关节实际力矩，单位 N·m。
    std::uint32_t wheel_contact_mask = 0;  ///< 轮接地位图：bit0..3 对应 FL、FR、RL、RR。
    std::uint32_t motor_saturated_mask = 0;  ///< 达到力矩上限的主动关节位图：bit i 对应关节 id i。
};

}  // namespace kairtos::wheelleg
