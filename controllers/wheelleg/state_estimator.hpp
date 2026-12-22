#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "controllers/wheelleg/robot_observation.hpp"
#include "controllers/wheelleg/robot_state.hpp"

namespace kairtos::wheelleg {

/// 最小无状态估计器：校验原始观测并把世界系速度/四元数转为控制可用的 RobotState。
/// 当前不做滤波、积分或延迟补偿；这些算法以后在相同接口内替换。
class WheelLegStateEstimator {
public:
    /// 用当前控制时刻和原始观测生成估计状态。
    /// @param raw 原始观测；要求 joint_count 与配置一致、valid=true、全部字段有限。
    /// @param cfg 机器人本体配置，只使用 joint_count。
    /// @param now_s 当前控制时刻，单位 s；与 raw.sample_time_s 的差作为观测年龄。
    /// @param out 成功时写入完整估计状态；失败时保持不变。
    /// @return 原始观测有效且转换结果全部有限时返回 true，否则返回 false。
    bool estimate(
        const RobotObservation& raw,
        const RobotConfig& cfg,
        double now_s,
        RobotState& out
    ) const noexcept {
        RobotState state{};
        state.sequence = raw.sequence;
        state.joint_count = raw.joint_count;
        state.valid = false;

        if (!raw.valid || raw.joint_count == 0 ||
            raw.joint_count != cfg.joint_count ||
            raw.joint_count > kMaxJointCount ||
            !finite(now_s) || !finite(raw.sample_time_s)) {
            return false;
        }
        const double age_s = now_s - raw.sample_time_s;
        if (!finite(age_s) || age_s < -1e-9) {
            return false;
        }
        for (double value : raw.base_position_m) {
            if (!finite(value)) {
                return false;
            }
        }
        for (double value : raw.base_quaternion_wxyz) {
            if (!finite(value)) {
                return false;
            }
        }
        for (double value : raw.base_linear_velocity_world_mps) {
            if (!finite(value)) {
                return false;
            }
        }
        for (double value : raw.base_angular_velocity_rad_s) {
            if (!finite(value)) {
                return false;
            }
        }
        for (std::size_t i = 0; i < raw.joint_count; ++i) {
            if (!finite(raw.joint_positions_rad[i]) ||
                !finite(raw.joint_velocities_rad_s[i]) ||
                !finite(raw.joint_torques_nm[i])) {
                return false;
            }
        }

        const double qw_raw = raw.base_quaternion_wxyz[0];
        const double qx_raw = raw.base_quaternion_wxyz[1];
        const double qy_raw = raw.base_quaternion_wxyz[2];
        const double qz_raw = raw.base_quaternion_wxyz[3];
        const double norm = std::sqrt(
            qw_raw * qw_raw + qx_raw * qx_raw +
            qy_raw * qy_raw + qz_raw * qz_raw
        );
        if (!finite(norm) || norm < 1e-12) {
            return false;
        }
        const double qw = qw_raw / norm;
        const double qx = qx_raw / norm;
        const double qy = qy_raw / norm;
        const double qz = qz_raw / norm;

        // 与原始 MuJoCo 适配层使用同一旋转约定：四元数为 wxyz，R 的第三列
        // 表示机体系 z 轴在世界系的方向。姿态欧拉角只用于状态观察/监控。
        const double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
        const double r01 = 2.0 * (qx * qy - qz * qw);
        const double r02 = 2.0 * (qx * qz + qy * qw);
        const double r10 = 2.0 * (qx * qy + qz * qw);
        const double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
        const double r12 = 2.0 * (qy * qz - qx * qw);
        const double r20 = 2.0 * (qx * qz - qy * qw);
        const double r21 = 2.0 * (qy * qz + qx * qw);
        const double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
        const double roll = std::atan2(r21, r22);
        const double pitch = std::asin(std::clamp(-r20, -1.0, 1.0));
        const double yaw = std::atan2(r10, r00);
        if (!finite(roll) || !finite(pitch) || !finite(yaw)) {
            return false;
        }

        const double vx_world = raw.base_linear_velocity_world_mps[0];
        const double vy_world = raw.base_linear_velocity_world_mps[1];
        const double vz_world = raw.base_linear_velocity_world_mps[2];
        // R^T * v_world：把线速度从世界系投影到当前机身系。
        const double vx_body = r00 * vx_world + r10 * vy_world + r20 * vz_world;
        const double vy_body = r01 * vx_world + r11 * vy_world + r21 * vz_world;
        const double vz_body = r02 * vx_world + r12 * vy_world + r22 * vz_world;
        if (!finite(vx_body) || !finite(vy_body) || !finite(vz_body)) {
            return false;
        }

        state.sample_time_s = raw.sample_time_s;
        state.age_s = age_s;
        for (std::size_t i = 0; i < 3; ++i) {
            state.base_position_m[i] = raw.base_position_m[i];
            state.base_linear_velocity_body_mps[i] =
                i == 0 ? vx_body : (i == 1 ? vy_body : vz_body);
            state.base_angular_velocity_rad_s[i] = raw.base_angular_velocity_rad_s[i];
        }
        state.base_quaternion_wxyz[0] = qw;
        state.base_quaternion_wxyz[1] = qx;
        state.base_quaternion_wxyz[2] = qy;
        state.base_quaternion_wxyz[3] = qz;
        state.roll_rad = roll;
        state.pitch_rad = pitch;
        state.yaw_rad = yaw;
        for (std::size_t i = 0; i < raw.joint_count; ++i) {
            state.joint_positions_rad[i] = raw.joint_positions_rad[i];
            state.joint_velocities_rad_s[i] = raw.joint_velocities_rad_s[i];
            state.joint_torques_nm[i] = raw.joint_torques_nm[i];
        }
        state.wheel_contact_mask = raw.wheel_contact_mask;
        state.motor_saturated_mask = raw.motor_saturated_mask;
        state.valid = true;
        out = state;
        return true;
    }

    /// 无状态估计器没有内部滤波器，保留该入口供未来带滤波实现统一调用。
    void reset() noexcept {}

private:
    /// 判断单个浮点量是否为有限值。
    /// @param value 待检查数值。
    /// @return 非 NaN 且非正负无穷时返回 true。
    static bool finite(double value) noexcept {
        return std::isfinite(value) != 0;
    }
};

}  // namespace kairtos::wheelleg
