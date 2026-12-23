#pragma once

// 12/16-DOF 的逻辑关节拓扑校验：同时核对 id、所属腿、角色、名称与数组顺序。
// 速度控制器与正运动学共用此函数，避免各模块只检查角色而接受错位关节。

#include <cstddef>
#include <cstring>

#include "controllers/wheelleg/robot_config.hpp"

namespace kairtos::wheelleg {

/// 比较两个关节名称字符串是否完全相同。
/// @param actual 配置中的实际名称，可为 nullptr。
/// @param expected 规范要求的名称。
/// @return actual 非空且与 expected 完全相同时返回 true。
inline bool same_joint_name(const char* actual, const char* expected) noexcept {
    return actual != nullptr && std::strcmp(actual, expected) == 0;
}

/// 校验 RobotConfig 的关节编号、所属腿、角色、名称与逻辑数组顺序是否一致。
/// @param config 待检查的完整机器人配置。
/// @return 12-DOF 固定髋外展或 16-DOF 全主动拓扑的所有关节逐项匹配时返回 true。
inline bool valid_robot_topology(const RobotConfig& config) noexcept {
    const std::size_t count = config.joint_count;
    if (count != kJointCount12 && count != kJointCount16) {
        return false;
    }
    const LegId legs[kLegCount] = {
        LegId::front_left, LegId::front_right,
        LegId::rear_left, LegId::rear_right,
    };
    if (count == kJointCount12) {
        if (config.hip_abduction_actuated) {
            return false;
        }
        for (std::size_t i = 0; i < count; ++i) {
            const JointConfig& joint = config.joints[i];
            const bool leg_joint = i < 2 * kLegCount;
            const LegId expected_leg = leg_joint ? legs[i / 2] : legs[i - 2 * kLegCount];
            const JointRole expected_role = leg_joint
                ? ((i % 2 == 0) ? JointRole::hip_pitch : JointRole::knee)
                : JointRole::wheel;
            if (joint.id != i || joint.leg != expected_leg ||
                joint.role != expected_role ||
                !same_joint_name(joint.name, kJointNames12[i])) {
                return false;
            }
        }
        return true;
    }

    if (!config.hip_abduction_actuated) {
        return false;
    }
    for (std::size_t i = 0; i < count; ++i) {
        const JointConfig& joint = config.joints[i];
        const bool leg_joint = i < 3 * kLegCount;
        const LegId expected_leg = leg_joint ? legs[i / 3] : legs[i - 3 * kLegCount];
        JointRole expected_role = JointRole::wheel;
        if (leg_joint) {
            const std::size_t offset = i % 3;
            expected_role = offset == 0
                ? JointRole::hip_abduction
                : (offset == 1 ? JointRole::hip_pitch : JointRole::knee);
        }
        if (joint.id != i || joint.leg != expected_leg ||
            joint.role != expected_role ||
            !same_joint_name(joint.name, kLegacyJointNames[i])) {
            return false;
        }
    }
    return true;
}

}  // namespace kairtos::wheelleg
