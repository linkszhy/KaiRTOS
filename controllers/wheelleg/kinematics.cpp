#include "controllers/wheelleg/kinematics.hpp"

#include "controllers/wheelleg/robot_topology.hpp"

#include <cmath>

namespace kairtos::wheelleg {
namespace {

/// 刚体位姿：旋转矩阵 R 与平移向量 t；仅存在于栈上。
struct Pose {
    double r[3][3]{};  ///< 3×3 旋转矩阵。
    double t[3]{};     ///< 平移向量，单位 m。
};

/// 判断单个浮点量是否为有限值。
/// @param value 待检查数值。
/// @return 非 NaN 且非正负无穷时返回 true。
bool finite(double value) noexcept {
    return std::isfinite(value) != 0;
}

/// 检查三维向量三个分量是否都有限。
/// @param vector 待检查向量。
/// @return 所有分量有限时返回 true。
bool finite_vec3(const Vec3& vector) noexcept {
    return finite(vector.x) && finite(vector.y) && finite(vector.z);
}

/// 计算四元数欧氏范数。
/// @param quaternion wxyz 四元数。
/// @return 范数；输入非有限时同样可能返回 NaN。
double quaternion_norm(const Quaternion& quaternion) noexcept {
    return std::sqrt(
        quaternion.w * quaternion.w + quaternion.x * quaternion.x +
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    );
}

/// 生成单位位姿。
/// @return 旋转为单位矩阵、平移为零的 Pose。
Pose identity_pose() noexcept {
    Pose pose{};
    pose.r[0][0] = 1.0;
    pose.r[1][1] = 1.0;
    pose.r[2][2] = 1.0;
    return pose;
}

/// 生成纯平移位姿。
/// @param vector 平移量，单位 m。
/// @return 旋转为单位矩阵、平移为 vector 的 Pose。
Pose translation_pose(const Vec3& vector) noexcept {
    Pose pose = identity_pose();
    pose.t[0] = vector.x;
    pose.t[1] = vector.y;
    pose.t[2] = vector.z;
    return pose;
}

/// 把归一化 wxyz 四元数转成主动旋转矩阵。
/// @param quaternion 安装旋转四元数，必须有限且范数非零。
/// @return 对应的 3×3 旋转矩阵 Pose（平移为零）；内部先归一化。
Pose quaternion_pose(const Quaternion& quaternion) noexcept {
    const double norm = quaternion_norm(quaternion);
    const double w = quaternion.w / norm;
    const double x = quaternion.x / norm;
    const double y = quaternion.y / norm;
    const double z = quaternion.z / norm;
    Pose pose{};
    pose.r[0][0] = 1.0 - 2.0 * (y * y + z * z);
    pose.r[0][1] = 2.0 * (x * y - z * w);
    pose.r[0][2] = 2.0 * (x * z + y * w);
    pose.r[1][0] = 2.0 * (x * y + z * w);
    pose.r[1][1] = 1.0 - 2.0 * (x * x + z * z);
    pose.r[1][2] = 2.0 * (y * z - x * w);
    pose.r[2][0] = 2.0 * (x * z - y * w);
    pose.r[2][1] = 2.0 * (y * z + x * w);
    pose.r[2][2] = 1.0 - 2.0 * (x * x + y * y);
    return pose;
}

/// 生成绕 +Y 轴右手主动旋转的位姿。
/// @param angle_rad 旋转角，单位 rad。
/// @return 旋转矩阵为 Ry(angle)、平移为零的 Pose。
Pose rotate_y_pose(double angle_rad) noexcept {
    const double cosine = std::cos(angle_rad);
    const double sine = std::sin(angle_rad);
    Pose pose = identity_pose();
    pose.r[0][0] = cosine;
    pose.r[0][2] = sine;
    pose.r[2][0] = -sine;
    pose.r[2][2] = cosine;
    return pose;
}

/// 计算位姿复合 A * B：先执行 B 的局部变换，再叠加到 A 所在坐标系。
/// @param a 父坐标系中的位姿 A。
/// @param b 子坐标系中的局部位姿 B。
/// @return 复合后的位姿。
Pose compose(const Pose& a, const Pose& b) noexcept {
    Pose result{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            result.r[row][column] =
                a.r[row][0] * b.r[0][column] +
                a.r[row][1] * b.r[1][column] +
                a.r[row][2] * b.r[2][column];
        }
        result.t[row] =
            a.r[row][0] * b.t[0] +
            a.r[row][1] * b.t[1] +
            a.r[row][2] * b.t[2] +
            a.t[row];
    }
    return result;
}

/// 检查机器人配置是否属于 12-DOF 变体且共享拓扑校验通过。
/// @param config 待检查机器人配置。
/// @return 关节数 12、髋外展固定、id/所属腿/角色/名称/顺序全部正确且超时合法时返回 true。
bool valid_kinematics_config(const RobotConfig& config) noexcept {
    if (config.joint_count != kJointCount12 ||
        config.hip_abduction_actuated ||
        !valid_robot_topology(config) ||
        !finite(config.observation_timeout_s) ||
        config.observation_timeout_s <= 0.0) {
        return false;
    }
    return true;
}

/// 检查 12-DOF 状态是否有效、未超时并携带完整有限的关节位置。
/// @param state 待检查状态。
/// @param config 提供 observation_timeout_s 的配置。
/// @return valid=true、joint_count=12、年龄合法且所有关节位置有限时返回 true。
bool valid_kinematics_state(
    const RobotState& state,
    const RobotConfig& config
) noexcept {
    if (!state.valid || state.joint_count != kJointCount12) {
        return false;
    }
    if (!finite(state.sample_time_s) || !finite(state.age_s) ||
        state.age_s < 0.0 ||
        state.age_s > config.observation_timeout_s + 1e-12) {
        return false;
    }
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        if (!finite(state.joint_positions_rad[i])) {
            return false;
        }
    }
    return true;
}

}  // namespace

/// @brief 检查单腿固定几何、两处安装旋转以及四元数范数是否有效。
/// @param geometry 待验证的逐腿真实几何。
/// @return 所有平移/四元数分量有限且两个四元数范数大于 1e-12 时返回 true。
bool valid_leg_geometry(const LegGeometry& geometry) noexcept {
    if (!finite_vec3(geometry.base_to_abduction) ||
        !finite_vec3(geometry.abduction_to_hip) ||
        !finite_vec3(geometry.hip_to_knee) ||
        !finite_vec3(geometry.knee_to_wheel) ||
        !finite_vec3(geometry.wheel_to_center)) {
        return false;
    }
    const double hip_norm = quaternion_norm(geometry.hip_rotation);
    const double knee_norm = quaternion_norm(geometry.knee_rotation);
    return finite(hip_norm) && hip_norm > 1e-12 &&
        finite(knee_norm) && knee_norm > 1e-12;
}

/// @brief 用实际三维安装位姿计算一条腿的轮心相对 base_link 坐标。
/// @param geometry 该腿精确几何（包含非镜像偏移和安装旋转）。
/// @param hip_angle_rad 髋俯仰角，单位 rad，绕 +Y。
/// @param knee_angle_rad 膝关节角，单位 rad，绕 +Y。
/// @param position 成功时写入轮心坐标，失败时保持不变。
/// @return 输入、几何与数值结果均有限且合法时返回 true。
bool forward_leg_kinematics(
    const LegGeometry& geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    WheelPosition& position
) noexcept {
    if (!valid_leg_geometry(geometry) ||
        !finite(hip_angle_rad) || !finite(knee_angle_rad)) {
        return false;
    }

    // 12-DOF 的髋外展 link 是固定连接；随后依次是髋俯仰安装旋转、
    // 主动绕 +Y 的髋角、膝轴偏移、膝关节安装旋转、主动膝角、
    // 轮轴偏移和轮碰撞圆柱中心相对轮轴的偏移。
    Pose pose = translation_pose(geometry.base_to_abduction);
    pose = compose(pose, translation_pose(geometry.abduction_to_hip));
    pose = compose(pose, quaternion_pose(geometry.hip_rotation));
    pose = compose(pose, rotate_y_pose(hip_angle_rad));
    pose = compose(pose, translation_pose(geometry.hip_to_knee));
    pose = compose(pose, quaternion_pose(geometry.knee_rotation));
    pose = compose(pose, rotate_y_pose(knee_angle_rad));
    pose = compose(pose, translation_pose(geometry.knee_to_wheel));
    pose = compose(pose, translation_pose(geometry.wheel_to_center));
    if (!finite(pose.t[0]) || !finite(pose.t[1]) || !finite(pose.t[2])) {
        return false;
    }
    position = WheelPosition{pose.t[0], pose.t[1], pose.t[2]};
    return true;
}

/// @brief 对 12-DOF 状态计算 FL、FR、RL、RR 四轮心坐标。
/// @param state 有效状态，joint_positions_rad 前 8 项必须是四腿髋/膝角。
/// @param config 含四腿真实几何的机器人配置，只支持 12-DOF 固定髋外展拓扑。
/// @param result 成功时写入完整结果；任何失败都不修改。
/// @return 配置、状态与所有轮心数值全部合法时返回 true。
bool forward_kinematics(
    const RobotState& state,
    const RobotConfig& config,
    KinematicsResult& result
) noexcept {
    if (!valid_kinematics_config(config) || !valid_kinematics_state(state, config)) {
        return false;
    }
    KinematicsResult computed{};
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        if (!valid_leg_geometry(config.leg_geometry[leg])) {
            return false;
        }
        if (!forward_leg_kinematics(
                config.leg_geometry[leg],
                state.joint_positions_rad[2 * leg],
                state.joint_positions_rad[2 * leg + 1],
                computed.wheel_positions[leg])) {
            return false;
        }
    }
    result = computed;
    return true;
}

}  // namespace kairtos::wheelleg
