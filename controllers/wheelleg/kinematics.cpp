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

/// 单腿正运动学中间结果：所有原点与转轴都已表示在 base_link 坐标系。
struct LegKinematicChain {
    Vec3 hip_origin;     ///< 髋俯仰关节原点在 base_link 系的位置，单位 m。
    Vec3 knee_origin;    ///< 膝关节原点在 base_link 系的位置，单位 m。
    Vec3 wheel_center;   ///< 轮碰撞圆柱几何中心在 base_link 系的位置，单位 m。
    Vec3 hip_axis;       ///< 髋俯仰旋转轴在 base_link 系的方向（单位向量，无量纲）。
    Vec3 knee_axis;      ///< 膝关节旋转轴在 base_link 系的方向（单位向量，无量纲）。
};

/// 计算两个三维向量的差 a - b。
/// @param a 被减向量。
/// @param b 减向量。
/// @return 分量差 a-b。
Vec3 subtract(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x - b.x, a.y - b.y, a.z - b.z};
}

/// 计算两个三维向量的叉乘 a × b。
/// @param a 左向量。
/// @param b 右向量。
/// @return 叉乘结果向量。
Vec3 cross_product(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

/// 用真实三维安装位姿建立单腿运动学链，供正运动学与几何雅可比共用。
/// @param geometry 单腿固定偏移与安装旋转。
/// @param hip_angle_rad 髋俯仰角，单位 rad。
/// @param knee_angle_rad 膝关节角，单位 rad。
/// @param chain 成功时写入髋/膝原点、转轴和轮心；失败时保持不变。
/// @return 几何/角度合法且中间位姿全部有限时返回 true。
bool build_leg_kinematic_chain(
    const LegGeometry& geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    LegKinematicChain& chain
) noexcept {
    if (!valid_leg_geometry(geometry) ||
        !finite(hip_angle_rad) || !finite(knee_angle_rad)) {
        return false;
    }
    // 12-DOF 的髋外展 link 是固定连接；先得到髋 body 的出厂安装位姿，
    // 此时旋转矩阵的 +Y 列就是髋俯仰轴在 base_link 系的方向。
    Pose pose = translation_pose(geometry.base_to_abduction);
    pose = compose(pose, translation_pose(geometry.abduction_to_hip));
    pose = compose(pose, quaternion_pose(geometry.hip_rotation));
    LegKinematicChain computed{};
    computed.hip_origin = {pose.t[0], pose.t[1], pose.t[2]};
    computed.hip_axis = {pose.r[0][1], pose.r[1][1], pose.r[2][1]};

    // 髋主动旋转后，叠加到膝关节 link 的固定偏移与安装旋转；
    // 此时旋转矩阵的 +Y 列是膝俯仰轴在 base_link 系的方向。
    pose = compose(pose, rotate_y_pose(hip_angle_rad));
    pose = compose(pose, translation_pose(geometry.hip_to_knee));
    pose = compose(pose, quaternion_pose(geometry.knee_rotation));
    computed.knee_origin = {pose.t[0], pose.t[1], pose.t[2]};
    computed.knee_axis = {pose.r[0][1], pose.r[1][1], pose.r[2][1]};

    // 施加膝角并加入轮轴和轮碰撞圆柱中心偏移，得到轮心位置。
    pose = compose(pose, rotate_y_pose(knee_angle_rad));
    pose = compose(pose, translation_pose(geometry.knee_to_wheel));
    pose = compose(pose, translation_pose(geometry.wheel_to_center));
    computed.wheel_center = {pose.t[0], pose.t[1], pose.t[2]};
    if (!finite_vec3(computed.hip_origin) || !finite_vec3(computed.knee_origin) ||
        !finite_vec3(computed.wheel_center) || !finite_vec3(computed.hip_axis) ||
        !finite_vec3(computed.knee_axis)) {
        return false;
    }
    chain = computed;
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
    LegKinematicChain chain{};
    if (!build_leg_kinematic_chain(
            geometry, hip_angle_rad, knee_angle_rad, chain)) {
        return false;
    }
    position = WheelPosition{
        chain.wheel_center.x, chain.wheel_center.y, chain.wheel_center.z};
    return true;
}

/// @brief 用旋转关节几何公式计算单腿 3×2 雅可比，保留安装偏角产生的 y 分量。
/// @param geometry 单腿真实三维安装几何。
/// @param hip_angle_rad 髋俯仰角，单位 rad。
/// @param knee_angle_rad 膝关节角，单位 rad。
/// @param jacobian 成功时写入 x/y/z 行、髋/膝列的雅可比；失败时保持不变。
/// @return 输入与中间链合法且全部矩阵元素有限时返回 true。
bool compute_leg_jacobian(
    const LegGeometry& geometry,
    double hip_angle_rad,
    double knee_angle_rad,
    LegJacobian& jacobian
) noexcept {
    LegKinematicChain chain{};
    if (!build_leg_kinematic_chain(
            geometry, hip_angle_rad, knee_angle_rad, chain)) {
        return false;
    }
    // 对每个旋转关节：J_j = a_j × (p_c - p_j)。
    // 轴与关节/轮心全部使用 base_link 坐标，因此 y 向安装偏角自然保留。
    const Vec3 hip_angular = cross_product(
        chain.hip_axis, subtract(chain.wheel_center, chain.hip_origin));
    const Vec3 knee_angular = cross_product(
        chain.knee_axis, subtract(chain.wheel_center, chain.knee_origin));
    LegJacobian computed{};
    computed.data[0][0] = hip_angular.x;
    computed.data[1][0] = hip_angular.y;
    computed.data[2][0] = hip_angular.z;
    computed.data[0][1] = knee_angular.x;
    computed.data[1][1] = knee_angular.y;
    computed.data[2][1] = knee_angular.z;
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            if (!finite(computed.data[row][column])) {
                return false;
            }
        }
    }
    jacobian = computed;
    return true;
}

/// @brief 用 J·qdot 将髋/膝角速度映射为轮心相对 base_link 的线速度。
/// @param jacobian 单腿 3×2 几何雅可比，单位 m/rad。
/// @param hip_velocity_rad_s 髋俯仰角速度，单位 rad/s。
/// @param knee_velocity_rad_s 膝关节角速度，单位 rad/s。
/// @param velocity 成功时写入机体系轮心相对速度；失败时保持不变。
/// @return 全部输入/结果有限时返回 true；不要求雅可比满秩。
bool compute_wheel_velocity(
    const LegJacobian& jacobian,
    double hip_velocity_rad_s,
    double knee_velocity_rad_s,
    WheelVelocity& velocity
) noexcept {
    if (!finite(hip_velocity_rad_s) || !finite(knee_velocity_rad_s)) {
        return false;
    }
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            if (!finite(jacobian.data[row][column])) {
                return false;
            }
        }
    }
    WheelVelocity computed{};
    computed.x = jacobian.data[0][0] * hip_velocity_rad_s +
        jacobian.data[0][1] * knee_velocity_rad_s;
    computed.y = jacobian.data[1][0] * hip_velocity_rad_s +
        jacobian.data[1][1] * knee_velocity_rad_s;
    computed.z = jacobian.data[2][0] * hip_velocity_rad_s +
        jacobian.data[2][1] * knee_velocity_rad_s;
    if (!finite(computed.x) || !finite(computed.y) || !finite(computed.z)) {
        return false;
    }
    velocity = computed;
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

/// @brief 对有效 12-DOF 状态计算四腿几何雅可比与四轮心相对 base_link 速度。
/// @param state 未超时状态；前 8 个关节位置/速度按 FL、FR、RL、RR 的髋、膝排列。
/// @param config 12-DOF 配置，复用共享拓扑/时效检查与逐腿真实几何。
/// @param result 成功时写入完整结果；失败时保持不变。
/// @return 输入与所有结果有限时返回 true；过期、16-DOF 或非法角速度返回 false。
bool differential_kinematics(
    const RobotState& state,
    const RobotConfig& config,
    DifferentialKinematicsResult& result
) noexcept {
    if (!valid_kinematics_config(config) || !valid_kinematics_state(state, config)) {
        return false;
    }
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        if (!finite(state.joint_velocities_rad_s[i])) {
            return false;
        }
    }
    DifferentialKinematicsResult computed{};
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const double hip_angle_rad = state.joint_positions_rad[2 * leg];
        const double knee_angle_rad = state.joint_positions_rad[2 * leg + 1];
        const double hip_velocity_rad_s = state.joint_velocities_rad_s[2 * leg];
        const double knee_velocity_rad_s = state.joint_velocities_rad_s[2 * leg + 1];
        if (!compute_leg_jacobian(
                config.leg_geometry[leg], hip_angle_rad, knee_angle_rad,
                computed.jacobians[leg]) ||
            !compute_wheel_velocity(
                computed.jacobians[leg], hip_velocity_rad_s, knee_velocity_rad_s,
                computed.wheel_velocities[leg])) {
            return false;
        }
    }
    result = computed;
    return true;
}

}  // namespace kairtos::wheelleg
