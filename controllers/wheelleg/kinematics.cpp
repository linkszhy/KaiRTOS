#include "controllers/wheelleg/kinematics.hpp"

#include "controllers/wheelleg/robot_topology.hpp"

#include <algorithm>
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

/// 计算两个三维向量的和 a + b。
/// @param a 左向量。
/// @param b 右向量。
/// @return 分量和 a+b。
Vec3 add_vectors(const Vec3& a, const Vec3& b) noexcept {
    return Vec3{a.x + b.x, a.y + b.y, a.z + b.z};
}

/// 计算两个三维向量的点积。
/// @param a 左向量。
/// @param b 右向量。
/// @return 标量点积。
double dot_product(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// 计算三维向量的欧氏长度。
/// @param vector 待求长度的向量。
/// @return 向量长度。
double vector_length(const Vec3& vector) noexcept {
    return std::sqrt(dot_product(vector, vector));
}

/// 用齐次位姿的旋转矩阵作用于向量：v' = R·v。
/// @param pose 给定位姿，只使用旋转部分。
/// @param vector 待旋转向量。
/// @return 旋转后的向量。
Vec3 rotate_vector(const Pose& pose, const Vec3& vector) noexcept {
    return Vec3{
        pose.r[0][0] * vector.x + pose.r[0][1] * vector.y + pose.r[0][2] * vector.z,
        pose.r[1][0] * vector.x + pose.r[1][1] * vector.y + pose.r[1][2] * vector.z,
        pose.r[2][0] * vector.x + pose.r[2][1] * vector.y + pose.r[2][2] * vector.z,
    };
}

/// 用位姿旋转矩阵的转置作用于向量：v' = R^T·v。
/// @param pose 给定位姿，只使用旋转部分。
/// @param vector 待旋转向量。
/// @return 旋转后的向量。
Vec3 rotate_vector_transpose(const Pose& pose, const Vec3& vector) noexcept {
    return Vec3{
        pose.r[0][0] * vector.x + pose.r[1][0] * vector.y + pose.r[2][0] * vector.z,
        pose.r[0][1] * vector.x + pose.r[1][1] * vector.y + pose.r[2][1] * vector.z,
        pose.r[0][2] * vector.x + pose.r[1][2] * vector.y + pose.r[2][2] * vector.z,
    };
}

/// 构造髋俯仰关节的固定安装位姿：base→abduction→hip 平移再乘 hip_rotation。
/// @param geometry 已验证合法的单腿几何。
/// @return 髋安装位姿；其原点是髋关节原点，旋转为 q1=0 时 hip link 的朝向。
Pose hip_mount_pose(const LegGeometry& geometry) noexcept {
    Pose pose = translation_pose(geometry.base_to_abduction);
    pose = compose(pose, translation_pose(geometry.abduction_to_hip));
    pose = compose(pose, quaternion_pose(geometry.hip_rotation));
    return pose;
}

/// 检查关节限位两个端点为有限值且上下界有序。
/// @param limits 待检查的限位。
/// @return 端点有限且 lower<=upper 时返回 true。
bool valid_joint_limits(const JointLimits& limits) noexcept {
    return finite(limits.lower_rad) && finite(limits.upper_rad) &&
        limits.lower_rad <= limits.upper_rad;
}

/// 检查 IK 求解器配置是否位于安全有限范围。
/// @param config 待检查配置。
/// @return 最大迭代 1..10000、容差/阻尼/步长有限为正且步长不超过 1 rad 时返回 true。
bool valid_ik_config(const IKSolverConfig& config) noexcept {
    return config.max_iterations >= 1U && config.max_iterations <= 10000U &&
        finite(config.position_tolerance_m) && config.position_tolerance_m > 0.0 &&
        finite(config.damping) && config.damping > 0.0 &&
        finite(config.max_step_rad) && config.max_step_rad > 0.0 &&
        config.max_step_rad <= 1.0 &&
        finite(config.max_solution_delta_rad) &&
        config.max_solution_delta_rad > 0.0 &&
        config.max_solution_delta_rad <= 6.283185307179586;
}

/// 逆运动学解析初值集合：最多包含两个膝分支的 (髋, 膝) 角度。
struct AnalyticIKSeeds {
    std::array<double, 2> hip_rad{};   ///< 髋角候选，单位 rad。
    std::array<double, 2> knee_rad{};  ///< 膝角候选，单位 rad。
    std::size_t count = 0U;            ///< 有效候选数量（0..2）。
};

/// 用余弦定理求理想双分支膝角，再按真实安装朝向求髋角初值。
/// @param geometry 单腿真实几何。
/// @param target 目标轮心位置，单位 m。
/// @return 最多两个解析初值；目标超出余弦定理范围时返回 count=0。
AnalyticIKSeeds analytic_ik_seeds(
    const LegGeometry& geometry,
    const WheelPosition& target
) noexcept {
    AnalyticIKSeeds seeds{};
    const Pose hip_pose = hip_mount_pose(geometry);
    const Vec3 hip_origin{hip_pose.t[0], hip_pose.t[1], hip_pose.t[2]};
    const Vec3 target_base{target.x, target.y, target.z};
    const Vec3 relative = rotate_vector_transpose(
        hip_pose, subtract(target_base, hip_origin));
    const Vec3 l1 = geometry.hip_to_knee;
    const Vec3 l2 = add_vectors(geometry.knee_to_wheel, geometry.wheel_to_center);
    const Pose knee_rotation = quaternion_pose(geometry.knee_rotation);
    const double l1_squared = dot_product(l1, l1);
    const double l2_squared = dot_product(l2, l2);
    const double denominator = 2.0 * std::sqrt(l1_squared * l2_squared);
    if (!finite(denominator) || denominator <= 1e-18) {
        return seeds;
    }
    const double cosine = (
        dot_product(relative, relative) - l1_squared - l2_squared
    ) / denominator;
    if (!finite(cosine) || cosine < -1.0 - 1e-12 || cosine > 1.0 + 1e-12) {
        return seeds;
    }
    const double alpha = std::acos(std::clamp(cosine, -1.0, 1.0));
    const double branch_knee[2] = {alpha, -alpha};
    for (std::size_t branch = 0; branch < 2U; ++branch) {
        const double q2 = branch_knee[branch];
        const Vec3 rotated_l2 = rotate_vector(
            knee_rotation, rotate_vector(rotate_y_pose(q2), l2));
        const Vec3 offset = add_vectors(l1, rotated_l2);
        double q1 = std::atan2(offset.z, offset.x) -
            std::atan2(relative.z, relative.x);
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTwoPi = 2.0 * kPi;
        while (q1 > kPi) {
            q1 -= kTwoPi;
        }
        while (q1 < -kPi) {
            q1 += kTwoPi;
        }
        if (!finite(q1) || !finite(q2)) {
            continue;
        }
        seeds.hip_rad[seeds.count] = q1;
        seeds.knee_rad[seeds.count] = q2;
        ++seeds.count;
    }
    return seeds;
}

/// 从单个初值执行阻尼最小二乘 IK，并返回 ok 或该分支失败原因。
/// @param geometry 单腿真实几何。
/// @param hip_limits 髋限位，单位 rad。
/// @param knee_limits 膝限位，单位 rad。
/// @param target 目标位置与自由轴掩码。
/// @param config 迭代配置。
/// @param seed_hip 初始髋角，单位 rad；会被限制到限位内。
/// @param seed_knee 初始膝角，单位 rad；会被限制到限位内。
/// @return ok 或 joint_limit/not_converged/numeric_error。
IKStatus solve_ik_from_seed(
    const LegGeometry& geometry,
    const JointLimits& hip_limits,
    const JointLimits& knee_limits,
    const LegIKTarget& target,
    const IKSolverConfig& config,
    double seed_hip,
    double seed_knee,
    LegIKResult& result
) noexcept {
    double hip = std::clamp(seed_hip, hip_limits.lower_rad, hip_limits.upper_rad);
    double knee = std::clamp(seed_knee, knee_limits.lower_rad, knee_limits.upper_rad);
    bool touched_limit = false;
    for (std::uint32_t iteration = 0; iteration <= config.max_iterations; ++iteration) {
        WheelPosition position{};
        if (!forward_leg_kinematics(geometry, hip, knee, position)) {
            return IKStatus::numeric_error;
        }
        const double error_x = (target.free_axes_mask & kIKFreeX) != 0U
            ? 0.0 : target.position_m.x - position.x;
        const double error_y = (target.free_axes_mask & kIKFreeY) != 0U
            ? 0.0 : target.position_m.y - position.y;
        const double error_z = (target.free_axes_mask & kIKFreeZ) != 0U
            ? 0.0 : target.position_m.z - position.z;
        const double error = std::sqrt(
            error_x * error_x + error_y * error_y + error_z * error_z);
        if (!finite(error)) {
            return IKStatus::numeric_error;
        }
        if (error <= config.position_tolerance_m) {
            LegIKResult solved{};
            solved.hip_angle_rad = hip;
            solved.knee_angle_rad = knee;
            solved.achieved_position_m = position;
            solved.position_error_m = error;
            solved.iterations = iteration;
            solved.status = IKStatus::ok;
            result = solved;
            return IKStatus::ok;
        }
        if (iteration == config.max_iterations) {
            break;
        }
        LegJacobian jacobian{};
        if (!compute_leg_jacobian(geometry, hip, knee, jacobian)) {
            return IKStatus::numeric_error;
        }
        const double mask_x = (target.free_axes_mask & kIKFreeX) != 0U ? 0.0 : 1.0;
        const double mask_y = (target.free_axes_mask & kIKFreeY) != 0U ? 0.0 : 1.0;
        const double mask_z = (target.free_axes_mask & kIKFreeZ) != 0U ? 0.0 : 1.0;
        const double j00 = jacobian.data[0][0] * mask_x;
        const double j10 = jacobian.data[1][0] * mask_y;
        const double j20 = jacobian.data[2][0] * mask_z;
        const double j01 = jacobian.data[0][1] * mask_x;
        const double j11 = jacobian.data[1][1] * mask_y;
        const double j21 = jacobian.data[2][1] * mask_z;
        const double damping_squared = config.damping * config.damping;
        // 只把受约束轴的行放入 J^T J：自由轴完全不参与残差与更新方向。
        const double a00 = j00 * j00 + j10 * j10 + j20 * j20 + damping_squared;
        const double a01 = j00 * j01 + j10 * j11 + j20 * j21;
        const double a11 = j01 * j01 + j11 * j11 + j21 * j21 + damping_squared;
        const double b0 = j00 * error_x + j10 * error_y + j20 * error_z;
        const double b1 = j01 * error_x + j11 * error_y + j21 * error_z;
        const double determinant = a00 * a11 - a01 * a01;
        if (!finite(determinant) || determinant <= 1e-24) {
            return IKStatus::numeric_error;
        }
        double delta_hip = (a11 * b0 - a01 * b1) / determinant;
        double delta_knee = (a00 * b1 - a01 * b0) / determinant;
        const double step = std::sqrt(
            delta_hip * delta_hip + delta_knee * delta_knee);
        if (!finite(step)) {
            return IKStatus::numeric_error;
        }
        if (step > config.max_step_rad) {
            const double scale = config.max_step_rad / step;
            delta_hip *= scale;
            delta_knee *= scale;
        }
        const double raw_hip = hip + delta_hip;
        const double raw_knee = knee + delta_knee;
        if (raw_hip < hip_limits.lower_rad || raw_hip > hip_limits.upper_rad ||
            raw_knee < knee_limits.lower_rad || raw_knee > knee_limits.upper_rad) {
            touched_limit = true;
        }
        const double next_hip = std::clamp(
            raw_hip, hip_limits.lower_rad, hip_limits.upper_rad);
        const double next_knee = std::clamp(
            raw_knee, knee_limits.lower_rad, knee_limits.upper_rad);
        if (next_hip == hip && next_knee == knee) {
            return touched_limit ? IKStatus::joint_limit : IKStatus::not_converged;
        }
        hip = next_hip;
        knee = next_knee;
    }
    return touched_limit ? IKStatus::joint_limit : IKStatus::not_converged;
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

/// @brief 把 IK 状态码映射为静态诊断字符串。
/// @param status 待转换的状态码。
/// @return 固定生命周期英文名称；未知值返回 "unknown"。
const char* ik_status_name(IKStatus status) noexcept {
    switch (status) {
        case IKStatus::ok: return "ok";
        case IKStatus::invalid_argument: return "invalid_argument";
        case IKStatus::invalid_config: return "invalid_config";
        case IKStatus::invalid_state: return "invalid_state";
        case IKStatus::stale_state: return "stale_state";
        case IKStatus::target_too_far: return "target_too_far";
        case IKStatus::unreachable: return "unreachable";
        case IKStatus::joint_limit: return "joint_limit";
        case IKStatus::not_converged: return "not_converged";
        case IKStatus::numeric_error: return "numeric_error";
        case IKStatus::discontinuous_solution: return "discontinuous_solution";
    }
    return "unknown";
}

/// @brief 用解析双分支初值 + 阻尼最小二乘求单腿 IK，失败时保持原输出不变。
/// @param geometry 单腿真实三维安装几何。
/// @param hip_limits 髋俯仰机械限位，单位 rad。
/// @param knee_limits 膝关节机械限位，单位 rad。
/// @param target 目标轮心位置与自由轴掩码；bit=1 的轴不参与残差。
/// @param reference_hip_angle_rad 当前/上一次髋角，单位 rad，用于分支连续性选择。
/// @param reference_knee_angle_rad 当前/上一次膝角，单位 rad，用于分支连续性选择。
/// @param config IK 最大迭代次数、容差、阻尼、最大步长与最终输出连续性限制。
/// @param result 成功时写入关节角、回代位置、误差、迭代次数与 ok 状态；失败保持原值。
/// @return ok 或明确失败状态；默认拒绝相对参考角超过 max_solution_delta_rad 的跳分支解。
IKStatus inverse_leg_kinematics(
    const LegGeometry& geometry,
    const JointLimits& hip_limits,
    const JointLimits& knee_limits,
    const LegIKTarget& target,
    double reference_hip_angle_rad,
    double reference_knee_angle_rad,
    const IKSolverConfig& config,
    LegIKResult& result
) noexcept {
    if (!valid_leg_geometry(geometry) || !valid_joint_limits(hip_limits) ||
        !valid_joint_limits(knee_limits) || !valid_ik_config(config)) {
        return IKStatus::invalid_config;
    }
    if (!finite(target.position_m.x) || !finite(target.position_m.y) ||
        !finite(target.position_m.z) ||
        !finite(reference_hip_angle_rad) || !finite(reference_knee_angle_rad)) {
        return IKStatus::invalid_argument;
    }
    if ((target.free_axes_mask & static_cast<std::uint8_t>(~kIKFreeAll)) != 0U ||
        target.free_axes_mask == kIKFreeAll) {
        return IKStatus::invalid_argument;
    }

    const Vec3 l1 = geometry.hip_to_knee;
    const Vec3 l2 = add_vectors(geometry.knee_to_wheel, geometry.wheel_to_center);
    const double l1_length = vector_length(l1);
    const double l2_length = vector_length(l2);
    if (!finite(l1_length) || !finite(l2_length)) {
        return IKStatus::numeric_error;
    }
    if (target.free_axes_mask == 0U) {
        const Pose hip_pose = hip_mount_pose(geometry);
        const Vec3 hip_origin{hip_pose.t[0], hip_pose.t[1], hip_pose.t[2]};
        const Vec3 target_base{
            target.position_m.x, target.position_m.y, target.position_m.z};
        const double distance = vector_length(subtract(target_base, hip_origin));
        if (distance > l1_length + l2_length + 1e-12) {
            return IKStatus::target_too_far;
        }
        if (distance < std::abs(l1_length - l2_length) - 1e-12) {
            return IKStatus::unreachable;
        }
    }

    // 自由轴只由参考姿态的 FK 值填入解析初值；调用者给自由轴填的占位数字
    // 不得改变解析种子、分支选择或求解成败。DLS 本身仍只使用受约束轴的残差行。
    WheelPosition analytic_target = target.position_m;
    if (target.free_axes_mask != 0U) {
        WheelPosition reference_position{};
        if (!forward_leg_kinematics(
                geometry, reference_hip_angle_rad, reference_knee_angle_rad,
                reference_position)) {
            return IKStatus::numeric_error;
        }
        if ((target.free_axes_mask & kIKFreeX) != 0U) {
            analytic_target.x = reference_position.x;
        }
        if ((target.free_axes_mask & kIKFreeY) != 0U) {
            analytic_target.y = reference_position.y;
        }
        if ((target.free_axes_mask & kIKFreeZ) != 0U) {
            analytic_target.z = reference_position.z;
        }
    }

    // 候选种子 0 为当前/上一次姿态，保证连续运动优先留在原分支；
    // 随后加入余弦定理给出的两个解析膝分支，即使参考姿态在另一分支也能找到目标。
    double seed_hip[3] = {reference_hip_angle_rad, 0.0, 0.0};
    double seed_knee[3] = {reference_knee_angle_rad, 0.0, 0.0};
    std::size_t seed_count = 1U;
    const AnalyticIKSeeds analytic = analytic_ik_seeds(geometry, analytic_target);
    for (std::size_t i = 0; i < analytic.count; ++i) {
        seed_hip[seed_count] = analytic.hip_rad[i];
        seed_knee[seed_count] = analytic.knee_rad[i];
        ++seed_count;
    }

    bool have_solution = false;
    double best_cost = 0.0;
    LegIKResult best{};
    bool saw_joint_limit = false;
    bool saw_numeric_error = false;
    bool saw_discontinuous = false;
    for (std::size_t candidate_index = 0; candidate_index < seed_count;
         ++candidate_index) {
        LegIKResult candidate{};
        const IKStatus status = solve_ik_from_seed(
            geometry, hip_limits, knee_limits, target, config,
            seed_hip[candidate_index], seed_knee[candidate_index], candidate);
        if (status == IKStatus::ok) {
            const double hip_delta = candidate.hip_angle_rad - reference_hip_angle_rad;
            const double knee_delta = candidate.knee_angle_rad - reference_knee_angle_rad;
            const double max_delta = std::max(std::abs(hip_delta), std::abs(knee_delta));
            if (!config.branch_switch_allowed &&
                max_delta > config.max_solution_delta_rad + 1e-12) {
                saw_discontinuous = true;
                continue;
            }
            const double cost = std::sqrt(
                hip_delta * hip_delta + knee_delta * knee_delta);
            if (!have_solution || cost < best_cost) {
                best = candidate;
                best_cost = cost;
                have_solution = true;
            }
        } else if (status == IKStatus::joint_limit) {
            saw_joint_limit = true;
        } else if (status == IKStatus::numeric_error) {
            saw_numeric_error = true;
        }
    }
    if (have_solution) {
        result = best;
        return IKStatus::ok;
    }
    if (saw_discontinuous) {
        return IKStatus::discontinuous_solution;
    }
    if (saw_numeric_error) {
        return IKStatus::numeric_error;
    }
    if (saw_joint_limit) {
        return IKStatus::joint_limit;
    }
    return IKStatus::not_converged;
}

/// @brief 对 12-DOF 整机四腿分别求 IK，任一腿失败时不更新调用者整机结果。
/// @param state 有效、未超时的 12-DOF 状态，同时作为四条腿的连续性参考角。
/// @param config 提供逐腿几何、关节限位、拓扑和 observation_timeout_s。
/// @param targets FL、FR、RL、RR 的目标轮心位置与自由轴掩码。
/// @param solver IK 最大迭代次数、容差、阻尼与最大步长。
/// @param result 四腿全部成功时一次性写入；失败时保持原输出不变。
/// @return ok 或首个失败腿的状态；配置/状态/超时在求解前单独检查。
IKStatus inverse_kinematics(
    const RobotState& state,
    const RobotConfig& config,
    const std::array<LegIKTarget, kLegCount>& targets,
    const IKSolverConfig& solver,
    InverseKinematicsResult& result
) noexcept {
    if (!valid_kinematics_config(config)) {
        return IKStatus::invalid_config;
    }
    if (!state.valid || state.joint_count != kJointCount12 ||
        !finite(state.sample_time_s) || !finite(state.age_s) || state.age_s < 0.0) {
        return IKStatus::invalid_state;
    }
    for (std::size_t i = 0; i < kJointCount12; ++i) {
        if (!finite(state.joint_positions_rad[i])) {
            return IKStatus::invalid_state;
        }
    }
    if (state.age_s > config.observation_timeout_s + 1e-12) {
        return IKStatus::stale_state;
    }
    if (!valid_ik_config(solver)) {
        return IKStatus::invalid_config;
    }

    InverseKinematicsResult computed{};
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const JointConfig& hip_config = config.joints[2 * leg];
        const JointConfig& knee_config = config.joints[2 * leg + 1];
        const JointLimits hip_limits{hip_config.lower_rad, hip_config.upper_rad};
        const JointLimits knee_limits{knee_config.lower_rad, knee_config.upper_rad};
        const IKStatus status = inverse_leg_kinematics(
            config.leg_geometry[leg], hip_limits, knee_limits, targets[leg],
            state.joint_positions_rad[2 * leg],
            state.joint_positions_rad[2 * leg + 1],
            solver, computed.legs[leg]);
        if (status != IKStatus::ok) {
            return status;
        }
    }
    result = computed;
    return IKStatus::ok;
}

}  // namespace kairtos::wheelleg
