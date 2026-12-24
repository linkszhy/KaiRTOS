#include "kairtos/wheelleg_kinematics.h"

#include "controllers/wheelleg/kinematics.hpp"
#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_topology.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <random>
#include <utility>

namespace {

using kairtos::wheelleg::DifferentialKinematicsResult;
using kairtos::wheelleg::IKStatus;
using kairtos::wheelleg::IKSolverConfig;
using kairtos::wheelleg::InverseKinematicsResult;
using kairtos::wheelleg::JointLimits;
using kairtos::wheelleg::KinematicsResult;
using kairtos::wheelleg::LegGeometry;
using kairtos::wheelleg::LegJacobian;
using kairtos::wheelleg::LegIKResult;
using kairtos::wheelleg::LegIKTarget;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::WheelPosition;
using kairtos::wheelleg::WheelVelocity;
using kairtos::wheelleg::kIKFreeY;

int failures = 0;
bool count_allocations = false;
std::size_t allocation_count = 0;

/// @brief 记录断言失败，便于一次看完所有回归项。
/// @param condition 期望为真的条件。
/// @param message 失败时输出的说明。
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/// @brief 比较两个浮点数是否在容差内相等。
/// @param actual 实际值。
/// @param expected 期望值。
/// @param tolerance 绝对误差容差，默认 1e-12。
/// @return 误差不超过容差返回 true。
bool close(double actual, double expected, double tolerance = 1e-12) {
    return std::abs(actual - expected) <= tolerance;
}

/// @brief 构造 12-DOF 默认站姿状态，前 8 个关节来自 RobotConfig，四个轮角为 0。
/// @param config 12-DOF 配置。
/// @return valid=true 的完整 RobotState。
RobotState make_default_state(const RobotConfig& config) {
    RobotState state{};
    state.valid = true;
    state.joint_count = static_cast<std::uint32_t>(config.joint_count);
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        state.joint_positions_rad[i] = config.default_joint_positions_rad[i];
    }
    return state;
}

/// @brief 构造用于比较新旧实现的哨兵结果，确认失败函数不改输出。
/// @return 所有轮心字段为非零标记值的结果。
KinematicsResult sentinel_result() {
    KinematicsResult result{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        result.wheel_positions[leg] = {123.0, 456.0, 789.0};
    }
    return result;
}

/// @brief 判断两个结果八个/十二个坐标字段是否完全相同。
/// @param left 实际结果。
/// @param right 预期哨兵结果。
/// @return xyz 均精确相等返回 true。
bool same_result(const KinematicsResult& left, const KinematicsResult& right) {
    for (std::size_t leg = 0; leg < 4; ++leg) {
        if (left.wheel_positions[leg].x != right.wheel_positions[leg].x ||
            left.wheel_positions[leg].y != right.wheel_positions[leg].y ||
            left.wheel_positions[leg].z != right.wheel_positions[leg].z) {
            return false;
        }
    }
    return true;
}

/// @brief 比较 C ABI 整机结果的四个轮心坐标是否与哨兵完全一致。
/// @param left C ABI 实际输出结果。
/// @param right C ABI 预期未修改结果。
/// @return 四个轮心的 xyz 都精确相等返回 true。
bool same_c_result(
    const WheelLegKinematicsResult& left,
    const WheelLegKinematicsResult& right
) {
    for (std::size_t leg = 0; leg < 4; ++leg) {
        if (left.wheel_positions[leg].x != right.wheel_positions[leg].x ||
            left.wheel_positions[leg].y != right.wheel_positions[leg].y ||
            left.wheel_positions[leg].z != right.wheel_positions[leg].z) {
            return false;
        }
    }
    return true;
}

/// @brief 构造含唯一标记值的微分运动学结果哨兵，用于验证失败不改输出。
/// @return 所有雅可比元素与轮心速度被填入非零有限标记值的结果。
DifferentialKinematicsResult sentinel_differential_result() {
    DifferentialKinematicsResult result{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 2; ++column) {
                result.jacobians[leg].data[row][column] =
                    100.0 + 10.0 * static_cast<double>(leg) +
                    static_cast<double>(row) + 0.1 * static_cast<double>(column);
            }
        }
        result.wheel_velocities[leg] = {
            1000.0 + static_cast<double>(leg),
            -2000.0 - static_cast<double>(leg),
            3000.0 + static_cast<double>(leg),
        };
    }
    return result;
}

/// @brief 比较两个微分运动学结果所有字段是否完全相等。
/// @param left 实际输出。
/// @param right 预期哨兵。
/// @return 所有雅可比元素与轮心速度 xyz 都精确相等返回 true。
bool same_differential_result(
    const DifferentialKinematicsResult& left,
    const DifferentialKinematicsResult& right
) {
    for (std::size_t leg = 0; leg < 4; ++leg) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 2; ++column) {
                if (left.jacobians[leg].data[row][column] !=
                    right.jacobians[leg].data[row][column]) {
                    return false;
                }
            }
        }
        if (left.wheel_velocities[leg].x != right.wheel_velocities[leg].x ||
            left.wheel_velocities[leg].y != right.wheel_velocities[leg].y ||
            left.wheel_velocities[leg].z != right.wheel_velocities[leg].z) {
            return false;
        }
    }
    return true;
}

/// @brief 构造理想平面二连杆几何（无安装偏置、L1=0.25 m、L2=0.20 m）。
/// @return 用于解析 IK 测试的 LegGeometry。
LegGeometry ideal_leg_geometry() {
    LegGeometry geometry{};
    geometry.hip_to_knee = {0.0, 0.0, -0.25};
    geometry.knee_to_wheel = {0.0, 0.0, -0.20};
    return geometry;
}

/// @brief 构造带明显标记值的单腿 IK 结果哨兵，验证失败不改输出。
/// @return hip/knee/位置/误差/迭代/状态均被标记的结果。
LegIKResult sentinel_leg_ik_result() {
    LegIKResult result{};
    result.hip_angle_rad = 11.0;
    result.knee_angle_rad = -22.0;
    result.achieved_position_m = {33.0, 44.0, 55.0};
    result.position_error_m = 0.66;
    result.iterations = 77U;
    result.status = IKStatus::not_converged;
    return result;
}

/// @brief 比较单腿 IK 结果全部字段是否与哨兵完全一致。
/// @param left 实际结果。
/// @param right 预期未修改结果。
/// @return 六个字段全部精确相等返回 true。
bool same_leg_ik_result(const LegIKResult& left, const LegIKResult& right) {
    return left.hip_angle_rad == right.hip_angle_rad &&
        left.knee_angle_rad == right.knee_angle_rad &&
        left.achieved_position_m.x == right.achieved_position_m.x &&
        left.achieved_position_m.y == right.achieved_position_m.y &&
        left.achieved_position_m.z == right.achieved_position_m.z &&
        left.position_error_m == right.position_error_m &&
        left.iterations == right.iterations &&
        left.status == right.status;
}

/// @brief 判断两个三维轮心位置误差是否不超过指定容差。
/// @param left 左位置，单位 m。
/// @param right 右位置，单位 m。
/// @param tolerance 欧氏距离容差，单位 m。
/// @return 距离不超过 tolerance 返回 true。
bool positions_close(
    const WheelPosition& left,
    const WheelPosition& right,
    double tolerance
) {
    const double dx = left.x - right.x;
    const double dy = left.y - right.y;
    const double dz = left.z - right.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz) <= tolerance;
}

/// @brief 验证四条腿的非对称几何都被保存在 RobotConfig 中。
void test_geometry_contract() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    check(config.leg_geometry == kairtos::wheelleg::kRobotLegGeometry,
          "RobotConfig must own the exact per-leg geometry");
    check(config.leg_geometry[0].wheel_to_center.y == 0.04074,
          "FL wheel center offset");
    check(config.leg_geometry[1].wheel_to_center.y == -0.040735,
          "FR wheel center offset is not a mirror-rounded copy");
    check(config.leg_geometry[2].hip_rotation.w == 1.0,
          "rear hip mount quaternion is identity");
    const RobotConfig reference16 = kairtos::wheelleg::make_wheelleg_16dof_config();
    check(reference16.leg_geometry == config.leg_geometry,
          "16-DOF reference keeps same physical geometry for future comparison");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(kairtos::wheelleg::valid_leg_geometry(config.leg_geometry[leg]),
              "default leg geometry must be valid");
    }
}

/// @brief 用理想对称平面二连杆验证解析公式与标准 +Y 旋转方向。
void test_planar_two_link_equation() {
    LegGeometry geometry{};
    geometry.hip_to_knee = {0.0, 0.0, -0.25};
    geometry.knee_to_wheel = {0.0, 0.0, -0.20};
    const double theta1 = 0.3;
    const double theta2 = -0.4;
    WheelPosition position{123.0, 456.0, 789.0};
    check(kairtos::wheelleg::forward_leg_kinematics(
              geometry, theta1, theta2, position),
          "ideal two-link geometry should solve");
    const double expected_x =
        -0.25 * std::sin(theta1) - 0.20 * std::sin(theta1 + theta2);
    const double expected_z =
        -0.25 * std::cos(theta1) - 0.20 * std::cos(theta1 + theta2);
    check(close(position.x, expected_x), "planar x = -L1 sin(q1) - L2 sin(q1+q2)");
    check(close(position.y, 0.0), "planar y stays zero");
    check(close(position.z, expected_z), "planar z = -L1 cos(q1) - L2 cos(q1+q2)");
}

/// @brief 对比理想二连杆雅可比解析公式，并确认默认站姿四腿输出有限。
void test_jacobian_analytic_and_default() {
    LegGeometry geometry{};
    geometry.hip_to_knee = {0.0, 0.0, -0.25};
    geometry.knee_to_wheel = {0.0, 0.0, -0.20};
    const double q1 = 0.3;
    const double q2 = -0.4;
    LegJacobian jacobian{};
    check(kairtos::wheelleg::compute_leg_jacobian(
              geometry, q1, q2, jacobian),
          "ideal two-link Jacobian must solve");
    const double c1 = std::cos(q1);
    const double c12 = std::cos(q1 + q2);
    const double s1 = std::sin(q1);
    const double s12 = std::sin(q1 + q2);
    check(close(jacobian.data[0][0], -0.25 * c1 - 0.20 * c12),
          "ideal dx/dtheta_hip");
    check(close(jacobian.data[0][1], -0.20 * c12),
          "ideal dx/dtheta_knee");
    check(close(jacobian.data[1][0], 0.0) && close(jacobian.data[1][1], 0.0),
          "ideal Jacobian y row is zero");
    check(close(jacobian.data[2][0], 0.25 * s1 + 0.20 * s12),
          "ideal dz/dtheta_hip");
    check(close(jacobian.data[2][1], 0.20 * s12),
          "ideal dz/dtheta_knee");

    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_default_state(config);
    DifferentialKinematicsResult result{};
    check(kairtos::wheelleg::differential_kinematics(state, config, result),
          "default stance differential kinematics must solve");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 2; ++column) {
                check(std::isfinite(result.jacobians[leg].data[row][column]),
                      "default stance Jacobian must be finite");
            }
        }
        check(result.wheel_velocities[leg].x == 0.0 &&
              result.wheel_velocities[leg].y == 0.0 &&
              result.wheel_velocities[leg].z == 0.0,
              "default stance with static joints has zero relative wheel velocity");
    }
}

/// @brief 对 1000 组随机四腿关节角用 epsilon=1e-6 中心差分核对解析雅可比。
void test_central_difference() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    std::mt19937_64 generator(20261224ULL);
    std::uniform_real_distribution<double> hip_distribution(-2.58, 2.58);
    std::uniform_real_distribution<double> knee_distribution(-2.65, 2.65);
    const double epsilon = 1e-6;
    double max_error = 0.0;
    for (std::size_t case_index = 0; case_index < 1000; ++case_index) {
        for (std::size_t leg = 0; leg < 4; ++leg) {
            const double hip = hip_distribution(generator);
            const double knee = knee_distribution(generator);
            const LegGeometry& geometry = config.leg_geometry[leg];
            LegJacobian jacobian{};
            check(kairtos::wheelleg::compute_leg_jacobian(
                      geometry, hip, knee, jacobian),
                  "random-angle Jacobian must solve");
            for (std::size_t column = 0; column < 2; ++column) {
                const double delta_hip = column == 0 ? epsilon : 0.0;
                const double delta_knee = column == 1 ? epsilon : 0.0;
                WheelPosition plus{};
                WheelPosition minus{};
                check(kairtos::wheelleg::forward_leg_kinematics(
                          geometry, hip + delta_hip, knee + delta_knee, plus) &&
                      kairtos::wheelleg::forward_leg_kinematics(
                          geometry, hip - delta_hip, knee - delta_knee, minus),
                      "central-difference FK must solve");
                const double numeric_x = (plus.x - minus.x) / (2.0 * epsilon);
                const double numeric_y = (plus.y - minus.y) / (2.0 * epsilon);
                const double numeric_z = (plus.z - minus.z) / (2.0 * epsilon);
                const double error_x =
                    std::abs(jacobian.data[0][column] - numeric_x);
                const double error_y =
                    std::abs(jacobian.data[1][column] - numeric_y);
                const double error_z =
                    std::abs(jacobian.data[2][column] - numeric_z);
                if (error_x > max_error) {
                    max_error = error_x;
                }
                if (error_y > max_error) {
                    max_error = error_y;
                }
                if (error_z > max_error) {
                    max_error = error_z;
                }
            }
        }
    }
    check(max_error < 1e-7,
          "central finite-difference max element error must be < 1e-7 m/rad");
    std::printf(
        "PASS Jacobian central difference / 1000 random angle sets / 4000 legs / "
        "max=%.3e m/rad (<1e-7)\n", max_error
    );
}

/// @brief 验证关节静止、仅轮自转、逐个八关节隔离运动以及 v=J*qdot 的关系。
void test_velocity_relations() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_default_state(config);
    DifferentialKinematicsResult result{};
    check(kairtos::wheelleg::differential_kinematics(state, config, result),
          "static-joint differential kinematics must solve");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(result.wheel_velocities[leg].x == 0.0 &&
              result.wheel_velocities[leg].y == 0.0 &&
              result.wheel_velocities[leg].z == 0.0,
              "static joints produce zero wheel-center relative velocity");
    }

    // 仅四个驱动轮自转：轮心位于轮轴上，绕轴自转不产生相对 base_link 的平移。
    state = make_default_state(config);
    for (std::size_t wheel = 0; wheel < 4; ++wheel) {
        state.joint_positions_rad[8 + wheel] = 0.3 + 0.2 * static_cast<double>(wheel);
        state.joint_velocities_rad_s[8 + wheel] = 2.0 + static_cast<double>(wheel);
    }
    check(kairtos::wheelleg::differential_kinematics(state, config, result),
          "wheel-only spin differential kinematics must solve");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(result.wheel_velocities[leg].x == 0.0 &&
              result.wheel_velocities[leg].y == 0.0 &&
              result.wheel_velocities[leg].z == 0.0,
              "wheel-only self rotation produces zero wheel-center relative velocity");
    }

    // 逐个只驱动八个髋/膝关节之一：运动腿 v 等于 J 对应列乘角速度，
    // 其余三条腿的轮心相对速度必须严格为零。避免只测 FL 髋造成覆盖缺口。
    for (std::size_t joint = 0; joint < 8; ++joint) {
        state = make_default_state(config);
        const double angular_velocity = 0.37 + 0.11 * static_cast<double>(joint);
        state.joint_velocities_rad_s[joint] = angular_velocity;
        check(kairtos::wheelleg::differential_kinematics(state, config, result),
              "single-joint differential kinematics must solve");
        const std::size_t leg = joint / 2;
        const std::size_t column = joint % 2;
        const WheelVelocity& actual = result.wheel_velocities[leg];
        const LegJacobian& jacobian = result.jacobians[leg];
        check(close(actual.x, angular_velocity * jacobian.data[0][column]),
              "single-joint vx equals matching Jacobian column times velocity");
        check(close(actual.y, angular_velocity * jacobian.data[1][column]),
              "single-joint vy equals matching Jacobian column times velocity");
        check(close(actual.z, angular_velocity * jacobian.data[2][column]),
              "single-joint vz equals matching Jacobian column times velocity");
        for (std::size_t other = 0; other < 4; ++other) {
            if (other == leg) {
                continue;
            }
            check(result.wheel_velocities[other].x == 0.0 &&
                  result.wheel_velocities[other].y == 0.0 &&
                  result.wheel_velocities[other].z == 0.0,
                  "non-moving legs have zero wheel-center velocity");
        }
        WheelVelocity velocity{};
        check(kairtos::wheelleg::compute_wheel_velocity(
                  jacobian, column == 0 ? angular_velocity : 0.0,
                  column == 1 ? angular_velocity : 0.0, velocity),
              "compute_wheel_velocity single-joint must solve");
        check(close(velocity.x, actual.x) && close(velocity.y, actual.y) &&
              close(velocity.z, actual.z),
              "compute_wheel_velocity agrees with differential_kinematics");
    }
}

/// @brief 验证奇异姿态、非法几何/角速度、过期状态和 16-DOF 拒绝及输出保护。
void test_jacobian_rejections() {
    LegGeometry ideal{};
    ideal.hip_to_knee = {0.0, 0.0, -0.25};
    ideal.knee_to_wheel = {0.0, 0.0, -0.20};
    LegJacobian singular{};
    check(kairtos::wheelleg::compute_leg_jacobian(ideal, 0.4, 0.0, singular),
          "singular ideal posture still returns a Jacobian");
    bool finite = true;
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            finite = finite && std::isfinite(singular.data[row][column]);
        }
    }
    const double cross_x = singular.data[1][0] * singular.data[2][1] -
        singular.data[2][0] * singular.data[1][1];
    const double cross_y = singular.data[2][0] * singular.data[0][1] -
        singular.data[0][0] * singular.data[2][1];
    const double cross_z = singular.data[0][0] * singular.data[1][1] -
        singular.data[1][0] * singular.data[0][1];
    check(finite, "singular Jacobian must contain no NaN/Inf");
    check(std::sqrt(cross_x * cross_x + cross_y * cross_y + cross_z * cross_z) < 1e-12,
          "fully extended ideal leg Jacobian is rank-deficient");
    WheelVelocity singular_velocity{};
    check(kairtos::wheelleg::compute_wheel_velocity(
              singular, 0.4, -0.7, singular_velocity),
          "rank-deficient Jacobian is allowed for velocity mapping");

    LegGeometry bad_geometry = ideal;
    bad_geometry.knee_rotation = {0.0, 0.0, 0.0, 0.0};
    LegJacobian guarded_jacobian{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            guarded_jacobian.data[row][column] = 123.0 + row + 0.1 * column;
        }
    }
    const LegJacobian jacobian_sentinel = guarded_jacobian;
    check(!kairtos::wheelleg::compute_leg_jacobian(
              bad_geometry, 0.2, -0.4, guarded_jacobian),
          "invalid geometry must reject Jacobian");
    check(std::memcmp(&guarded_jacobian, &jacobian_sentinel,
                      sizeof(LegJacobian)) == 0,
          "failed Jacobian leaves output unchanged");
    check(!kairtos::wheelleg::compute_leg_jacobian(
              ideal, std::numeric_limits<double>::quiet_NaN(), 0.0,
              guarded_jacobian),
          "NaN Jacobian angle rejected");

    WheelVelocity velocity{11.0, 22.0, 33.0};
    const WheelVelocity velocity_sentinel = velocity;
    check(!kairtos::wheelleg::compute_wheel_velocity(
              singular, std::numeric_limits<double>::quiet_NaN(), 0.0, velocity),
          "NaN hip velocity rejected");
    check(velocity.x == velocity_sentinel.x && velocity.y == velocity_sentinel.y &&
          velocity.z == velocity_sentinel.z,
          "invalid velocity leaves output unchanged");
    LegJacobian bad_jacobian = singular;
    bad_jacobian.data[1][1] = std::numeric_limits<double>::infinity();
    check(!kairtos::wheelleg::compute_wheel_velocity(
              bad_jacobian, 0.1, 0.2, velocity),
          "Inf Jacobian element rejected for velocity mapping");

    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    DifferentialKinematicsResult guarded = sentinel_differential_result();
    const DifferentialKinematicsResult sentinel = guarded;
    RobotState state = make_default_state(config);
    state.joint_velocities_rad_s[3] = std::numeric_limits<double>::quiet_NaN();
    check(!kairtos::wheelleg::differential_kinematics(state, config, guarded),
          "NaN leg angular velocity rejected");
    check(same_differential_result(guarded, sentinel),
          "NaN velocity failure keeps differential result unchanged");
    state = make_default_state(config);
    state.age_s = 0.100001;
    check(!kairtos::wheelleg::differential_kinematics(state, config, guarded),
          "expired differential state rejected");
    check(same_differential_result(guarded, sentinel),
          "expired-state failure keeps differential result unchanged");
    state = make_default_state(config);
    state.joint_velocities_rad_s[10] = std::numeric_limits<double>::infinity();
    check(!kairtos::wheelleg::differential_kinematics(state, config, guarded),
          "non-finite wheel-joint state velocity rejected");

    const RobotConfig config16 = kairtos::wheelleg::make_wheelleg_16dof_config();
    RobotState state16{};
    state16.valid = true;
    state16.joint_count = 16;
    check(!kairtos::wheelleg::differential_kinematics(state16, config16, guarded),
          "16-DOF differential kinematics rejected");
    check(same_differential_result(guarded, sentinel),
          "16-DOF failure keeps differential result unchanged");
}

/// @brief 验证默认站姿四轮坐标与题目给出的 MuJoCo 参考值一致。
void test_default_stance_reference() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_default_state(config);
    KinematicsResult result{};
    check(kairtos::wheelleg::forward_kinematics(state, config, result),
          "default stance must solve");
    const double expected[4][3] = {
        {0.370451, 0.196290, -0.327529},
        {0.369076, -0.205256, -0.325167},
        {-0.111243, 0.191503, -0.328097},
        {-0.111894, -0.191123, -0.327813},
    };
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(close(result.wheel_positions[leg].x, expected[leg][0], 1e-6),
              "default stance x (m)");
        check(close(result.wheel_positions[leg].y, expected[leg][1], 1e-6),
              "default stance y (m)");
        check(close(result.wheel_positions[leg].z, expected[leg][2], 1e-6),
              "default stance z (m)");
    }
}

/// @brief 验证 NaN、过期状态、错位关节拓扑、非法几何和 16-DOF 全部被拒绝且不写输出。
void test_invalid_inputs() {
    RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_default_state(config);
    KinematicsResult guarded = sentinel_result();
    const KinematicsResult sentinel = guarded;

    KinematicsResult valid_result{};
    check(kairtos::wheelleg::forward_kinematics(state, config, valid_result),
          "valid 12-DOF state should not be rejected");
    state.valid = false;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "invalid state must be rejected");
    check(same_result(guarded, sentinel), "invalid state keeps result unchanged");

    state = make_default_state(config);
    state.joint_count = 11;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "joint_count mismatch rejected");
    state = make_default_state(config);
    state.joint_positions_rad[7] = std::numeric_limits<double>::quiet_NaN();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "NaN hip/knee angle rejected");
    state = make_default_state(config);
    state.joint_positions_rad[10] = std::numeric_limits<double>::infinity();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "Inf in state positions rejected");
    check(same_result(guarded, sentinel), "failed state keeps result unchanged");

    // 每个异常用例都从干净默认状态开始，避免前一例残留的 Inf 掩盖后续拓扑检查失效。
    RobotConfig bad_config = config;
    state = make_default_state(config);
    bad_config.hip_abduction_actuated = true;
    check(!kairtos::wheelleg::forward_kinematics(state, bad_config, guarded),
          "hip abduction active topology rejected");

    RobotConfig state16_config = kairtos::wheelleg::make_wheelleg_16dof_config();
    RobotState state16{};
    state16.valid = true;
    state16.joint_count = 16;
    for (std::size_t i = 0; i < 16; ++i) {
        state16.joint_positions_rad[i] = state16_config.default_joint_positions_rad[i];
    }
    check(kairtos::wheelleg::valid_robot_topology(state16_config),
          "real 16-DOF reference topology itself is internally valid");
    check(!kairtos::wheelleg::forward_kinematics(state16, state16_config, guarded),
          "16-DOF topology must be rejected by kinematics");
    check(same_result(guarded, sentinel), "rejected topology keeps result unchanged");

    // 交换整组 FL/FR 关节后角色仍为“髋/膝”，必须靠 id、leg、name 和顺序共同拒绝。
    RobotConfig swapped = config;
    std::swap(swapped.joints[0], swapped.joints[2]);
    std::swap(swapped.joints[1], swapped.joints[3]);
    check(!kairtos::wheelleg::valid_robot_topology(swapped),
          "swapping FL and FR joint configs must fail topology validation");
    check(!kairtos::wheelleg::forward_kinematics(
              make_default_state(config), swapped, guarded),
          "swapped FL/FR topology must be rejected by forward kinematics");
    check(same_result(guarded, sentinel), "swapped topology keeps result unchanged");

    RobotConfig bad_id = config;
    bad_id.joints[0].id = 2;
    check(!kairtos::wheelleg::valid_robot_topology(bad_id), "joint id mismatch rejected");
    RobotConfig bad_leg = config;
    bad_leg.joints[0].leg = kairtos::wheelleg::LegId::front_right;
    check(!kairtos::wheelleg::valid_robot_topology(bad_leg), "joint leg mismatch rejected");
    RobotConfig bad_role = config;
    bad_role.joints[0].role = kairtos::wheelleg::JointRole::knee;
    check(!kairtos::wheelleg::valid_robot_topology(bad_role), "joint role mismatch rejected");
    RobotConfig bad_name = config;
    bad_name.joints[3].name = "fl_knee_joint";
    check(!kairtos::wheelleg::valid_robot_topology(bad_name), "joint name mismatch rejected");

    // 整机入口按配置 observation_timeout_s 检查 age_s；单腿离线函数不受时效限制。
    state = make_default_state(config);
    state.age_s = 0.1;
    KinematicsResult at_limit{};
    check(kairtos::wheelleg::forward_kinematics(state, config, at_limit),
          "age equal to 100 ms timeout must still be accepted");
    state.age_s = 0.100001;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "age beyond 100 ms timeout must be rejected");
    state.age_s = 1.0;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "one-second-old state must be rejected");
    check(same_result(guarded, sentinel), "stale state keeps result unchanged");
    state = make_default_state(config);
    state.age_s = std::numeric_limits<double>::quiet_NaN();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "NaN age rejected");
    state = make_default_state(config);
    state.age_s = -0.001;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "negative age rejected");
    state = make_default_state(config);
    state.sample_time_s = std::numeric_limits<double>::infinity();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "non-finite sample time rejected");
    RobotConfig bad_timeout = config;
    bad_timeout.observation_timeout_s = 0.0;
    check(!kairtos::wheelleg::forward_kinematics(
              make_default_state(bad_timeout), bad_timeout, guarded),
          "non-positive observation timeout rejected");

    // 单腿入口不接收 RobotState，仍可用于离线历史角度计算。
    WheelPosition offline_position{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              config.leg_geometry[0], 0.55, -1.125, offline_position),
          "single-leg function remains usable offline without RobotState age");

    LegGeometry bad_geometry = config.leg_geometry[0];
    bad_geometry.hip_rotation = {0.0, 0.0, 0.0, 0.0};
    check(!kairtos::wheelleg::valid_leg_geometry(bad_geometry),
          "zero quaternion geometry rejected");
    WheelPosition position{123.0, 456.0, 789.0};
    check(!kairtos::wheelleg::forward_leg_kinematics(
              bad_geometry, 0.2, -0.4, position),
          "invalid geometry rejected");
    check(position.x == 123.0 && position.y == 456.0 && position.z == 789.0,
          "invalid geometry keeps single-leg output unchanged");
    check(!kairtos::wheelleg::forward_leg_kinematics(
              config.leg_geometry[0],
              std::numeric_limits<double>::quiet_NaN(), 0.0, position),
          "NaN angle rejected");
}

/// @brief 验证 C ABI 的默认几何、单腿/整机调用、空指针与错误保护。
void test_c_abi() {
    check(wheelleg_kinematics_abi_version() == 2U, "kinematics C ABI version");
    WheelLegKinematicsConfig c_config{};
    check(wheelleg_kinematics_default_config(&c_config) == 0, "C ABI default config");
    check(wheelleg_kinematics_default_config(nullptr) != 0, "C ABI null config");
    check(c_config.joint_count == 12 && c_config.hip_abduction_actuated == 0,
          "C ABI default topology");
    check(close(c_config.observation_timeout_s, 0.10),
          "C ABI default observation timeout");
    check(close(c_config.legs[0].wheel_to_center.y, 0.04074), "C ABI FL geometry");

    WheelLegKinematicsState c_state{};
    c_state.joint_count = 12;
    c_state.valid = 1;
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    for (std::size_t i = 0; i < 12; ++i) {
        c_state.joint_positions_rad[i] = robot.default_joint_positions_rad[i];
    }
    WheelLegKinematicsResult c_result{};
    check(wheelleg_kinematics_forward(&c_config, &c_state, &c_result) == 0,
          "C ABI forward kinematics");
    KinematicsResult cpp_result{};
    const RobotState state = make_default_state(robot);
    check(kairtos::wheelleg::forward_kinematics(state, robot, cpp_result),
          "C++ default stance result");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(close(c_result.wheel_positions[leg].x, cpp_result.wheel_positions[leg].x),
              "C ABI x equals C++");
        check(close(c_result.wheel_positions[leg].y, cpp_result.wheel_positions[leg].y),
              "C ABI y equals C++");
        check(close(c_result.wheel_positions[leg].z, cpp_result.wheel_positions[leg].z),
              "C ABI z equals C++");
    }
    WheelLegKinematicsWheelPosition single{};
    check(wheelleg_kinematics_forward_leg(
              &c_config.legs[0], 0.550, -1.125, &single) == 0,
          "C ABI single-leg forward kinematics");
    check(close(single.x, cpp_result.wheel_positions[0].x), "C ABI FL equals integral FK");
    check(wheelleg_kinematics_forward(nullptr, &c_state, &c_result) != 0,
          "C ABI null config rejected");
    check(wheelleg_kinematics_forward_leg(nullptr, 0.0, 0.0, &single) != 0,
          "C ABI null leg rejected");

    WheelLegKinematicsResult guarded{};
    guarded.wheel_positions[0] = {11.0, 22.0, 33.0};
    const WheelLegKinematicsResult sentinel = guarded;
    WheelLegKinematicsState bad_state = c_state;
    bad_state.valid = 0;
    check(wheelleg_kinematics_forward(&c_config, &bad_state, &guarded) != 0,
          "C ABI invalid state rejected");
    check(guarded.wheel_positions[0].x == sentinel.wheel_positions[0].x,
          "C ABI failure keeps result unchanged");
    WheelLegKinematicsState age_state = c_state;
    age_state.age_s = 0.10;
    WheelLegKinematicsResult age_result{};
    check(wheelleg_kinematics_forward(&c_config, &age_state, &age_result) == 0,
          "C ABI accepts age equal to timeout");
    const WheelLegKinematicsResult age_sentinel = guarded;
    age_state.age_s = 0.100001;
    check(wheelleg_kinematics_forward(&c_config, &age_state, &guarded) != 0,
          "C ABI rejects age beyond timeout");
    age_state.age_s = 1.0;
    check(wheelleg_kinematics_forward(&c_config, &age_state, &guarded) != 0,
          "C ABI rejects one-second-old state");
    age_state.age_s = std::numeric_limits<double>::quiet_NaN();
    check(wheelleg_kinematics_forward(&c_config, &age_state, &guarded) != 0,
          "C ABI rejects NaN age");
    check(same_c_result(guarded, age_sentinel), "C ABI stale failure keeps result unchanged");

    WheelLegKinematicsLegJacobian c_jacobian{};
    check(wheelleg_kinematics_leg_jacobian(
              &c_config.legs[0], 0.550, -1.125, &c_jacobian) == 0,
          "C ABI single-leg Jacobian");
    LegJacobian cpp_jacobian{};
    check(kairtos::wheelleg::compute_leg_jacobian(
              robot.leg_geometry[0], 0.550, -1.125, cpp_jacobian),
          "C++ single-leg Jacobian reference");
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 2; ++column) {
            check(close(c_jacobian.data[row][column],
                        cpp_jacobian.data[row][column]),
                  "C ABI Jacobian equals C++");
        }
    }
    WheelLegKinematicsWheelVelocity c_velocity{};
    check(wheelleg_kinematics_wheel_velocity(
              &c_jacobian, 0.31, -0.27, &c_velocity) == 0,
          "C ABI wheel velocity");
    WheelVelocity cpp_velocity{};
    check(kairtos::wheelleg::compute_wheel_velocity(
              cpp_jacobian, 0.31, -0.27, cpp_velocity),
          "C++ wheel velocity reference");
    check(close(c_velocity.x, cpp_velocity.x) &&
          close(c_velocity.y, cpp_velocity.y) &&
          close(c_velocity.z, cpp_velocity.z),
          "C ABI wheel velocity equals C++");
    check(wheelleg_kinematics_leg_jacobian(
              &c_config.legs[0], 0.55, -1.125, nullptr) != 0 &&
          wheelleg_kinematics_wheel_velocity(
              &c_jacobian, 0.31, -0.27, nullptr) != 0,
          "C ABI Jacobian/velocity null output rejected");

    WheelLegKinematicsDifferentialState differential_state{};
    differential_state.joint_count = 12;
    differential_state.valid = 1;
    differential_state.age_s = 0.0;
    for (std::size_t i = 0; i < 12; ++i) {
        differential_state.joint_positions_rad[i] = c_state.joint_positions_rad[i];
        differential_state.joint_velocities_rad_s[i] = 0.0;
    }
    for (std::size_t leg = 0; leg < 4; ++leg) {
        differential_state.joint_velocities_rad_s[2 * leg] = 0.11 + 0.03 * leg;
        differential_state.joint_velocities_rad_s[2 * leg + 1] = -0.17 - 0.02 * leg;
    }
    WheelLegKinematicsDifferentialResult differential_result{};
    check(wheelleg_kinematics_differential(
              &c_config, &differential_state, &differential_result) == 0,
          "C ABI differential kinematics");
    RobotState cpp_state = make_default_state(robot);
    for (std::size_t i = 0; i < 12; ++i) {
        cpp_state.joint_velocities_rad_s[i] =
            differential_state.joint_velocities_rad_s[i];
    }
    DifferentialKinematicsResult cpp_differential{};
    check(kairtos::wheelleg::differential_kinematics(
              cpp_state, robot, cpp_differential),
          "C++ differential kinematics reference");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 2; ++column) {
                check(close(differential_result.jacobians[leg].data[row][column],
                            cpp_differential.jacobians[leg].data[row][column]),
                      "C ABI differential Jacobian equals C++");
            }
        }
        check(close(differential_result.wheel_velocities[leg].x,
                    cpp_differential.wheel_velocities[leg].x) &&
              close(differential_result.wheel_velocities[leg].y,
                    cpp_differential.wheel_velocities[leg].y) &&
              close(differential_result.wheel_velocities[leg].z,
                    cpp_differential.wheel_velocities[leg].z),
              "C ABI differential wheel velocity equals C++");
    }
    const WheelLegKinematicsDifferentialResult differential_sentinel =
        differential_result;
    differential_state.joint_velocities_rad_s[0] =
        std::numeric_limits<double>::quiet_NaN();
    check(wheelleg_kinematics_differential(
              &c_config, &differential_state, &differential_result) != 0,
          "C ABI rejects NaN leg velocity");
    check(std::memcmp(&differential_result, &differential_sentinel,
                      sizeof(differential_result)) == 0,
          "C ABI differential failure keeps result unchanged");
    differential_state.joint_velocities_rad_s[0] = 0.0;
    differential_state.age_s = 0.100001;
    check(wheelleg_kinematics_differential(
              &c_config, &differential_state, &differential_result) != 0,
          "C ABI rejects expired differential state");
    check(std::memcmp(&differential_result, &differential_sentinel,
                      sizeof(differential_result)) == 0,
          "C ABI expired differential failure keeps result unchanged");
    check(wheelleg_kinematics_differential(
              nullptr, &differential_state, &differential_result) != 0,
          "C ABI differential null config rejected");
}

/// @brief 验证理想二连杆 IK 的余弦定理公式、双分支与参考姿态分支选择。
void test_ik_analytic_and_branches() {
    const LegGeometry geometry = ideal_leg_geometry();
    const JointLimits hip_limits{-3.14, 3.14};
    const JointLimits knee_limits{-3.14, 3.14};
    const IKSolverConfig solver{};
    const double expected_hip = 0.3;
    const double expected_knee = -0.4;
    WheelPosition target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              geometry, expected_hip, expected_knee, target),
          "ideal IK target generation");
    const double radius_squared = target.x * target.x + target.z * target.z;
    const double cosine_knee =
        (radius_squared - 0.25 * 0.25 - 0.20 * 0.20) / (2.0 * 0.25 * 0.20);
    check(close(cosine_knee, std::cos(expected_knee), 1e-12),
          "cosine law q2 matches FK target");
    const double alpha = std::acos(std::clamp(cosine_knee, -1.0, 1.0));
    double branch_hip[2] = {0.0, 0.0};
    double branch_knee[2] = {alpha, -alpha};
    for (std::size_t branch = 0; branch < 2; ++branch) {
        const double q2 = branch_knee[branch];
        branch_hip[branch] = std::atan2(-target.x, -target.z) -
            std::atan2(0.20 * std::sin(q2), 0.25 + 0.20 * std::cos(q2));
        WheelPosition reproduced{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  geometry, branch_hip[branch], q2, reproduced),
              "ideal analytic IK branch must FK");
        check(positions_close(reproduced, target, 1e-12),
              "ideal analytic q1/q2 returns the same target for both branches");
    }
    check(close(branch_hip[1], expected_hip, 1e-12) &&
          close(branch_knee[1], expected_knee, 1e-12),
          "negative-knee analytic branch recovers original FK angles");

    LegIKResult result = sentinel_leg_ik_result();
    IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
        geometry, hip_limits, knee_limits,
        LegIKTarget{target, 0U}, expected_hip + 0.04, expected_knee - 0.03,
        solver, result);
    check(status == IKStatus::ok && result.status == IKStatus::ok,
          "IK near negative-knee reference should solve");
    check(close(result.hip_angle_rad, branch_hip[1], 1e-3) &&
          close(result.knee_angle_rad, branch_knee[1], 1e-3),
          "IK should prefer the branch nearest the negative-knee reference");
    check(result.position_error_m < solver.position_tolerance_m,
          "negative branch IK satisfies position tolerance");

    result = sentinel_leg_ik_result();
    status = kairtos::wheelleg::inverse_leg_kinematics(
        geometry, hip_limits, knee_limits,
        LegIKTarget{target, 0U}, branch_hip[0] + 0.04, branch_knee[0] + 0.03,
        solver, result);
    check(status == IKStatus::ok,
          "IK near positive-knee reference should solve");
    check(close(result.knee_angle_rad, branch_knee[0], 1e-3) &&
          close(result.hip_angle_rad, branch_hip[0], 1e-3),
          "IK should prefer the branch nearest the positive-knee reference");
    check(positions_close(result.achieved_position_m, target, 1e-8),
          "positive branch FK round-trip reaches original target");

    // 完全伸直 q2=0 是奇异边界，仍需有限收敛而不能发散。
    WheelPosition extended_target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              geometry, 0.4, 0.0, extended_target),
          "fully extended target generation");
    result = sentinel_leg_ik_result();
    IKSolverConfig extended_solver = solver;
    extended_solver.branch_switch_allowed = true;
    status = kairtos::wheelleg::inverse_leg_kinematics(
        geometry, hip_limits, knee_limits,
        LegIKTarget{extended_target, 0U}, 0.2, -0.3, extended_solver, result);
    check(status == IKStatus::ok, "fully extended reachable post should solve");
    check(std::isfinite(result.hip_angle_rad) && std::isfinite(result.knee_angle_rad) &&
          std::isfinite(result.position_error_m),
          "fully extended solution has no NaN/Inf");
    check(result.position_error_m <= solver.position_tolerance_m,
          "fully extended solution meets tolerance");
}

/// @brief 验证 IK 对越远/内不可达/非法输入/关节限位/迭代上限/失败输出保护的处理。
void test_ik_rejections() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const LegGeometry geometry = config.leg_geometry[0];
    const JointLimits hip_limits{
        config.joints[0].lower_rad, config.joints[0].upper_rad};
    const JointLimits knee_limits{
        config.joints[1].lower_rad, config.joints[1].upper_rad};
    const IKSolverConfig solver{};
    IKSolverConfig unrestricted_solver = solver;
    unrestricted_solver.branch_switch_allowed = true;
    const LegIKResult result_sentinel = sentinel_leg_ik_result();
    LegIKResult result = result_sentinel;
    WheelPosition default_target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              geometry, config.default_joint_positions_rad[0],
              config.default_joint_positions_rad[1], default_target),
          "default target for IK rejection tests");
    const double l1 = std::sqrt(
        geometry.hip_to_knee.x * geometry.hip_to_knee.x +
        geometry.hip_to_knee.y * geometry.hip_to_knee.y +
        geometry.hip_to_knee.z * geometry.hip_to_knee.z);
    const double l2x = geometry.knee_to_wheel.x + geometry.wheel_to_center.x;
    const double l2y = geometry.knee_to_wheel.y + geometry.wheel_to_center.y;
    const double l2z = geometry.knee_to_wheel.z + geometry.wheel_to_center.z;
    const double l2 = std::sqrt(l2x * l2x + l2y * l2y + l2z * l2z);
    const WheelPosition hip_origin{
        geometry.base_to_abduction.x + geometry.abduction_to_hip.x,
        geometry.base_to_abduction.y + geometry.abduction_to_hip.y,
        geometry.base_to_abduction.z + geometry.abduction_to_hip.z,
    };
    const WheelPosition too_far{
        hip_origin.x, hip_origin.y, hip_origin.z - (l1 + l2 + 0.01)};
    result = result_sentinel;
    IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
        geometry, hip_limits, knee_limits, LegIKTarget{too_far, 0U},
        0.0, 0.0, solver, result);
    check(status == IKStatus::target_too_far,
          "target beyond maximum reach is rejected as target_too_far");
    check(same_leg_ik_result(result, result_sentinel),
          "target_too_far leaves output unchanged");

    result = result_sentinel;
    status = kairtos::wheelleg::inverse_leg_kinematics(
        geometry, hip_limits, knee_limits, LegIKTarget{hip_origin, 0U},
        0.0, 0.0, solver, result);
    check(status == IKStatus::unreachable,
          "target inside inner radial workspace bound is rejected");
    check(same_leg_ik_result(result, result_sentinel),
          "unreachable leaves output unchanged");

    WheelPosition nan_target = default_target;
    nan_target.x = std::numeric_limits<double>::quiet_NaN();
    result = result_sentinel;
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, hip_limits, knee_limits, LegIKTarget{nan_target, 0U},
              0.0, 0.0, solver, result) == IKStatus::invalid_argument,
          "NaN target rejected");
    check(same_leg_ik_result(result, result_sentinel), "NaN target keeps output unchanged");
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, hip_limits, knee_limits, LegIKTarget{default_target, 7U},
              0.0, 0.0, solver, result) == IKStatus::invalid_argument,
          "all-free target mask rejected");
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, hip_limits, knee_limits, LegIKTarget{default_target, 8U},
              0.0, 0.0, solver, result) == IKStatus::invalid_argument,
          "unknown free-axis mask bits rejected");
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, hip_limits, knee_limits, LegIKTarget{default_target, 0U},
              std::numeric_limits<double>::quiet_NaN(), 0.0, solver, result) ==
              IKStatus::invalid_argument,
          "NaN reference angle rejected");
    IKSolverConfig zero_iterations = solver;
    zero_iterations.max_iterations = 0U;
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, hip_limits, knee_limits, LegIKTarget{default_target, 0U},
              0.0, 0.0, zero_iterations, result) == IKStatus::invalid_config,
          "zero iteration limit rejected as invalid_config");
    LegGeometry bad_geometry = geometry;
    bad_geometry.hip_rotation = {0.0, 0.0, 0.0, 0.0};
    check(kairtos::wheelleg::inverse_leg_kinematics(
              bad_geometry, hip_limits, knee_limits, LegIKTarget{default_target, 0U},
              0.0, 0.0, solver, result) == IKStatus::invalid_config,
          "zero-quaternion geometry rejected by IK");
    const JointLimits reversed_limits{1.0, -1.0};
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, reversed_limits, knee_limits, LegIKTarget{default_target, 0U},
              0.0, 0.0, solver, result) == IKStatus::invalid_config,
          "reversed joint limits rejected");
    check(same_leg_ik_result(result, result_sentinel),
          "invalid input/config failures keep output unchanged");

    const LegGeometry ideal = ideal_leg_geometry();
    WheelPosition folded_target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              ideal, 0.4, -1.2, folded_target),
          "limited target generation");
    const JointLimits limited_hip{-2.0, 2.0};
    const JointLimits limited_knee{-0.5, 0.5};
    result = result_sentinel;
    status = kairtos::wheelleg::inverse_leg_kinematics(
        ideal, limited_hip, limited_knee, LegIKTarget{folded_target, 0U},
        0.0, 0.0, unrestricted_solver, result);
    check(status == IKStatus::joint_limit,
          "target requiring out-of-limit knee returns joint_limit");
    check(same_leg_ik_result(result, result_sentinel),
          "joint-limit failure outputs no out-of-limit angles");

    WheelPosition roundtrip_target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              geometry, 0.8, -1.4, roundtrip_target),
          "non-convergence test target generation");
    IKSolverConfig tight_solver{};
    tight_solver.max_iterations = 1U;
    tight_solver.position_tolerance_m = 1e-12;
    tight_solver.branch_switch_allowed = true;
    result = result_sentinel;
    status = kairtos::wheelleg::inverse_leg_kinematics(
        geometry, hip_limits, knee_limits, LegIKTarget{roundtrip_target, 0U},
        config.default_joint_positions_rad[0],
        config.default_joint_positions_rad[1], tight_solver, result);
    check(status == IKStatus::not_converged,
          "max-iteration exhaustion returns explicit not_converged");
    check(same_leg_ik_result(result, result_sentinel),
          "not_converged leaves output unchanged");
}

/// @brief 1000 组随机关节角 × 4 腿的 FK→IK→FK 回代验收：
/// 校验 4000 次成功率、位置误差、零越限输出，不要求 q'==q。
void test_ik_random_roundtrip() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    IKSolverConfig solver{};
    solver.branch_switch_allowed = true;
    std::mt19937_64 generator(20261225ULL);
    std::uniform_real_distribution<double> hip_distribution(-2.58, 2.58);
    std::uniform_real_distribution<double> knee_distribution(-2.65, 2.65);
    const double reference_hip = config.default_joint_positions_rad[0];
    const double reference_knee = config.default_joint_positions_rad[1];
    std::size_t attempts = 0;
    std::size_t successes = 0;
    std::size_t limit_violations = 0;
    double max_roundtrip_error = 0.0;
    std::uint32_t max_iterations = 0;
    for (std::size_t case_index = 0; case_index < 1000; ++case_index) {
        for (std::size_t leg = 0; leg < 4; ++leg) {
            const double hip = hip_distribution(generator);
            const double knee = knee_distribution(generator);
            WheelPosition target{};
            check(kairtos::wheelleg::forward_leg_kinematics(
                      config.leg_geometry[leg], hip, knee, target),
                  "random roundtrip target FK must solve");
            const JointLimits hip_limits{
                config.joints[2 * leg].lower_rad,
                config.joints[2 * leg].upper_rad};
            const JointLimits knee_limits{
                config.joints[2 * leg + 1].lower_rad,
                config.joints[2 * leg + 1].upper_rad};
            LegIKResult result{};
            ++attempts;
            const IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
                config.leg_geometry[leg], hip_limits, knee_limits,
                LegIKTarget{target, 0U}, reference_hip, reference_knee,
                solver, result);
            if (status != IKStatus::ok) {
                continue;
            }
            ++successes;
            if (result.hip_angle_rad < hip_limits.lower_rad ||
                result.hip_angle_rad > hip_limits.upper_rad ||
                result.knee_angle_rad < knee_limits.lower_rad ||
                result.knee_angle_rad > knee_limits.upper_rad) {
                ++limit_violations;
            }
            WheelPosition roundtrip{};
            const bool fk_ok = kairtos::wheelleg::forward_leg_kinematics(
                config.leg_geometry[leg], result.hip_angle_rad,
                result.knee_angle_rad, roundtrip);
            check(fk_ok, "IK result must pass FK roundtrip");
            const double error =
                std::sqrt(
                    (roundtrip.x - target.x) * (roundtrip.x - target.x) +
                    (roundtrip.y - target.y) * (roundtrip.y - target.y) +
                    (roundtrip.z - target.z) * (roundtrip.z - target.z));
            if (error > max_roundtrip_error) {
                max_roundtrip_error = error;
            }
            if (result.iterations > max_iterations) {
                max_iterations = result.iterations;
            }
            check(error < 0.1e-3,
                  "FK roundtrip maximum wheel-center error must be <0.1 mm");
            check(result.position_error_m <= solver.position_tolerance_m,
                  "IK reported error must meet tolerance");
            check(positions_close(result.achieved_position_m, roundtrip, 1e-12),
                  "IK achieved_position matches independent FK roundtrip");
        }
    }
    check(attempts == 4000, "must validate 4000 single-leg inverse solves");
    check(successes == attempts, "100% of reachable FK-generated targets must solve");
    check(limit_violations == 0, "IK must never output joint-limit violations");
    check(max_roundtrip_error < 0.1e-3,
          "max wheel-center roundtrip error must be <0.1 mm");
    std::printf(
        "PASS IK random FK round-trip / 1000 angle sets / %zu legs / "
        "success=%zu/%zu / max_error=%.3e mm (<0.1) / limit_violations=%zu / "
        "max_iterations=%u\n",
        successes, successes, attempts, max_roundtrip_error * 1000.0,
        limit_violations, static_cast<unsigned>(max_iterations));
}

/// @brief 验证四腿整机 IK 成功聚合、单腿一致、失败不更新整机结果、过期和16-DOF。
void test_ik_whole_body() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_default_state(config);
    IKSolverConfig solver{};
    solver.branch_switch_allowed = true;
    const double leg_angles[8] = {
        0.8, -1.4, 0.9, -1.5, 0.7, -1.3, 0.85, -1.45};
    std::array<LegIKTarget, 4> targets{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(kairtos::wheelleg::forward_leg_kinematics(
                  config.leg_geometry[leg], leg_angles[2 * leg],
                  leg_angles[2 * leg + 1], targets[leg].position_m),
              "whole-body IK target generation");
    }
    InverseKinematicsResult result{};
    IKStatus status = kairtos::wheelleg::inverse_kinematics(
        state, config, targets, solver, result);
    check(status == IKStatus::ok, "whole-body IK should solve all four legs");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(result.legs[leg].status == IKStatus::ok,
              "each whole-body leg result has ok status");
        WheelPosition actual{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  config.leg_geometry[leg], result.legs[leg].hip_angle_rad,
                  result.legs[leg].knee_angle_rad, actual),
              "whole-body result passes FK");
        check(positions_close(actual, targets[leg].position_m, 1e-4),
              "whole-body each leg reaches target <0.1 mm");
        LegIKResult single{};
        check(kairtos::wheelleg::inverse_leg_kinematics(
                  config.leg_geometry[leg],
                  {config.joints[2 * leg].lower_rad, config.joints[2 * leg].upper_rad},
                  {config.joints[2 * leg + 1].lower_rad,
                   config.joints[2 * leg + 1].upper_rad},
                  targets[leg], state.joint_positions_rad[2 * leg],
                  state.joint_positions_rad[2 * leg + 1], solver, single) ==
                  IKStatus::ok,
              "single-leg IK agrees with whole-body success");
        check(close(single.hip_angle_rad, result.legs[leg].hip_angle_rad) &&
              close(single.knee_angle_rad, result.legs[leg].knee_angle_rad),
              "whole-body IK equals per-leg inverse result");
    }

    InverseKinematicsResult guarded{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        guarded.legs[leg] = sentinel_leg_ik_result();
    }
    const InverseKinematicsResult sentinel = guarded;
    std::array<LegIKTarget, 4> bad_targets = targets;
    bad_targets[2].position_m.x += 10.0;
    status = kairtos::wheelleg::inverse_kinematics(
        state, config, bad_targets, solver, guarded);
    check(status == IKStatus::target_too_far,
          "one too-far leg makes whole-body IK fail");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(same_leg_ik_result(guarded.legs[leg], sentinel.legs[leg]),
              "whole-body failure leaves all four original legs unchanged");
    }
    bad_targets = targets;
    bad_targets[1].free_axes_mask = 7U;
    check(kairtos::wheelleg::inverse_kinematics(
              state, config, bad_targets, solver, guarded) ==
              IKStatus::invalid_argument,
          "whole-body invalid target rejected");
    state.age_s = 0.100001;
    check(kairtos::wheelleg::inverse_kinematics(
              state, config, targets, solver, guarded) == IKStatus::stale_state,
          "whole-body expired state returns stale_state");
    state.valid = false;
    check(kairtos::wheelleg::inverse_kinematics(
              state, config, targets, solver, guarded) == IKStatus::invalid_state,
          "whole-body invalid state returns invalid_state");
    RobotConfig config16 = kairtos::wheelleg::make_wheelleg_16dof_config();
    RobotState state16{};
    state16.valid = true;
    state16.joint_count = 16;
    check(kairtos::wheelleg::inverse_kinematics(
              state16, config16, targets, solver, guarded) == IKStatus::invalid_config,
          "whole-body IK rejects 16-DOF topology");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(same_leg_ik_result(guarded.legs[leg], sentinel.legs[leg]),
              "all failed whole-body calls keep result unchanged");
    }
    check(std::strcmp(kairtos::wheelleg::ik_status_name(IKStatus::ok), "ok") == 0 &&
          std::strcmp(kairtos::wheelleg::ik_status_name(
                          static_cast<IKStatus>(99)), "unknown") == 0,
          "IK status name helper");
}

/// @brief 验证 IK 的 C ABI 默认配置、单腿/整机结果、非零失败状态与输出保护。
void test_ik_c_abi() {
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    WheelLegKinematicsConfig c_config{};
    check(wheelleg_kinematics_default_config(&c_config) == 0, "C ABI config for IK");
    WheelLegKinematicsIKSolverConfig c_solver{};
    check(wheelleg_kinematics_default_ik_config(&c_solver) == 0,
          "C ABI default IK config");
    check(wheelleg_kinematics_default_ik_config(nullptr) != 0,
          "C ABI default IK config null rejected");
    check(c_solver.max_iterations == 64U && close(c_solver.position_tolerance_m, 1e-6) &&
          close(c_solver.damping, 1e-4) && close(c_solver.max_step_rad, 0.3),
          "legacy C ABI default IK config values unchanged");
    WheelLegKinematicsIKContinuityConfig c_continuity{};
    check(wheelleg_kinematics_default_ik_continuity_config(&c_continuity) == 0,
          "C ABI default continuity IK config");
    check(c_continuity.max_iterations == 64U &&
          close(c_continuity.position_tolerance_m, 1e-6) &&
          close(c_continuity.damping, 1e-4) && close(c_continuity.max_step_rad, 0.3) &&
          close(c_continuity.max_solution_delta_rad, 0.05) &&
          c_continuity.branch_switch_allowed == 0U,
          "C ABI continuity IK default values");
    check(wheelleg_kinematics_ik_abi_version() == 2U,
          "C ABI extended IK ABI version reports 2");

    RobotState cpp_state = make_default_state(robot);
    WheelPosition target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              robot.leg_geometry[0], 0.8, -1.4, target),
          "C ABI IK target generation");
    WheelLegKinematicsLegIKTarget c_target{};
    c_target.position_m = {target.x, target.y, target.z};
    c_target.free_axes_mask = 0U;
    WheelLegKinematicsLegIKResult strict_guarded{};
    strict_guarded.hip_angle_rad = 12.0;
    strict_guarded.status = WHEEL_LEG_IK_OK;
    WheelLegKinematicsLegIKResult legacy_result{};
    check(wheelleg_kinematics_inverse_leg(
              &c_config, 0U, &c_target,
              cpp_state.joint_positions_rad[0], cpp_state.joint_positions_rad[1],
              &c_solver, &legacy_result) == WHEEL_LEG_IK_OK,
          "legacy v2 inverse_leg remains compatible and allows branch switching");
    check(wheelleg_kinematics_inverse_leg_with_continuity(
              &c_config, 0U, &c_target,
              cpp_state.joint_positions_rad[0], cpp_state.joint_positions_rad[1],
              &c_continuity, &strict_guarded) == WHEEL_LEG_IK_DISCONTINUOUS_SOLUTION,
          "C ABI default continuity guard rejects a large branch jump");
    check(strict_guarded.hip_angle_rad == 12.0 &&
          strict_guarded.status == WHEEL_LEG_IK_OK,
          "C ABI discontinuous failure leaves result unchanged");
    c_continuity.branch_switch_allowed = 1U;
    IKSolverConfig cpp_solver{};
    cpp_solver.branch_switch_allowed = true;
    LegIKResult cpp_single{};
    check(kairtos::wheelleg::inverse_leg_kinematics(
              robot.leg_geometry[0],
              {robot.joints[0].lower_rad, robot.joints[0].upper_rad},
              {robot.joints[1].lower_rad, robot.joints[1].upper_rad},
              LegIKTarget{target, 0U},
              cpp_state.joint_positions_rad[0], cpp_state.joint_positions_rad[1],
              cpp_solver, cpp_single) == IKStatus::ok,
          "C++ IK reference for C ABI");
    WheelLegKinematicsLegIKResult c_single{};
    check(wheelleg_kinematics_inverse_leg_with_continuity(
              &c_config, 0U, &c_target,
              cpp_state.joint_positions_rad[0], cpp_state.joint_positions_rad[1],
              &c_continuity, &c_single) == WHEEL_LEG_IK_OK,
          "C ABI single-leg IK success");
    check(close(c_single.hip_angle_rad, cpp_single.hip_angle_rad) &&
          close(c_single.knee_angle_rad, cpp_single.knee_angle_rad) &&
          close(c_single.position_error_m, cpp_single.position_error_m) &&
          c_single.iterations == cpp_single.iterations && c_single.status == 0,
          "C ABI single-leg IK equals C++");

    WheelLegKinematicsState c_state{};
    c_state.joint_count = 12;
    c_state.valid = 1;
    for (std::size_t i = 0; i < 12; ++i) {
        c_state.joint_positions_rad[i] = cpp_state.joint_positions_rad[i];
    }
    std::array<LegIKTarget, 4> cpp_targets{};
    WheelLegKinematicsLegIKTarget c_targets[4]{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(kairtos::wheelleg::forward_leg_kinematics(
                  robot.leg_geometry[leg], 0.8 + 0.02 * leg,
                  -1.4 - 0.02 * leg, cpp_targets[leg].position_m),
              "C ABI whole-body target generation");
        c_targets[leg].position_m = {
            cpp_targets[leg].position_m.x, cpp_targets[leg].position_m.y,
            cpp_targets[leg].position_m.z};
    }
    InverseKinematicsResult cpp_whole{};
    check(kairtos::wheelleg::inverse_kinematics(
              cpp_state, robot, cpp_targets, cpp_solver, cpp_whole) ==
              IKStatus::ok,
          "C++ whole-body IK reference");
    WheelLegKinematicsInverseResult c_whole{};
    check(wheelleg_kinematics_inverse_with_continuity(
              &c_config, &c_state, c_targets, &c_continuity, &c_whole) ==
              WHEEL_LEG_IK_OK,
          "C ABI whole-body IK success");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(close(c_whole.legs[leg].hip_angle_rad,
                    cpp_whole.legs[leg].hip_angle_rad) &&
              close(c_whole.legs[leg].knee_angle_rad,
                    cpp_whole.legs[leg].knee_angle_rad) &&
              close(c_whole.legs[leg].position_error_m,
                    cpp_whole.legs[leg].position_error_m),
              "C ABI whole-body IK equals C++");
    }
    WheelLegKinematicsLegIKResult guarded_single{};
    guarded_single.hip_angle_rad = 12.0;
    guarded_single.status = 123;
    WheelLegKinematicsLegIKTarget far_target = c_target;
    far_target.position_m.x = 10.0;
    check(wheelleg_kinematics_inverse_leg_with_continuity(
              &c_config, 0U, &far_target, 0.0, 0.0, &c_continuity, &guarded_single) ==
              WHEEL_LEG_IK_TARGET_TOO_FAR,
          "C ABI single IK returns explicit too-far status");
    check(guarded_single.hip_angle_rad == 12.0 && guarded_single.status == 123,
          "C ABI single IK failure leaves result unchanged");
    WheelLegKinematicsInverseResult guarded_whole{};
    guarded_whole.legs[0].hip_angle_rad = 99.0;
    guarded_whole.legs[0].status = 456;
    WheelLegKinematicsLegIKTarget bad_c_targets[4]{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        bad_c_targets[leg] = c_targets[leg];
    }
    bad_c_targets[2].position_m.x = 10.0;
    check(wheelleg_kinematics_inverse_with_continuity(
              &c_config, &c_state, bad_c_targets, &c_continuity, &guarded_whole) ==
              WHEEL_LEG_IK_TARGET_TOO_FAR,
          "C ABI whole-body IK reports failing leg status");
    check(guarded_whole.legs[0].hip_angle_rad == 99.0 &&
          guarded_whole.legs[0].status == 456,
          "C ABI whole-body IK failure leaves result unchanged");
    c_state.age_s = 0.100001;
    check(wheelleg_kinematics_inverse_with_continuity(
              &c_config, &c_state, c_targets, &c_continuity, &guarded_whole) ==
              WHEEL_LEG_IK_STALE_STATE,
          "C ABI whole-body IK rejects expired state");
    check(wheelleg_kinematics_inverse_leg_with_continuity(
              nullptr, 0U, &c_target, 0.0, 0.0, &c_continuity, &c_single) ==
              WHEEL_LEG_IK_INVALID_ARGUMENT,
          "C ABI IK null config rejected");
}

/// @brief FR 髋固定 0.55、膝从 -0.125 到 +0.125 每步 0.001 rad 跨伸直姿态的连续性回归。
void test_ik_continuity_singular_crossing() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const LegGeometry geometry = config.leg_geometry[1];
    const JointLimits hip_limits{
        config.joints[2].lower_rad, config.joints[2].upper_rad};
    const JointLimits knee_limits{
        config.joints[3].lower_rad, config.joints[3].upper_rad};
    const IKSolverConfig strict_solver{};
    const double hip = 0.55;
    double reference_hip = hip;
    double reference_knee = -0.125;
    std::size_t accepted = 0;
    std::size_t discontinuities = 0;
    double max_accepted_delta = 0.0;
    for (int step = 0; step <= 250; ++step) {
        const double target_knee = -0.125 + 0.001 * static_cast<double>(step);
        WheelPosition target{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  geometry, hip, target_knee, target),
              "singular crossing target FK must solve");
        LegIKResult result{};
        const IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
            geometry, hip_limits, knee_limits, LegIKTarget{target, 0U},
            reference_hip, reference_knee, strict_solver, result);
        if (status == IKStatus::discontinuous_solution) {
            ++discontinuities;
            break;
        }
        check(status == IKStatus::ok,
              "crossing regression expects ok or discontinuous_solution");
        if (status != IKStatus::ok) {
            break;
        }
        const double delta = std::max(
            std::abs(result.hip_angle_rad - reference_hip),
            std::abs(result.knee_angle_rad - reference_knee));
        max_accepted_delta = std::max(max_accepted_delta, delta);
        check(delta <= strict_solver.max_solution_delta_rad + 1e-12,
              "accepted crossing solutions must respect solution delta gate");
        WheelPosition actual{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  geometry, result.hip_angle_rad, result.knee_angle_rad, actual),
              "accepted crossing solution must FK");
        check(positions_close(actual, target, 0.1e-3),
              "accepted crossing solution must reach target within 0.1 mm");
        reference_hip = result.hip_angle_rad;
        reference_knee = result.knee_angle_rad;
        ++accepted;
    }
    check(discontinuities >= 1,
          "FR crossing extension must return discontinuous_solution without a jump");
    check(accepted > 100,
          "strict continuity must accept the smooth pre-crossing portion");
    check(max_accepted_delta <= strict_solver.max_solution_delta_rad + 1e-12,
          "strict crossing output never exceeds max_solution_delta_rad");

    // 只有显式允许分支切换时才跨过伸直姿态；跳跃幅度应超过默认连续性阈值。
    IKSolverConfig relaxed_solver = strict_solver;
    relaxed_solver.branch_switch_allowed = true;
    reference_hip = hip;
    reference_knee = -0.125;
    double max_relaxed_delta = 0.0;
    double max_error = 0.0;
    std::size_t solved = 0;
    for (int step = 0; step <= 250; ++step) {
        const double target_knee = -0.125 + 0.001 * static_cast<double>(step);
        WheelPosition target{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  geometry, hip, target_knee, target),
              "relaxed crossing target FK must solve");
        LegIKResult result{};
        const IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
            geometry, hip_limits, knee_limits, LegIKTarget{target, 0U},
            reference_hip, reference_knee, relaxed_solver, result);
        check(status == IKStatus::ok,
              "branch_switch_allowed=true must allow all crossing targets");
        if (status != IKStatus::ok) {
            break;
        }
        const double delta = std::max(
            std::abs(result.hip_angle_rad - reference_hip),
            std::abs(result.knee_angle_rad - reference_knee));
        max_relaxed_delta = std::max(max_relaxed_delta, delta);
        WheelPosition actual{};
        check(kairtos::wheelleg::forward_leg_kinematics(
                  geometry, result.hip_angle_rad, result.knee_angle_rad, actual),
              "relaxed crossing solution must FK");
        const double error = std::sqrt(
            (actual.x - target.x) * (actual.x - target.x) +
            (actual.y - target.y) * (actual.y - target.y) +
            (actual.z - target.z) * (actual.z - target.z));
        max_error = std::max(max_error, error);
        reference_hip = result.hip_angle_rad;
        reference_knee = result.knee_angle_rad;
        ++solved;
    }
    check(solved == 251, "relaxed crossing must solve all 251 targets");
    check(max_error < 0.1e-3, "relaxed crossing FK error must stay <0.1 mm");
    check(max_relaxed_delta > strict_solver.max_solution_delta_rad,
          "relaxed crossing should expose branch jump exceeding default threshold");
    std::printf(
        "PASS IK singular-crossing continuity / FR knee -0.125..+0.125 step 0.001 / "
        "strict accepted=%zu then discontinuous / max_continuous_step=%.6f rad / "
        "relaxed solved=%zu max_jump=%.6f rad / max_error=%.3e mm\n",
        accepted, max_accepted_delta, solved, max_relaxed_delta, max_error * 1000.0);
}

/// @brief 固定受约束轴与参考角，随机/极端自由轴占位值不得改变解析初值与求解结果。
void test_ik_free_axis_seed_invariance() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const LegGeometry geometry = config.leg_geometry[0];
    const JointLimits hip_limits{
        config.joints[0].lower_rad, config.joints[0].upper_rad};
    const JointLimits knee_limits{
        config.joints[1].lower_rad, config.joints[1].upper_rad};
    IKSolverConfig solver{};
    solver.branch_switch_allowed = true;
    const double reference_hip = config.default_joint_positions_rad[0];
    const double reference_knee = config.default_joint_positions_rad[1];
    const double placeholder_values[4] = {0.198917, 0.0, 0.4, -7.5};
    LegIKResult baseline{};
    for (std::size_t index = 0; index < 4; ++index) {
        const LegIKTarget target{
            {0.066680, placeholder_values[index], 0.220587}, kIKFreeY};
        LegIKResult result = sentinel_leg_ik_result();
        const IKStatus status = kairtos::wheelleg::inverse_leg_kinematics(
            geometry, hip_limits, knee_limits, target,
            reference_hip, reference_knee, solver, result);
        check(status == IKStatus::ok,
              "free-Y placeholder must not affect reachable IK success");
        if (status != IKStatus::ok) {
            continue;
        }
        check(std::isfinite(result.hip_angle_rad) &&
              std::isfinite(result.knee_angle_rad) &&
              result.position_error_m <= solver.position_tolerance_m,
              "free-Y solution must be finite and within tolerance");
        if (index == 0U) {
            baseline = result;
        } else {
            check(result.hip_angle_rad == baseline.hip_angle_rad &&
                  result.knee_angle_rad == baseline.knee_angle_rad &&
                  result.achieved_position_m.x == baseline.achieved_position_m.x &&
                  result.achieved_position_m.y == baseline.achieved_position_m.y &&
                  result.achieved_position_m.z == baseline.achieved_position_m.z &&
                  result.iterations == baseline.iterations,
                  "changing only free-Y placeholder must not change IK result");
        }
    }
    // 自由轴占位值不必是有限值以外的秘密信息：NaN/Inf 仍按输入非法拒绝。
    LegIKResult invalid_result = sentinel_leg_ik_result();
    check(kairtos::wheelleg::inverse_leg_kinematics(
              geometry, hip_limits, knee_limits,
              LegIKTarget{{0.066680, std::numeric_limits<double>::quiet_NaN(), 0.220587},
                          kIKFreeY},
              reference_hip, reference_knee, solver, invalid_result) ==
              IKStatus::invalid_argument,
          "free-axis target must still reject NaN");
    check(same_leg_ik_result(invalid_result, sentinel_leg_ik_result()),
          "invalid free-axis value leaves output unchanged");
    std::printf(
        "PASS IK free-axis seed invariance / FL XZ fixed, Y placeholders "
        "0.198917/0/0.4/-7.5 -> identical angles, position, iterations\n"
    );
}

/// @brief 统计实时正运动学调用期间的全局 new 次数，确认栈上计算无堆分配。
void test_zero_allocation() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_default_state(config);
    KinematicsResult result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 10000; ++i) {
        const bool solved = kairtos::wheelleg::forward_kinematics(state, config, result);
        (void)solved;
    }
    count_allocations = false;
    check(allocation_count == 0, "forward_kinematics allocated heap memory");

    WheelLegKinematicsConfig c_config{};
    wheelleg_kinematics_default_config(&c_config);
    WheelLegKinematicsState c_state{};
    c_state.joint_count = 12;
    c_state.valid = 1;
    for (std::size_t i = 0; i < 12; ++i) {
        c_state.joint_positions_rad[i] = config.default_joint_positions_rad[i];
    }
    WheelLegKinematicsResult c_result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 1000; ++i) {
        wheelleg_kinematics_forward(&c_config, &c_state, &c_result);
    }
    count_allocations = false;
    check(allocation_count == 0, "C ABI forward kinematics allocated heap memory");

    RobotState moving_state = state;
    for (std::size_t i = 0; i < 8; ++i) {
        moving_state.joint_velocities_rad_s[i] = 0.1 * static_cast<double>(i + 1);
    }
    DifferentialKinematicsResult differential_result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 10000; ++i) {
        const bool solved = kairtos::wheelleg::differential_kinematics(
            moving_state, config, differential_result);
        (void)solved;
    }
    count_allocations = false;
    check(allocation_count == 0, "differential_kinematics allocated heap memory");

    WheelLegKinematicsDifferentialState c_differential_state{};
    c_differential_state.joint_count = 12;
    c_differential_state.valid = 1;
    for (std::size_t i = 0; i < 12; ++i) {
        c_differential_state.joint_positions_rad[i] =
            c_state.joint_positions_rad[i];
        c_differential_state.joint_velocities_rad_s[i] =
            moving_state.joint_velocities_rad_s[i];
    }
    WheelLegKinematicsDifferentialResult c_differential_result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 1000; ++i) {
        wheelleg_kinematics_differential(
            &c_config, &c_differential_state, &c_differential_result);
    }
    count_allocations = false;
    check(allocation_count == 0,
          "C ABI differential kinematics allocated heap memory");

    LegIKTarget allocation_target{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              config.leg_geometry[0], 0.8, -1.4, allocation_target.position_m),
          "zero-allocation IK target generation");
    const JointLimits allocation_hip_limits{
        config.joints[0].lower_rad, config.joints[0].upper_rad};
    const JointLimits allocation_knee_limits{
        config.joints[1].lower_rad, config.joints[1].upper_rad};
    IKSolverConfig allocation_solver{};
    allocation_solver.branch_switch_allowed = true;
    LegIKResult allocation_ik_result{};
    allocation_count = 0;
    count_allocations = true;
    IKStatus allocation_ik_status = IKStatus::numeric_error;
    for (int i = 0; i < 10000; ++i) {
        allocation_ik_status = kairtos::wheelleg::inverse_leg_kinematics(
            config.leg_geometry[0], allocation_hip_limits, allocation_knee_limits,
            allocation_target, config.default_joint_positions_rad[0],
            config.default_joint_positions_rad[1], allocation_solver,
            allocation_ik_result);
    }
    count_allocations = false;
    check(allocation_count == 0, "inverse_leg_kinematics allocated heap memory");
    check(allocation_ik_status == IKStatus::ok,
          "zero-allocation IK sample should converge");

    WheelLegKinematicsLegIKTarget c_ik_target{};
    c_ik_target.position_m = {
        allocation_target.position_m.x, allocation_target.position_m.y,
        allocation_target.position_m.z};
    WheelLegKinematicsIKContinuityConfig c_ik_solver{};
    check(wheelleg_kinematics_default_ik_continuity_config(&c_ik_solver) == 0,
          "C ABI continuity solver for zero-allocation IK");
    c_ik_solver.branch_switch_allowed = 1U;
    WheelLegKinematicsLegIKResult c_ik_result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 1000; ++i) {
        wheelleg_kinematics_inverse_leg_with_continuity(
            &c_config, 0U, &c_ik_target,
            config.default_joint_positions_rad[0],
            config.default_joint_positions_rad[1],
            &c_ik_solver, &c_ik_result);
    }
    count_allocations = false;
    check(allocation_count == 0,
          "C ABI inverse_leg_with_continuity allocated heap memory");
}

}  // namespace

/// @brief 分配内存时按测试开关计数，用于检测正运动学实时路径的堆分配。
/// @param size 请求分配的字节数。
/// @return 分配成功的内存指针；失败时抛出 std::bad_alloc。
void* operator new(std::size_t size) {
    if (count_allocations) {
        ++allocation_count;
    }
    void* pointer = std::malloc(size == 0 ? 1 : size);
    if (pointer == nullptr) {
        throw std::bad_alloc();
    }
    return pointer;
}

/// @brief 对应全局 operator new 的释放函数。
/// @param pointer 待释放指针，允许为 nullptr。
void operator delete(void* pointer) noexcept {
    std::free(pointer);
}

/// @brief 对应带大小的全局 operator delete。
/// @param pointer 待释放指针，允许为 nullptr。
/// @param ignored_size 分配大小，本实现不使用。
void operator delete(void* pointer, std::size_t ignored_size) noexcept {
    (void)ignored_size;
    std::free(pointer);
}

/// @brief 运行全部正运动学原生测试并返回退出码。
/// @return 全部通过返回 0，否则返回 1。
int main() {
    test_geometry_contract();
    test_planar_two_link_equation();
    test_jacobian_analytic_and_default();
    test_central_difference();
    test_velocity_relations();
    test_jacobian_rejections();
    test_ik_analytic_and_branches();
    test_ik_rejections();
    test_ik_random_roundtrip();
    test_ik_whole_body();
    test_ik_c_abi();
    test_ik_continuity_singular_crossing();
    test_ik_free_axis_seed_invariance();
    test_default_stance_reference();
    test_invalid_inputs();
    test_c_abi();
    test_zero_allocation();
    if (failures != 0) {
        std::fprintf(stderr, "FAIL: %d wheelleg kinematics assertion(s)\n", failures);
        return 1;
    }
    std::printf(
        "PASS wheelleg kinematics / 12-DOF geometry, planar equation, default stance, "
        "geometric Jacobians, central differences, velocity isolation, invalid inputs, "
        "analytic/DLS inverse kinematics, round-trip limits, whole-body atomicity, "
        "singular-crossing continuity, free-axis seed invariance, "
        "C ABI v2 additive differential/IK API, zero allocation\n"
    );
    return 0;
}
