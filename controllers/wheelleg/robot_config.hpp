#pragma once

// 轮腿机器人本体描述的单一来源：物理、惯量、关节、执行器和控制参数。
// 该文件只依赖 C++ 标准库，不包含 MuJoCo、Python 或运行平台头文件。

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "controllers/wheelleg/leg_geometry.hpp"

namespace kairtos::wheelleg {

inline constexpr std::size_t kMaxJointCount = 16;  ///< 16-DOF 参考方案的最大主动关节数。
inline constexpr std::size_t kJointCount12 = 12;   ///< 12-DOF 方案：8 个腿关节 + 4 个驱动轮。
inline constexpr std::size_t kJointCount16 = 16;   ///< 16-DOF 参考方案：12 个腿关节 + 4 个驱动轮。
inline constexpr std::size_t kLegCount = 4;        ///< FL、FR、RL、RR 四条腿。
inline constexpr std::size_t kRobotWheelCount = 4;  ///< 四个驱动轮。
inline constexpr std::size_t kLinkCount = 17;      ///< 有质量的机身与 16 个腿部/轮部 link。

inline constexpr double kRobotWheelRadiusM = 0.10;            ///< 轮半径，单位 m。
inline constexpr double kRobotThighLengthM = 0.25;            ///< 髋俯仰轴到膝轴的名义垂向长度，单位 m。
inline constexpr double kRobotShankLengthM = 0.20;            ///< 膝轴到轮轴的名义垂向长度，单位 m。
inline constexpr double kRobotWheelbaseM = 0.48078;           ///< 前后髋俯仰轴沿机身 x 的名义距离，单位 m。
inline constexpr double kRobotTrackWidthM = 0.32;             ///< 上游控制配置使用的名义轮距，单位 m。
inline constexpr double kRobotNominalBaseHeightM = 0.42;      ///< 默认站姿机身高度，单位 m。
inline constexpr double kRobotTotalMassKg = 18.0377;          ///< 上游 MJCF 全部有质量 link 的总质量，单位 kg。
inline constexpr double kRobotControlPeriodS = 0.02;          ///< 50 Hz 控制周期，单位 s。
inline constexpr double kRobotObservationTimeoutS = 0.10;     ///< 观测最大允许年龄，单位 s。
inline constexpr double kRobotVelocityKp = 2.0;               ///< 外环速度增益，单位 (rad/s)/(m/s)。
inline constexpr double kRobotCorrectionLimitRadS = 2.0;      ///< 反馈修正幅度上限，单位 rad/s。
inline constexpr double kRobotWheelSpeedLimitRadS = 13.0;     ///< 轮速目标对称上限，单位 rad/s。
inline constexpr double kRobotLegMaxVelocityRadS = 12.0;      ///< 腿关节软件速度上限，单位 rad/s。
inline constexpr double kRobotMaxTorqueNm = 17.0;             ///< 各执行器力矩上限，单位 N·m。

enum class LegId : std::uint8_t {
    front_left = 0,   ///< 左前腿 FL。
    front_right = 1,  ///< 右前腿 FR。
    rear_left = 2,    ///< 左后腿 RL。
    rear_right = 3,   ///< 右后腿 RR。
};

enum class JointRole : std::uint8_t {
    hip_abduction = 0,  ///< 髋外展；12-DOF 实物方案中固定，不主动控制。
    hip_pitch = 1,      ///< 髋俯仰；大腿前后摆动。
    knee = 2,           ///< 膝关节；腿伸缩。
    wheel = 3,          ///< 驱动轮；机器人行驶。
};

enum class ActuatorMode : std::uint8_t {
    disabled = 0,  ///< 执行器不输出。
    position = 1,  ///< 位置目标控制，当前用于腿关节。
    velocity = 2,  ///< 速度目标控制，当前用于驱动轮。
    torque = 3,    ///< 力矩控制，预留给后续力矩级控制器。
};

/// 一个主动关节的编号、方向、零位、范围和执行器属性。
struct JointConfig {
    std::uint8_t id = 0;                  ///< 在 RobotConfig::joints 与 RobotState 数组中的逻辑编号。
    const char* name = nullptr;           ///< 与 MuJoCo/固件一致的稳定关节名。
    LegId leg = LegId::front_left;        ///< 所属腿；驱动轮也归属于对应腿。
    JointRole role = JointRole::hip_pitch;  ///< 关节角色：外展、俯仰、膝或轮。
    std::int8_t direction = 1;            ///< 电机正方向到关节正方向的比例，+1 或 -1。
    double zero_offset_rad = 0.0;         ///< 电机零位对应的关节角偏置，单位 rad。
    bool has_position_limit = true;       ///< 是否有有限位置范围；驱动轮为 false。
    double lower_rad = 0.0;               ///< 位置下限，单位 rad；无位置限制时可忽略。
    double upper_rad = 0.0;               ///< 位置上限，单位 rad；无位置限制时可忽略。
    double max_torque_nm = 0.0;           ///< 执行器最大力矩，单位 N·m。
    double max_velocity_rad_s = 0.0;      ///< 执行器/软件速度上限，单位 rad/s。
    ActuatorMode control_mode = ActuatorMode::disabled;  ///< 该关节当前接受哪种指令。
};

/// 一个有质量 link 的质量、质心和惯性参数。
struct LinkInertia {
    const char* name = nullptr;  ///< 与上游 MJCF body 一致的 link 名。
    double mass_kg = 0.0;        ///< link 质量，单位 kg。
    double com_m[3] = {0.0, 0.0, 0.0};  ///< link 坐标系中的质心 xyz，单位 m。
    // 惯性张量顺序：ixx、iyy、izz、ixy、ixz、iyz，单位 kg·m^2。
    double inertia_kg_m2[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
};

/// 12-DOF 方案的主动关节逻辑编号；数组按关节而非按 MuJoCo 原始执行器顺序排列。
enum class JointId : std::uint8_t {
    fl_hip_pitch = 0,  ///< 左前髋俯仰。
    fl_knee = 1,       ///< 左前膝。
    fr_hip_pitch = 2,  ///< 右前髋俯仰。
    fr_knee = 3,       ///< 右前膝。
    rl_hip_pitch = 4,  ///< 左后髋俯仰。
    rl_knee = 5,       ///< 左后膝。
    rr_hip_pitch = 6,  ///< 右后髋俯仰。
    rr_knee = 7,       ///< 右后膝。
    fl_wheel = 8,      ///< 左前驱动轮。
    fr_wheel = 9,      ///< 右前驱动轮。
    rl_wheel = 10,     ///< 左后驱动轮。
    rr_wheel = 11,     ///< 右后驱动轮。
};

/// 一份完整的轮腿机器人本体与控制配置，使用固定容量数组，不在控制周期内分配内存。
struct RobotConfig {
    const char* name = nullptr;                     ///< 配置名，例如 wheelleg_12dof。
    std::size_t joint_count = 0;                    ///< 主动关节数量：12 或 16。
    std::array<JointConfig, kMaxJointCount> joints{};  ///< 按逻辑关节编号排列的配置。
    std::size_t link_count = 0;                     ///< 有质量 link 数量，当前为 17。
    std::array<LinkInertia, kLinkCount> links{};     ///< 与上游 MJCF 对齐的全部 link 惯量。
    std::array<LegGeometry, kLegCount> leg_geometry{};  ///< FL、FR、RL、RR 的真实安装偏移与固定旋转。
    double total_mass_kg = 0.0;                     ///< 整机质量，单位 kg。
    double thigh_length_m = 0.0;                    ///< 大腿名义长度，单位 m。
    double shank_length_m = 0.0;                    ///< 小腿名义长度，单位 m。
    double wheel_radius_m = 0.0;                    ///< 轮半径，单位 m。
    double wheelbase_m = 0.0;                       ///< 前后轮轴名义距离，单位 m。
    double track_width_m = 0.0;                     ///< 左右轮名义轮距，单位 m。
    double nominal_base_height_m = 0.0;             ///< 默认机身高度，单位 m。
    double control_period_s = 0.0;                  ///< 标称控制周期，单位 s。
    double observation_timeout_s = 0.0;             ///< 允许的最大观测年龄，单位 s。
    double velocity_kp = 0.0;                       ///< 车身速度外环比例增益，单位 (rad/s)/(m/s)。
    double correction_limit_rad_s = 0.0;            ///< 反馈修正量上限，单位 rad/s。
    double wheel_speed_limit_rad_s = 0.0;           ///< 轮速目标对称上限，单位 rad/s。
    bool hip_abduction_actuated = false;            ///< 是否存在主动髋外展自由度；12-DOF 为 false。
    std::array<double, kMaxJointCount> default_joint_positions_rad{};  ///< 默认站姿的主动关节角，单位 rad。
};

/// 上游 17 个有质量 link 的质量、质心与完整惯性张量，数值逐项取自原始 MJCF。
inline constexpr std::array<LinkInertia, kLinkCount> kRobotLinks = {{
    {"base_link", 6.5377, {0.1517, 0.0002, 0.0542}, {0.0402, 0.1689, 0.184, -0.0001, 0.0, 0.0}},
    {"fl_hip_abduction_Link", 0.63, {0.0488, -0.0026, 0.0007}, {0.0004, 0.0007, 0.0006, 0.0, 0.0, 0.0}},
    {"fl_hip_pitch_Link", 0.998, {0.0019, 0.1119, -0.048}, {0.0066, 0.0068, 0.0011, 0.0, 0.0, 0.0004}},
    {"fl_knee_Link", 0.6965, {0.0002, 0.0242, -0.1539}, {0.0045, 0.0048, 0.0006, 0.0, 0.0, 0.0002}},
    {"fl_wheel_Link", 0.5505, {-0.0002, 0.0407, -0.0001}, {0.0017, 0.0034, 0.0017, 0.0, 0.0, 0.0}},
    {"fr_hip_abduction_Link", 0.63, {0.0488, 0.0026, 0.0008}, {0.0004, 0.0007, 0.0006, 0.0, 0.0, 0.0}},
    {"fr_hip_pitch_Link", 0.998, {-0.0019, -0.1119, -0.048}, {0.0066, 0.0068, 0.0011, 0.0, 0.0, 0.0004}},
    {"fr_knee_Link", 0.6965, {-0.0002, -0.0242, -0.1539}, {0.0045, 0.0048, 0.0006, 0.0, 0.0, 0.0002}},
    {"fr_wheel_Link", 0.5505, {0.0002, -0.0407, -0.0001}, {0.0017, 0.0034, 0.0017, 0.0, 0.0, 0.0}},
    {"rl_hip_abduction_Link", 0.63, {-0.0488, -0.0026, -0.0007}, {0.0004, 0.0007, 0.0006, 0.0, 0.0, 0.0}},
    {"rl_hip_pitch_Link", 0.998, {0.0019, 0.1119, -0.048}, {0.0066, 0.0068, 0.0011, 0.0, -0.0001, -0.0005}},
    {"rl_knee_Link", 0.6965, {0.0002, 0.0242, -0.1539}, {0.0045, 0.0048, 0.0006, 0.0, 0.0, -0.0003}},
    {"rl_wheel_Link", 0.5505, {-0.0002, 0.0407, -0.0001}, {0.0017, 0.0034, 0.0017, 0.0, 0.0, 0.0}},
    {"rr_hip_abduction_Link", 0.63, {-0.0488, 0.0026, 0.0008}, {0.0004, 0.0007, 0.0006, 0.0, 0.0, 0.0}},
    {"rr_hip_pitch_Link", 0.998, {-0.002, -0.1111, -0.0498}, {0.0066, 0.0068, 0.0011, 0.0, -0.0001, -0.0003}},
    {"rr_knee_Link", 0.6965, {-0.0002, -0.0225, -0.1541}, {0.0045, 0.0048, 0.0006, 0.0, 0.0, -0.0002}},
    {"rr_wheel_Link", 0.5505, {0.0002, -0.0407, -0.0005}, {0.0017, 0.0034, 0.0017, 0.0, 0.0, 0.0}},
}};

inline constexpr std::array<const char*, kJointCount12> kJointNames12 = {
    "fl_hip_pitch_joint", "fl_knee_joint",
    "fr_hip_pitch_joint", "fr_knee_joint",
    "rl_hip_pitch_joint", "rl_knee_joint",
    "rr_hip_pitch_joint", "rr_knee_joint",
    "fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint",
};

inline constexpr std::array<const char*, kJointCount16> kLegacyJointNames = {
    "fl_hip_abduction_joint", "fl_hip_pitch_joint", "fl_knee_joint",
    "fr_hip_abduction_joint", "fr_hip_pitch_joint", "fr_knee_joint",
    "rl_hip_abduction_joint", "rl_hip_pitch_joint", "rl_knee_joint",
    "rr_hip_abduction_joint", "rr_hip_pitch_joint", "rr_knee_joint",
    "fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint",
};

/// 构造一条关节配置，避免 12-DOF/16-DOF 两套表出现字段遗漏。
/// @param id 逻辑关节编号。
/// @param name 与 MJCF 一致的关节名。
/// @param leg 所属腿。
/// @param role 关节角色。
/// @param direction 电机正方向系数，+1 或 -1。
/// @param zero_offset_rad 电机零位偏置，单位 rad。
/// @param has_position_limit 是否具有有限位置范围。
/// @param lower_rad 位置下限，单位 rad。
/// @param upper_rad 位置上限，单位 rad。
/// @param max_torque_nm 最大力矩，单位 N·m。
/// @param max_velocity_rad_s 最大速度，单位 rad/s。
/// @param control_mode 执行器控制模式。
/// @return 填满字段的关节配置。
inline constexpr JointConfig make_joint_config(
    std::uint8_t id,
    const char* name,
    LegId leg,
    JointRole role,
    std::int8_t direction,
    double zero_offset_rad,
    bool has_position_limit,
    double lower_rad,
    double upper_rad,
    double max_torque_nm,
    double max_velocity_rad_s,
    ActuatorMode control_mode
) noexcept {
    return JointConfig{
        id, name, leg, role, direction, zero_offset_rad, has_position_limit,
        lower_rad, upper_rad, max_torque_nm, max_velocity_rad_s, control_mode,
    };
}

/// 构造当前计划的 12-DOF 机器人描述：每条腿固定髋外展，只保留髋俯仰、膝和轮。
/// @return 主动关节顺序为 FL 髋俯仰/膝、FR、RL、RR，随后四个轮的完整配置。
inline RobotConfig make_wheelleg_12dof_config() noexcept {
    RobotConfig cfg{};
    cfg.name = "wheelleg_12dof";
    cfg.joint_count = kJointCount12;
    cfg.link_count = kLinkCount;
    cfg.links = kRobotLinks;
    cfg.leg_geometry = kRobotLegGeometry;
    cfg.total_mass_kg = kRobotTotalMassKg;
    cfg.thigh_length_m = kRobotThighLengthM;
    cfg.shank_length_m = kRobotShankLengthM;
    cfg.wheel_radius_m = kRobotWheelRadiusM;
    cfg.wheelbase_m = kRobotWheelbaseM;
    cfg.track_width_m = kRobotTrackWidthM;
    cfg.nominal_base_height_m = kRobotNominalBaseHeightM;
    cfg.control_period_s = kRobotControlPeriodS;
    cfg.observation_timeout_s = kRobotObservationTimeoutS;
    cfg.velocity_kp = kRobotVelocityKp;
    cfg.correction_limit_rad_s = kRobotCorrectionLimitRadS;
    cfg.wheel_speed_limit_rad_s = kRobotWheelSpeedLimitRadS;
    cfg.hip_abduction_actuated = false;

    const LegId legs[kLegCount] = {
        LegId::front_left, LegId::front_right,
        LegId::rear_left, LegId::rear_right,
    };
    for (std::size_t leg_index = 0; leg_index < kLegCount; ++leg_index) {
        const auto hip_id = static_cast<std::uint8_t>(2 * leg_index);
        const auto knee_id = static_cast<std::uint8_t>(2 * leg_index + 1);
        cfg.joints[hip_id] = make_joint_config(
            hip_id, kJointNames12[hip_id], legs[leg_index], JointRole::hip_pitch,
            1, 0.0, true, -2.58, 2.58, kRobotMaxTorqueNm,
            kRobotLegMaxVelocityRadS, ActuatorMode::position);
        cfg.joints[knee_id] = make_joint_config(
            knee_id, kJointNames12[knee_id], legs[leg_index], JointRole::knee,
            1, 0.0, true, -2.65, 2.65, kRobotMaxTorqueNm,
            kRobotLegMaxVelocityRadS, ActuatorMode::position);
        cfg.default_joint_positions_rad[hip_id] = 0.550;
        cfg.default_joint_positions_rad[knee_id] = -1.125;
    }
    for (std::size_t wheel_index = 0; wheel_index < kRobotWheelCount; ++wheel_index) {
        const auto id = static_cast<std::uint8_t>(kJointCount12 - kRobotWheelCount + wheel_index);
        cfg.joints[id] = make_joint_config(
            id, kJointNames12[id], legs[wheel_index], JointRole::wheel,
            1, 0.0, false,
            -std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity(),
            kRobotMaxTorqueNm, kRobotWheelSpeedLimitRadS, ActuatorMode::velocity);
    }
    return cfg;
}

/// 构造保留的 16-DOF 参考机器人描述，顺序与上游训练动作一致。
/// @return 12 个腿关节（每条腿外展、髋俯仰、膝）后接 4 个轮的完整配置。
inline RobotConfig make_wheelleg_16dof_config() noexcept {
    RobotConfig cfg = make_wheelleg_12dof_config();
    cfg.name = "wheelleg_16dof_reference";
    cfg.joint_count = kJointCount16;
    cfg.hip_abduction_actuated = true;
    cfg.joints = {};
    cfg.default_joint_positions_rad.fill(0.0);
    const LegId legs[kLegCount] = {
        LegId::front_left, LegId::front_right,
        LegId::rear_left, LegId::rear_right,
    };
    for (std::size_t leg_index = 0; leg_index < kLegCount; ++leg_index) {
        const std::size_t base = 3 * leg_index;
        const bool left_side = leg_index == 0 || leg_index == 2;
        const auto abd_id = static_cast<std::uint8_t>(base);
        const auto hip_id = static_cast<std::uint8_t>(base + 1);
        const auto knee_id = static_cast<std::uint8_t>(base + 2);
        cfg.joints[abd_id] = make_joint_config(
            abd_id, kLegacyJointNames[abd_id], legs[leg_index],
            JointRole::hip_abduction, 1, 0.0, true,
            left_side ? -0.436 : -0.611, left_side ? 0.611 : 0.436,
            kRobotMaxTorqueNm, kRobotLegMaxVelocityRadS, ActuatorMode::position);
        cfg.joints[hip_id] = make_joint_config(
            hip_id, kLegacyJointNames[hip_id], legs[leg_index],
            JointRole::hip_pitch, 1, 0.0, true, -2.58, 2.58,
            kRobotMaxTorqueNm, kRobotLegMaxVelocityRadS, ActuatorMode::position);
        cfg.joints[knee_id] = make_joint_config(
            knee_id, kLegacyJointNames[knee_id], legs[leg_index],
            JointRole::knee, 1, 0.0, true, -2.65, 2.65,
            kRobotMaxTorqueNm, kRobotLegMaxVelocityRadS, ActuatorMode::position);
        cfg.default_joint_positions_rad[hip_id] = 0.550;
        cfg.default_joint_positions_rad[knee_id] = -1.125;
    }
    for (std::size_t wheel_index = 0; wheel_index < kRobotWheelCount; ++wheel_index) {
        const auto id = static_cast<std::uint8_t>(kJointCount16 - kRobotWheelCount + wheel_index);
        cfg.joints[id] = make_joint_config(
            id, kLegacyJointNames[id], legs[wheel_index], JointRole::wheel,
            1, 0.0, false,
            -std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity(),
            kRobotMaxTorqueNm, kRobotWheelSpeedLimitRadS, ActuatorMode::velocity);
    }
    return cfg;
}

/// 按主动自由度数选择配置。
/// @param dof 12 或 16。
/// @param out 成功时写入对应配置；失败时保持不变。
/// @return 支持的 dof 返回 true，否则返回 false。
inline bool make_robot_config(std::size_t dof, RobotConfig& out) noexcept {
    if (dof == kJointCount12) {
        out = make_wheelleg_12dof_config();
        return true;
    }
    if (dof == kJointCount16) {
        out = make_wheelleg_16dof_config();
        return true;
    }
    return false;
}

}  // namespace kairtos::wheelleg
