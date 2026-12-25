#pragma once

// Day 7 关节轨迹跟踪：复用统一 RobotConfig/RobotState/RobotAction 与
// TrajectoryStepResult。C++ 只做目标/约束/状态/误差/保护管理；腿的位置伺服
// 由现有 MuJoCo position actuator（Kp=50, Kd=1.5）承担，这里不重复叠加 PD。

#include <array>
#include <cstdint>

#include "controllers/wheelleg/robot_action.hpp"
#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_state.hpp"
#include "controllers/wheelleg/trajectory.hpp"

namespace kairtos::wheelleg {

/// 关节跟踪周期返回状态；非零时按诊断/保护规则处理。
enum class JointTrackingStatus : std::uint8_t {
    ok = 0,                       ///< 状态/参考/约束通过并已生成 RobotAction。
    invalid_config = 1,           ///< RobotConfig、控制周期或 JointTrackingConfig 非法。
    invalid_state = 2,            ///< 状态 valid=false、长度不符或含 NaN/Inf。
    stale_observation = 3,        ///< 观测年龄超过 observation_timeout_s。
    invalid_reference = 4,        ///< 参考关节数/数值非法或 IK 参考不可用。
    reference_unavailable = 5,    ///< IK 求解失败，参考有效标志为 false。
    joint_target_out_of_range = 6,///< 8 个腿部目标角超出机械位置限位。
    joint_velocity_limit_exceeded = 7, ///< 腿部目标速度超过配置/本体限速。
    wheel_velocity_limit_exceeded = 8, ///< 4 个轮目标速度超过配置/本体限速。
    command_rate_exceeded = 9,    ///< 相对上一有效指令的目标变化率超限。
    tracking_error_exceeded = 10, ///< 跟踪误差连续多个周期超过保护阈值并锁存。
    emergency_stop = 11,          ///< 急停请求锁存，输出当前位置保持动作。
    numeric_error = 12,           ///< 中间误差/动作计算出现非有限量。
    invalid_argument = 13,        ///< C ABI 空句柄/空必需指针。
    persistent_reference_loss = 14, ///< 参考持续不可用超过 max_reference_loss_cycles，锁存保持直到 reset。
    persistent_observation_loss = 15, ///< 观测持续超时超过 max_observation_loss_cycles，锁存停车保护直到 reset。
    rearm_in_progress = 16,         ///< reset 后正在执行限速平滑站姿恢复轨迹，尚未允许正常运动。
};

/// 跟踪约束、误差阈值和保护参数；数值单位均为机器人统一 SI 单位。
struct JointTrackingConfig {
    double max_joint_speed_rad_s = 12.0;       ///< 腿部参考角速度上限，还与关节配置取较小值。
    double max_wheel_speed_rad_s = 13.0;       ///< 轮速目标对称上限，还与轮配置取较小值。
    double max_command_rate_rad_s = 3.0;       ///< 指令位置相对上一有效目标的最大变化率，rad/s。
    double max_tracking_position_error_rad = 0.35; ///< 持续位置误差保护阈值，rad。
    double max_tracking_velocity_error_rad_s = 20.0; ///< 持续速度误差保护阈值，rad/s。
    std::uint32_t max_tracking_error_cycles = 10; ///< 连续超阈值达到此周期数则保护（50 Hz 下 0.2 s）。
    std::uint32_t max_reference_loss_cycles = 5; ///< 连续参考丢失超过此周期数升级为锁存保护（0.1 s）。
    std::uint32_t max_observation_loss_cycles = 5; ///< 连续观测丢失超过此周期数升级为锁存故障保护（0.1 s）。
    bool emergency_stop_requested = false;     ///< 急停请求；true 时锁存并输出当前位置保持动作。
};

/// 12-DOF 目标参考：前8槽为腿部目标角/角速度，后4槽为轮速度目标。
/// 轮位置字段不参与执行，但所有活动槽的数值都必须有限。
struct JointReference {
    std::uint32_t joint_count = 0;  ///< 必须等于 RobotConfig::joint_count（本控制器要求12）。
    bool valid = true;              ///< false 表示上游轨迹/IK 失败，跟踪器输出保持并返回 reference_unavailable。
    std::array<double, kMaxJointCount> position_rad{};     ///< 腿部目标角，轮槽忽略。
    std::array<double, kMaxJointCount> velocity_rad_s{};   ///< 腿目标角速度与前8槽，轮目标速度载于8..11。
};

/// 最近控制周期误差、限速/变化率观测和保护锁存信息。
struct JointTrackingDiagnostics {
    std::uint64_t update_count = 0;                  ///< 已调用 update 的次数（含失败）。
    JointTrackingStatus last_status = JointTrackingStatus::ok; ///< 最近一次状态。
    std::uint32_t consecutive_tracking_error_cycles = 0; ///< 当前连续误差超阈值周期数。
    bool tracking_error_latched = false;             ///< 跟踪误差保护已锁存；reset 清除。
    bool emergency_stop_latched = false;             ///< 急停已锁存；reset 清除。
    bool reference_loss_latched = false;             ///< 持续参考丢失保护已锁存；reset 清除。
    bool observation_loss_latched = false;            ///< 持续观测丢失保护已锁存；reset 清除。
    bool hold_target_latched = false;                ///< 是否已有锁存的一次保持目标；正常成功/reset清除。
    double max_position_error_rad = 0.0;             ///< 本周期8腿最大绝对位置误差。
    double max_velocity_error_rad_s = 0.0;           ///< 本周期12主动关节最大绝对速度误差。
    double max_reference_velocity_rad_s = 0.0;       ///< 本周期12主动关节参考速度最大绝对值。
    double max_wheel_velocity_rad_s = 0.0;           ///< 本周期4轮目标速度最大绝对值。
    double max_command_rate_rad_s = 0.0;             ///< 8腿指令最大变化率 |Δq_ref|/T_control。
    double max_command_step_rad = 0.0;               ///< 8腿指令最大单周期变化 |Δq_ref|。
    std::array<double, kMaxJointCount> position_error_rad{};   ///< 8腿 e_q=q_ref−q_actual；其余0。
    std::array<double, kMaxJointCount> velocity_error_rad_s{}; ///< 12主动关节 e_qdot=qdot_ref−qdot_actual。
    std::uint32_t consecutive_reference_loss_cycles = 0U; ///< 当前连续参考丢失周期数。
    std::uint32_t consecutive_observation_loss_cycles = 0U; ///< 当前连续观测超时周期数。
    bool action_written = false;                     ///< C++ 本周期是否显式写入 action；C/Python不按状态码推断。
};

/// 把跟踪状态码转换为稳定英文名称。
/// @param status 待转换状态码。
/// @return 固定生命周期名称；未知值返回 "unknown"。
const char* joint_tracking_status_name(JointTrackingStatus status) noexcept;

/// 从一次成功的 TrajectoryStepResult 构造 12-DOF JointReference（单腿轨迹，其余默认站姿/轮速0）。
/// @param config 12-DOF RobotConfig，提供默认站姿和拓扑。
/// @param leg_index 0..3 对应轨迹作用的 FL/FR/RL/RR。
/// @param step 轨迹执行器的步骤结果；status 非 ok/finished 或 IK 非 ok 时参考 valid=false。
/// @param reference 成功填充时写入参考；失败也写 joint_count/valid 供诊断。
/// @return 参数/参考可用返回 true；否则返回 false。
bool make_joint_reference_from_trajectory_step(
    const RobotConfig& config,
    std::uint32_t leg_index,
    const TrajectoryStepResult& step,
    JointReference& reference
) noexcept;

/// 无动态分配的关节跟踪状态机；每周期只生成目标动作并更新诊断/保护。
class JointTrackingController {
public:
    /// 清空参考历史、误差计数、保护/急停锁存和诊断；可在新实验前调用。
    void reset() noexcept;

    /// 锁存急停请求；下一次合法状态会输出当前位置保持动作，reset 前保持锁存。
    void request_emergency_stop() noexcept;

    /// @return 急停请求当前是否锁存。
    bool emergency_stop_latched() const noexcept;

    /// @return 故障 reset 后是否需要下一有效观测启动限速平滑站姿重使能。
    bool rearm_required() const noexcept;

    /// 记录C ABI在映射/转换前拒绝的输入并同步诊断；不写动作、不改变已有保护锁存。
    /// @param status C ABI返回的明确状态（如invalid_reference/invalid_config）。
    /// @return 原样返回 status，便于 return controller->tracking.record_rejected_update(status)。
    JointTrackingStatus record_rejected_update(JointTrackingStatus status) noexcept;

    /// 执行一个控制周期：急停锁存优先→配置/状态校验→观测丢失保护→参考/限位→误差/变化率→动作。
    /// @param state 统一 RobotState；正常控制需 valid、12-DOF、有限且未超时；急停和观测丢失保护不依赖其有效性。
    /// @param reference 12-DOF 关节/轮目标参考。
    /// @param config 12-DOF RobotConfig；腿 position、轮 velocity 模式。
    /// @param tracking 跟踪约束、误差阈值和保护参数。
    /// @param action 成功、参考/限位/保护类失败、观测超时/无效状态和急停时写完整安全动作（含轮速0）；
    ///               仅无效配置失败时保持调用者传入的 action 不变；诊断action_written明确标记。
    /// @return ok、rearm_in_progress 或明确失败状态；不会抛出异常，核心路径无动态分配。
    JointTrackingStatus update(
        const RobotState& state,
        const JointReference& reference,
        const RobotConfig& config,
        const JointTrackingConfig& tracking,
        RobotAction& action
    ) noexcept;

    /// 直接以单腿 TrajectoryStepResult 为参考执行一个控制周期（复用已有轨迹/IK）。
    /// @param state 当前 RobotState。
    /// @param leg_index 0..3 对应被轨迹驱动的一条腿。
    /// @param step 轨迹执行器结果；IK/轨迹失败时返回 reference_unavailable 并输出保持动作。
    /// @param config 12-DOF RobotConfig。
    /// @param tracking 跟踪约束/阈值/保护。
    /// @param action 成功时写动作；失败按 update 的降级规则处理。
    /// @return ok 或明确失败状态。
    JointTrackingStatus update_from_trajectory_step(
        const RobotState& state,
        std::uint32_t leg_index,
        const TrajectoryStepResult& step,
        const RobotConfig& config,
        const JointTrackingConfig& tracking,
        RobotAction& action
    ) noexcept;

    /// @return 最近一次 update 的误差/限速/保护诊断；不分配内存。
    const JointTrackingDiagnostics& diagnostics() const noexcept;

private:
    /// 写入“当前位置保持、轮速0”的降级动作，并把它记为最新实际指令。
    /// @param state 已校验有效的当前状态。
    /// @param config 已校验的12-DOF配置。
    /// @param action 调用者动作输出；成功写入安全保持动作。
    void write_hold_command(
        const RobotState& state,
        const RobotConfig& config,
        RobotAction& action
    ) noexcept;

    /// 从有效实际关节位置截到机械限位，只在尚无锁存目标时锁存一次保持目标。
    /// @param state 已校验有效且未过期的当前状态。
    /// @param config 12-DOF机器人配置。
    void latch_hold_target(
        const RobotState& state,
        const RobotConfig& config
    ) noexcept;

    /// 无可用实际观测时，用上一有效指令或默认站姿锁存一次可信保持目标。
    /// @param config 12-DOF机器人配置。
    void latch_fallback_hold_target(const RobotConfig& config) noexcept;

    /// 锁存/复用一次保持目标，写安全保持动作并同步诊断后返回给定状态。
    /// @param diag 本周期的局部诊断，将写入 action_written/hold_target_latched/last_status。
    /// @param state 已校验有效的当前状态（用于首次锁存当前姿势与 sequence）。
    /// @param config 已校验的12-DOF配置。
    /// @param action 写入腿部保持目标、轮速0的动作。
    /// @param status 要返回并记录的明确失败状态。
    /// @return 原样返回 status。
    JointTrackingStatus hold_and_return(
        JointTrackingDiagnostics& diag,
        const RobotState& state,
        const RobotConfig& config,
        RobotAction& action,
        JointTrackingStatus status
    ) noexcept;

    JointTrackingDiagnostics diagnostics_{}; ///< 最近一次调用的诊断。
    std::array<double, kMaxJointCount> last_command_position_rad_{}; ///< 上一有效腿部指令角。
    std::array<double, kMaxJointCount> held_position_rad_{}; ///< 一次性锁存的保持目标角。
    std::array<double, kMaxJointCount> rearm_start_position_rad_{}; ///< 重使能起点（实际关节角）。
    std::array<double, kMaxJointCount> rearm_target_position_rad_{}; ///< 重使能终点（请求站姿角）。
    std::uint32_t consecutive_error_cycles_ = 0U; ///< 连续跟踪误差超阈值周期数。
    std::uint32_t consecutive_reference_loss_cycles_ = 0U; ///< 连续参考丢失周期数。
    std::uint32_t consecutive_observation_loss_cycles_ = 0U; ///< 连续观测超时周期数。
    std::uint32_t rearm_elapsed_cycles_ = 0U; ///< 当前重使能平滑轨迹已执行周期数。
    std::uint32_t rearm_total_cycles_ = 0U; ///< 当前重使能平滑轨迹总周期数。
    bool has_last_command_ = false; ///< 是否已有可比较的上一腿部指令。
    bool has_held_target_ = false; ///< 是否已锁存保持目标。
    bool tracking_error_latched_ = false; ///< 跟踪误差保护锁存。
    bool emergency_stop_latched_ = false; ///< 急停锁存。
    bool reference_loss_latched_ = false; ///< 持续参考丢失锁存。
    bool observation_loss_latched_ = false; ///< 持续观测丢失锁存。
    bool rearm_required_ = false; ///< 故障reset后需要显式平滑重使能。
    bool rearm_active_ = false; ///< 已收到有效观测并启动重使能轨迹。
};

}  // namespace kairtos::wheelleg
