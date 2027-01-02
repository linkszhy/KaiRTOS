#pragma once

// D15 12-DOF 自由机身高度几何前馈：
// 固定容量状态、外部时间、复用现有 IK/五次轨迹与唯一的 JointTrackingController。
// 只规划机身相对升降量，不固定机身、不写浮动基位姿、不引入高度反馈或姿态增益。

#include <array>
#include <cstdint>

#include "controllers/wheelleg/joint_tracking.hpp"
#include "controllers/wheelleg/kinematics.hpp"
#include "controllers/wheelleg/robot_action.hpp"
#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_state.hpp"

namespace kairtos::wheelleg {

/// 机身高度规划状态；非零值均为显式失败或等待状态。
enum class BodyHeightStatus : std::uint8_t {
    ok = 0,                       ///< 正常跟踪/保持。
    finished = 1,                 ///< 当前轨迹段已到终点并保持。
    busy = 2,                     ///< 运动中的新普通指令被拒绝。
    not_initialized = 3,          ///< 尚未 initialize。
    invalid_config = 4,           ///< BodyHeightConfig 或 12-DOF RobotConfig 非法。
    invalid_command = 5,          ///< 指令数值、时长、序号冲突等非法。
    invalid_state = 6,            ///< RobotState 无效或拓扑不符。
    invalid_time = 7,             ///< 非有限或倒退/重复的外部时间。
    height_limit_exceeded = 8,    ///< 目标偏移超过上/下限；不截断。
    trajectory_limit_exceeded = 9,///< 五次轨迹峰速/峰加速度超限。
    ik_failed = 10,               ///< 四腿 IK 失败（非 joint_limit）。
    joint_limit_exceeded = 11,    ///< IK 或候选关节角越限。
    joint_velocity_exceeded = 12, ///< 相邻参考差分速度或指令变化率超限。
    fk_error_exceeded = 13,       ///< 独立 FK 回代 XZ 误差超限。
    tracking_failed = 14,         ///< 跟踪器拒绝/保持/重使能或观测保护中。
    emergency_stop = 15,          ///< 急停锁存，最高优先级。
    numeric_error = 16,           ///< 中间量非有限。
    invalid_argument = 17,        ///< C ABI 空指针等参数错误。
};

/// 绝对机身高度偏移指令；零点是冻结的初始化站姿参考。
struct BodyHeightCommand {
    std::uint64_t sequence = 0;   ///< 指令序号；同序同内容幂等，同序冲突/旧序拒绝。
    double height_offset_m = 0.0; ///< 相对冻结站姿的绝对高度偏移，m；正升负降。
    double duration_s = 1.0;      ///< 五次轨迹时长，s；必须有限且大于 0。
};

/// 机身高度约束与安全阈值；与现有跟踪/轨迹参数保持独立。
struct BodyHeightConfig {
    double max_up_offset_m = 0.020;
    double max_down_offset_m = 0.020;
    double max_vertical_speed_mps = 0.05;
    double max_vertical_acceleration_mps2 = 0.20;
    double control_period_s = 0.020;
    double max_fk_error_m = 1e-4;
};

/// 一个规划周期的完整输出；失败时保留可获得的诊断，参考 valid=false 时不得提交。
struct BodyHeightOutput {
    BodyHeightStatus status = BodyHeightStatus::not_initialized;
    bool active = false;
    bool finished = false;
    bool segment_faulted = false;  ///< 规划失败后该段冻结；须新序号 start 或 reset 才能重新起段。
    bool action_written = false;
    std::uint64_t accepted_sequence = 0;
    std::uint32_t failed_leg_mask = 0;
    IKStatus ik_status = IKStatus::ok;
    std::array<std::uint8_t, 4> ik_leg_status{};
    std::array<std::uint32_t, 4> ik_iterations{};
    double desired_height_offset_m = 0.0;
    double desired_vertical_speed_mps = 0.0;
    double desired_vertical_acceleration_mps2 = 0.0;
    double max_fk_error_m = 0.0;
    double max_y_offset_m = 0.0;
    std::array<double, 4> leg_fk_error_m{};
    std::array<double, 4> leg_y_offset_m{};
    std::array<double, 8> target_joint_rad{};
    std::array<double, 8> target_joint_velocity_rad_s{};
    std::array<WheelPosition, 4> target_wheel_body_m{};
    std::array<WheelPosition, 4> achieved_wheel_body_m{};
    JointReference reference{};
    JointTrackingStatus tracking_status = JointTrackingStatus::invalid_config;
    JointTrackingDiagnostics tracking{};
    RobotAction action{};
    double planned_elapsed_s = 0.0;
};

/// 清空规划状态，但绝不解除跟踪器急停/故障锁存。
void reset_body_height(class BodyHeightController& controller) noexcept;
/// 转成稳定英文名称；未知值返回 "unknown"。
const char* body_height_status_name(BodyHeightStatus status) noexcept;

/// 无堆分配、无 I/O、无墙钟依赖的机身高度规划与执行状态机。
class BodyHeightController {
public:
    /// 只清除规划状态，绝不解除跟踪器急停/故障锁存。
    void reset() noexcept;

    /// 显式故障恢复：清规划状态并 reset 跟踪器（会要求下一有效观测走 rearm）；
    /// 调用方仍须使用有效状态重新 initialize。
    void reset_for_recovery() noexcept;

    /// 冻结站姿参考。控制基准始终来自 RobotConfig.default_joint_positions_rad 的四腿 FK，
    /// 不取实际负载姿态。measured_height_m 仅作为评价标签保存，不参与控制。
    /// 调用方须保证默认站姿已经下发；本函数校验状态有效、12-DOF 固定髋外展、年龄与几何。
    BodyHeightStatus initialize(
        const RobotState& state,
        const RobotConfig& robot,
        double now_s,
        const BodyHeightConfig& config,
        double measured_height_m = 0.0
    ) noexcept;

    /// 接受一条绝对偏移指令。start 在给定外部时刻锚定新段；不推进物理或规划时间。
    /// 同序同内容幂等；运动中新序号 busy；非法/超限不改变已接受目标与当前段。
    BodyHeightStatus start(
        const BodyHeightCommand& command,
        double now_s,
        const BodyHeightConfig& config
    ) noexcept;

    /// 执行一个周期：规划候选 → 四腿 IK → 限位/限速 → 独立 FK → 唯一一次跟踪器 update。
    /// 每帧只调用一次 JointTrackingController::update；仅跟踪 ok 且 action_written 时提交规划。
    BodyHeightStatus update(
        const RobotState& state,
        const RobotConfig& robot,
        double now_s,
        const BodyHeightConfig& config,
        const JointTrackingConfig& tracking,
        BodyHeightOutput& output
    ) noexcept;

    /// 独立急停入口；下一周期无论普通配置/时间/观测是否合法都优先输出保护动作。
    void request_emergency_stop() noexcept;

    /// @return 最近已接受指令（即使尚未完成）；未接受过时 sequence=0、偏移=0。
    BodyHeightCommand accepted_command() const noexcept;
    /// @return 初始化冻结的四腿机体系轮心 p0。
    const std::array<WheelPosition, 4>& initial_wheels() const noexcept;
    /// @return initialize 保存的评价标签高度，单位 m。
    double initial_height_m() const noexcept;
    bool initialized() const noexcept;
    bool segment_faulted() const noexcept;

private:
    bool initialized_ = false;
    bool active_ = false;
    bool finished_ = false;
    bool segment_faulted_ = false;
    bool has_accepted_ = false;
    bool has_update_time_ = false;
    bool update_allowed_at_same_time_ = false;
    bool has_success_ = false;

    std::uint64_t accepted_sequence_ = 0;
    double target_offset_ = 0.0;        ///< 最近接受指令的绝对目标偏移。
    double planned_offset_ = 0.0;       ///< 最近成功提交的轨迹偏移；新段从此处开始。
    double segment_start_offset_ = 0.0;
    double duration_ = 1.0;
    double segment_planned_elapsed_ = 0.0; ///< 最近成功提交的段内时间。
    double segment_tick_time_ = 0.0;       ///< 上一次规划时间评估的外部时刻（保护期暂停）。
    double initialized_time_ = 0.0;
    double last_update_time_ = 0.0;
    double last_success_time_ = 0.0;
    double measured_height_m_ = 0.0;
    BodyHeightStatus last_failure_ = BodyHeightStatus::ok;

    std::array<WheelPosition, 4> initial_wheels_{};
    std::array<double, 8> previous_joint_{};
    std::array<double, 8> previous_velocity_{};
    JointReference last_reference_{};
    JointTrackingController tracker_{};
};

}  // namespace kairtos::wheelleg
