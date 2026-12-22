#pragma once

#include "controllers/wheelleg/controller.hpp"

namespace kairtos::wheelleg {

/// 新统一接口下的轮腿速度控制诊断，字段含义与旧实现保持一致并增加输入速度。
struct VelocityControlDiagnostics {
    double target_vx_mps = 0.0;            ///< 本次目标车身前进速度，单位 m/s。
    double observed_vx_mps = 0.0;          ///< 状态估计器提供的车身前进速度，单位 m/s。
    double feedforward_rad_s = 0.0;        ///< 前馈轮速，单位 rad/s。
    double feedback_rad_s = 0.0;           ///< 限幅后的比例反馈，单位 rad/s。
    double unsaturated_wheel_rad_s = 0.0;  ///< 前馈 + 反馈、最终限幅前的轮速，单位 rad/s。
    bool wheel_saturated = false;          ///< 最终轮速是否被 wheel_speed_limit_rad_s 限幅。
};

/// 检查 RobotConfig 是否足以运行轮腿速度控制器。
/// @param config 待检查配置；要求 12 或 16 个主动关节，腿位置模式、轮速度模式，参数有限且范围合法。
/// @return 可以运行速度控制器时返回 true，否则返回 false。
bool valid_velocity_config(const RobotConfig& config) noexcept;

/// 检查状态是否可送入实时控制器：有效标记、长度、观测年龄和所有必用字段。
/// @param state 待检查估计状态。
/// @param config 用于核对关节数量与观测超时的配置。
/// @return 控制结果码：ok、invalid_state 或 stale_observation。
ControlStatus validate_velocity_state(
    const RobotState& state,
    const RobotConfig& config
) noexcept;

/// Phase-1 速度控制器的统一接口迁移版本。
///
/// 它实现 Controller::update，不依赖旧 velocity.hpp 的实现、MuJoCo 或动态内存；
/// 输入为已验证的 RobotState + MotionCommand + RobotConfig，输出为 RobotAction。
class VelocityController final : public Controller {
public:
    /// 创建无内部积分/滤波状态的速度控制器。
    VelocityController() noexcept = default;

    /// 清除最近诊断量。
    void reset() noexcept override;

    /// 计算站姿保持、轮速前馈、车身速度反馈、两级限幅和诊断。
    /// @param state 当前估计状态；必须有效且未超过配置的观测超时。
    /// @param command 运动指令；支持 idle、body_velocity（仅 x 向前）与急停。
    /// @param config 12 或 16 自由度机器人本体/执行器/控制配置。
    /// @param action 成功时写入动作；任何失败都保持原值。
    /// @return 统一控制结果码。
    ControlStatus update(
        const RobotState& state,
        const MotionCommand& command,
        const RobotConfig& config,
        RobotAction& action
    ) noexcept override;

    /// 读取最近一次成功 update 的诊断；失败或 reset 后为全零。
    /// @return 当前诊断量的只读引用。
    const VelocityControlDiagnostics& diagnostics() const noexcept {
        return diagnostics_;
    }

private:
    VelocityControlDiagnostics diagnostics_{};  ///< 最近一次成功更新产生的诊断快照。
};

}  // namespace kairtos::wheelleg
