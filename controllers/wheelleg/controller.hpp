#pragma once

#include <cstdint>

#include "controllers/wheelleg/motion_command.hpp"
#include "controllers/wheelleg/robot_action.hpp"
#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_state.hpp"

namespace kairtos::wheelleg {

/// 统一控制结果码；非零返回时 Controller 不会写入本次 RobotAction。
enum class ControlStatus : std::uint8_t {
    ok = 0,                   ///< 计算成功，动作已更新。
    invalid_config = 1,       ///< RobotConfig 参数/模式/长度不合法。
    invalid_state = 2,        ///< 状态 valid=false、长度不符或包含非有限值。
    stale_observation = 3,    ///< 状态年龄超过 RobotConfig::observation_timeout_s。
    invalid_command = 4,      ///< 运动指令包含非有限值。
    unsupported_command = 5,  ///< 当前控制器不支持该模式、横向速度或偏航请求。
    numeric_error = 6,        ///< 中间计算产生非有限值。
    invalid_argument = 7,     ///< C ABI 遇到空句柄或空必需指针。
};

/// 把控制结果码转换为稳定的可读英文名称，便于日志与测试断言。
/// @param status 待转换的控制结果码。
/// @return 静态字符串，不需要释放。
inline constexpr const char* control_status_name(ControlStatus status) noexcept {
    switch (status) {
        case ControlStatus::ok: return "ok";
        case ControlStatus::invalid_config: return "invalid_config";
        case ControlStatus::invalid_state: return "invalid_state";
        case ControlStatus::stale_observation: return "stale_observation";
        case ControlStatus::invalid_command: return "invalid_command";
        case ControlStatus::unsupported_command: return "unsupported_command";
        case ControlStatus::numeric_error: return "numeric_error";
        case ControlStatus::invalid_argument: return "invalid_argument";
    }
    return "unknown_status";
}

/// 所有轮腿控制算法实现的最小同步接口；update 内不得动态分配内存。
class Controller {
public:
    /// 允许通过基类指针释放具体控制器。
    virtual ~Controller() noexcept = default;

    /// 清除控制器内部诊断/滤波/积分状态；新实验开始前调用。
    virtual void reset() noexcept = 0;

    /// 根据状态、运动指令和本体配置生成一份执行器动作。
    /// @param state 当前估计状态，可带观测年龄。
    /// @param command 上层运动指令。
    /// @param config 机器人本体、执行器和控制参数。
    /// @param action 成功时写入动作；失败时保持不变。
    /// @return 统一控制结果码。
    virtual ControlStatus update(
        const RobotState& state,
        const MotionCommand& command,
        const RobotConfig& config,
        RobotAction& action
    ) noexcept = 0;
};

}  // namespace kairtos::wheelleg
