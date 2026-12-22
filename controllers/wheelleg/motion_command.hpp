#pragma once

#include <array>
#include <cstdint>

namespace kairtos::wheelleg {

/// 上层运动模式；底层宽度与 C ABI 的 uint32_t 一致，避免高位被截成合法模式。
enum class MotionMode : std::uint32_t {
    idle = 0,          ///< 无运动请求，速度控制器输出零速/站姿。
    body_velocity = 1,  ///< 机体系速度请求，当前只支持 x 向前速度。
};

/// 上层运动指令，与具体执行器及控制算法解耦。
struct MotionCommand {
    std::uint64_t sequence = 0;       ///< 指令序号，便于动作与指令追溯。
    MotionMode mode = MotionMode::idle;  ///< 运动模式。
    std::array<double, 3> body_velocity_mps{};  ///< 机体系目标速度 xyz，单位 m/s。
    double yaw_rate_rad_s = 0.0;      ///< 偏航角速度前馈请求，单位 rad/s；当前速度控制器要求为 0。
    bool emergency_stop = false;      ///< 急停请求：true 时速度控制器输出零轮速并保持站姿。
};

/// 构造仅包含向前速度的最小运动指令，其余分量保持为零。
/// @param forward_velocity_mps 机体系 x 向目标速度，单位 m/s。
/// @param sequence 指令序号。
/// @return 填好的 body_velocity 运动指令。
inline MotionCommand make_body_velocity_command(
    double forward_velocity_mps,
    std::uint64_t sequence = 0
) noexcept {
    MotionCommand command{};
    command.sequence = sequence;
    command.mode = MotionMode::body_velocity;
    command.body_velocity_mps = {forward_velocity_mps, 0.0, 0.0};
    command.yaw_rate_rad_s = 0.0;
    command.emergency_stop = false;
    return command;
}

}  // namespace kairtos::wheelleg
