#include "controllers/wheelleg/velocity.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kairtos::wheelleg {
namespace {

/// @brief 判断一个 double 是否为有限值。
/// @param value 待检查的数值。
/// @return 不是 NaN 且不是正负无穷时返回 true。
bool finite(double value) noexcept {
    return std::isfinite(value) != 0;
}

}  // namespace

/// @brief 用当前轮腿模型的默认参数填满一份 Config。
/// @return 采用仓库内训练模型轮半径、轮速上限、默认 Kp 和站姿的配置。
Config default_config() noexcept {
    Config cfg{};
    cfg.radius_m = kDefaultWheelRadiusM;
    cfg.kp = kDefaultVelocityKp;
    cfg.correction_limit_rad_s = kDefaultCorrectionLimitRadS;
    cfg.wheel_limit_rad_s = kDefaultWheelLimitRadS;
    for (std::size_t i = 0; i < kLegJointCount; ++i) {
        cfg.stance_rad[i] = kDefaultStanceRad[i];
    }
    return cfg;
}

/// @brief 检查配置中的物理与数学约束。
/// @param cfg 待检查的配置；重点拒绝 NaN、无穷、非正半径/轮速上限和负增益。
/// @return 所有标量有限且数值范围合法时返回 true，否则返回 false。
bool valid_config(const Config& cfg) noexcept {
    if (!finite(cfg.radius_m) || cfg.radius_m <= 0.0 ||
        !finite(cfg.kp) || cfg.kp < 0.0 ||
        !finite(cfg.correction_limit_rad_s) || cfg.correction_limit_rad_s < 0.0 ||
        !finite(cfg.wheel_limit_rad_s) || cfg.wheel_limit_rad_s <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < kLegJointCount; ++i) {
        if (!finite(cfg.stance_rad[i])) {
            return false;
        }
    }
    return true;
}

/// @brief 执行一次前馈 + 比例反馈的速度控制计算。
/// @param cfg 只读的物理参数、增益、限幅与默认站姿。
/// @param obs 控制器看到的车身前进速度，通常来自带延迟的观测帧。
/// @param target_vx_mps 目标车身前进速度，单位为 m/s。
/// @param out 成功时写入 12 个腿目标与 4 个轮目标；失败时保持不变。
/// @param diagnostics 可选诊断输出；成功时写入限幅前后的中间量，失败时保持不变。
/// @return 输入合法且全部中间运算有限时返回 true；否则返回 false。
bool evaluate(
    const Config& cfg,
    const Observation& obs,
    double target_vx_mps,
    Action& out,
    Diagnostics* diagnostics
) noexcept {
    // 先完成全部校验，再写临时结果；失败路径不能留下半更新的动作。
    if (!valid_config(cfg) || !finite(obs.vx_mps) || !finite(target_vx_mps)) {
        return false;
    }

    const double feedforward_rad_s = target_vx_mps / cfg.radius_m;
    const double error_mps = target_vx_mps - obs.vx_mps;
    if (!finite(feedforward_rad_s) || !finite(error_mps)) {
        return false;
    }

    const double raw_feedback_rad_s = cfg.kp * error_mps;
    if (!finite(raw_feedback_rad_s)) {
        return false;
    }
    // 先限制反馈对前馈的修正幅度，再限制最终轮速目标。
    const double feedback_rad_s = std::clamp(
        raw_feedback_rad_s,
        -cfg.correction_limit_rad_s,
        cfg.correction_limit_rad_s
    );
    const double unsaturated_wheel_rad_s = feedforward_rad_s + feedback_rad_s;
    if (!finite(unsaturated_wheel_rad_s)) {
        return false;
    }
    const double wheel_command_rad_s = std::clamp(
        unsaturated_wheel_rad_s,
        -cfg.wheel_limit_rad_s,
        cfg.wheel_limit_rad_s
    );
    if (!finite(wheel_command_rad_s)) {
        return false;
    }

    Action result{};
    for (std::size_t i = 0; i < kLegJointCount; ++i) {
        result.leg_rad[i] = cfg.stance_rad[i];
    }
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        result.wheel_rad_s[i] = wheel_command_rad_s;
    }

    out = result;
    if (diagnostics != nullptr) {
        diagnostics->feedforward_rad_s = feedforward_rad_s;
        diagnostics->feedback_rad_s = feedback_rad_s;
        diagnostics->unsaturated_wheel_rad_s = unsaturated_wheel_rad_s;
        diagnostics->wheel_saturated =
            unsaturated_wheel_rad_s < -cfg.wheel_limit_rad_s ||
            unsaturated_wheel_rad_s > cfg.wheel_limit_rad_s;
    }
    return true;
}

/// @brief 仅返回动作的最简控制入口。
/// @param cfg 只读的控制器配置。
/// @param obs 当前可用的车身速度观测。
/// @param target_vx_mps 目标车身前进速度，单位为 m/s。
/// @param out 成功时写入动作；失败时保持不变。
/// @return evaluate 的计算结果；该入口不输出诊断量。
bool compute(
    const Config& cfg,
    const Observation& obs,
    double target_vx_mps,
    Action& out
) noexcept {
    return evaluate(cfg, obs, target_vx_mps, out, nullptr);
}

}  // namespace kairtos::wheelleg
