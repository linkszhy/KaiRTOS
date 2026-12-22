#include "kairtos/wheelleg_velocity.h"

#include "controllers/wheelleg/velocity.hpp"

#include <array>
#include <cmath>
#include <cstdint>

namespace {

using kairtos::wheelleg::Action;
using kairtos::wheelleg::Config;
using kairtos::wheelleg::Diagnostics;
using kairtos::wheelleg::Observation;

/// @brief 把 C ABI 配置逐字段复制为 C++ 核心配置。
/// @param source 调用者传入的 C 结构体，不会被本函数修改。
/// @return 与 source 字段值相同、可直接交给核心 evaluate 的 C++ 配置。
Config to_cpp_config(const WheelLegVelocityConfig& source) noexcept {
    Config cfg{};
    cfg.radius_m = source.radius_m;
    cfg.kp = source.kp;
    cfg.correction_limit_rad_s = source.correction_limit_rad_s;
    cfg.wheel_limit_rad_s = source.wheel_limit_rad_s;
    for (std::size_t i = 0; i < kairtos::wheelleg::kLegJointCount; ++i) {
        cfg.stance_rad[i] = source.stance_rad[i];
    }
    return cfg;
}

/// @brief 把 C++ 核心配置复制为 C ABI 结构体。
/// @param source 默认配置或 C++ 核心使用的只读配置。
/// @return 填满标量和 12 个站姿关节的 C 结构体，供 Python/固件读取。
WheelLegVelocityConfig from_cpp_config(const Config& source) noexcept {
    WheelLegVelocityConfig cfg{};
    cfg.radius_m = source.radius_m;
    cfg.kp = source.kp;
    cfg.correction_limit_rad_s = source.correction_limit_rad_s;
    cfg.wheel_limit_rad_s = source.wheel_limit_rad_s;
    for (std::size_t i = 0; i < kairtos::wheelleg::kLegJointCount; ++i) {
        cfg.stance_rad[i] = source.stance_rad[i];
    }
    return cfg;
}

/// @brief 把 C++ 动作复制到调用者的输出结构体。
/// @param source 核心计算成功得到的 12 腿 + 4 轮目标。
/// @param target 调用者提供的输出缓冲区，本函数只在其上写入。
void copy_action(const Action& source, WheelLegVelocityAction& target) noexcept {
    for (std::size_t i = 0; i < kairtos::wheelleg::kLegJointCount; ++i) {
        target.leg_rad[i] = source.leg_rad[i];
    }
    for (std::size_t i = 0; i < kairtos::wheelleg::kWheelCount; ++i) {
        target.wheel_rad_s[i] = source.wheel_rad_s[i];
    }
}

/// @brief 在进入核心计算前分类检查 C ABI 输入。
/// @param cfg 已转换为 C++ 类型的配置。
/// @param obs 已转换为 C++ 类型的观测。
/// @param target 调用者请求的目标速度，单位为 m/s。
/// @return 输入合法时为 OK；否则返回对应的配置、观测或目标错误码。
int status_for(const Config& cfg, const Observation& obs, double target) noexcept {
    if (!kairtos::wheelleg::valid_config(cfg)) {
        return WHEEL_LEG_VELOCITY_INVALID_CONFIG;
    }
    if (!std::isfinite(obs.vx_mps)) {
        return WHEEL_LEG_VELOCITY_INVALID_OBSERVATION;
    }
    if (!std::isfinite(target)) {
        return WHEEL_LEG_VELOCITY_INVALID_TARGET;
    }
    // 有限但过大的输入可能在中间运算溢出；核心 evaluate 会再次检查并拒绝。
    return WHEEL_LEG_VELOCITY_OK;
}

}  // namespace

extern "C" {

/// @brief 返回当前 C ABI 的版本号。
/// @return 本实现对应的整数版本 1；布局或调用约定变化时必须递增。
uint32_t wheelleg_velocity_abi_version(void) {
    return 1U;
}

/// @brief 用 C++ 核心默认值填充调用者的配置结构体。
/// @param cfg 调用者提供的输出指针，不能为空。
/// @return 成功返回 WHEEL_LEG_VELOCITY_OK；空指针返回 INVALID_ARGUMENT。
int wheelleg_velocity_default_config(WheelLegVelocityConfig* cfg) {
    if (cfg == nullptr) {
        return WHEEL_LEG_VELOCITY_INVALID_ARGUMENT;
    }
    *cfg = from_cpp_config(kairtos::wheelleg::default_config());
    return WHEEL_LEG_VELOCITY_OK;
}

/// @brief 通过 C ABI 计算控制动作，并可同时返回诊断量。
/// @param cfg 只读配置指针；必须包含合法的轮半径、增益、限幅和站姿。
/// @param obs 只读观测指针；当前只读取车身前进速度 vx_mps。
/// @param target_vx_mps 目标车身前进速度，单位为 m/s。
/// @param action 调用者提供的动作输出缓冲区，不能为空；失败时保持不变。
/// @param diagnostics 可选诊断输出；为 NULL 时只计算动作，失败时保持不变。
/// @return OK 或非零错误状态码；任何非零返回都不表示动作已更新。
int wheelleg_velocity_compute_detailed(
    const WheelLegVelocityConfig* cfg,
    const WheelLegVelocityObservation* obs,
    double target_vx_mps,
    WheelLegVelocityAction* action,
    WheelLegVelocityDiagnostics* diagnostics
) {
    if (cfg == nullptr || obs == nullptr || action == nullptr) {
        return WHEEL_LEG_VELOCITY_INVALID_ARGUMENT;
    }

    const Config cpp_cfg = to_cpp_config(*cfg);
    const Observation cpp_obs{obs->vx_mps};
    const int status = status_for(cpp_cfg, cpp_obs, target_vx_mps);
    if (status != WHEEL_LEG_VELOCITY_OK) {
        return status;
    }

    Action cpp_action{};
    Diagnostics cpp_diagnostics{};
    if (!kairtos::wheelleg::evaluate(
            cpp_cfg, cpp_obs, target_vx_mps, cpp_action, &cpp_diagnostics)) {
        return WHEEL_LEG_VELOCITY_NUMERIC_OVERFLOW;
    }

    copy_action(cpp_action, *action);
    if (diagnostics != nullptr) {
        diagnostics->feedforward_rad_s = cpp_diagnostics.feedforward_rad_s;
        diagnostics->feedback_rad_s = cpp_diagnostics.feedback_rad_s;
        diagnostics->unsaturated_wheel_rad_s =
            cpp_diagnostics.unsaturated_wheel_rad_s;
        diagnostics->wheel_saturated = cpp_diagnostics.wheel_saturated ? 1 : 0;
    }
    return WHEEL_LEG_VELOCITY_OK;
}

/// @brief 不返回诊断量的最简 C ABI 计算入口。
/// @param cfg 只读配置指针。
/// @param obs 只读观测指针。
/// @param target_vx_mps 目标车身前进速度，单位为 m/s。
/// @param action 调用者提供的动作输出缓冲区；失败时保持不变。
/// @return 与 wheelleg_velocity_compute_detailed 相同的状态码。
int wheelleg_velocity_compute(
    const WheelLegVelocityConfig* cfg,
    const WheelLegVelocityObservation* obs,
    double target_vx_mps,
    WheelLegVelocityAction* action
) {
    return wheelleg_velocity_compute_detailed(
        cfg, obs, target_vx_mps, action, nullptr);
}

}  // extern "C"
