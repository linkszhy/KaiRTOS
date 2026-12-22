#include "controllers/wheelleg/velocity.hpp"
#include "kairtos/wheelleg_velocity.h"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>

namespace {

using kairtos::wheelleg::Action;
using kairtos::wheelleg::Config;
using kairtos::wheelleg::Diagnostics;
using kairtos::wheelleg::Observation;

int failures = 0;

/// @brief 记录一条测试断言，失败时打印消息并累计失败数。
/// @param condition 断言条件；false 表示失败。
/// @param message 失败时输出的人类可读说明。
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/// @brief 判断两个浮点数是否在给定容差内相等。
/// @param actual 实际值。
/// @param expected 期望值。
/// @param tolerance 允许的绝对误差，默认 1e-12。
/// @return 绝对误差不超过容差时返回 true。
bool close(double actual, double expected, double tolerance = 1e-12) {
    return std::abs(actual - expected) <= tolerance;
}

/// @brief 比较两个动作的 12 个腿目标和 4 个轮目标是否逐项相等。
/// @param left 第一个动作。
/// @param right 第二个动作。
/// @return 所有字段都在默认浮点容差内相等时返回 true。
bool action_equals(const Action& left, const Action& right) {
    for (std::size_t i = 0; i < kairtos::wheelleg::kLegJointCount; ++i) {
        if (!close(left.leg_rad[i], right.leg_rad[i])) {
            return false;
        }
    }
    for (std::size_t i = 0; i < kairtos::wheelleg::kWheelCount; ++i) {
        if (!close(left.wheel_rad_s[i], right.wheel_rad_s[i])) {
            return false;
        }
    }
    return true;
}

/// @brief 验证默认配置、默认站姿以及零指令下的前馈/反馈/饱和诊断。
void test_defaults_and_stance() {
    const Config cfg = kairtos::wheelleg::default_config();
    check(kairtos::wheelleg::valid_config(cfg), "默认配置必须有效");
    check(close(cfg.radius_m, 0.10), "默认轮半径");
    check(close(cfg.wheel_limit_rad_s, 13.0), "默认轮速上限");
    for (std::size_t i = 0; i < kairtos::wheelleg::kLegJointCount; ++i) {
        check(
            close(cfg.stance_rad[i], kairtos::wheelleg::kDefaultStanceRad[i]),
            "默认站姿关节"
        );
    }

    Action action{};
    Diagnostics diagnostics{};
    const Observation stopped{0.0};
    check(
        kairtos::wheelleg::evaluate(cfg, stopped, 0.0, action, &diagnostics),
        "零指令应当可计算"
    );
    for (std::size_t i = 0; i < kairtos::wheelleg::kLegJointCount; ++i) {
        check(close(action.leg_rad[i], cfg.stance_rad[i]), "零指令保持默认站姿");
    }
    for (std::size_t i = 0; i < kairtos::wheelleg::kWheelCount; ++i) {
        check(close(action.wheel_rad_s[i], 0.0), "零指令轮速为零");
    }
    check(close(diagnostics.feedforward_rad_s, 0.0), "零指令前馈为零");
    check(close(diagnostics.feedback_rad_s, 0.0), "零误差反馈为零");
    check(!diagnostics.wheel_saturated, "零指令不应报告饱和");
}

/// @brief 验证已跟踪、低速正误差和倒车三种情况下的前馈 + 反馈计算。
void test_velocity_law() {
    Config cfg = kairtos::wheelleg::default_config();
    cfg.kp = 2.0;
    cfg.correction_limit_rad_s = 2.0;
    cfg.wheel_limit_rad_s = 13.0;
    Action action{};
    Diagnostics diagnostics{};

    // 已跟踪上目标时只剩前馈：omega_cmd = v_target / R。
    Observation matched{0.2};
    check(
        kairtos::wheelleg::evaluate(cfg, matched, 0.2, action, &diagnostics),
        "前馈工况应当可计算"
    );
    check(close(diagnostics.feedforward_rad_s, 2.0), "前馈 v/R");
    check(close(diagnostics.feedback_rad_s, 0.0), "速度相等时反馈为零");
    check(close(action.wheel_rad_s[0], 2.0), "前馈结果写入轮目标");
    for (std::size_t i = 0; i < kairtos::wheelleg::kWheelCount; ++i) {
        check(close(action.wheel_rad_s[i], 2.0), "四个轮共享直行速度目标");
    }

    // 实际速度低于目标时反馈为正，总轮速目标为前馈与反馈之和。
    Observation slow{0.1};
    check(
        kairtos::wheelleg::evaluate(cfg, slow, 0.2, action, &diagnostics),
        "正向误差工况应当可计算"
    );
    check(close(diagnostics.feedforward_rad_s, 2.0), "正向误差前馈");
    check(close(diagnostics.feedback_rad_s, 0.2), "正向误差 Kp*(v_target-v_actual)");
    check(close(diagnostics.unsaturated_wheel_rad_s, 2.2), "限幅前轮速");
    check(close(action.wheel_rad_s[2], 2.2), "前馈与反馈相加");

    // 实际速度高于目标时反馈为负；倒车指令两侧符号同时翻转。
    Observation fast{-0.1};
    check(
        kairtos::wheelleg::evaluate(cfg, fast, -0.2, action, &diagnostics),
        "倒车工况应当可计算"
    );
    check(close(diagnostics.feedforward_rad_s, -2.0), "倒车前馈符号");
    check(close(diagnostics.feedback_rad_s, -0.2), "倒车反馈符号");
    check(close(action.wheel_rad_s[3], -2.2), "倒车轮速目标");
}

/// @brief 验证反馈校正限幅、最终轮速上下限和纯前馈消融配置。
void test_limits_and_diagnostics() {
    Config cfg = kairtos::wheelleg::default_config();
    cfg.kp = 100.0;
    cfg.correction_limit_rad_s = 0.5;
    cfg.wheel_limit_rad_s = 13.0;
    Action action{};
    Diagnostics diagnostics{};
    const Observation stopped{0.0};

    // 反馈先被单独限幅；此时总轮速未触及最终轮速上限。
    check(
        kairtos::wheelleg::evaluate(cfg, stopped, 0.2, action, &diagnostics),
        "反馈限幅工况应当可计算"
    );
    check(close(diagnostics.feedback_rad_s, 0.5), "正反馈校正限幅");
    check(close(action.wheel_rad_s[0], 2.5), "校正限幅后前馈仍保留");
    check(close(diagnostics.unsaturated_wheel_rad_s, 2.5), "未饱和轮速诊断");
    check(!diagnostics.wheel_saturated, "未触及最终轮速上限不应报告饱和");

    // 最终轮速目标在两个方向都必须被限制。
    cfg.kp = 0.0;
    check(
        kairtos::wheelleg::evaluate(cfg, stopped, 2.0, action, &diagnostics),
        "正轮速限幅工况应当可计算"
    );
    check(close(action.wheel_rad_s[0], 13.0), "正轮速上限");
    check(close(diagnostics.unsaturated_wheel_rad_s, 20.0), "保留限幅前诊断");
    check(diagnostics.wheel_saturated, "正轮速限幅标志");
    check(
        kairtos::wheelleg::evaluate(cfg, stopped, -2.0, action, &diagnostics),
        "负轮速限幅工况应当可计算"
    );
    check(close(action.wheel_rad_s[0], -13.0), "负轮速下限");
    check(diagnostics.wheel_saturated, "负轮速限幅标志");

    // kp=0 是允许的纯前馈消融配置；负校正限幅不是合法配置。
    cfg.correction_limit_rad_s = 0.0;
    check(
        kairtos::wheelleg::evaluate(cfg, stopped, 0.2, action, &diagnostics),
        "Kp=0 且零校正上限是合法的最简纯前馈配置"
    );
    check(close(action.wheel_rad_s[0], 2.0), "纯前馈仍按 v/R 输出");
    cfg.correction_limit_rad_s = -0.1;
    check(!kairtos::wheelleg::valid_config(cfg), "负校正上限必须拒绝");
}

/// @brief 验证 NaN、无穷和无效物理参数被拒绝，且失败时不写输出。
void test_invalid_inputs() {
    const Config valid_cfg = kairtos::wheelleg::default_config();
    const Observation valid_obs{0.0};

    Action untouched{};
    untouched.leg_rad[0] = 123.0;
    untouched.wheel_rad_s[0] = 456.0;
    const Action sentinel = untouched;
    Diagnostics diagnostics{};
    diagnostics.feedforward_rad_s = 789.0;
    const Diagnostics diagnostics_sentinel = diagnostics;

    check(
        !kairtos::wheelleg::evaluate(
            valid_cfg, Observation{std::numeric_limits<double>::quiet_NaN()},
            0.0, untouched, &diagnostics),
        "NaN 观测必须拒绝"
    );
    check(
        !kairtos::wheelleg::evaluate(
            valid_cfg, valid_obs, std::numeric_limits<double>::infinity(),
            untouched, &diagnostics),
        "无穷目标必须拒绝"
    );
    check(action_equals(untouched, sentinel), "失败时不得修改动作");
    check(
        close(diagnostics.feedforward_rad_s, diagnostics_sentinel.feedforward_rad_s),
        "失败时不得修改诊断量"
    );

    const double bad_values[] = {
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };
    for (double bad : bad_values) {
        Config cfg = valid_cfg;
        cfg.radius_m = bad;
        check(!kairtos::wheelleg::valid_config(cfg), "非有限轮半径必须拒绝");
        cfg = valid_cfg;
        cfg.kp = bad;
        check(!kairtos::wheelleg::valid_config(cfg), "非有限 Kp 必须拒绝");
        cfg = valid_cfg;
        cfg.correction_limit_rad_s = bad;
        check(!kairtos::wheelleg::valid_config(cfg), "非有限校正上限必须拒绝");
        cfg = valid_cfg;
        cfg.wheel_limit_rad_s = bad;
        check(!kairtos::wheelleg::valid_config(cfg), "非有限轮速上限必须拒绝");
        cfg = valid_cfg;
        cfg.stance_rad[11] = bad;
        check(!kairtos::wheelleg::valid_config(cfg), "非有限站姿必须拒绝");
    }

    Config cfg = valid_cfg;
    cfg.radius_m = 0.0;
    check(!kairtos::wheelleg::valid_config(cfg), "零轮半径必须拒绝");
    cfg = valid_cfg;
    cfg.radius_m = -0.1;
    check(!kairtos::wheelleg::valid_config(cfg), "负轮半径必须拒绝");
    cfg = valid_cfg;
    cfg.kp = -1.0;
    check(!kairtos::wheelleg::valid_config(cfg), "负 Kp 必须拒绝");
    cfg = valid_cfg;
    cfg.wheel_limit_rad_s = 0.0;
    check(!kairtos::wheelleg::valid_config(cfg), "零轮速上限必须拒绝");
}

/// @brief 验证有限输入造成的中间运算溢出被拒绝，且输出缓冲区保持不变。
void test_overflow_is_rejected() {
    Config cfg = kairtos::wheelleg::default_config();
    // 构造一个哨兵动作，稍后用它确认失败调用没有写入任何字段。
    const Action sentinel = [] {
        Action value{};
        value.leg_rad[0] = 42.0;
        return value;
    }();
    Action action = sentinel;
    Diagnostics diagnostics{};
    diagnostics.feedback_rad_s = 99.0;

    // 有限输入也可能在 v/R 时溢出；控制器必须返回失败而不是传播 inf。
    cfg.radius_m = std::numeric_limits<double>::min();
    check(
        !kairtos::wheelleg::evaluate(
            cfg, Observation{0.0}, std::numeric_limits<double>::max(),
            action, &diagnostics),
        "前馈运算溢出必须拒绝"
    );
    check(action_equals(action, sentinel), "溢出失败时动作保持不变");
    check(close(diagnostics.feedback_rad_s, 99.0), "溢出失败时诊断量保持不变");

    cfg = kairtos::wheelleg::default_config();
    cfg.kp = std::numeric_limits<double>::max();
    check(
        !kairtos::wheelleg::evaluate(
            cfg, Observation{-std::numeric_limits<double>::max()},
            std::numeric_limits<double>::max(), action, &diagnostics),
        "误差/反馈运算溢出必须拒绝"
    );
}

/// @brief 用带可选诊断指针的参数调用 C ABI，减少各断言的重复代码。
/// @param cfg C ABI 格式的控制器配置。
/// @param obs C ABI 格式的观测。
/// @param target 目标车身前进速度，单位为 m/s。
/// @param action 动作输出缓冲区。
/// @param diagnostics 可选诊断输出；默认只验证动作。
/// @return C ABI 状态码。
int c_status(
    const WheelLegVelocityConfig& cfg,
    const WheelLegVelocityObservation& obs,
    double target,
    WheelLegVelocityAction& action,
    WheelLegVelocityDiagnostics* diagnostics = nullptr
) {
    return wheelleg_velocity_compute_detailed(
        &cfg, &obs, target, &action, diagnostics);
}

/// @brief 验证 C ABI 的版本、默认配置、正常计算、各类错误码和失败不改输出。
void test_c_abi() {
    check(wheelleg_velocity_abi_version() == 1U, "C ABI 版本");
    WheelLegVelocityConfig cfg{};
    WheelLegVelocityObservation obs{};
    WheelLegVelocityAction action{};
    WheelLegVelocityDiagnostics diagnostics{};

    check(
        wheelleg_velocity_default_config(&cfg) == WHEEL_LEG_VELOCITY_OK,
        "C ABI 默认配置成功"
    );
    check(
        wheelleg_velocity_default_config(nullptr) ==
            WHEEL_LEG_VELOCITY_INVALID_ARGUMENT,
        "C ABI 默认配置空指针"
    );
    check(
        wheelleg_velocity_compute(nullptr, &obs, 0.0, &action) ==
            WHEEL_LEG_VELOCITY_INVALID_ARGUMENT,
        "C ABI 计算空配置"
    );
    check(
        c_status(cfg, obs, 0.0, action) == WHEEL_LEG_VELOCITY_OK,
        "C ABI 计算成功"
    );
    check(
        wheelleg_velocity_compute(&cfg, nullptr, 0.0, &action) ==
            WHEEL_LEG_VELOCITY_INVALID_ARGUMENT,
        "C ABI 计算空观测"
    );
    check(
        wheelleg_velocity_compute(&cfg, &obs, 0.0, nullptr) ==
            WHEEL_LEG_VELOCITY_INVALID_ARGUMENT,
        "C ABI 计算空输出"
    );

    obs.vx_mps = 0.1;
    diagnostics.wheel_saturated = 555;
    check(
        c_status(cfg, obs, 0.2, action, &diagnostics) == WHEEL_LEG_VELOCITY_OK,
        "C ABI 带诊断计算成功"
    );
    check(close(action.wheel_rad_s[0], 2.2), "C ABI 结果与核心公式一致");
    check(close(diagnostics.feedforward_rad_s, 2.0), "C ABI 前馈诊断");
    check(close(diagnostics.feedback_rad_s, 0.2), "C ABI 反馈诊断");
    check(diagnostics.wheel_saturated == 0, "C ABI 饱和标志为普通 int");
    check(
        wheelleg_velocity_compute(&cfg, &obs, 0.2, &action) ==
            WHEEL_LEG_VELOCITY_OK,
        "C ABI 最简入口成功"
    );

    WheelLegVelocityAction sentinel{};
    sentinel.leg_rad[3] = 321.0;
    WheelLegVelocityAction untouched = sentinel;
    obs.vx_mps = std::numeric_limits<double>::quiet_NaN();
    check(
        c_status(cfg, obs, 0.2, untouched, &diagnostics) ==
            WHEEL_LEG_VELOCITY_INVALID_OBSERVATION,
        "C ABI 非法观测状态"
    );
    check(untouched.leg_rad[3] == 321.0, "C ABI 失败不写动作");

    obs.vx_mps = 0.0;
    check(
        c_status(cfg, obs, std::numeric_limits<double>::infinity(), untouched) ==
            WHEEL_LEG_VELOCITY_INVALID_TARGET,
        "C ABI 非法目标状态"
    );

    cfg.radius_m = 0.0;
    check(
        c_status(cfg, obs, 0.2, untouched) == WHEEL_LEG_VELOCITY_INVALID_CONFIG,
        "C ABI 非法配置状态"
    );

    cfg = WheelLegVelocityConfig{};
    wheelleg_velocity_default_config(&cfg);
    cfg.radius_m = std::numeric_limits<double>::min();
    check(
        c_status(
            cfg, obs, std::numeric_limits<double>::max(), untouched) ==
            WHEEL_LEG_VELOCITY_NUMERIC_OVERFLOW,
        "C ABI 数值溢出状态"
    );
}

}  // namespace

/// @brief 运行全部轮腿 C++ 控制器测试，并用进程退出码报告是否失败。
/// @return 全部断言通过返回 0，否则返回 1。
int main() {
    test_defaults_and_stance();
    test_velocity_law();
    test_limits_and_diagnostics();
    test_invalid_inputs();
    test_overflow_is_rejected();
    test_c_abi();

    if (failures != 0) {
        std::fprintf(stderr, "FAIL: %d wheelleg controller assertion(s)\n", failures);
        return 1;
    }
    std::printf(
        "PASS wheelleg C++ controller / feedforward, feedback, limits, validation, C ABI\n"
    );
    return 0;
}
