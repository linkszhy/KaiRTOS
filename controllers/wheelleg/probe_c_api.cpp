#include "kairtos/wheelleg_probe.h"

#include <cmath>
#include <limits>

#include "probe.hpp"

namespace {

/// @brief C配置映射为C++配置。
/// @param config C配置。
/// @return 对应C++配置。
kairtos::wheelleg::ProbeConfig to_cpp(const WheelLegProbeConfig& config) noexcept {
    kairtos::wheelleg::ProbeConfig result{};
    result.baseline_speed_rad_s = config.baseline_speed_rad_s;
    result.amplitude_rad_s = config.amplitude_rad_s;
    result.duration_s = config.duration_s;
    result.control_period_s = config.control_period_s;
    return result;
}

/// @brief C++配置映射为C配置。
/// @param config C++配置。
/// @return 对应C配置。
WheelLegProbeConfig to_c(const kairtos::wheelleg::ProbeConfig& config) noexcept {
    return {
        config.baseline_speed_rad_s, config.amplitude_rad_s,
        config.duration_s, config.control_period_s,
    };
}

/// @brief 检查调用方状态已初始化且保留字段合法。
/// @param state 可能为空的C状态。
/// @return 指针非空且magic正确。
bool valid_state(const WheelLegProbeState* state) noexcept {
    return state != nullptr && state->magic == WHEEL_LEG_PROBE_STATE_MAGIC;
}

/// @brief 从C状态恢复C++值类型状态。
/// @param source 已初始化C状态。
/// @return C++状态副本。
kairtos::wheelleg::ProbeState to_cpp_state(
    const WheelLegProbeState& source
) noexcept {
    kairtos::wheelleg::ProbeState state{};
    state.config = to_cpp(source.config);
    state.mode = static_cast<kairtos::wheelleg::ProbeMode>(source.mode);
    state.active = source.active == 1U;
    state.stopped = source.stopped == 1U;
    state.completed = source.completed == 1U;
    state.start_time_s = source.start_time_s;
    return state;
}

/// @brief 将C++状态运行标志写回C状态。
/// @param source C++状态。
/// @param target C状态。
void write_flags(
    const kairtos::wheelleg::ProbeState& source,
    WheelLegProbeState& target
) noexcept {
    target.active = source.active ? 1U : 0U;
    target.stopped = source.stopped ? 1U : 0U;
    target.completed = source.completed ? 1U : 0U;
}

}  // namespace

/// @return C ABI版本。
uint32_t wheelleg_probe_abi_version(void) {
    return WHEEL_LEG_PROBE_ABI_VERSION;
}

/// @param config 输出默认配置。
/// @return 空指针1，否则0。
int wheelleg_probe_default_config(WheelLegProbeConfig* config) {
    if (config == nullptr) {
        return 1;
    }
    *config = to_c(kairtos::wheelleg::ProbeConfig{});
    return 0;
}

/// @param config 待验证配置。
/// @return 合法1，非法/空0。
int wheelleg_probe_config_valid(const WheelLegProbeConfig* config) {
    return config != nullptr &&
        kairtos::wheelleg::probe_config_valid(to_cpp(*config)) ? 1 : 0;
}

/// @param state 输出状态；NULL非法。
/// @param config 输入配置；NULL用默认。
/// @return 成功0，否则1。
int wheelleg_probe_init(
    WheelLegProbeState* state, const WheelLegProbeConfig* config
) {
    if (state == nullptr) {
        return 1;
    }
    const auto defaults = kairtos::wheelleg::ProbeConfig{};
    const auto cpp_config = config == nullptr ? defaults : to_cpp(*config);
    if (!kairtos::wheelleg::probe_config_valid(cpp_config)) {
        return 1;
    }
    *state = {};
    state->magic = WHEEL_LEG_PROBE_STATE_MAGIC;
    state->mode = static_cast<uint32_t>(kairtos::wheelleg::ProbeMode::steady);
    state->config = to_c(cpp_config);
    return 0;
}

/// @param state 已初始化状态。
/// @param config 新配置。
/// @return 成功0，非法1且保持原状态。
int wheelleg_probe_configure(
    WheelLegProbeState* state, const WheelLegProbeConfig* config
) {
    if (!valid_state(state) || config == nullptr ||
        state->mode > static_cast<uint32_t>(
            kairtos::wheelleg::ProbeMode::front_wheel_pulse)) {
        return 1;
    }
    auto cpp_state = to_cpp_state(*state);
    if (!kairtos::wheelleg::probe_configure(cpp_state, to_cpp(*config))) {
        return 1;
    }
    state->config = to_c(cpp_state.config);
    write_flags(cpp_state, *state);
    state->start_time_s = 0.0;
    return 0;
}

/// @param state 已初始化状态。
/// @param mode 0..2。
/// @return 成功0，否则1。
int wheelleg_probe_set_mode(WheelLegProbeState* state, uint32_t mode) {
    if (!valid_state(state) ||
        mode > static_cast<uint32_t>(
            kairtos::wheelleg::ProbeMode::front_wheel_pulse)) {
        return 1;
    }
    state->mode = mode;
    return 0;
}

/// @param state 已初始化状态。
/// @return 成功0，否则1。
int wheelleg_probe_reset(WheelLegProbeState* state) {
    if (!valid_state(state)) {
        return 1;
    }
    auto cpp_state = to_cpp_state(*state);
    kairtos::wheelleg::probe_reset(cpp_state);
    write_flags(cpp_state, *state);
    state->start_time_s = 0.0;
    return 0;
}

/// @param state 已初始化状态。
/// @param start_time_s 外部启动时间。
/// @return 成功0，否则1。
int wheelleg_probe_start(WheelLegProbeState* state, double start_time_s) {
    if (!valid_state(state) || !std::isfinite(start_time_s) ||
        state->mode > static_cast<uint32_t>(
            kairtos::wheelleg::ProbeMode::front_wheel_pulse)) {
        return 1;
    }
    auto cpp_state = to_cpp_state(*state);
    if (!kairtos::wheelleg::probe_start(cpp_state, start_time_s)) {
        return 1;
    }
    write_flags(cpp_state, *state);
    state->start_time_s = cpp_state.start_time_s;
    return 0;
}

/// @param state 已初始化状态。
/// @return 成功0，否则1。
int wheelleg_probe_stop(WheelLegProbeState* state) {
    if (!valid_state(state)) {
        return 1;
    }
    auto cpp_state = to_cpp_state(*state);
    kairtos::wheelleg::probe_stop(cpp_state);
    write_flags(cpp_state, *state);
    return 0;
}

/// @param state 已初始化状态。
/// @param time_s 外部时间。
/// @param output 输出。
/// @return 成功0，否则1且不调用内部更新。
int wheelleg_probe_update(
    WheelLegProbeState* state, double time_s, WheelLegProbeOutput* output
) {
    if (!valid_state(state) || output == nullptr ||
        !std::isfinite(time_s) ||
        state->mode > static_cast<uint32_t>(
            kairtos::wheelleg::ProbeMode::front_wheel_pulse)) {
        return 1;
    }
    auto cpp_state = to_cpp_state(*state);
    const auto result = kairtos::wheelleg::probe_update(cpp_state, time_s);
    write_flags(cpp_state, *state);
    output->time_s = result.time_s;
    output->elapsed_s = result.elapsed_s;
    output->reference_increment_rad_s = result.reference_increment_rad_s;
    for (int index = 0; index < 4; ++index) {
        output->wheel_speed_rad_s[index] = result.wheel_speed_rad_s[index];
    }
    output->active = result.active ? 1U : 0U;
    output->stopped = result.stopped ? 1U : 0U;
    output->completed = result.completed ? 1U : 0U;
    return 0;
}
