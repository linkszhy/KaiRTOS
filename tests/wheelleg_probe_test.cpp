#include "controllers/wheelleg/probe.hpp"
#include "kairtos/wheelleg_probe.h"

#include <cmath>
#include <cstdio>
#include <limits>

namespace {
int failures = 0;

/// @brief 记录探测波形断言。
/// @param condition 条件。
/// @param message 失败说明。
/// @param line 调用行。
void expect(bool condition, const char* message, int line) {
    if (!condition) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, message);
        ++failures;
    }
}
#define EXPECT(condition, message) expect((condition), (message), __LINE__)

/// @brief 比较双精度值。
/// @param left 左值。
/// @param right 右值。
/// @param tolerance 容差。
/// @return 差值不超过容差。
bool close(double left, double right, double tolerance = 1e-12) {
    return std::abs(left - right) <= tolerance;
}

/// @brief 测试默认配置/非法配置与原子configure。
void test_config() {
    using namespace kairtos::wheelleg;
    const ProbeConfig defaults{};
    EXPECT(close(defaults.baseline_speed_rad_s, 2.0) &&
           close(defaults.amplitude_rad_s, 2.0) &&
           close(defaults.duration_s, 0.4) &&
           close(defaults.control_period_s, 0.02), "defaults 2/2/.4/.02");
    EXPECT(probe_config_valid(defaults), "defaults valid");
    ProbeState state{};
    EXPECT(probe_configure(state, ProbeConfig{2.5, 2.0, 0.4, 0.02}),
           "valid configure accepted");
    const ProbeConfig bad[] = {
        {-1.0, 2.0, 0.4, 0.02}, {2.0, -1.0, 0.4, 0.02},
        {2.0, 2.0, 0.0, 0.02}, {2.0, 2.0, 0.4, 0.0},
        {std::nan(""), 2.0, 0.4, 0.02},
        {2.0, std::numeric_limits<double>::infinity(), 0.4, 0.02},
    };
    for (const ProbeConfig& candidate : bad) {
        EXPECT(!probe_configure(state, candidate) &&
               close(state.config.baseline_speed_rad_s, 2.5),
               "invalid configure rejected atomically");
    }
}

/// @brief 测试sin²波形边界、三模式与外部时间驱动。
void test_waveform_and_modes() {
    using namespace kairtos::wheelleg;
    ProbeState state{};
    state.config = ProbeConfig{2.0, 2.0, 0.4, 0.02};
    ProbeOutput before = probe_update(state, 7.0);
    EXPECT(!before.active && close(before.reference_increment_rad_s, 0.0) &&
           close(before.wheel_speed_rad_s[0], 2.0), "not started outputs baseline");
    EXPECT(probe_start(state, 7.0), "start at external 7s");
    probe_set_mode(state, ProbeMode::front_wheel_pulse);
    ProbeOutput start = probe_update(state, 7.0);
    ProbeOutput quarter = probe_update(state, 7.1);
    ProbeOutput peak = probe_update(state, 7.2);
    ProbeOutput end = probe_update(state, 7.4);
    ProbeOutput after = probe_update(state, 7.6);
    EXPECT(start.active && close(start.reference_increment_rad_s, 0.0),
           "t=start sin²=0 and active");
    EXPECT(close(quarter.reference_increment_rad_s, 1.0),
           "quarter T amplitude half=1");
    EXPECT(peak.active && close(peak.reference_increment_rad_s, 2.0) &&
           close(peak.wheel_speed_rad_s[0], 4.0) &&
           close(peak.wheel_speed_rad_s[1], 4.0) &&
           close(peak.wheel_speed_rad_s[2], 2.0) &&
           close(peak.wheel_speed_rad_s[3], 2.0),
           "front pulse only FL/FR +A");
    EXPECT(!end.active && end.completed && close(end.reference_increment_rad_s, 0.0),
           "t=T zero and completed");
    EXPECT(!after.active && close(after.wheel_speed_rad_s[0], 2.0),
           "after duration stays baseline");
    probe_reset(state);
    probe_set_mode(state, ProbeMode::uniform_acceleration);
    probe_start(state, 0.0);
    ProbeOutput uniform = probe_update(state, 0.2);
    EXPECT(close(uniform.reference_increment_rad_s, 1.0) &&
           close(uniform.wheel_speed_rad_s[0], 3.0) &&
           close(uniform.wheel_speed_rad_s[3], 3.0) &&
           close(0.5 * uniform.wheel_speed_rad_s[0] * 4.0 -
                 0.5 * 2.0 * 4.0, 2.0),
           "uniform accel each wheel +A/2 total increment sum equals front pulse");
    probe_reset(state);
    probe_set_mode(state, ProbeMode::steady);
    probe_start(state, 0.0);
    ProbeOutput steady = probe_update(state, 0.2);
    EXPECT(steady.active && close(steady.reference_increment_rad_s, 0.0) &&
           close(steady.wheel_speed_rad_s[0], 2.0), "steady baseline all wheels");
}

/// @brief 测试中途stop/reset、两个状态互不污染以及C ABI。
void test_stop_reset_isolation_and_c_api() {
    using namespace kairtos::wheelleg;
    ProbeState first{};
    ProbeState second{};
    first.config = ProbeConfig{};
    second.config = ProbeConfig{};
    probe_set_mode(first, ProbeMode::front_wheel_pulse);
    probe_set_mode(second, ProbeMode::uniform_acceleration);
    probe_start(first, 0.0);
    probe_start(second, 0.0);
    ProbeOutput active = probe_update(first, 0.2);
    ProbeOutput second_active = probe_update(second, 0.2);
    EXPECT(close(active.wheel_speed_rad_s[0], 4.0) &&
           close(second_active.wheel_speed_rad_s[0], 3.0),
           "independent states/modes do not contaminate");
    probe_stop(first);
    ProbeOutput stopped = probe_update(first, 0.2);
    EXPECT(!stopped.active && stopped.stopped &&
           close(stopped.reference_increment_rad_s, 0.0) &&
           close(stopped.wheel_speed_rad_s[0], 2.0), "mid-stop baseline only");
    probe_reset(first);
    ProbeOutput reset = probe_update(first, 0.2);
    EXPECT(!reset.active && !reset.stopped && !reset.completed &&
           close(reset.wheel_speed_rad_s[0], 2.0), "reset clears stopped");
    probe_start(first, 0.2);
    EXPECT(first.active && close(probe_update(first, 0.2).wheel_speed_rad_s[0], 2.0),
           "restart after reset works");
    ProbeGenerator generator;
    generator.set_mode(ProbeMode::front_wheel_pulse);
    generator.start(1.0);
    EXPECT(close(generator.update(1.2).reference_increment_rad_s, 2.0),
           "C++ convenience class works");

    EXPECT(wheelleg_probe_abi_version() == 1U, "C ABI version1");
    WheelLegProbeConfig config{};
    EXPECT(wheelleg_probe_default_config(&config) == 0 &&
           close(config.baseline_speed_rad_s, 2.0), "C default config");
    WheelLegProbeState state{};
    EXPECT(wheelleg_probe_init(&state, &config) == 0, "C init");
    EXPECT(wheelleg_probe_set_mode(
               &state, static_cast<uint32_t>(ProbeMode::front_wheel_pulse)) == 0,
           "C mode");
    EXPECT(wheelleg_probe_start(&state, 10.0) == 0, "C start");
    WheelLegProbeOutput output{};
    EXPECT(wheelleg_probe_update(&state, 10.2, &output) == 0 &&
           output.active == 1U && close(output.reference_increment_rad_s, 2.0) &&
           close(output.wheel_speed_rad_s[0], 4.0), "C update peak");
    EXPECT(wheelleg_probe_stop(&state) == 0 &&
           wheelleg_probe_update(&state, 10.2, &output) == 0 &&
           output.stopped == 1U && close(output.wheel_speed_rad_s[0], 2.0),
           "C stop baseline");
    EXPECT(wheelleg_probe_reset(&state) == 0 &&
           wheelleg_probe_update(&state, 10.2, &output) == 0 &&
           output.stopped == 0U, "C reset");
    WheelLegProbeConfig bad{};
    EXPECT(wheelleg_probe_default_config(&bad) == 0 &&
           (bad.amplitude_rad_s = std::nan(""), true) &&
           wheelleg_probe_config_valid(&bad) == 0, "C NaN rejected");
    const auto old = state.mode;
    EXPECT(wheelleg_probe_set_mode(&state, 99U) == 1 && state.mode == old,
           "C invalid mode rejected atomically");
    const auto snapshot = state;
    bad = config;
    bad.duration_s = -0.1;
    EXPECT(wheelleg_probe_configure(&state, &bad) == 1 &&
           state.config.duration_s == snapshot.config.duration_s,
           "C invalid configure preserves state");
    EXPECT(wheelleg_probe_update(
               &state, std::numeric_limits<double>::quiet_NaN(), &output) == 1,
           "C nonfinite time rejected");
}

}  // namespace

/// @return 全部通过0，否则1。
int main() {
    test_config();
    test_waveform_and_modes();
    test_stop_reset_isolation_and_c_api();
    if (failures != 0) {
        std::fprintf(stderr, "probe test failures=%d\n", failures);
        return 1;
    }
    std::printf(
        "PASS probe waveform / steady+uniform+front modes / sin2 endpoints and peak / "
        "external time, mid-stop, reset, isolation / invalid config and C ABI\n");
    return 0;
}
