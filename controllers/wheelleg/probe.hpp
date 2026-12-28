#ifndef KAIRTOS_WHEEL_LEG_PROBE_HPP
#define KAIRTOS_WHEEL_LEG_PROBE_HPP

#include <array>
#include <cstdint>

namespace kairtos::wheelleg {

/// 主动探测激励模式；共同使用四轮2rad/s基线并由外部时间推进。
enum class ProbeMode : std::uint8_t {
    steady = 0,                 ///< 四轮稳态基线（被动观测）。
    uniform_acceleration = 1,   ///< 四轮各追加一半sin^2速度增量（普通加减速对照）。
    front_wheel_pulse = 2,      ///< 仅FL/FR追加完整增量（前轮短时主动试探）。
};

/// 波形与执行器目标配置；默认值即第一阶段正式实验基线。
struct ProbeConfig {
    double baseline_speed_rad_s = 2.0; ///< 四轮基线目标角速度，rad/s。
    double amplitude_rad_s = 2.0;      ///< sin^2速度增量幅度A，rad/s。
    double duration_s = 0.4;           ///< 波形持续时间T，s。
    double control_period_s = 0.02;    ///< 控制采样周期，s。
};

/// 一次外部时间驱动的固定容量输出；不含任何摩擦系数读取。
struct ProbeOutput {
    double time_s = 0.0;                          ///< 调用方给定的外部时间，s。
    double elapsed_s = 0.0;                       ///< 相对start_time的时间，s。
    double reference_increment_rad_s = 0.0;       ///< 当前波形速度增量Delta omega，rad/s。
    std::array<double, 4> wheel_speed_rad_s{};    ///< FL/FR/RL/RR目标角速度，rad/s。
    bool active = false;                           ///< 是否处于0<=elapsed<duration活动窗口。
    bool stopped = false;                          ///< 是否被中途stop锁存（reset后清除）。
    bool completed = false;                        ///< 是否已到duration并自动结束。
};

/// 固定容量、无动态分配的探测状态；所有时间由调用方update(time_s)提供。
struct ProbeState {
    ProbeConfig config{};                         ///< 当前已经校验的配置。
    ProbeMode mode = ProbeMode::steady;           ///< 当前策略。
    bool active = false;                          ///< 是否已start且仍在波形活动窗口。
    bool stopped = false;                         ///< 中途停止标志。
    bool completed = false;                       ///< 正常到时标志。
    double start_time_s = 0.0;                    ///< 外部起始时间，s。
};

/// @return 模式的可读名称；未知值返回"unknown"。
const char* probe_mode_name(ProbeMode mode) noexcept;

/// @return 配置基线/幅值/时长/控制周期是否全部有限且满足范围。
bool probe_config_valid(const ProbeConfig& config) noexcept;

/// 校验并设置配置；成功会reset运行状态，失败保持原配置和状态不变。
bool probe_configure(ProbeState& state, const ProbeConfig& config) noexcept;

/// 设置模式；不改变配置、活动标志或外部时间原点。
void probe_set_mode(ProbeState& state, ProbeMode mode) noexcept;

/// 清零活动/停止/完成标志与起始时间，保留配置和模式。
void probe_reset(ProbeState& state) noexcept;

/// 以调用方外部时间start；时间有限则允许从任意起点开始波形。
bool probe_start(ProbeState& state, double start_time_s) noexcept;

/// 中途停止：活动标志清零、停止标志置位；update仅输出基线速度。
void probe_stop(ProbeState& state) noexcept;

/// 外部时间驱动一次；不读墙钟、不读MuJoCo摩擦系数、不分配内存。
ProbeOutput probe_update(ProbeState& state, double time_s) noexcept;

/// 便利封装：持有固定ProbeState，禁止隐式拷贝运行历史干扰。
class ProbeGenerator {
public:
    /// @param config 初始配置；非法配置回退到默认配置且状态reset。
    explicit ProbeGenerator(const ProbeConfig& config = ProbeConfig{}) noexcept;
    /// @return 当前配置只读引用。
    const ProbeConfig& config() const noexcept;
    /// @return 当前模式。
    ProbeMode mode() const noexcept;
    /// @return 当前固定状态只读引用。
    const ProbeState& state() const noexcept;
    /// @param config 待校验配置；成功reset。
    /// @return 配置合法且已应用。
    bool configure(const ProbeConfig& config) noexcept;
    /// @param mode 目标策略。
    void set_mode(ProbeMode mode) noexcept;
    /// 清除运行历史，保留配置/模式。
    void reset() noexcept;
    /// @param start_time_s 外部起始时间，单位s。
    /// @return 时间有限且成功start。
    bool start(double start_time_s) noexcept;
    /// 中途停止并保持停止到reset/start。
    void stop() noexcept;
    /// @param time_s 外部时间，单位s。
    /// @return 当前四轮目标及状态。
    ProbeOutput update(double time_s) noexcept;

private:
    ProbeState state_{};
};

}  // namespace kairtos::wheelleg

#endif
