#ifndef KAIRTOS_WHEEL_LEG_PROBE_H
#define KAIRTOS_WHEEL_LEG_PROBE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) && defined(WHEEL_LEG_PROBE_BUILD_DLL)
#define WHEEL_LEG_PROBE_API __declspec(dllexport)
#else
#define WHEEL_LEG_PROBE_API
#endif

#define WHEEL_LEG_PROBE_ABI_VERSION 1U
#define WHEEL_LEG_PROBE_STATE_MAGIC 0x50524F42U

/** 主动试探配置C结构；与C++ ProbeConfig字段顺序一致。 */
typedef struct WheelLegProbeConfig {
    double baseline_speed_rad_s; /**< 四轮基线目标角速度，rad/s。 */
    double amplitude_rad_s; /**< sin^2增量幅度A，rad/s。 */
    double duration_s; /**< 持续时间T，s。 */
    double control_period_s; /**< 控制周期，s。 */
} WheelLegProbeConfig;

/** 调用方拥有的固定容量状态；不含指针、不动态分配。 */
typedef struct WheelLegProbeState {
    uint32_t magic; /**< 初始化标记WHEEL_LEG_PROBE_STATE_MAGIC。 */
    uint32_t mode; /**< ProbeMode 0=steady,1=uniform_acceleration,2=front_wheel_pulse。 */
    uint32_t active; /**< 0/1 当前活动波形窗口。 */
    uint32_t stopped; /**< 0/1 被中途stop锁存。 */
    uint32_t completed; /**< 0/1 正常到时完成。 */
    uint32_t reserved; /**< 保留，必须为0。 */
    double start_time_s; /**< start使用的外部绝对时间，s。 */
    WheelLegProbeConfig config; /**< 当前已校验配置。 */
} WheelLegProbeState;

/** 一次外部时间驱动的输出；无动态容量。 */
typedef struct WheelLegProbeOutput {
    double time_s; /**< 本次外部时间，s。 */
    double elapsed_s; /**< 相对start的时间，s。 */
    double reference_increment_rad_s; /**< Delta omega，rad/s。 */
    double wheel_speed_rad_s[4]; /**< FL/FR/RL/RR目标角速度，rad/s。 */
    uint32_t active; /**< 活动窗口标志。 */
    uint32_t stopped; /**< 中途停止标志。 */
    uint32_t completed; /**< 正常到时标志。 */
} WheelLegProbeOutput;

/** @return 探测C ABI版本1。 */
WHEEL_LEG_PROBE_API uint32_t wheelleg_probe_abi_version(void);

/** 写入默认配置(2.0 rad/s基线、2.0 rad/s幅度、0.4s、0.02s周期)。
 * @param config 非空输出。
 * @return 0成功，1空指针。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_default_config(WheelLegProbeConfig* config);

/** @param config 待校验配置。
 * @return 1合法（有限非负幅值、正时长/周期），0非法/空指针。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_config_valid(const WheelLegProbeConfig* config);

/** 初始化固定容量状态；mode重置为steady=0并reset运行历史。
 * @param state 调用方拥有的状态。
 * @param config 配置，NULL使用默认。
 * @return 0成功，1空state/非法配置。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_init(
    WheelLegProbeState* state, const WheelLegProbeConfig* config);

/** 应用新配置；非法配置不改变原配置/状态，合法配置会reset运行历史。
 * @param state 已初始化状态。
 * @param config 新配置。
 * @return 0成功并应用，1空指针/未初始化/非法配置。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_configure(
    WheelLegProbeState* state, const WheelLegProbeConfig* config);

/** @param state 已初始化状态。
 * @param mode 0..2；非法模式返回1且不修改。
 * @return 0成功。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_set_mode(
    WheelLegProbeState* state, uint32_t mode);

/** 清零活动/停止/完成标志与起点，保留配置和模式。
 * @param state 已初始化状态。
 * @return 0成功，1无效状态。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_reset(WheelLegProbeState* state);

/** 以外部绝对时间启动。
 * @param state 已初始化状态。
 * @param start_time_s 有限外部时间，s。
 * @return 0成功，1无效状态/非有限时间。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_start(
    WheelLegProbeState* state, double start_time_s);

/** 中途停止；update只输出基线目标，直到reset或重新start。
 * @param state 已初始化状态。
 * @return 0成功，1无效状态。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_stop(WheelLegProbeState* state);

/** 由外部时间驱动一次；不读墙钟或任何仿真/真实摩擦。
 * @param state 已初始化状态。
 * @param time_s 有限外部时间，s。
 * @param output 非空输出。
 * @return 0成功，1无效状态/空指针/非有限时间。
 */
WHEEL_LEG_PROBE_API int wheelleg_probe_update(
    WheelLegProbeState* state, double time_s, WheelLegProbeOutput* output);

#ifdef __cplusplus
}
#endif

#endif
