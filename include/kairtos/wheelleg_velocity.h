#ifndef KAIRTOS_WHEEL_LEG_VELOCITY_H
#define KAIRTOS_WHEEL_LEG_VELOCITY_H

#include <stdint.h>

/*
 * 轮腿速度控制器的稳定 C ABI。
 *
 * Python/MuJoCo 通过 ctypes 调用这里的函数；以后真机固件若用 C++ 直接接入，
 * 可以包含 controllers/wheelleg/velocity.hpp 并静态编译核心，不必经过动态库。
 * 本头文件只使用 C 兼容类型，所有函数都不分配内存、不阻塞、不抛异常。
 */

#if defined(_WIN32) && defined(WHEEL_LEG_VELOCITY_BUILD_DLL)
#define WHEEL_LEG_VELOCITY_API __declspec(dllexport)
#else
#define WHEEL_LEG_VELOCITY_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum WheelLegVelocityStatus {
    WHEEL_LEG_VELOCITY_OK = 0,                    /**< 计算成功，输出已更新。 */
    WHEEL_LEG_VELOCITY_INVALID_CONFIG = 1,        /**< 配置含非有限值或越界参数。 */
    WHEEL_LEG_VELOCITY_INVALID_OBSERVATION = 2,   /**< 观测速度 vx_mps 不是有限值。 */
    WHEEL_LEG_VELOCITY_INVALID_TARGET = 3,        /**< 目标速度 target_vx_mps 不是有限值。 */
    WHEEL_LEG_VELOCITY_INVALID_ARGUMENT = 4,      /**< 必需的配置/观测/动作指针为空。 */
    WHEEL_LEG_VELOCITY_NUMERIC_OVERFLOW = 5       /**< 有限输入在中间运算中溢出，输出未更新。 */
};

typedef struct WheelLegVelocityConfig {
    double radius_m;               /**< 轮半径，单位 m；必须有限且大于 0。 */
    double kp;                     /**< 车身速度比例增益，单位 (rad/s)/(m/s)；必须有限且不小于 0。 */
    double correction_limit_rad_s; /**< 反馈修正幅度上限，单位 rad/s；必须有限且不小于 0。 */
    double wheel_limit_rad_s;      /**< 最终轮速目标上限，单位 rad/s；必须有限且大于 0。 */
    double stance_rad[12];         /**< 默认站姿，单位 rad；FL、FR、RL、RR 各 3 个关节，必须全部有限。 */
} WheelLegVelocityConfig;

typedef struct WheelLegVelocityObservation {
    double vx_mps; /**< 控制器看到(可带延迟)的车身 x 向前进速度，单位 m/s；必须有限。 */
} WheelLegVelocityObservation;

typedef struct WheelLegVelocityAction {
    double leg_rad[12];    /**< 12 个腿关节位置目标，单位 rad；顺序同 Config::stance_rad。 */
    double wheel_rad_s[4]; /**< FL、FR、RL、RR 轮角速度目标，单位 rad/s；直行时四轮相同。 */
} WheelLegVelocityAction;

typedef struct WheelLegVelocityDiagnostics {
    double feedforward_rad_s;       /**< 前馈轮速 v_target / radius_m，单位 rad/s。 */
    double feedback_rad_s;          /**< 已按 correction_limit_rad_s 限幅的反馈，单位 rad/s。 */
    double unsaturated_wheel_rad_s; /**< 前馈 + 反馈、尚未按 wheel_limit_rad_s 限幅的轮速，单位 rad/s。 */
    int wheel_saturated;            /**< 限幅前轮速是否超过最终轮速上限；0 表示否，非 0 表示是。 */
} WheelLegVelocityDiagnostics;

/*
 * ABI 版本 1；结构体布局或调用约定变化时必须递增。
 * @return 当前动态库实现的整数 ABI 版本。
 */
WHEEL_LEG_VELOCITY_API uint32_t wheelleg_velocity_abi_version(void);

/*
 * 用与当前 MuJoCo 模型匹配的默认参数填满 cfg。
 * @param cfg 调用者提供的输出结构体指针，不能为 NULL。
 * @return OK；cfg 为 NULL 时返回 INVALID_ARGUMENT。
 */
WHEEL_LEG_VELOCITY_API int wheelleg_velocity_default_config(
    WheelLegVelocityConfig* cfg
);

/*
 * 最简计算入口；失败时返回非零状态且不写入 action。
 * @param cfg 只读配置指针；必须包含合法轮半径、增益、限幅和站姿。
 * @param obs 只读观测指针；当前读取 vx_mps 作为车身前进速度。
 * @param target_vx_mps 目标车身前进速度，单位 m/s；必须为有限值。
 * @param action 调用者提供的动作输出指针，不能为 NULL；失败时保持不变。
 * @return OK 或非零 WheelLegVelocityStatus 错误码。
 */
WHEEL_LEG_VELOCITY_API int wheelleg_velocity_compute(
    const WheelLegVelocityConfig* cfg,
    const WheelLegVelocityObservation* obs,
    double target_vx_mps,
    WheelLegVelocityAction* action
);

/*
 * 与 wheelleg_velocity_compute 相同，并额外写入诊断量。
 * @param cfg 只读配置指针；必须包含合法轮半径、增益、限幅和站姿。
 * @param obs 只读观测指针；当前读取 vx_mps 作为车身前进速度。
 * @param target_vx_mps 目标车身前进速度，单位 m/s；必须为有限值。
 * @param action 调用者提供的动作输出指针，不能为 NULL；失败时保持不变。
 * @param diagnostics 可选诊断输出指针；为 NULL 时只计算动作，失败时保持不变。
 * @return OK 或非零 WheelLegVelocityStatus 错误码。
 */
WHEEL_LEG_VELOCITY_API int wheelleg_velocity_compute_detailed(
    const WheelLegVelocityConfig* cfg,
    const WheelLegVelocityObservation* obs,
    double target_vx_mps,
    WheelLegVelocityAction* action,
    WheelLegVelocityDiagnostics* diagnostics
);

#ifdef __cplusplus
}
#endif

#endif /* KAIRTOS_WHEEL_LEG_VELOCITY_H */
