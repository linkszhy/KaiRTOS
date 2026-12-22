#pragma once

#include <array>
#include <cstddef>

namespace kairtos::wheelleg {

// 与现有 MuJoCo 训练/部署契约一致：12 个腿关节按四条腿分组，4 个轮单独成组。
inline constexpr std::size_t kLegJointCount = 12;  ///< 腿关节数：4 条腿 × 每腿 3 个关节。
inline constexpr std::size_t kWheelCount = 4;      ///< 轮关节/轮目标数：FL、FR、RL、RR。

// 默认物理参数来自 hal/sim/wheelleg/constants.py 和当前训练模型。
inline constexpr double kDefaultWheelRadiusM = 0.10;       ///< 默认轮半径，单位 m。
inline constexpr double kDefaultWheelLimitRadS = 13.0;    ///< 默认轮速目标上下限，单位 rad/s。
// Kp 的量纲是 (rad/s)/(m/s)；它是外环比例增益，不是轮执行器的 Kd。
inline constexpr double kDefaultVelocityKp = 2.0;         ///< 外环比例增益，单位 (rad/s)/(m/s)。
// 反馈单独限幅，避免速度误差瞬间把轮速目标推到执行器上限。
inline constexpr double kDefaultCorrectionLimitRadS = 2.0;  ///< 反馈修正幅度的对称上限，单位 rad/s。
inline constexpr std::array<double, kLegJointCount> kDefaultStanceRad = {
    0.0, 0.550, -1.125,  ///< FL：髋外展、髋俯仰、膝关节，单位 rad。
    0.0, 0.550, -1.125,  ///< FR：髋外展、髋俯仰、膝关节，单位 rad。
    0.0, 0.550, -1.125,  ///< RL：髋外展、髋俯仰、膝关节，单位 rad。
    0.0, 0.550, -1.125,  ///< RR：髋外展、髋俯仰、膝关节，单位 rad。
};

// 机器人物理参数和控制器增益。所有角度使用弧度，长度使用米，时间使用秒。
struct Config {
    double radius_m;                 ///< 轮半径，单位 m；必须有限且大于 0。
    double kp;                       ///< 车身速度外环比例增益，单位 (rad/s)/(m/s)；必须有限且不小于 0。
    double correction_limit_rad_s;   ///< 反馈修正量的对称上限，单位 rad/s；必须有限且不小于 0。
    double wheel_limit_rad_s;        ///< 最终轮速目标的对称上限，单位 rad/s；必须有限且大于 0。
    double stance_rad[12];           ///< 默认站姿关节角，单位 rad；按 FL、FR、RL、RR 各 3 个关节排列，必须全部有限。
};

// 第一阶段的反馈量只需要车身前进速度；以后增加 IMU/关节反馈时扩展这个结构。
struct Observation {
    double vx_mps;  ///< 控制器看到(可带观测延迟)的车身 x 向前进速度，单位 m/s；必须有限。
};

// 控制器输出：腿保持默认站姿，四个轮接收同一个直线行驶速度目标。
struct Action {
    double leg_rad[12];     ///< 12 个腿关节位置目标，单位 rad；顺序同 Config::stance_rad。
    double wheel_rad_s[4];  ///< FL、FR、RL、RR 四个轮的角速度目标，单位 rad/s。
};

// 逐周期诊断量，便于实验记录与排查饱和；不参与下一周期的控制计算。
struct Diagnostics {
    double feedforward_rad_s;          ///< 前馈轮速 v_target / radius_m，单位 rad/s。
    double feedback_rad_s;             ///< 经过 correction_limit_rad_s 限幅后的比例反馈，单位 rad/s。
    double unsaturated_wheel_rad_s;    ///< 前馈与反馈相加、但尚未经过 wheel_limit_rad_s 限幅的轮速，单位 rad/s。
    bool wheel_saturated;              ///< 上述限幅前轮速是否超出 [-wheel_limit_rad_s, +wheel_limit_rad_s]。
};

/// @brief 使用当前模型常数生成一份完整配置。
/// @return 已填入默认物理参数、控制增益、限幅和站姿的 Config。
[[nodiscard]] Config default_config() noexcept;

/// @brief 检查配置是否有限且在物理/数学上有效。
/// @param cfg 待检查的配置；会拒绝 NaN、无穷、非正半径/轮速上限和负增益等。
/// @return 配置合法时返回 true，否则返回 false。
[[nodiscard]] bool valid_config(const Config& cfg) noexcept;

/// @brief 计算控制律并可选地返回诊断量。
/// @param cfg 只读的配置、增益、限幅与默认站姿。
/// @param obs 控制器实际看到的车身前进速度观测。
/// @param target_vx_mps 目标车身前进速度，单位 m/s。
/// @param out 成功时写入动作；失败时保持不变。
/// @param diagnostics 可选诊断输出；为 nullptr 时不写诊断，失败时保持不变。
/// @return 输入合法且中间运算全部有限时返回 true；否则返回 false 且不写输出。
[[nodiscard]] bool evaluate(
    const Config& cfg,
    const Observation& obs,
    double target_vx_mps,
    Action& out,
    Diagnostics* diagnostics = nullptr
) noexcept;

/// @brief 与 evaluate 相同，但只返回动作；保留为最简控制算法入口。
/// @param cfg 只读的控制器配置。
/// @param obs 控制器实际看到的车身前进速度观测。
/// @param target_vx_mps 目标车身前进速度，单位 m/s。
/// @param out 成功时写入动作；失败时保持不变。
/// @return 输入合法且计算成功时返回 true，否则返回 false。
[[nodiscard]] bool compute(
    const Config& cfg,
    const Observation& obs,
    double target_vx_mps,
    Action& out
) noexcept;

}  // namespace kairtos::wheelleg
