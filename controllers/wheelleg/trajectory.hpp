#pragma once

// 12-DOF 轮腿末端轨迹规划：五次多项式、外部时间驱动、无阻塞/动态分配。
// 采样与执行器只复用已有 RobotConfig、FK/IK/雅可比/拓扑和年龄校验。

#include <cstddef>
#include <cstdint>

#include "controllers/wheelleg/kinematics.hpp"
#include "controllers/wheelleg/robot_config.hpp"

namespace kairtos::wheelleg {

/// 轮心目标加速度，单位 m/s²；坐标轴为 base_link 系 X 前、Y 左、Z 上。
struct WheelAcceleration {
    double x = 0.0;  ///< 机体系 x 向加速度，单位 m/s²。
    double y = 0.0;  ///< 机体系 y 向加速度，单位 m/s²。
    double z = 0.0;  ///< 机体系 z 向加速度，单位 m/s²。
};

/// 轨迹采样与执行状态码；失败时调用者提供的输出保持不变。
enum class TrajectoryStatus : std::uint8_t {
    ok = 0,                    ///< 轨迹正在执行，采样成功。
    finished = 1,              ///< 已到或超过终点，返回终点、零速度、零加速度。
    invalid_parameter = 2,     ///< 起点/终点/时长或参考状态参数非法（含 NaN/Inf）。
    invalid_time = 3,          ///< 相对时间为负/非有限，或控制时间不递增。
    invalid_config = 4,        ///< 轨迹配置、几何、拓扑、限位或 IK 配置非法。
    limit_exceeded = 5,        ///< 五次多项式峰值线速度或线加速度超过 TrajectoryConfig。
    ik_failed = 6,             ///< IK 返回非零；具体原因见执行状态的 last_ik_status。
    joint_position_limit = 7,  ///< IK 结果超出髋/膝机械位置限位。
    joint_velocity_limit = 8,  ///< 相邻成功采样的关节角速度超过配置/本体限速。
    roundtrip_error = 9,       ///< FK 回代在受约束轴上的误差超过 max_roundtrip_error_m。
    numeric_error = 10,        ///< 计算产生非有限量或内部数值失败。
    initial_pose_mismatch = 11, ///< 初始化阶段目标与初始参考角 FK 的受约束位置不一致。
};

/// 一个五次多项式轨迹段：起点、终点、持续时间；采样时间由外部传入。
struct TrajectorySegment {
    WheelPosition start_m{};   ///< 起始轮心位置，单位 m。
    WheelPosition end_m{};     ///< 目标轮心位置，单位 m。
    double duration_s = 0.0;   ///< 运动持续时间 T，必须有限且 >0，单位 s。
};

/// 当前相对时间的目标位置、速度、加速度与轨迹状态。
struct TrajectorySample {
    WheelPosition position_m{};          ///< 目标轮心位置，单位 m。
    WheelVelocity velocity_mps{};        ///< 目标轮心速度，单位 m/s。
    WheelAcceleration acceleration_mps2{};  ///< 目标轮心加速度，单位 m/s²。
    TrajectoryStatus status = TrajectoryStatus::invalid_parameter;  ///< 采样状态。
};

/// 轨迹规划与周期执行共用配置；约束以 SI 单位表示。
struct TrajectoryConfig {
    double max_linear_speed_mps = 0.25;        ///< 允许的五次多项式峰值线速度，单位 m/s。
    double max_linear_acceleration_mps2 = 1.0; ///< 允许的峰值线加速度，单位 m/s²。
    double control_period_s = 0.02;            ///< 标称控制周期（50 Hz）；速度检查的有效 Δt 最多取一个此周期。
    double max_joint_speed_rad_s = 12.0;       ///< 任务允许的髋/膝最大角速度，单位 rad/s。
    double max_roundtrip_error_m = 1e-4;       ///< 受约束轴 FK 回代误差上限，默认 0.1 mm。
    std::uint8_t free_axes_mask = 0U;          ///< 传给 IK/回代检查的自由轴掩码，0..6。
    IKSolverConfig ik{};                       ///< IK 最大迭代、容差、阻尼、最终输出连续性门限。
};

/// 周期执行器的显式状态；成功求解时刻与实际控制/保持时刻分别保存。
/// 失败时保留上一有效参考角，但当前控制时刻已经发出“保持旧指令”，所以推进实际指令时刻。
struct TrajectoryExecutionState {
    double previous_hip_angle_rad = 0.0;   ///< 当前有效髋角（首次调用前为初始姿态），单位 rad。
    double previous_knee_angle_rad = 0.0;  ///< 当前有效膝角（首次调用前为初始姿态），单位 rad。
    double previous_success_time_s = 0.0;  ///< 上一次成功求解/提交新参考角的全局时间，单位 s。
    double previous_command_time_s = 0.0;  ///< 上一次实际控制时刻（成功新指令或失败保持旧指令），单位 s。
    bool has_success = false;              ///< 是否至少有一次成功求解；首次成功前需通过首帧姿态一致性。
    bool has_command = false;              ///< 是否已有实际控制基准；失败保持旧指令也会推进该时刻。
    IKStatus last_ik_status = IKStatus::ok; ///< 最近一次 IK 诊断状态；不参与下一周期参考角。
};

/// 成功轨迹步骤的完整结果：期望采样、IK 输出、FK 回代与相邻采样角速度。
struct TrajectoryStepResult {
    TrajectorySample desired{};             ///< 本时刻的期望轮心位置/速度/加速度。
    LegIKResult ik{};                       ///< IK 输出的髋/膝角、回代位置/误差/迭代/状态。
    WheelPosition achieved_position_m{};    ///< 独立 FK 回代得到的轮心位置，单位 m。
    double hip_velocity_rad_s = 0.0;        ///< 相邻成功采样的髋角速度，单位 rad/s。
    double knee_velocity_rad_s = 0.0;       ///< 相邻成功采样的膝角速度，单位 rad/s。
    double roundtrip_error_m = 0.0;         ///< 受约束轴 FK 回代误差范数，单位 m。
    TrajectoryStatus status = TrajectoryStatus::invalid_parameter;  ///< ok 或 finished。
};

/// 把轨迹状态码转成静态诊断名称。
/// @param status 轨迹状态码。
/// @return 固定生命周期名称；未知值返回 "unknown"。
const char* trajectory_status_name(TrajectoryStatus status) noexcept;

/// 校验单个轨迹段与配置的数值/限位/峰值速度加速度可达性。
/// @param segment 起点、终点与持续时间。
/// @param config 轨迹速度/加速度/时间/关节约束与 IK 配置。
/// @return ok 表示可采样；否则为 invalid_parameter/invalid_config/limit_exceeded。
TrajectoryStatus validate_trajectory(
    const TrajectorySegment& segment,
    const TrajectoryConfig& config
) noexcept;

/// 在相对时间 t 对五次多项式轨迹采样；u=clamp(t/T,0,1)，s(u)=10u³−15u⁴+6u⁵。
/// @param segment 起点、终点、持续时间 T。
/// @param config 线速度/线加速度/时间等约束。
/// @param relative_time_s 当前相对时间 t，单位 s；t≥T 返回 finished 与终点零速度零加速度。
/// @param sample 成功（ok/finished）时写入期望位置/速度/加速度与状态；失败保持原值。
/// @return ok、finished 或明确失败状态；不调用 sleep，不依赖系统实际时间。
TrajectoryStatus sample_trajectory(
    const TrajectorySegment& segment,
    const TrajectoryConfig& config,
    double relative_time_s,
    TrajectorySample& sample
) noexcept;

/// 执行一个控制周期：采样→IK→位置/速度限位→FK 回代；全部通过才提交新参考角。
/// @param robot_config 12-DOF RobotConfig，提供真实几何、关节限位/限速、默认站姿。
/// @param leg_index 0..3 对应 FL、FR、RL、RR。
/// @param segment 本周期所在轨迹段，采样用相对时间。
/// @param config 轨迹约束、自由轴掩码与 IK 连续性配置。
/// @param relative_time_s 相对本轨迹段起点的时间，用于 sample_trajectory。
/// @param control_time_s 全局单调实际控制时刻；速度检查用其与上一指令时刻之差，并封顶 control_period_s。
/// @param state 显式状态；成功提交新参考角/成功时刻/指令时刻，失败只推进实际指令时刻并保留参考角。
/// @param result 成功（ok/finished）时写入完整结果；失败时保持不变。
/// @return ok/finished 或明确失败状态（含 initial_pose_mismatch）；IK 细节记录到 state.last_ik_status。
TrajectoryStatus execute_trajectory_step(
    const RobotConfig& robot_config,
    std::size_t leg_index,
    const TrajectorySegment& segment,
    const TrajectoryConfig& config,
    double relative_time_s,
    double control_time_s,
    TrajectoryExecutionState& state,
    TrajectoryStepResult& result
) noexcept;

}  // namespace kairtos::wheelleg
