# 轮腿末端轨迹规划（Day 6）

## 1. 目标与控制链

前五天已经能回答“某个轮心目标对应的关节角是多少”。Day 6 回答：

> 左前轮在 1 s 内平滑抬高 100 mm，停留 0.5 s，再用 1 s 平滑放下，每个 50 Hz 控制周期该给髋/膝关节什么目标角？

完整链路：

```text
上层运动指令
  → 末端轨迹规划（五次多项式，外部时间驱动）
  → 目标轮心位置/速度/加速度
  → IK（已有模块，带关节限位与最终输出连续性门限）
  → 关节目标角度
  → 关节位置限位 + 独立关节速度检查 → 关节跟踪控制器（Day 7）
  → 仿真或实物电机
同时：FK 回代验证轮心位置；IK 失败绝不更新下一周期参考角
```

本阶段完成橙色模块：五次多项式、目标轮心运动学量、关节限位/角速度检查；复用蓝色已有的 IK/FK。C++ 是核心算法，Python 只做实验、数据分析和 SVG 可视化。

## 2. 五次多项式数学模型

每个段给定起点 `p0`、终点 `pf` 和持续时间 `T`。归一化时间：

```text
u = clamp(t / T, 0, 1)
s(u) = 10u³ − 15u⁴ + 6u⁵
p(t) = p0 + (pf − p0) · s(u)
```

逐项求导得到目标轮心速度、加速度：

```text
ds/du  = 30u²(1−u)²
d²s/du² = 60u(1−u)(1−2u)
v(t) = (pf − p0) / T · ds/du
a(t) = (pf − p0) / T² · d²s/du²
```

位置分量按同一插值比例变化，等式也适用于 3 维轮心向量。归一化函数在两端满足：

```text
s(0)=0, s(1)=1
ds/du(0)=ds/du(1)=0
d²s/du²(0)=d²s/du²(1)=0
```

因此每段起终点速度、加速度为零。相邻段采用相同端点和零斜率/零曲率拼接，得到 C2 连续轨迹；保持段 `p0=pf` 的位置恒定、速度/加速度为零。

### 2.1 100 mm / 1 s 参考表

默认 FL 起点轮心为 `(0.3704505566, 0.1962902513, -0.3275289908) m`，终点只把 Z 增加 `0.1 m`。

| 时间 t | 抬高高度 | Z 速度 | Z 加速度 |
|---:|---:|---:|---:|
| 0 s | 0 mm | 0 mm/s | 0 m/s² |
| 0.25 s | 10.3515625 mm | 105.46875 mm/s | +0.5625 m/s² |
| 0.50 s | 50 mm | 187.5 mm/s | 0 m/s² |
| 0.75 s | 89.6484375 mm | 105.46875 mm/s | −0.5625 m/s² |
| 1.00 s | 100 mm | 0 mm/s | 0 m/s² |

该表在 [wheelleg_trajectory_test.cpp](../../tests/wheelleg_trajectory_test.cpp) 与 [wheelleg_trajectory_test.py](../../tests/wheelleg_trajectory_test.py) 中逐项核对。

## 3. 数据结构和配置

[trajectory.hpp](../../controllers/wheelleg/trajectory.hpp) / [trajectory.cpp](../../controllers/wheelleg/trajectory.cpp) 定义：

| 类型 | 职责 |
|---|---|
| `TrajectoryConfig` | 轨迹线速度/线加速度/控制周期、关节限速、FK 回代误差上限、自由轴掩码、IK 配置 |
| `TrajectorySegment` | `start_m`、`end_m`、`duration_s` |
| `TrajectorySample` | 当前目标 `position_m`、`velocity_mps`、`acceleration_mps2`、`status` |
| `TrajectoryStatus` | `ok`、`finished`、参数/时间/配置非法、峰值限幅、IK/限位/速度/回代/数值失败等 |
| `TrajectoryExecutionState` | 上一有效髋/膝角、上一次成功时刻、上一次实际指令时刻、`has_success`/`has_command`、诊断用 `last_ik_status` |
| `TrajectoryStepResult` | 本周期期望采样、IK 结果、FK 回代位置、相邻采样角速度、回代误差、状态 |

默认 `TrajectoryConfig`：

| 字段 | 默认值 | 说明 |
|---|---:|---|
| `max_linear_speed_mps` | `0.25` | 五次多项式峰值线速度上限；100 mm/1 s 峰值 `0.1875 m/s` |
| `max_linear_acceleration_mps2` | `1.0` | 峰值线加速度上限；100 mm/1 s 峰值约 `0.57735 m/s²` |
| `control_period_s` | `0.02` | 标称 50 Hz 周期；实际指令间隔更短用实际Δt，更长/暂停时最多只给一个标称周期的角速度额度 |
| `max_joint_speed_rad_s` | `12.0` | 任务允许的髋/膝最大角速度；还与 `RobotConfig` 关节本体限速取较小值 |
| `max_roundtrip_error_m` | `1e-4` | 受约束轴 FK 回代误差上限，0.1 mm |
| `free_axes_mask` | `0` | 传给 IK/回代的轴自由掩码（0..6）；FL 抬轮实验设 `2`（Y 自由） |
| `ik` | `IKSolverConfig{}` | 默认 64 迭代、1e-6 m 容差、1e-4 阻尼、0.3 rad 步长、0.05 rad 连续性门限 |

### 3.1 状态码

| 数值 | `TrajectoryStatus` | 含义 |
|---:|---|---|
| 0 | `ok` | 正在执行且本周期全部检查成功 |
| 1 | `finished` | `t≥T`，目标为终点、速度/加速度为零；本周期 IK/限位/速度/回代仍通过才提交 |
| 2 | `invalid_parameter` | 起终点非有限、`T≤0` 或参考状态非有限 |
| 3 | `invalid_time` | `t<0`/非有限，或控制时间不严格递增 |
| 4 | `invalid_config` | 配置标量、mask、IK 配置或几何/拓扑/限位非法 |
| 5 | `limit_exceeded` | 段的理论峰值线速度或线加速度超过配置 |
| 6 | `ik_failed` | IK 返回非零；具体为 `state.last_ik_status` |
| 7 | `joint_position_limit` | IK 关节角越出髋/膝机械限位 |
| 8 | `joint_velocity_limit` | 相对上一有效参考角、以实际指令间隔（封顶 `control_period_s`）算出的 Δq/Δt 超过配置/本体限速 |
| 9 | `roundtrip_error` | 独立 FK 回代在受约束轴误差超过 `max_roundtrip_error_m` |
| 10 | `numeric_error` | 计算产生非有限量或内部数值失败 |
| 11 | `initial_pose_mismatch` | 首次成功前，受约束轴目标与初始参考角 FK 不一致（超过 IK 位置容差） |

## 4. 纯采样接口（外部时间驱动）

```cpp
TrajectoryStatus sample_trajectory(
    const TrajectorySegment& segment,
    const TrajectoryConfig& config,
    double relative_time_s,
    TrajectorySample& sample) noexcept;
```

- 输入：起点、终点、持续时间、当前相对时间；没有内部线程、没有 `sleep()`、不读取系统实际时钟；
- 输出：目标位置 m、速度 m/s、加速度 m/s²、状态；
- `t<0` 或非有限返回 `invalid_time`；
- `t≥T` 返回 `finished`，位置精确为终点、速度/加速度为零，并在终点之后保持；
- 采样前用解析峰值检查 `‖pf−p0‖·1.875/T ≤ max_linear_speed_mps` 和 `‖pf−p0‖·(10/√3)/T² ≤ max_linear_acceleration_mps2`；
- 不满足直接返回 `limit_exceeded`，不自动重新规划时间；过长或过短的时间由调用者显式处理；
- 成功才写 `sample`；任何失败保持输出原值。

`validate_trajectory(segment, config)` 可提前返回相同的参数/配置/峰值可达性判断。

## 5. 轨迹与 IK 联合周期执行

```cpp
TrajectoryStatus execute_trajectory_step(
    const RobotConfig& robot_config, std::size_t leg_index,
    const TrajectorySegment& segment, const TrajectoryConfig& config,
    double relative_time_s, double control_time_s,
    TrajectoryExecutionState& state, TrajectoryStepResult& result) noexcept;
```

`relative_time_s` 用于当前段的五次多项式采样；`control_time_s` 是全局单调的**实际控制指令时刻**。跨段时保持同一个单调控制时间，局部相对时间可归零。

执行状态明确区分两种时间：

- `previous_success_time_s`：最近一次成功求解并提交新参考关节角的时刻；
- `previous_command_time_s`：最近一次实际控制指令的时刻。成功时它发出新角度；失败时控制器仍发出“保持上一有效角度”的指令，因此它也必须推进到本次 `control_time_s`；
- `has_success`：首次成功前首帧一致性检查一直生效；
- `has_command`：是否已有实际控制基准；失败保持旧指令后也为真，用于下一次速度检查。

每个控制周期顺序：

1. 校验配置、12-DOF 拓扑/真实几何、关节限位/限速、状态有限性和 `control_time_s` 严格递增；
2. 用 `relative_time_s` 采样目标轮心位置、速度、加速度；
3. 若 `has_success=false`，先用初始参考角做 FK；目标受约束轴位置与该 FK 位置之差必须不超过 `config.ik.position_tolerance_m`，否则返回 `initial_pose_mismatch`（3 mm 首帧偏移被拒绝）。只有自由轴 Y 偏 3 mm 时受约束 XZ 仍一致，可接受；
4. 使用上一有效（或初始）髋/膝角作为 IK 参考；
5. 调用 `inverse_leg_kinematics()`，含机械位置限位、`max_step_rad` 单步阻尼与 `max_solution_delta_rad` 最终输出连续性门限；
6. 显式复核 IK 髋/膝角在机械限位内；
7. 有实际控制基准时独立计算关节速度：

```text
actual_command_dt = control_time_s − previous_command_time_s
effective_dt      = min(actual_command_dt, config.control_period_s)
q̇                 = (q_candidate − previous_valid_q) / effective_dt
```

   与 `min(TrajectoryConfig.max_joint_speed_rad_s, RobotConfig关节.max_velocity_rad_s)` 比较；禁止 `actual_command_dt≤0`；
8. 独立调用 `forward_leg_kinematics()`，只对受约束轴计算范数误差并与回代误差上限比较；
9. **全部通过**才写 `result`，更新上一有效髋/膝角、`previous_success_time_s=previous_command_time_s=control_time_s`、`has_success=true`、`has_command=true`。

### 5.1 为什么不用 `max_solution_delta_rad` 代替速度检查

`max_solution_delta_rad=0.05 rad` 是 IK 的“单周期最终解相对参考角不跨分支”的连续性保护，并不是关节速度限制。按 50 Hz 换算，0.05 rad/0.02 s 相当于 2.5 rad/s；实际允许速度随控制周期和机器人配置改变。因此执行器仍独立检查相邻采样的 Δq/Δt，两套约束各司其职。

### 5.2 失败原子性与时间基准（审计修复）

- 对有效控制时刻的失败（`limit_exceeded`、`initial_pose_mismatch`、`ik_failed`、位置/速度限位、回代/数值失败）：`result`、上一有效髋/膝角、`previous_success_time_s`、`has_success` 保持原值；
- 但本次控制周期实际发出的是“保持上一有效关节角”，所以 `previous_command_time_s=control_time_s` 且 `has_command=true`；`last_ik_status` 记录 IK 诊断（不参与下一周期参考角）；
- 非法配置/非法时间/空指针等输入校验失败不更新任何状态；
- **速度额度不累积**：重试分母是距上一实际指令时刻的 Δt，并封顶于一个标称周期 `control_period_s`。同目标下一周期重试不会被旧实现算成 0.04 s；连续失败时每个失败保持周期继续推进指令时刻；暂停 0.5 s 后重试也最多只有 0.02 s 的位移额度；
- 首帧必须通过初始姿态一致性校验，`has_success=false` 时每次尝试都检查；匹配初始目标后自然完成初始化，不要求额外初始化调用；不匹配的参考角永不更新；
- 首个成功帧的关节速度为 0 仅因为参考目标与初始姿态一致；3 mm 首帧偏移不再被接受为零速度成功。

审计复现实测：`max_joint_speed_rad_s=1.0 rad/s` 时 t=0.30 s 成功、t=0.32 s 首次 `joint_velocity_limit`。t=0.34 s 同目标重试仍拒绝（有效 Δt=0.02 s，角速度约 1.0453 rad/s）；t=0.36/0.38/0.40/0.42 s 连续重试全部拒绝；再暂停 0.5 s 重试仍拒绝。每次失败只把 `previous_command_time_s` 推进到当前控制时刻，参考角与成功时刻保持 0.30 s 的值。首帧 Z+3 mm 返回 `initial_pose_mismatch`；仅 Y 自由轴 +3 mm 接受；随后给出匹配初始姿态的目标可成功初始化。

## 6. C ABI 与 Python 适配

追加 [wheelleg_trajectory.h](../../include/kairtos/wheelleg_trajectory.h)，与既有运动学符号一起编入 `libwheelleg_kinematics.so/.dll`：

```c
uint32_t wheelleg_trajectory_abi_version(void); // 2
int wheelleg_trajectory_default_config(WheelLegTrajectoryConfig*);
int wheelleg_trajectory_validate(const WheelLegTrajectorySegment*, const WheelLegTrajectoryConfig*);
int wheelleg_trajectory_sample(const WheelLegTrajectorySegment*, const WheelLegTrajectoryConfig*,
                               double relative_time_s, WheelLegTrajectorySample*);
int wheelleg_trajectory_step(const WheelLegKinematicsConfig*, uint32_t leg_index,
                             const WheelLegTrajectorySegment*, const WheelLegTrajectoryConfig*,
                             double relative_time_s, double control_time_s,
                             WheelLegTrajectoryExecutionState*, WheelLegTrajectoryStepResult*);
```

- `WHEEL_LEG_TRAJECTORY_ABI_VERSION=2`（状态改为双时间+双标志并加入 `INITIAL_POSE_MISMATCH=11`）；返回码 `WHEEL_LEG_TRAJECTORY_*` 与 C++ `TrajectoryStatus` 数值一致；
- `WheelLegTrajectoryConfig` 嵌入 `WheelLegKinematicsIKContinuityConfig`，继续使用已有连续性 IK；
- `WheelLegTrajectoryExecutionState` 是调用者持有的普通 C 结构，不是堆对象：有效时刻失败只推进 `previous_command_time_s`/`has_command` 并保留有效参考角、成功时刻、`has_success`；`result` 不变；
- C ABI 追加不改既有 `WheelLegKinematicsConfig/SolverConfig` 布局；旧 IK/FK/C 控制器 ABI 保持兼容。

### 6.1 C ABI 原始整数严格校验

- `validate` / `sample` / `step` 在把 `WheelLegTrajectoryConfig.free_axes_mask`（`uint32_t`）窄化为 C++ `uint8_t` **之前**先检查原值 `0..6`；`ik.branch_switch_allowed` 原值必须先严格为 0 或 1；
- 直接注入原值 `7、256、258、262、263、UINT32_MAX` 均返回 `INVALID_CONFIG`，不再出现 256→0、258→2、262→6 的截断接受；`validate/sample/step` 输出保持不变；
- IK 连续性入口的 `branch_switch_allowed` 原值必须 0/1，2 或 `UINT32_MAX` 返回 `IK_INVALID_CONFIG`；
- `WheelLegKinematicsState.valid` / `WheelLegKinematicsDifferentialState.valid` 原值必须 0/1（2 被 IK 返回 `INVALID_STATE`，FK/微分返回非零失败）；`WheelLegKinematicsConfig.hip_abduction_actuated` 原值必须 0/1，2 被 IK/轨迹返回 `INVALID_CONFIG`；
- `WheelLegTrajectoryExecutionState.has_success` / `has_command` 输入原值必须 0/1，2 或 `UINT32_MAX` 返回 `INVALID_PARAMETER`；输出字段始终只写 0/1；
- v1 旧 Python 适配器检查 `wheelleg_trajectory_abi_version()==1`；新库返回2，因此旧适配器会给出 ABI 版本不匹配的 `KinematicsLibraryError`，不会按旧小结构体调用造成内存越界。新 `TrajectoryState` 暴露 `previous_success_time_s`、`previous_command_time_s`、`has_success`、`has_command`。

Python [trajectory.py](../../hal/sim/wheelleg/trajectory.py)：

- `TrajectoryAdapter` 加载同一动态库；检查 `wheelleg_trajectory_abi_version()==2` 和全部新符号，缺失则抛 `KinematicsLibraryError`；
- `TrajectoryState(initial_hip, initial_knee)` 保存显式状态；成功更新参考角/成功时刻/指令时刻，失败只推进指令时刻；
- `sample(segment, t, config)` 返回 NumPy 位置/速度/加速度；
- `step(leg_index, segment, local_t, control_t, state, config)` 调 C++ 执行器；
- 失败抛 `TrajectoryError`，带 `status/status_name/ik_status/ik_status_name`；
- 配置严格验证：非有限/非正标量、未知键、`free_axes_mask` 非整数或超出0..6、嵌套 IK 配置的整数截断等都在 ctypes 前拒绝或由 C++ 明确返回状态。

## 7. FL Wheel Lift and Return 实验

[trajectory_experiments.py](../../hal/sim/wheelleg/trajectory_experiments.py) 在 **base_link** 系、50 Hz、`Δt=0.02 s` 下运行 176 个采样点（t=0…3.5 s，含初始）：

| 全局时间 | 阶段 | 动作 | 相对高度 |
|---:|---|---|---:|
| 0.0–0.5 s | `hold_stance` | 保持初始站姿 | 0 mm |
| 0.5–1.5 s | `lift` | 五次多项式平滑抬轮 | 0 → 100 mm |
| 1.5–2.0 s | `hold_lifted` | 保持抬轮高度 | 100 mm |
| 2.0–3.0 s | `lower` | 五次多项式平滑放下 | 100 → 0 mm |
| 3.0–3.5 s | `recover_stance` | 恢复站姿 | 0 mm |

仅 FL 动，其他三腿保持默认站姿；X、Z 受约束，Y 自由由 IK 按参考姿态 FK 填充，不参与受约束轴误差。每个样本调用 C++ `execute_trajectory_step()`；初始状态 `hip=0.55 rad, knee=-1.125 rad`。为了满足起终点位置 `<1e-9 m`，本实验把 `ik.position_tolerance_m` 从默认 `1e-6 m` 收紧到 `1e-10 m`，其余默认连续性/限位不变。

实测（`results/wheelleg_trajectory_report.json`）：

| 验收项 | 实测 |
|---|---|
| 样本数 / 时长 / 周期 | `176 / 3.5 s / 0.02 s` |
| 初始约束位置误差 | `0 m` |
| 最终约束位置误差 | `1.461e-13 m`（目标 `<1e-9 m`） |
| 最大 XZ FK 回代误差 | `7.629e-8 mm`（目标 `<0.1 mm`） |
| 最大完整 FK 回代误差 | `7.629e-11 m` |
| IK 成功率 | `176/176 = 100%` |
| IK 总迭代 / 单周期最大迭代 | `276 / 3` |
| 最大髋/膝角速度 | `0.544296 / 1.262525 rad/s`（配置限速 `12 rad/s`） |
| 关节位置超限数 | 髋 `0`、膝 `0` |
| 关节速度超限数 | `0` |
| 最大单周期髋/膝角度变化 | `0.010886 / 0.025251 rad`（均 `<0.05 rad` 连续性门限） |
| 膝分支符号切换 | `0` |
| 初始/最终目标速度 | `0 / 0 m/s` |
| 初始/最终目标加速度 | `0 / 0 m/s²` |
| 所有阶段边界速度/加速度最大值 | `0 / 0` |
| 最大相邻目标速度变化 | `0.011540 m/s` |
| 最大相邻目标加速度变化 | `0.112896 m/s²` |
| 最终 Y 自由漂移 | 约 `-3.9e-13 mm`（数值零） |
| 重复执行 | 176/176 关节结果逐样本完全一致；CSV/JSON/SVG 字节一致 |

说明：Y 是自由轴，X/Z 的回代误差才是受约束轮心精度验收；Y 的物理漂移不应与 XZ 定位精度混淆。本实验是几何/时间轨迹离线验收，不是动力学抬腿稳定性或实物精度证明。关节跟踪控制器留给 Day 7。

输出（`results/`）：

- `wheelleg_trajectory.csv`：每周期目标位置/速度/加速度、FK 回代位置/误差、髋/膝角速度、限速和轨迹状态；
- `wheelleg_trajectory_report.json`：全部验收指标、阶段配置与通过状态；
- `wheelleg_trajectory_positions.svg`：X/Y/Z 三面板目标位置与 FK 回代位置；
- `wheelleg_trajectory_velocity_acceleration.svg`：Z 目标速度与加速度；
- `wheelleg_trajectory_joint_angles.svg`：髋/膝目标角度；
- `wheelleg_trajectory_joint_velocities.svg`：髋/膝角速度与 ±12 rad/s 限制线。

## 8. 异常测试与工程收尾

原生 [wheelleg_trajectory_test.cpp](../../tests/wheelleg_trajectory_test.cpp) 和 Python [wheelleg_trajectory_test.py](../../tests/wheelleg_trajectory_test.py) 覆盖：

| 异常 | 处理与验证 |
|---|---|
| 持续时间零/负数 | `invalid_parameter`，不写采样 |
| 起点/终点/时长含 NaN/Inf | `invalid_parameter`；配置非有限为 `invalid_config` 或 Python `ValueError` |
| 采样时间超过终点 | 钳位到终点，`finished`，速度/加速度为零；重复采样稳定 |
| 负/NaN/Inf 采样时间 | `invalid_time`，输出不变 |
| 目标不可达 | IK 返回非零→`ik_failed`，`state.last_ik_status`/Python 异常保留具体 IK 原因；有效参考角、成功时刻和结果不变，实际指令时刻推进为本次控制时刻 |
| 轨迹运动时间过短 | 解析峰值线速度/线加速度超限→`limit_exceeded`，明确拒绝，不自动改时长 |
| 关节速度超限 / 失败重试 | `joint_velocity_limit`；收紧 `max_joint_speed_rad_s=1.0` 的 1 s 轨迹在 t=0.32 s 首次拒绝，t=0.34 s 同目标重试仍拒绝；连续失败/暂停0.5 s后重试均拒绝；仅推进实际指令时刻，参考角/成功时刻/结果保持原有效值 |
| 首帧偏离初始姿态 | 3 mm Z 偏移→`initial_pose_mismatch`，不报告零速度成功、不更新参考/结果；重试仍拒绝直到给出匹配目标；仅自由 Y 偏3 mm允许 |
| IK 中途失败 | `ik_failed`；失败帧不写下一周期参考角（原生和 Python 均有中途不可达测试） |
| 非递增控制时间 | `invalid_time`，状态/结果不变 |
| 非法自由轴 mask、IK 迭代 0、非正限速/回代误差 | C++ `invalid_config`；Python 对整数/有限标量提前 `ValueError` 或 C++ 返回错误 |
| C ABI 原始 mask 截断 | 直接调用 `validate/sample/step` 注入 `uint32` 原值 7/256/258/262/263/`UINT32_MAX` 全部 `INVALID_CONFIG`，输出不变 |
| C ABI 布尔字段 | `branch_switch_allowed`、`state.valid`、`hip_abduction_actuated`、`has_success`、`has_command` 原值仅接受0/1；2/`UINT32_MAX` 被 IK/FK/轨迹明确拒绝 |
| 重复执行 | 176 点序列第二次运行逐样本完全一致，输出文件字节一致 |
| 动态内存分配 | 原生全局 `operator new` 计数：`sample_trajectory` 10000 次、`execute_trajectory_step` 1000 次，均为 0 |
| 核心阻塞 | 轨迹/IK 核心无 `sleep()`、无系统时钟读取、无动态分配、函数 `noexcept` |

构建入口：

```bash
make wheelleg-kinematics-lib
make wheelleg-kinematics-test   # 原正运动学/IK + 新 trajectory 原生与 Python 回归
```

Windows：

```powershell
powershell -ExecutionPolicy Bypass -File .\build_wheelleg_kinematics.ps1 -Force
.\.venv\Scripts\python.exe tests\wheelleg_trajectory_test.py
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

CI 仍运行 `make -j2 check`、`make compare`、`make wheelleg-experiment`、`make wheelleg-kinematics-test`；轨迹测试已接入该链路。
