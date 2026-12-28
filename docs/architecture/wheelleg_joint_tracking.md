# 轮腿关节轨迹跟踪与真实动力学验证（Day 7）

## 1. 工程目标与边界

Day 6 已验证“时间 → 轮心目标 → IK → 关节角”的几何执行链；Day 7 让这条轨迹在 MuJoCo 的重力、惯量、地面接触和电机力矩限制下真实运行。

```text
物理仿真 mj_step（500 Hz） → RobotObservation → RobotState
末端轨迹规划 → IK → 目标关节角度/角速度 ─┐
                                      ├→ 关节轨迹跟踪模块 → RobotAction → MuJoCo set_action → mj_step
RobotState（实际 q/qdot/tau）──────────┘
      └→ 跟踪误差、力矩、接触、机身姿态等实验数据分析
```

当天橙色核心：**关节轨迹跟踪模块**和**跟踪误差/实验数据分析**。已有轨迹、IK、RobotConfig/State/Action 和 MuJoCo 执行器继续复用。

### 1.1 不重复叠加位置 PD

仓库 12-DOF MuJoCo 腿部执行器已经是位置 PD：

```text
τ = Kp (qd − q) − Kd q̇
Kp = 50.0, Kd = 1.5
```

车轮执行器使用速度阻尼 `Kd = 1.0`，12 个执行器统一 `forcerange = [-17, 17] N·m`，腿软件速度上限 `12 rad/s`，控制频率 50 Hz。Day 7 **不改 Kp/Kd、不改力矩上限、不放宽速度上限**。

C++ `JointTrackingController` 不计算也不输出腿部额外 PD 力矩；它只管理目标参考、检查位置/速度/变化率、计算误差、生成位置/速度目标并执行保护降级。MuJoCo 的低层 position actuator 负责位置跟踪。`RobotAction.position_rad[0..7]` 是腿目标角，`RobotAction.velocity_rad_s[8..11]` 是 4 个轮目标速度；腿的 `velocity_rad_s` 保持 0（只在诊断中比较目标速度）。

## 2. C++ 接口

文件：[joint_tracking.hpp](../../controllers/wheelleg/joint_tracking.hpp)、[joint_tracking.cpp](../../controllers/wheelleg/joint_tracking.cpp)。

### 2.1 数据类型

| 类型 | 职责 |
|---|---|
| `JointTrackingConfig` | 目标速度限幅、指令变化率限幅、持续误差阈值/周期数、急停请求 |
| `JointReference` | 12 活动槽参考：前 8 槽腿位置/速度；轮目标速度在 8..11；`valid=false` 表示上游 IK/轨迹失败 |
| `JointTrackingDiagnostics` | 每周期 8 腿位置误差/12 主动关节速度误差、最大误差、参考/轮速、指令变化率、保护/急停锁存 |
| `JointTrackingStatus` | 成功、配置/状态/时效、参考无效、位置/速度/变化率异常、跟踪误差保护、急停等明确状态 |
| `JointTrackingController` | 周期执行、参考历史、诊断、误差计数、保护/急停锁存、reset |

控制器内部所有数组固定容量，不保存 MuJoCo/观测数据副本；复用 `RobotConfig`、`RobotState`、`RobotAction`、`TrajectoryStepResult`，避免重复定义本体参数和观测。

### 2.2 默认配置

| 字段 | 默认值 | 说明 |
|---|---:|---|
| `max_joint_speed_rad_s` | `12.0` | 腿部参考角速度上限，与 RobotConfig 关节限速取较小值 |
| `max_wheel_speed_rad_s` | `13.0` | 4 轮目标速度上限，与轮配置限速取较小值 |
| `max_command_rate_rad_s` | `3.0` | 腿目标位置变化率上限；每关节实际允许 `min(max_command_rate, max_joint_speed, joint.max_velocity)` |
| `max_tracking_position_error_rad` | `0.35` | 任一条腿位置误差连续超阈值的保护阈值 |
| `max_tracking_velocity_error_rad_s` | `20.0` | 任一活动关节速度误差连续超阈值的保护阈值 |
| `max_tracking_error_cycles` | `10` | 连续超阈值 10 周期（50 Hz 下 0.2 s）锁存保护 |
| `max_reference_loss_cycles` | `5` | 连续参考丢失超过 5 周期（0.1 s）升级为 `persistent_reference_loss` 锁存 |
| `max_observation_loss_cycles` | `5` | 连续观测超时达到 5 周期（0.1 s）升级为 `persistent_observation_loss` 停车故障锁存 |
| `emergency_stop_requested` | `false` | 急停请求；true 时锁存安全保持直到 reset |

### 2.3 每周期处理顺序

`JointTrackingController::update(state, reference, robot_config, tracking_config, action) noexcept`：

1. **先处理急停**：`emergency_stop_requested` 或已有急停锁存时立即进入独立停车路径，不依赖普通跟踪参数是否合法、也不依赖 `RobotState.valid/age`；用可信 `RobotConfig`（若它无效则使用默认12-DOF配置）和已锁存目标/上一有效指令/默认站姿之一写腿保持/四轮0，返回 `emergency_stop` 且 `action_written=1`；
2. 普通路径校验 12-DOF `RobotConfig` 拓扑：前 8 槽 position 模式且有限位，后 4 槽 velocity 模式；控制周期/观测超时/扭矩/速度限值合法；
3. 校验 `JointTrackingConfig` 有限正阈值和保护周期数（含 `max_reference_loss_cycles`、`max_observation_loss_cycles`）；
4. 校验 `RobotState.valid=true`、12-DOF、采样时刻/年龄、四元数/机身量、关节位置/速度/力矩全部有限；年龄必须在 `±1e-9` 容差内非负；
5. 若持续观测丢失已锁存，写腿部锁存保持/四轮0并返回 `persistent_observation_loss`，直到 `reset()`；
6. **无效/过期观测统一保护**：`!finite_tracking_state(state)`（`valid=false`、12-DOF长度/NaN/Inf/四元数等错误）与 `age_s > observation_timeout_s` 走同一观测故障路径；锁存上一有效指令/默认站姿保持目标并写轮速0，绝不读取损坏/过期状态的关节位置；连续计数未达阈值分别返回 `invalid_state` 或 `stale_observation`，达到 `max_observation_loss_cycles` 统一升级 `persistent_observation_loss` 锁存；新有效观测在未锁存时清零计数；
7. 参考 `joint_count=12`、`valid=true`、全部活动位置/速度有限；
8. 读取实际关节位置与速度，计算：

```text
e_q  = q_ref  − q_actual       （8 个腿部位置关节）
e_qd = qd_ref − qd_actual      （12 个主动关节）
```

9. 检查腿部目标角在机械限位内；检查腿参考速度 ≤ min(tracking.max_joint_speed, joint.max_velocity)，轮目标速度 ≤ min(tracking.max_wheel_speed, joint.max_velocity)；
10. 检查每关节指令变化率：`|q_ref,i − previous_command,i| / control_period_s ≤ min(max_command_rate_rad_s, max_joint_speed_rad_s, joint_i.max_velocity_rad_s)`。首个周期相对实际位置，之后相对上一有效指令；
11. 检查持续误差：位置或速度误差超阈值累计 `consecutive_tracking_error_cycles`，达到保护周期数后锁存 `tracking_error_exceeded`；
12. 若故障 `reset()` 置位重使能标志，则先执行 2.4.1 平滑限速站姿恢复；达到目标并满足误差检查才返回 `ok` 并恢复普通控制；
13. 成功生成 `RobotAction`：腿 `position_rad` = 参考角，轮 `velocity_rad_s` = 参考轮速；更新上一有效腿部指令、诊断。

### 2.4 状态码与降级行为

| 数值 | `JointTrackingStatus` | 行为 |
|---:|---|---|
| 0 | `ok` | 写正常 `RobotAction`，更新指令历史/诊断 |
| 1 | `invalid_config` | 普通路径不写 action；若同周期合法急停请求/已锁存急停，急停路径优先并写停车动作 |
| 2 | `invalid_state` | 观测无效(valid=false/NaN/结构错误)也进入统一观测故障：写锁存腿保持/轮速0停车动作并累计观测丢失，短时可恢复；`action_written=1` |
| 3 | `stale_observation` | 写一次锁存腿保持/四轮0停车动作；短时可恢复，`action_written=1` |
| 4 | `invalid_reference` | 锁存一次可信保持目标并写保持动作，返回错误；短时可恢复 |
| 5 | `reference_unavailable` | 上游轨迹/IK失败：使用上一有效指令/默认站姿锁存保持目标；连续未达阈值可恢复 |
| 6 | `joint_target_out_of_range` | 锁存/复用保持目标并写安全保持动作 |
| 7 | `joint_velocity_limit_exceeded` | 锁存/复用保持目标并写安全保持动作 |
| 8 | `wheel_velocity_limit_exceeded` | 锁存/复用保持目标并写安全保持动作 |
| 9 | `command_rate_exceeded` | 锁存/复用保持目标并写安全保持动作 |
| 10 | `tracking_error_exceeded` | 锁存保持目标与保护，安全保持直到 `reset()` |
| 11 | `emergency_stop` | 独立于观测有效性；锁存保持目标并写腿保持/轮速0，直到 `reset()` |
| 12 | `numeric_error` | 锁存/复用保持目标并写安全保持动作 |
| 13 | `invalid_argument` | C ABI 空句柄/空必需指针，不写 action |
| 14 | `persistent_reference_loss` | 连续参考丢失达到 `max_reference_loss_cycles` 后锁存保持目标/保护，直到 `reset()` |
| 15 | `persistent_observation_loss` | 连续观测超时/无效达到 `max_observation_loss_cycles` 后锁存停车故障（腿保持/轮速0），直到 `reset()` |
| 16 | `rearm_in_progress` | 故障reset后用三次平滑插值按限速恢复站姿，轮速0；达到目标且误差检查通过前不允许正常运动 |

“一次性锁存保持目标”动作（P0 修复）：

- **进入保持状态时只锁存一次**腿部位置目标；后续周期一直复用该目标，不重新读取实际关节位置，因此不会跟随重力偏差继续下塌；
- 急停/跟踪误差/限速等进入保持：有可信当前观测时锁存 `clamp(actual_q, lower, upper)`；
- 参考丢失：优先锁存上一有效指令目标（没有历史则默认站姿），短时恢复不会因重力偏差产生大指令跳变；
- 无有效/未过期观测但急停锁存时：使用上一有效指令或 `RobotConfig.default_joint_positions_rad` 作为可信故障降级目标；
- 4 个轮 `velocity_rad_s` 始终为 0；保持动作同时成为新的上一有效指令，恢复目标仍需通过变化率检查；
- 正常成功写新参考后清除保持锁存。

**急停与非法配置解耦（本轮 P1 修复）**：先吸收急停请求并设置锁存，再进行普通 `JointTrackingConfig`/`RobotConfig` 合法性校验；如 `max_command_rate_rad_s=0.0` 与 `emergency_stop_requested=true` 同周期注入，仍返回 `emergency_stop`、锁存急停、`action_written=1`、写轮速0安全动作，不会返回 `invalid_config` 并丢掉急停请求。后续周期即使恢复正常配置也保持急停直到 `reset()`。

**状态区分与优先级（本轮 P0/P1/P2 修复）**：成功校验配置后，急停在普通 `RobotState.valid/age` 校验之前处理；急停锁存后即使观测过期/无效，也强制写腿保持/轮速0，绝不保留旧轮速运动指令。短时参考丢失（`reference_unavailable`/`invalid_reference` 连续 `<max_reference_loss_cycles`）保持最后可信目标，可被后续有效参考恢复；达到阈值升级 `persistent_reference_loss` 并锁存；跟踪误差连续超阈值升级 `tracking_error_exceeded` 并锁存；急停是独立 `emergency_stop` 锁存。**仅观测超时（无急停）或无效观测（valid=false/NaN/损坏编码器）**：第一次即写轮速0/腿保持，连续未达阈值分别返回 `stale_observation` 或 `invalid_state`（都可被下一个 fresh valid observation 恢复）；达到 `max_observation_loss_cycles` 后统一升级 `persistent_observation_loss` 并锁存到 `reset()`。这解决了“前周期轮速目标3 rad/s时，观测丢失但仍继续前进”的问题（旧实测3秒前进868.96mm；最新 new moving timeout 实测约 -2.10mm并停止；NaN注入同路径）。

`reset()` 清空上一有效指令、一次性保持目标、误差/参考丢失/观测丢失计数、保护/急停/参考丢失锁存和诊断；若 reset 前存在急停/跟踪误差/参考/观测丢失锁存、保持目标或正在重使能，则置 `rearm_required=true`，不会立即接受运动。下一次有效观测起执行平滑重使能（见 2.4.1），不经过 `command_rate_exceeded` 反复拒绝，也不会直接跳变到默认站姿。`request_emergency_stop()` 及 C ABI `wheelleg_joint_tracking_request_emergency_stop()`/Python `request_emergency_stop()` 可独立锁存急停，不依赖普通配置。

### 2.4.1 故障复位后的完整重使能流程

1. 故障解除后显式 `reset()`；若此前有故障/保持/急停则 `rearm_required=true`；
2. 等待有效且新鲜的观测；期间无效/过期观测仍走观测故障保护，不启动恢复；
3. 首个有效周期同步当前实际关节角为每腿起点，请求站姿为终点；按每关节允许率 `min(v_command,v_tracking,v_joint)` 计算周期数，并用三次平滑插值 `s(u)=3u²−2u³` 生成离散轨迹（峰值斜率1.5，计算周期数时留1.6倍容量余量）；**每个恢复周期都按当前(可能已收紧的)限速重新校验本周期候选步长**，若超限则以当前上一有效指令为新起点、以当前限速重新计算剩余周期数并重新规划三次插值剩余轨迹，因此恢复中途动态把限速从3收紧到0.5rad/s也不会写入超限动作；
4. 恢复期间四轮目标固定为0、腿部命令逐步接近站姿，状态 `rearm_in_progress=16`、`action_written=true`；
5. 用位置/速度误差阈值持续检查姿态与关节误差；达到目标且本周期误差合格后才清除 `rearm_required` 并返回 `ok`；下一周期才接受正常轮速目标；
6. 恢复期间再次出现急停/参考丢失/持续误差仍按对应保护处理，锁存需再次 `reset()`。

### 2.5 复用 TrajectoryStepResult

```cpp
bool make_joint_reference_from_trajectory_step(
    const RobotConfig& config, std::uint32_t leg_index,
    const TrajectoryStepResult& step, JointReference& reference) noexcept;
```

- 仅当 `step.status` 为 `ok/finished` 且 `step.ik.status==ok` 时参考有效；
- 将 `step.ik.hip_angle_rad/knee_angle_rad` 写入该腿 2 个位置槽；
- 将 `step.hip_velocity_rad_s/knee_velocity_rad_s` 写入该腿 2 个速度槽；
- 其余 3 条腿保持 `RobotConfig.default_joint_positions_rad`，轮速目标0；
- `step.status` 为 IK/轨迹失败时 `reference.valid=false`，跟踪器返回 `reference_unavailable` 并输出当前位置保持动作。

`update_from_trajectory_step(state, leg_index, step, config, tracking, action)` 直接复用此映射。

## 3. C ABI 与 Python 适配

### 3.1 C ABI v3

追加 [wheelleg_joint_tracking.h](../../include/kairtos/wheelleg_joint_tracking.h)，与 FK/IK/轨迹对象一起编入 `libwheelleg_kinematics.so/.dll`：

```c
uint32_t wheelleg_joint_tracking_abi_version(void); /* == 3 */
int wheelleg_joint_tracking_default_config(WheelLegJointTrackingConfig*);
WheelLegJointTrackingController* wheelleg_joint_tracking_create(void);
void wheelleg_joint_tracking_destroy(WheelLegJointTrackingController*);
int wheelleg_joint_tracking_reset(WheelLegJointTrackingController*);
int wheelleg_joint_tracking_request_emergency_stop(
    WheelLegJointTrackingController*);
int wheelleg_joint_tracking_update_observation(
    WheelLegJointTrackingController*, const WheelLegControllerObservation*,
    double now_s, const WheelLegJointTrackingReference*,
    const WheelLegJointTrackingConfig*, WheelLegControllerAction*,
    WheelLegJointTrackingDiagnostics*);
```

- 复用已有 `WheelLegControllerObservation` / `WheelLegControllerAction` 的 16 槽内存布局（活动数 12），不新增重复观测结构；
- `update_observation` 内部使用统一 `WheelLegStateEstimator`：原始观测→`RobotState`（含四元数投影、年龄）/合法性检查→跟踪器；
- 原始 `observation.valid`、`reference.valid`、`emergency_stop_requested` 在转 bool 前严格检查只允许0/1；2/大整数返回明确错误；
- **显式 `action_written`**：`WheelLegJointTrackingDiagnostics` 新增 `action_written`，C ABI 只在该字段为1时把 C++ `RobotAction` 复制给调用者；Python 直接使用此字段，不再按返回状态码推断（P1 修复）；
- 所有可定位错误路径都递增 `update_count` 并同步 `last_status`；原始参考标志2不再在C ABI提前拒绝，而是送入C++返回`invalid_reference`并实际写腿保持/轮速0，`action_written=1`，诊断与动作一致；
- **急停优先级**：合法急停请求与 `observation.valid=2`/`reference.valid=2`/过期观测同周期时，急停锁存并写停止保持，动作 `action_written=1`、轮速0；C ABI在所有提前返回之前同时检查 `config.emergency_stop_requested==1` **或控制器内部 `emergency_stop_latched()`**；独立 `request_emergency_stop()` 后即使注入原始 `reference.valid=2`/非法配置标志2/非法普通阈值，仍走急停路径写轮速0，不再被普通校验拦截；
- `JointTrackingDiagnostics` 新增 `reference_loss_latched`、`hold_target_latched`、`consecutive_reference_loss_cycles`、`observation_loss_latched`、`consecutive_observation_loss_cycles`；配置新增 `max_reference_loss_cycles=5`、`max_observation_loss_cycles=5`；
- **无效状态与超时统一为观测故障动作路径**：没有急停时，`invalid_state`/`stale_observation`/`persistent_observation_loss` 都写锁存保持动作和四轮0，并令 `action_written=1`；只有非法普通配置保持 `action_written=0`（合法急停例外，先走急停路径）；
- 原始 `observation.valid>1` 不再提前不写动作，而是转换为无效 RobotState 送入同一观测故障停车路径；原始 `reference.valid=2` 也不再提前返回，而是构造joint_count非法的有效参考送入C++参考故障分支，返回`invalid_reference`、写锁存保持/轮速0、`action_written=1`。因此无主动急停时，无效/过期观测也优先于非法参考，不会被参考校验挡在观测故障保护之前；
- **独立急停 C ABI**：`wheelleg_joint_tracking_request_emergency_stop(handle)`只锁存急停，NULL返回`invalid_argument`，成功返回0；不经过普通配置校验，下一周期即使配置无效/观测无效也写轮速0保持；
- **故障 reset 后重使能**：有故障历史时下一有效观测进入`rearm_in_progress=16`平滑限速恢复，达标后`ok`；无故障历史初始`reset`不启用重使能；
- **非法普通配置不能吞掉急停**：C ABI把合法 `emergency_stop_requested=1` 与非法跟踪阈值一起传入时，C++优先锁存急停并用可信默认机器人配置生成停车动作，返回 `emergency_stop` 而不是 `invalid_config`；
- `create` 只分配一个固定状态对象；`reset` 清历史/保持目标/锁存；`destroy` 释放。

#### 3.1.1 统一保护优先级（最终契约）

1. 指针及必要内存有效性检查（空指针返回`invalid_argument`，不能写动作）；
2. 主动急停请求与控制器内部已锁存急停（不依赖普通配置/参考/观测）；
3. 无效观测、观测超时、已锁存观测故障（写腿保持/轮速0并累计）；
4. 无效参考及参考丢失（写锁存保持/轮速0，连续达到阈值升级`persistent_reference_loss`）；
5. 运动限位与跟踪误差保护（写安全保持/锁存按各自规则）；
6. 正常控制计算。

原始`reference.valid=2`属于第4级而不是C ABI提前返回；当它与NaN/过期观测同周期且无主动急停时，第3级观测故障先执行，返回`invalid_state`/`stale_observation`并写轮速0，不会保留旧运动指令。只有无法生成有效控制动作的异常路径（如指针无效或无效普通配置）才允许`action_written=false`；此情形HAL/执行器侧必须实现独立停车策略，不能把“未写新动作”当作安全状态。

### 3.2 Python 适配

[joint_tracking.py](../../hal/sim/wheelleg/joint_tracking.py)：

- `JointTrackingAdapter(library_path=None)`：加载运动学库、检查 ABI/符号、创建 C ABI 句柄；
- `make_reference(position_rad, velocity_rad_s, valid=True)`：构造12主动槽参考；支持12或16长度输入；
- `reference_from_trajectory_result(result, leg_index, wheel_velocities_rad_s, valid=True)`：从 `TrajectoryAdapter.step()` 的字典构造单腿参考；
- `update(observation, reference, now_s=None, config=None)`：把 `WheelLegObservation` 映射到统一 C 观测（旧16稳定库布局→12主动槽，固定髋外展槽 → 0 占位），返回 `status/status_name/action_written/action/diagnostics`；
- `now_s=None` 时使用独立 `time.monotonic()` 的单调经过时间：同一 `observation.time_s` 重复（或回退）只让年龄增长、不重置基准，因此零 `age_s` 的冻结旧观测最终触发自动停车；物理控制循环仍应显式传入独立持续推进的单调时刻并由 HAL/通信看门狗独立保护；
- `request_emergency_stop()`：独立锁存急停；`update()` 在调用 `_fill_observation()`/普通配置转换**之前**先识别并锁存合法急停；即使同字典普通参数为`None`/非法、观测力矩数组长度错误(如15)，也以安全默认配置和无效占位观测走C++急停路径，同周期真正写轮速0停车动作，不再抛TypeError/ValueError阻断；合法数据仍优先使用真实观测保持当前姿势；非法急停标志(如2)在无内部急停锁存时仍拒绝；
- `action.position_rad[:8]` 再按 `ACTIVE_16DOF_REFERENCE_INDICES` 写回旧12腿位置槽，固定髋外展槽保持0；轮目标写 `velocity_rad_s[8..11]`，索引不错位；
- `reset()`、`close()`、上下文析构释放句柄；`config` 严格校验有限正阈值、正整数周期数（含 `max_reference_loss_cycles`、`max_observation_loss_cycles`）、bool/0/1急停标志；`reset()` 不清除 Python 的单调时钟基准，避免用同一冻结旧观测重新“变新鲜”；
- 非零状态不抛异常（便于实验记录失败），`action_written` 直接来自 C++/C ABI 诊断，不依赖状态码列表；只有Python输入配置非法抛 `ValueError`；
- 适配器加载时要求关节跟踪 ABI 版本3（并检查追加的request_emergency_stop符号）；旧v1/v2适配器会被明确拒绝，v3是向后兼容追加符号，未改变结构体布局。

## 4. 真实动力学执行链路

[tracking_experiments.py](../../hal/sim/wheelleg/tracking_experiments.py) 只用真实现有接口：

```text
model.observe() → tracking.update(observation, JointReference)
              → model.set_action(leg_targets_old12, wheel_targets4)
              → model.step() × (#physics steps per control period)
```

### 4.1 控制周期与物理周期

- 控制周期 `Tc = 0.02 s`（50 Hz）；
- MuJoCo `model.opt.timestep = 0.002 s`（从模型读取）；
- 每个控制周期后执行 `0.02 / 0.002 = 10` 个 `mj_step`，保证控制时间与仿真时间严格对齐；最后一个采样点不再额外推进，因此静态实验 t=0…5.0 s 共251点，抬轮实验 t=0…3.5 s 共176点；
- **接触时序对齐（P2 修复）**：`WheelLegModel.observe()` 在读取前调用一次不积分、不推进时间的 `mj_forward(model,data)`，使 `data.contact`/`xpos`/`actuator_force` 与刚积分后的 qpos/qvel 对齐；原实现 `mj_step` 后直接读 contact 可能滞后一个积分步；
- 接触真值修正后：自由机身 FL 全程0次离地，t=2.84s 掩码由旧`14`变为同步重算的`15`；RR仍离地83周期，失败结论不变；
- 实验循环不写 `qpos/qvel`；只在构造函数 `reset()` 设置初始条件，之后施加动作全部经 `set_action()`，由 MuJoCo 的重力/接触/力矩物理推进。初始目标与初始默认站姿一致，第一个控制周期满足 Day 6 首帧一致性。

### 4.2 关节布局

12-DOF 活动关节顺序：`FL_hip_pitch, FL_knee, FR_hip_pitch, FR_knee, RL_hip_pitch, RL_knee, RR_hip_pitch, RR_knee, FL_wheel, FR_wheel, RL_wheel, RR_wheel`。

MuJoCo `set_action()` 接受稳定旧 12 腿位置槽 `(FL abd,FL hip,FL knee, …)`；固定髋外展位无执行器。Python 必须：

```text
旧腿槽索引: 0  1  2  3  4  5  6  7  8  9 10 11
           abd hip knee abd hip knee abd hip knee abd hip knee
活动腿槽:      FL      FR      RL      RR
```

四个固定髋外展槽填0占位；8 个活动腿槽按 `ACTIVE_16DOF_REFERENCE_INDICES[:8]` 填入 C++ action 的 active order；4 轮速度独立填 `velocity_rad_s[8:12]`。测试验证无索引错位。

### 4.3 固定机身实验的物理夹具

固定机身实验临时复制原始 scene XML，在 `</mujoco>` 前插入：

```xml
<equality>
  <weld body1="world" body2="base_link" relpose="0 0 0.42 1 0 0 0"
        solref="0.002 1" solimp="0.99 0.9999 0.0001"/>
</equality>
```

这只固定 `base_link` 在 0.42 m 默认站立姿态，不改模型网格、执行器 Kp/Kd、力矩范围、控制周期或重力/地面接触。原始场景文件不改；临时文件在 `WheelLegModel` 加载后删除。自由机身实验用原场景（无 weld）。

### 4.4 进程内存隔离

一个带网格的 WheelLegModel 编译后工作集约0.9 GB；同进程反复创建大型模型会在 Windows 上出现高内存压力和 thrash。实验运行器将三个实验各放独立 Python 子进程，每个进程只创建一个模型并退出，输出逐周期 JSON 供父进程合并 CSV/JSON/SVG。物理参数、随机性、确定性不变；重复运行报告/产物逐字节一致。

## 5. 三项动力学实验

### 5.1 Experiment 7.1：静态站立

- t=0…5.0 s，251 控制周期；髋目标 `0.550 rad`，膝目标 `-1.125 rad`，轮速目标 `0 rad/s`；
- 重力开启（`0 0 -9.81`），地面接触开启，四轮接地；
- 在原始位置伺服 Kp=50/Kd=1.5、原17 N·m力矩上限下观察重力稳态偏差/机身高度/力矩。

### 5.2 Experiment 7.2：固定机身单腿抬升

- 固定浮动基（weld），避免机身倾斜干扰单腿跟踪评价；
- 复用 Day 6 `FL Wheel Lift and Return` 时序：0–0.5 s 站姿保持、0.5–1.5 s 抬升100 mm、1.5–2.0 s 保持、2.0–3.0 s 下降、3.0–3.5 s 恢复，共176周期；
- 只 FL 轨迹动，X/Z约束、Y自由，其余三腿默认；`ik.position_tolerance_m=1e-10` 仍沿用 Day 6 高精度设置；
- 目标由轨迹规划→IK得到，目标关节角/角速度送 C++ 跟踪器，动作再送 MuJoCo。

### 5.3 Experiment 7.3：自由机身单腿抬升

- 解除 weld，恢复完整浮动基物理；重复上面完全相同的时间/目标/初始状态；
- 观察是否倾倒、机身倾角、其他三腿支撑/接触、轮滑移代理、执行器力矩饱和、FL 轮心是否真正离地；
- 如果失败，报告保存 `outcome/failure_reason` 而不是掩盖；本实验仍完成控制链路验收，为 Day 8+ 机身高度/姿态/重心控制提供需求。

## 6. 实测结果（原始增益/力矩限制不变）

以下数据来自 `results/wheelleg_tracking_report.json`（`results/` 为生成目录，不提交）。这些文件由 `hal/sim/wheelleg/tracking_experiments.py` 生成。

### 6.1 实验模型与时间基准

| 项目 | 实测配置 |
|---|---:|
| 腿执行器模式 / Kp / Kd | position / 50 / 1.5 |
| 轮执行器模式 / Kd | velocity / 1.0 |
| 每个执行器 forcerange | ±17 N·m |
| 腿软件速度上限 | 12 rad/s |
| MuJoCo 物理步长 | 0.002 s |
| 控制周期 | 0.02 s |
| 每控制周期物理步数 | 10 |
| 重力 / 地面接触 | 开 / 开 |

### 6.2 静态站立（251 周期）

| 指标 | 实测 |
|---|---:|
| 跟踪状态 | 251/251 `ok` |
| 关节位置 RMSE（8腿） | `0.0581845 rad` |
| 最大关节跟踪误差 | `0.1016651 rad` |
| 稳态窗口（最后1 s，4–5 s）RMSE | `0.0582763 rad` |
| 稳态最大绝对平均误差 | `0.0867353 rad` |
| 稳态样本数 / 实际起止 | `51` / `4.00–5.00 s` |
| 最大轮心跟踪误差（4轮3D） | `24.7111 mm` |
| FL 轮心 XZ 误差 | `24.1916 mm` |
| 最大机身倾角 | `0.544129°` |
| 初始/最终机身高度 | `0.420000 / 0.417660 m` |
| 最小机身高度 | `0.416138 m` |
| 最大腿/轮执行器力矩 | `5.09338 / 0.46422 N·m` |
| 力矩饱和采样数 / 比例 | `0 / 0` |
| 轮接触 | 251/251 周期四轮全接地 |
| 最大接触轮角速度（代理） | `0.44534 rad/s` |

### 6.3 固定机身抬轮（176 周期）

| 指标 | 实测 |
|---|---:|
| 轨迹/IK成功 | 176/176；176/176 跟踪 `ok` |
| 关节位置 RMSE（8腿） | `0.0409593 rad` |
| 最大关节跟踪误差 | `0.0798785 rad` |
| 稳态窗口（phase=`hold_lifted`，1.5–2.0 s）RMSE | `0.0391931 rad` |
| 稳态最大绝对平均误差（保持阶段） | `0.0677401 rad` |
| 稳态样本数 / 实际起止 | `25` / `1.52–2.00 s` |
| 最大轮心跟踪误差（4轮3D） | `13.9610 mm` |
| FL 轮心全3D / XZ误差 | `11.9033 / 11.9028 mm` |
| 最大机身倾角 | `0.000973°`（weld固定） |
| 初始/最终机身高度 | `0.420000 / 0.4199997 m` |
| 最大腿/轮执行器力矩 | `3.40055 / 0.37323 N·m` |
| 力矩饱和采样数 / 比例 | `0 / 0` |
| FL 离地样本数 / 最长连续 | `101 / 101`（占176周期约57%） |
| FL接触 / 其他三轮接触 | FL 75/176；FR/RL/RR各176/176 |
| 接触掩码分布 | `15`(四轮) 75周期；`14`(FL离地) 101周期 |
| 最大接触轮角速度（代理） | `0.35364 rad/s` |

结论：固定机身下 FL 真实持续离地101周期，三轮保持接触，轨迹/跟踪无保护触发；轮心最大动态误差约11.9 mm，比 Day 6 纯几何0.1 mm门槛大，这是重力/PD动态滞后/关节伺服误差的真实结果，不修改增益来修饰。

### 6.4 自由机身抬轮（176 周期）

| 指标 | 实测 |
|---|---:|
| 轨迹/IK成功 | 176/176；176/176 跟踪 `ok`（未触发保护） |
| 关节位置 RMSE（8腿） | `0.0821022 rad` |
| 最大关节跟踪误差 | `0.2333380 rad`（仍低于0.35阈值） |
| 稳态窗口（phase=`hold_lifted`，1.5–2.0 s）RMSE | `0.0966231 rad` |
| 稳态最大绝对平均误差（保持阶段） | `0.1875633 rad` |
| 稳态样本数 / 实际起止 | `25` / `1.52–2.00 s` |
| 最大轮心跟踪误差（4轮3D） | `51.7157 mm` |
| FL 轮心全3D / XZ误差 | `51.7157 / 51.7155 mm` |
| 最大机身倾角 | `22.1690°` |
| 初始/最终/最小机身高度 | `0.420000 / 0.418109 / 0.410889 m` |
| 最大腿/轮执行器力矩 | `10.8826 / 0.82081 N·m` |
| 力矩饱和采样数 / 比例 | `0 / 0` |
| 接触轮数 | 满4轮 `93` 周期；三支撑 `83` 周期（`7` 83周期：FL/FR/RL接触、RR离地） |
| FL 离地样本数 / 最长连续 | `0 / 0`（全程接地，未达到任何离地） |
| FR/RL/RR 离地样本 | `0 / 0 / 83` |
| FL/FR/RL/RR 接触样本 | `176 / 176 / 176 / 93` |
| 最大接触轮角速度（代理） | `0.82097 rad/s` |
| 结果 | **`goal_not_achieved`**：控制链路全部成功、未倾倒（倾角22.17°<30°，最低0.4109 m>0.20 m）；同步接触真值显示 FL 全程接地（0/176离地），机身倾斜把卸载转移到右后轮，RR离地83周期 |

自由机身实验的结论是真实且有工程价值的：在不动控制器增益/力矩上限的前提下，单腿抬轮会造成明显机身姿态变化并转移支撑；虽然控制器/IK全程成功，不能宣称“成功抬起FL”。它明确表明 Day 8 需要机身高度/姿态控制、重心调整/多腿协同，而不是简单照搬固定基座单腿轨迹。

### 6.5 P0/P1/P2 审计修复的 2–5 s 动力学保护实验

新增 `wheelleg_tracking_protection.csv`（1785控制周期）和报告 `protection_experiments`，全部真实 MuJoCo、原Kp/Kd/17N·m/50Hz不变：

| 场景（触发1.0s） | 持续时间/保持 | 状态/动作写入 | 保持高度（触发→结束、最小） | 保持期最大关节变化 | 最大腿力矩 | 通过 |
|---|---|---:|---:|---:|---:|---:|
| `emergency_hold` 正常站姿1s后急停 | 4s / 3s | 151周期全部`emergency_stop`，151写保持 | 417.917→404.402mm，最小401.537mm，最大下降16.38mm | 0.128188 rad | 6.4256 N·m | 是 |
| `persistent_ik_failure_hold` 持续IK失败 | 4s / 3s | 4周期`reference_unavailable`→147周期`persistent_reference_loss`，151写保持，锁存 | 417.917→417.658mm，最小417.356mm，最大下降0.561mm | 0.008710 rad | 4.4972 N·m | 是 |
| `short_reference_loss_recovery` 短时2周期IK失败 | 2.5s | 2周期`reference_unavailable`后74周期`ok`，无锁存 | 最大下降0.561mm | 0.008710 rad | 4.4972 N·m | 是 |
| `observation_timeout_hold` 仅观测超时无急停（静止） | 3s / 2s | 4周期`stale_observation`→97周期`persistent_observation_loss`，101写轮速0保持并锁存 | 417.917→417.626mm，最大下降0.561mm | 0.008710 rad | 4.4972 N·m | 是 |
| `moving_observation_timeout` 先轮速3rad/s行驶1s，再过期观测3s且无急停 | 4s / 3s | 4周期`stale_observation`→147周期`persistent_observation_loss`，151写轮速0保持并锁存；触发前轮目标3→首保持周期0 | 419.759→417.743mm，最小414.075mm，最大下降5.684mm | 0.073586 rad | 6.0175 N·m | 是 |
| `moving_nan_observation` 先轮速3rad/s行驶1s，再向一个活动腿部编码器持续注入NaN 3s且无急停 | 4s / 3s | 4周期`invalid_state`→147周期`persistent_observation_loss`，151写轮速0保持并锁存；NaN注入151周期 | 419.759→417.743mm，最小414.075mm，最大下降5.684mm | 0.073586 rad | 6.0175 N·m | 是 |
| `observation_timeout_recovery` 先轮速3rad/s，过期观测2周期后恢复 | 2.5s | 2周期`stale_observation`写轮速0后74周期`ok`恢复控制；无锁存 | 最大下降4.383mm；结束时FL实际轮速2.9818 rad/s | 0.059327 rad | 5.4731 N·m | 是 |
| `post_fault_rearm_flow` 观测超时锁存→reset→平滑重使能→恢复驱动 | 4.5s | 4`stale`+46`persistent_observation_loss`后reset；2周期`rearm_in_progress`→`ok`；`command_rate_exceeded=0` | 全段最大下降7.939mm，倾角0.812°；结束时FL轮速2.9766 rad/s | 保持段最大0.073586 rad；重使能最大率2.1419 rad/s | 7.5706 N·m | 是 |
| `emergency_with_stale_observation` 触发前轮速3rad/s+过期观测+急停同周期 | 3s / 2s | 101周期`emergency_stop`，101写保持；触发前轮目标3→触发保持0rad/s | 419.759→417.034mm，最小414.075mm，最大下降5.684mm | 0.073586 rad | 6.0175 N·m | 是 |
| `moving_emergency_stop` 轮速3rad/s有效观测行驶1s后独立急停 | 4s / 3s | 151周期`emergency_stop`，151写保持；首保持轮目标0rad/s | 运行时最大下降15.036mm；2ms前冲峰值40.402mm | 保持段最大0.073586 rad | 6.0175 N·m | 是 |

急停保持高度时间线（触发后）与审计对照目标一致：

| 触发后时间 | 0s | 0.1s | 0.2s | 0.5s | 1s | 2s |
|---|---:|---:|---:|---:|---:|---:|
| 新锁存策略高度 | 417.92mm | 408.90mm | 408.26mm | 402.18mm | 404.90mm | 404.06mm |

旧实现是每周期读实际q作为新目标，重力偏差被目标跟随，1s后高度跌到约157.11mm/触发跌倒判据；新实现进入保持后锁存一次目标，后续恒持，1s约404.90mm、2s约404.06mm（最低401.54mm）。`persistent_ik_failure_hold` 用最后有效指令作为可信保持目标，全程高度约417–418mm；短时参考丢失可恢复。**修订后的观测故障保护实测**：仅观测超时（无急停）也会写轮速0停车动作；`moving_observation_timeout` 在3秒保持结束时FL实际轮速仅 **0.000728 rad/s**、前向位移 **-2.098 mm**（旧审计值：2.967 rad/s、868.96 mm）；`moving_nan_observation` 对活动编码器注入NaN 151周期，4周期`invalid_state`后锁存，3秒结束FL实际轮速同为0.000728 rad/s、位移-2.098mm，不再出现损坏传感器下的持续运动；`observation_timeout_recovery` 的2周期短暂超时被下一个有效观测清除计数并重新使能。**P2 重使能实测**：故障锁存后 `reset()` 再发默认站姿，旧实现连续51周期 `command_rate_exceeded`；新实现2周期 `rearm_in_progress`（最高指令变化率2.1419 rad/s <3）后 `ok`，无 `command_rate_exceeded`，结束时FL实际轮速2.9766 rad/s，全段前向位移706.5mm、最大倾角0.812°、最大腿力矩7.5706 N·m。达到阈值后的观测丢失锁存需 `reset()`，重使能期间轮速0；上述所有场景无力矩饱和、无跌倒判据触发。

**本轮 P0/P1/P2 追加修复实测**：独立急停C ABI在内部已锁存时优先于原始非法参考/非法配置提前返回，注入`reference.valid=2`仍返回`emergency_stop`、`action_written=1`、轮速0；Python 在 `_fill_observation()` 和普通配置解析前先锁存急停，`emergency_stop_requested=True + max_command_rate_rad_s=None` 不再抛TypeError，力矩数组长度15的损坏观测也不再抛ValueError，两种均同周期写轮速0；重使能恢复中途把限速从3收紧到0.5rad/s的回归要求每个恢复周期实际指令变化率≤当前限速，并成功重规划到达站姿；保护实验每个场景新建`JointTrackingAdapter`，不再跨场景复用控制器，`moving_nan_observation`单独运行与整套顺序运行的全部摘要与指标完全一致（首帧轮速目标3rad/s，非残留0）。

**非法配置 + 急停实测**：在原生/C ABI回归中绕过Python参数校验，注入 `max_command_rate_rad_s=0.0` 与 `emergency_stop_requested=true` 同周期，返回 `emergency_stop`、`emergency_stop_latched=1`、`action_written=1`、四轮目标0；后续正常配置不能解除，`reset()` 后恢复正常。

#### 6.5.1 停车性能指标（2 ms物理步长）

在`moving_observation_timeout`、`moving_nan_observation`、`emergency_with_stale_observation`和`moving_emergency_stop`的停车后窗口，每个物理步长(2 ms)记录世界x位移、机身纵向速度与四轮速度绝对最大值：

- 稳定判据：机身纵向速度绝对值持续低于`0.01 m/s`直到观测窗口结束；四轮速度绝对值持续低于`0.05 rad/s`直到窗口结束；
- 报告摘要增加`max_forward_displacement_mm`（相对触发位置的峰值前向位移）、`time_to_peak_displacement_s`（峰值时刻）、`body_settling_time_s`、`wheel_settling_time_s`；保护CSV每行也带这些字段（非停车遥测场景为null/空）；
- 观测窗口：`moving_nan/moving_timeout/moving_emergency`为触发后3 s，`emergency_with_stale`为2 s（稳定时间超过窗口时如实在报告为null）。

| 场景 | 最大前冲距离 | 峰值时刻 | 机身纵向速度稳定时间 | 轮速稳定时间 |
|---|---:|---:|---:|---:|
| 编码器NaN `moving_nan_observation` | `44.315 mm` | `0.260 s` | `2.596 s` | `2.104 s` |
| 仅观测超时 `moving_observation_timeout` | `44.315 mm` | `0.260 s` | `2.596 s` | `2.104 s` |
| 独立急停 `moving_emergency_stop` | `40.402 mm` | `0.236 s` | `2.576 s` | `2.134 s` |

**最终P0回归**：原始`reference.valid=2`不再被C ABI提前返回；NaN观测+非法参考、过期观测+非法参考均优先返回观测故障并写轮速0；参考故障本身也写锁存保持/轮速0并`action_written=1`。所有旧测试“非法参考不写动作”的接口契约已同步更新。

### 6.6 整体验收

| 验收项 | 实测 |
|---|---:|
| C++ 跟踪模块 | 完成，原生测试通过 |
| 动力学执行链路 | Trajectory→IK→Tracking→set_action→mj_step→Observation 真实闭环 |
| 关节指令位置越限 | 0 次（全部603周期+保持动作） |
| 关节指令速度越限 | 0 次；最大指令变化率 `1.262525 rad/s`（限速12） |
| 非有限输出 | 0 次 |
| 控制周期 | 20 ms；物理0.002 s×10 |
| 核心动态内存分配 | 跟踪update 10000次全局 new=0；完整周期核心无分配 |
| 静态站立 | 251周期全部完成并记录完整稳定性指标 |
| 固定机身抬轮 | 176周期完成，FL持续离地101周期，量化关节/轮心误差 |
| 自由机身抬轮 | 176周期完成；未倾倒，FL全程接地→捕获 `goal_not_achieved` 原因与数据（同步接触真值） |
| 保护长时动力学 | 10个2–5s场景全部通过：急停/持续IK/短时恢复/观测超时静止/行驶中观测超时/行驶中NaN无效观测/观测恢复/故障reset重使能/急停+超时/行驶中独立急停；保持高度稳定 |
| 观测失效自动停车 | 无效状态(valid=false/NaN)与超时统一：首次即写轮速0保持并`action_written=1`；持续→`persistent_observation_loss`锁存；有效观测恢复短时计数；行驶中超时/NaN注入3秒位移均约-2.10mm（旧868.96mm） |
| NaN无效编码器 | 活动腿部位置注入NaN 151周期→4`invalid_state`+147`persistent_observation_loss`，151写轮速0保持；结束时FL实际0.000728rad/s、位移-2.098mm |
| 保持目标 | 进入保持锁存一次，后续不跟随实际q漂移；`hold_target_latched`可查 |
| 急停独立性 | 观测过期/无效且急停同周期仍写轮速0停止动作，`action_written=1`；非法普通跟踪配置(rate=0)+急停同周期仍锁存急停并写停车动作，不返回`invalid_config` |
| C ABI action_written/保护优先级 | 由C++诊断显式给出；无主动急停时观测故障优先于非法参考；原始参考标志2返回`invalid_reference`并写保持/轮速0(`action_written=1`)；只有指针/无效普通配置可`action_written=false`且HAL须独立停车 |
| 停车性能指标 | 2ms遥测：NaN前冲44.315mm@260ms、机身稳定2.596s、轮速2.104s；独立急停前冲40.402mm@236ms、机身2.576s、轮速2.134s |
| 指令变化率统一 | 逐关节`min(v_command,v_tracking,v_joint)`；v_command=15/v_tracking=12/v_joint=12时13rad/s被拒绝 |
| 接触时序/稳态窗口 | `observe()`先`mj_forward`且不推进时间；D11复核重复读取一致；抬轮稳态按`phase=="hold_lifted"`严格25帧，t=1.52–2.00s；static仍最后1s共51帧 |
| D11 四轮世界坐标与几何真值 | 路径A FK+机身位姿(含约40.7mm碰撞圆柱偏心)与路径B MuJoCo geom_xpos独立交叉验证；三实验全603周期最大3D残差`1.111e-12 mm`，轮地间隙范围`-8.097…95.558mm` |
| D11 轮地间隙与接触独立 | `wheel_ground_gap_m`按实际圆柱朝向/半径0.1m/半长0.015m求最低点z减地面z；四轮`wheel_contact_i`逐周期等于mask bit，共603×4一致；正间隙不等于接触判据 |
| D11 接触分析报告 | `results/wheelleg_contact_analysis.svg`四子图、五阶段色带/边界与4事件注记；`wheelleg_contact_report.json`关键事件与失败过程解释；固定/自由均输出间隙 |
| 故障reset重使能 | 超时锁存后reset：2周期`rearm_in_progress`(最高2.1419rad/s <3)后`ok`，`command_rate_exceeded=0`，随后FL实际轮速2.9766rad/s；不再连续51周期拒绝 |
| Python独立急停/时钟 | `request_emergency_stop()`与非法普通配置+急停同周期均返回急停/写轮速0；省略now_s用独立monotonic检测冻结旧观测（0.20s年龄→stale停车）；物理HAL仍需独立通信看门狗 |
| 实验重复性/顺序无关 | 相同初始条件重跑：报告、603行主CSV、1785行保护CSV、10 SVG（D11五项+D12五组）全部字节一致；每场景独立控制器，`moving_nan_observation`单独子进程与十场景整套运行摘要逐项相等、首帧目标均为声明值 |
| 恢复中动态收紧限速 | 从3rad/s中途收紧到0.5rad/s：每个`rearm_in_progress`周期实际变化率≤当前限速，剩余轨迹自动重规划并最终`ok` |
| Python急停损坏输入 | 急停+`max_command_rate_rad_s=None`、急停+15元素力矩数组均不再抛异常，同周期`emergency_stop`、`action_written=1`、轮速0；已锁存急停优先于原始非法参考 |
| 历史测试 | `run_wheelleg_simulation_tests.ps1 -Headless` 全量通过，见最终交付记录 |

## 7. 科研数据采集

### 7.1 输出

`results/`（生成产物不提交）：

- `wheelleg_tracking.csv`：603个控制周期（静态251 + 固定抬轮176 + 自由抬轮176）每周期一行，字段用平铺向量列便于直接用 NumPy/Pandas/CSV读取；
- `wheelleg_tracking_protection.csv`：1785个保护场景周期行（急停201、持续IK201、短时参考丢失126、静止观测超时151、行驶观测超时201、行驶NaN无效观测201、观测恢复126、故障reset重使能226、急停+超时151、行驶中独立急停201），记录高度、base_position_x/y、实际关节位置/变化、执行器力矩、状态、`action_written`、最大指令变化率、NaN注入标志、保持/参考丢失/观测丢失锁存标志；
- `wheelleg_tracking_report.json`：三实验+10保护场景指标、模型元数据、验收、字段来源及`contact_analysis`；每个保护场景摘要含`first_frame_wheel_target_rad_s`用于检查无跨实验状态残留；
- `wheelleg_tracking.csv`新增D11接触字段：四轮`wheel_world_{x,y,z}_m_i`（路径A）、`wheel_ground_gap_mm_i`、`wheel_contact_i`，及独立真值`wheel_geom_world_{x,y,z}_m_i`、`wheel_geom_ground_gap_mm_i`、`wheel_model_residual_mm_i`；四轮全部记录；
- `wheelleg_contact_report.json`：自由机身失败过程的五阶段样本数、关键事件（FL开始收腿0.52s、RR首次离地1.04s、最大倾角1.70s、RR重新接触2.70s）、指标定义和结论；
- `wheelleg_contact_analysis.svg`：D11四子图接触状态报告（A FL目标/实际机身系高度、B四轮世界系轮地间隙、C四轮独立接触状态、D Roll/Pitch），共享五个轨迹阶段色带/边界和4个事件注释；
- `wheelleg_tracking_positions.svg`：三实验 FL 轮心目标 Z vs FK实际 Z；
- `wheelleg_tracking_errors.svg`：三实验最大8腿误差 + FL hip/knee误差；
- `wheelleg_tracking_torques.svg`：三实验 FL hip/knee力矩；
- `wheelleg_tracking_base_attitude.svg`：三实验机身倾角与高度。

### 7.2 每周期字段与单位

CSV 的平铺列命名：向量字段 `<field>_<i>`；轮位置 `<field>_{x,y,z}_<i>`。`i=0..7` 顺序 `FL_hip,FL_knee,FR_hip,FR_knee,RL_hip,RL_knee,RR_hip,RR_knee`；轮 `i=0..3` 为 FL/FR/RL/RR。

| 任务要求字段 | CSV列（示例） | 单位/说明 |
|---|---|---|
| `time_s` | `time_s` | s，t=0…实验结束，50 Hz |
| `target_joint_position` | `target_joint_position_0..7` | rad，8腿参考目标 |
| `actual_joint_position` | `actual_joint_position_0..7` | rad，仿真编码器等价实际q |
| `joint_position_error` | `joint_position_error_0..7` | rad，`q_ref−q_actual` |
| `joint_velocity` | `joint_velocity_0..7` | rad/s，实际腿角速度 |
| `joint_torque` | `joint_torque_0..7` | N·m，MuJoCo `actuator_force` |
| `wheel_velocity` | `wheel_velocity_0..3` | rad/s，实际轮速 |
| `target_wheel_position` | `target_wheel_position_{x,y,z}_0..3` | m，base_link系目标轮心 |
| `actual_wheel_position` | `actual_wheel_position_{x,y,z}_0..3` | m，FK(actual joint angles)相对base_link |
| `base_height` | `base_height` | m，base_link世界z（仿真真值） |
| `roll` / `pitch` | `roll` / `pitch` | rad（仿真真值） |
| `wheel_contact_mask` | `wheel_contact_mask` | bit0..3 FL/FR/RL/RR（仿真真值） |
| `torque_saturation` | `torque_saturation` | 0/1，任一活动关节触达实际forcerange（仿真真值代理） |

附加字段：`experiment/sample/phase/trajectory_status/tracking_status/action_written/ik_iterations`、`target_joint_velocity_0..7`、`wheel_torque_0..3`、`motor_saturated_mask`（12主动槽）、`joint_velocity_error_rad_s`未单列但 `max_velocity_error_rad_s`有输出、`base_tilt_rad`、`max_position_error_rad`、`max_velocity_error_rad_s`、`max_reference_velocity_rad_s`、`max_command_rate_rad_s`、`max_command_step_rad`、指令违规/非有限计数、轮心误差和FL XZ误差。

### 7.3 仿真真值与未来实物可测观测的明确区分

报告 `data_provenance` 和 `field_catalog` 原样给出以下分类：

**未来硬件可通过控制器/编码器/电机电流或力矩传感器得到：**

- `time_s`、`target_joint_position*`、`target_joint_velocity*`、`target_wheel_velocity*`、`target_wheel_position*`（轨迹/IK目标）
- `actual_joint_position*`、`joint_velocity*`、`joint_position_error*`（编码器等价+控制器）
- `wheel_velocity*`（轮编码器）
- `actual_wheel_position*`（编码器 q + 已知几何 FK，相对 base_link；不是世界绝对位置）
- `wheel_center_body_m`、`wheel_center_world_m`、`wheel_ground_gap_m`（D11路径A：编码器FK+机身IMU/姿态估计后的世界轮心与轮地间隙；含碰撞圆柱中心偏移和实际圆柱朝向）
- 状态/保护字段

**实物可通过电机电流/力矩估计/驱动器饱和标志近似得到（本仿真取 MuJoCo actuator_force）：**

- `joint_torque*`、`wheel_torque*`、`torque_saturation`、`motor_saturated_mask`

**纯仿真真值，当前硬件没有直接传感器可直接测得（必须先估计/由外部视觉或IMU等获得）：**

- `base_height`、`roll`、`pitch`、`base_tilt_rad`（本实验由 MuJoCo qpos 四元数真值给出；未来控制器需要状态估计）
- `wheel_contact_mask`（MuJoCo接触真值；实物需接触/电流/视觉等估计）
- `wheel_geom_center_world_m`、`wheel_geom_ground_gap_m`、`wheel_contact_i`、`wheel_model_residual_mm_i`（D11路径B几何真值与A/B一致性验证，仅仿真真值侧）

注意：`joint_torque`/`torque_saturation` 在 CSV 中保留任务要求字段名，但报告明确标为仿真执行器量/未来电流或力矩传感代理，不能当作现成硬件直接测量结果；`actual_wheel_position` 的原型是编码器+几何派生，不是外部实测精度。

### 7.4 指标定义

- `joint_position_rmse_rad`：全实验所有周期、8个腿关节的 `mean(e_q²)` 平方根（rad）；
- `max_joint_tracking_error_rad`：全实验所有周期/8腿 `max |e_q|`（rad）；
- `steady_state_phase` / `steady_state_window_s`：static为`[4.0,5.0]s`，抬轮为标称保持阶段`[1.5,2.0]s`；**抬轮稳态实际按 `phase=="hold_lifted"` 严格筛选25帧**，不再用闭区间时间筛进t=1.50的lift帧；
- `steady_state_sample_count` / `steady_state_start_time_s` / `steady_state_end_time_s`：实际样本数及首末采样时刻（static 51、4.00–5.00s；lift 25、1.52–2.00s）；
- `steady_state_rmse_rad`：上述稳态样本的关节位置 RMSE（固定0.0391931rad、自由0.0966231rad）；
- `steady_state_max_abs_mean_error_rad`：稳态窗口每关节时间平均误差绝对值的最大值；
- `max_wheel_center_tracking_error_mm`：每周期四轮 `‖actual_wheel_position − target_wheel_position‖₂` 的最大值（3D，mm）；
- `wheel_world_{x,y,z}_m_i` / `wheel_ground_gap_mm_i`：D11路径A（FK实际关节+碰撞圆柱中心偏移→机身位姿变换→世界系轮心；间隙按实际圆柱朝向/半长取最低点z减地面z）；
- `wheel_geom_world_{x,y,z}_m_i` / `wheel_geom_ground_gap_mm_i`：D11路径B（MuJoCo `geom_xpos`/`geom_xmat`独立仿真真值）；
- `wheel_model_residual_mm_i`：路径A与B轮心3D位置残差范数；`wheel_contact_i`：与`wheel_contact_mask`逐bit一致的独立接触标志；
- `max_fl_constrained_wheel_error_mm`：FL XZ 两轴误差范数最大值（对应 Day 6 自由Y约束）；
- `max_base_tilt_rad/deg`：`acos(clamp(1−2(qx²+qy²),−1,1))` 最大机身z轴世界倾角；
- `max_joint_torque_nm` / `max_wheel_torque_nm`：所有周期的腿/轮 `abs(actuator_force)` 最大值；
- `torque_saturation_sample_ratio`：任一活动关节达到实际 forcerange ±17 N·m 的周期数/总周期数；
- `torque_saturation_joint_cycle_ratio`：饱和活动关节-周期数/(总周期×12)；
- `max_joint_command_rate_rad_s`：相邻有效/保持 command position 差/0.02s 的最大值；
- `joint_command_position_violations`：指令腿目标超出hip±2.58/knee±2.65 rad的计数；
- `joint_command_velocity_violations`：指令位置单周期变化速率>12 rad/s的计数；
- `nonfinite_outputs`：动作位置/轮速/力矩任一非有限的周期计数；
- 自由/固定抬轮“持续离地”判据：FL 离地最长连续样本≥20周期（0.4 s）；该判据明确写入报告 `failure_reason.required_sustained_airborne_run`，不修改仿真结果。

## 8. 异常/保护回归

原生 [wheelleg_joint_tracking_test.cpp](../../tests/wheelleg_joint_tracking_test.cpp) 和 Python [wheelleg_joint_tracking_test.py](../../tests/wheelleg_joint_tracking_test.py) 覆盖：

| 异常 | 处理与验证 |
|---|---|
| NaN/Inf 输入 | 状态NaN/Inf→`invalid_state`并进入观测故障停车(轮速0/可信保持/计数)；参考NaN→`invalid_reference`写保持；配置非有限→`invalid_config`或Python `ValueError`（合法急停优先） |
| 观测超时（仅，无急停） | 首次即写锁存腿保持/四轮0并`action_written=1`，返回`stale_observation`；短时fresh观测恢复并清零计数；连续达到`max_observation_loss_cycles`升级`persistent_observation_loss`锁存到reset |
| 行驶中观测丢失/NaN | `moving_observation_timeout`与`moving_nan_observation`：预轮速3rad/s，3秒过期或NaN注入且无急停→FL实际轮速0.000728rad/s、前向位移-2.098mm；NaN路径4周期invalid_state后锁存；`observation_timeout_recovery`短暂丢失后可恢复驱动 |
| 故障reset重使能 | `post_fault_rearm_flow`真实动力学：超时锁存reset后2周期`rearm_in_progress`(最高率2.1419<3)后`ok`，`command_rate_exceeded=0`，随后FL实际2.9766rad/s；轮速在rearm阶段保持0 |
| Python独立急停/单调时钟 | `request_emergency_stop`、非法普通配置+急停同周期经Python不抛ValueError并写轮速0；`+max_command_rate_rad_s=None`不抛TypeError、15元素力矩数组不抛ValueError且同周期急停写轮速0；省略now_s重复旧观测在monotonic经过0.20s→stale停车；HAL仍需独立通信看门狗 |
| 观测故障优先于非法参考 | 无主动急停：NaN观测+`reference.valid=2`→`invalid_state`、`action_written=1`、轮速0；超时+非法参考→`stale_observation`、轮速0；单独非法参考→`invalid_reference`并写锁存保持/轮速0；原C ABI“不写动作”旧契约测试已更新 |
| 2ms停车性能 | NaN/超时前冲44.315mm@260ms、机身稳定2.596s、轮速2.104s；独立急停40.402mm@236ms、2.576s、2.134s；报告与保护CSV字段`max_forward_displacement_mm/time_to_peak_displacement_s/body_settling_time_s/wheel_settling_time_s` |
| 内部急停锁存优先级 | 独立request后注入原始`reference.valid=2`/非法配置标志2/非法普通阈值：仍`emergency_stop`、`action_written=1`、轮速0；C ABI提前返回检查内部锁存状态 |
| 重使能自适应限速 | 恢复中途3→0.5rad/s收紧：每周期按当前限速重新校验，超限则从上一有效指令重规划剩余三次平滑路径，实测无超限并最终ok |
| 实验顺序无关 | 保护场景每场景新建JointTrackingAdapter；`moving_nan_observation`独立子进程运行与十场景整套运行的摘要完全相等，首帧目标3rad/s（修复复用reset后的0rad/s残留） |
| 非法配置+急停同周期 | `max_command_rate_rad_s=0.0`且`emergency_stop_requested=true`：急停优先锁存、写轮速0、`action_written=1`、返回`emergency_stop`；不会丢请求，reset后恢复 |
| 关节目标越限 | `joint_target_out_of_range`，写当前位置保持动作 |
| 目标变化速度过大 | `command_rate_exceeded`，写当前位置保持动作；目标相对上一有效指令/首帧相对实际位置检查 |
| 腿/轮目标速度过大 | 分别`joint_velocity_limit_exceeded`/`wheel_velocity_limit_exceeded`，安全保持 |
| 跟踪误差持续过大 | 位置或速度误差连续超阈值达`max_tracking_error_cycles`→`tracking_error_exceeded`并锁存，安全保持；原有2周期、3周期测试验证 |
| IK/轨迹求解失败 | `TrajectoryStepResult.status!=ok`→参考无效→短时`reference_unavailable`；达到`max_reference_loss_cycles`→`persistent_reference_loss`锁存；原生/Python+动力学保护测试覆盖 |
| 2–5s保护动力学 | 10场景全部通过：急停(4s)、持续IK(4s)、短时参考恢复(2.5s)、观测超时静止(3s)、行驶观测超时(4s)、行驶NaN无效观测(4s)、观测恢复(2.5s)、故障reset重使能(4.5s)、急停+超时(3s)；高度/关节变化/力矩/观测锁存/重使能写入保护CSV |
| 急停请求 | 锁存`emergency_stop`；进入时锁存一次腿目标，后续恒持同一目标；四轮0；直到`reset()`；独立C ABI/Python `request_emergency_stop`不依赖普通配置 |
| 短时/持续参考丢失 | 短时`reference_unavailable`保持上一有效指令并可恢复；连续达到阈值升级`persistent_reference_loss`锁存；`tracking_error_exceeded`单独锁存；三种与急停明确区分 |
| 急停+过期观测 | 急停路径先于valid/age校验：过期/更坏观测同周期仍写腿保持/轮速0，`action_written=1`、诊断`emergency_stop`；旧3rad/s目标变0 |
| C ABI原始整数/标志 | `observation.valid/reference.valid/emergency_stop_requested`必须0/1；原始无效观测/参考不再提前不写动作，而走C++对应故障保持并`action_written=1`；C ABI空指针返回13；错误路径诊断一致；与急停同周期时急停优先。仅无效普通配置等无法生成动作路径`action_written=false`，须HAL独立停车 |
| 指令变化率统一 | 逐关节实际允许率=min(v_command,v_tracking,v_joint)；原生13rad/s测试在v_command15/v_tracking12/v_joint12下必须拒绝 |
| 接触时序 | `WheelLegModel.observe()`先`mj_forward`；自由机身t=2.84s contact mask15、FL airborne0、RR83保持不变 |
| reset/恢复 | reset清空参考历史/计数/保护/急停，随后正常参考成功 |
| 核心实时路径 | C++ update 10000次全局operator new=0；无动态分配，无阻塞，`noexcept`；C ABI handle仅create分配一次 |
| 实验重复性 | 相同初始条件重跑报告、603行主CSV、1785行保护CSV及10 SVG（D11五项+D12五组）SHA-256全部相同 |

## 9. 构建与运行

```bash
make wheelleg-kinematics-lib
make wheelleg-kinematics-test
```

`make wheelleg-kinematics-test` 现在运行：

1. 原生 FK/IK/C ABI/零分配测试；
2. 原生轨迹测试；
3. 原生关节跟踪测试；
4. Python FK/MuJoCo 交叉验证与 IK；
5. Python轨迹实验；
6. Python三项真实动力学实验（内部三个隔离子进程）+ 保护长时实验（独立子进程）；
7. 隔离`contact_probe`复核observe时间同步/重复读取；
8. 重新生成`results/wheelleg_tracking.*`、`results/wheelleg_tracking_protection.csv`、`results/wheelleg_contact_report.json`与`results/wheelleg_contact_analysis.svg`。

Windows：

```powershell
powershell -ExecutionPolicy Bypass -File .\build_wheelleg_kinematics.ps1 -Force
.\.venv\Scripts\python.exe tests\wheelleg_joint_tracking_test.py
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

CI 仍 `make -j2 check`、`make compare`、`make wheelleg-experiment`、`make wheelleg-kinematics-test`。

**新环境/空构建目录依赖**：`make wheelleg-experiment` 显式依赖 `$(WHEEL_LEG_CONTROLLER_LIB) wheelleg-kinematics-lib`；`make wheelleg-sim` 同样依赖两个动态库；`wheelleg-controller-test` 也补上 `wheelleg-kinematics-lib`。Windows `start_wheelleg.ps1` 不论 `-Controller` 选 unified/reference/cpp，都会先构建或复用 `libwheelleg_kinematics.dll`，再按需构建控制器 DLL；D11 `observe()` 首次计算路径A时才加载该运动学库。因此从空 `build/` 直接运行实验或启动查看器，不会因原先只建速度控制器库而报“未找到正运动学动态库”。

## 10. D11：接触状态观测与动力学分析

### 10.1 观测时间同步复核

`WheelLegModel.observe()`先执行不推进物理的`mj_forward(model,data)`，随后在同一个调用内读取机身位置/四元数、活动关节位置/速度、轮速、接触、执行器力矩、仿真时间和D11几何量。独立子进程`contact_probe`验证：

- `observe()`前后`data.time`不变、`qpos/qvel`逐元素不变；
- 同一状态连续读取两次，全部旧字段和D11字段完全一致（静止及推进到0.02s后都验证）；
- 观测`time_s`等于`data.time`，机身位姿/关节状态/执行器力矩分别等于同一时刻的qpos/qvel/actuator_force，路径B轮心等于同一时刻`geom_xpos`；
- 全程单次`observe()`不推进时间，自由机身实验t=2.84s仍为mask15，FL airborne0、RR83。

### 10.2 稳态统计按真实轨迹阶段

抬轮实验稳态样本严格按`phase=="hold_lifted"`筛选，恰好25帧，实际时间1.52–2.00s；不再用闭区间`[1.5,2.0]`把t=1.50属于lift的一帧混入。静态站立仍为最后1秒51帧（4.00–5.00s）。报告增加`steady_state_sample_count`、`steady_state_start_time_s`、`steady_state_end_time_s`。

| 实验 | 样本数 | 实际起止 | 稳态RMSE | 稳态最大绝对平均误差 |
|---|---:|---:|---:|---:|
| static_stance | 51 | 4.00–5.00s | `0.0582763 rad` | `0.0867353 rad` |
| fixed_lift | 25 | 1.52–2.00s | `0.0391931 rad` | `0.0677401 rad` |
| free_lift | 25 | 1.52–2.00s | `0.0966231 rad` | `0.1875633 rad` |

### 10.3 两条独立轮心世界坐标路径

`WheelLegObservation`新增：

- `wheel_center_body_m` / `wheel_center_world_m`：**路径A**。用实际活动关节角调用同一C++正运动学`forward_leg`，几何参数`wheel_to_center`已包含轮碰撞圆柱相对轮轴的偏心（各腿约40.7mm，前后/左右符号不同）；再用当前机身四元数和位置变换到世界系。它是编码器+姿态估计可派生的运动学预测；
- `wheel_geom_center_world_m`：**路径B**。独立读取MuJoCo编译碰撞圆柱的`geom_xpos`世界系几何中心，是仿真真值；
- `wheel_center_model_residual_m`：两条路径同一物理参考点的三维位置残差范数。必须比较“轮碰撞圆柱几何中心”，不能拿轮轴原点与几何中心直接比较，否则会引入约40.7mm系统性误差；
- `wheel_center_world_m`/`wheel_center_body_m`形状均为(4,3)，统一轮序FL/FR/RL/RR=0/1/2/3。

**模型类型严格区分**：路径A的C++ FK是固定髋外展的12-DOF平面二连杆模型，只对`profile=="12dof"`计算并令`wheel_fk_available=true`、`wheel_fk_profile="12dof"`。16-DOF参考模型的髋外展可活动，若套用12-DOF FK会忽略外展角；因此16-DOF下`wheel_fk_available=false`、`wheel_fk_profile=None`，并明确将`wheel_center_body_m/wheel_center_world_m/wheel_ground_gap_m/wheel_center_model_residual_m`设为`None`，不输出错误残差/间隙。**路径B不依赖12-DOF FK，仍对16-DOF可用**：`wheel_geom_center_world_m`、`wheel_geom_ground_gap_m`、`wheel_contact_flags`继续从MuJoCo几何真值输出。实测16-DOF FL髋外展0.2rad时，旧错误12DOF FK会给出约80.48mm残差/错误负间隙；修复后路径A明确不可用，MuJoCo几何真值FL轮地间隙为`+24.935846mm`、contact mask14（FL离地），与独立测试一致。

实测三实验603周期全部有限，路径A/B最大残差约`1.111e-12 mm`（`contact_probe`约`6.94e-14 mm`），证明坐标系与几何常数一致。

### 10.4 轮地间隙与接触是不同物理量

`wheel_ground_gap_m`（路径A中心）与`wheel_geom_ground_gap_m`（路径B真值中心）都使用碰撞圆柱实际世界朝向：

```text
a = 圆柱局部z轴旋转到世界系后的单位轴
e = half_length*|a_z| + radius*sqrt(1-a_z^2)
gap = center_z - e - floor_z
```

当前模型`radius=0.1m`、`half_length=0.015m`、`floor_z=0`；自由/固定实验均输出四轮间隙。几何间隙范围`-8.097…95.558mm`：负值是接触法向压缩/穿透深度，不能反过来用“gap<=0”替代仿真接触标志。`wheel_contact_i`独立来自`wheel_contact_mask`的bit i，603×4周期全部与mask一致。

三个量明确区分：

| 量 | 含义 | 本任务记录 |
|---|---|---|
| Wheel Center Error | 目标轮心与FK实际轮心的运动学偏差 | 旧`wheel_center_error_mm`，不等于离地 |
| Ground Clearance | 轮胎碰撞圆柱最低点到地面的距离 | `wheel_ground_gap_mm_i`及几何真值 |
| Wheel Contact | MuJoCo碰撞检测是否产生接触 | `wheel_contact_i`与mask bit |

CSV新增四轮全部记录：`wheel_world_x_m_i`、`wheel_world_y_m_i`、`wheel_world_z_m_i`、`wheel_ground_gap_mm_i`、`wheel_contact_i`，另加路径B真值`wheel_geom_world_*`/`wheel_geom_ground_gap_mm_i`和A-B残差`wheel_model_residual_mm_i`。路径A是仿真真值之外的编码器/姿态可派生量，路径B/接触/间隙真值仍仅仿真可验证，未来实机需视觉/接触/IMU等估计。

### 10.5 自由机身失败过程的接触分析

`results/wheelleg_contact_analysis.svg`含四个标注子图：A FL目标/实际机身系高度；B四轮世界系轮地间隙；C四轮独立接触状态（分四lane避免重叠）；D Roll/Pitch（deg）。顶部色带和所有面板虚线边界标出五个轨迹阶段，副标题标出关键事件：

| 事件 | 时刻 | 阶段 | 证据 |
|---|---:|---|---|
| FL开始收腿 | `0.52 s` | lift | `target_wheel_position_z_0`首次高于初始站姿 |
| RR首次离地 | `1.04 s` | lift | RR接触标志1→0，间隙转为正（首次约0.152mm） |
| 最大机身倾角 | `1.70 s` | hold_lifted | `22.169°`（roll −17.538°、pitch 13.779°） |
| RR重新接触 | `2.70 s` | lower | RR接触标志0→1；此前RR共离地83周期 |

`results/wheelleg_contact_report.json`同时记录五阶段实际样本时间/帧数（26/50/25/50/25）、事件样本、指标定义、答案解释：指令是收FL，但自由机身发生姿态耦合/载荷转移，FL全程0周期离地，先卸载RR并使其离地83周期；不能仅凭FL轮心跟踪误差小判断抬轮成功。这也解释了“为什么指令抬左前，却离右后”的核心问题：控制的是轮心相对机身目标，接触/离地由世界系几何与整机动力学共同决定。

### 10.6 D11测试与验收

- `observe()`不推进仿真时间；(静止及步进后)连续读取同态得到完全相同旧/新字段；TIME/POS/QUAT/关节/力矩/几何真值同刻一致；
- 四轮世界坐标、间隙、残差全有限；路径A/B残差<1e-6mm；`wheel_contact_i`逐周期等于mask；
- 固定/自由抬轮稳态严格25帧且t=1.52–2.00s；静态最后1s共51帧；RMSE按新定义更新；
- 固定与自由实验均生成轮地间隙；自由事件完整、五阶段/四子图SVG和JSON写入并通过解析；
- `abduction_probe`：16DOF参考模型FL髋外展0.2rad，`wheel_fk_available=false`/路径A四字段均为None，路径B几何真值仍有限且FL间隙+24.9358mm、mask14；明确不复用12DOF FK；
- 主603周期数据、保护1785周期数据及报告、10个SVG（D11五项+D12五组）重复运行SHA-256一致；原有10项基础运动实验（Phase-1）及10项保护场景全部通过。


> D12 扩展：三项D7实验已原参数重放，`WheelLegObservation`新增四轮轮地法向力/加权接触中心、双路径整机CoM与支撑状态；新增纯C++支撑多边形/稳定裕度核心、C ABI/Python适配、603周期CSV/JSON与五组D12 SVG。数学推导、已证实结论与待验证假设见[D12整机质心、轮地接触力与支撑稳定性](wheelleg_support.md)。 P1修复进一步区分全方向wheel_normal_force_n与向上法线+世界竖直分力的wheel_vertical_support_force_n/wheel_support_mask；退化S为JSON null/CSV空/SVG断线；D12事件、文字与已验证结论由实际数据动态生成，固定参考仅在测试中。 最新修复将D11/D12统一到同一可选事件检测器：不强制RR离地/重接，缺失事件为null且完整run_tracking_experiments入口通过反事实数据测试；并新增wheel_ground_support_force_n从向上地表分力筛选mask（总环境竖直合力保留），以及steady_state_com_sensitivity四状态敏感性。

## 11. 限制与后续

- 本日是真实 MuJoCo 动力学 **低层位置伺服下的上层跟踪/保护/数据采集**，不是学习控制器、不是硬件实测；
- 自由机身抬轮未让 FL 持续离地是重要的真实结论：下一步需要机身高度/姿态控制（Day 8/9）、重心调整/多腿协同或轨迹重新规划，而不是调大Kp或力矩上限掩盖；
- `wheel_center` 误差是相对 `base_link` 的FK派生；不能替代世界系视觉/外部测量；
- `wheel_contact_mask`、机身高度/姿态是仿真真值；未来硬件部署前需要估计/传感方案；
- `torque_saturation` 用MuJoCo实际forcerange，当前原17 N·m无饱和；若调整电机上限需重新验证。
