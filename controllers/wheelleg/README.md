# 轮腿控制器：12-DOF 统一架构与速度基线

[控制器入口](../README.md) · [统一接口架构](../../docs/architecture/wheelleg_control_interface.md) · [仿真入口](../../hal/sim/wheelleg/README.md) · [实验记录](../../docs/experiments/wheelleg_phase1.md)

本目录现在是 **12-DOF 主动方案 + 统一 C++17 控制接口**。数据流为：

```text
RobotObservation -> WheelLegStateEstimator -> RobotState
RobotState + MotionCommand + RobotConfig -> Controller::update -> RobotAction
RobotAction -> MuJoCo / 未来 STM32 -> 下一次 RobotObservation
```

12-DOF 方案按减配示意图固定四条腿的髋外展，每条腿保留髋俯仰、膝和驱动轮，即 8 个腿关节电机 + 4 个轮电机。原 16-DOF 模型、训练资产和 v0.1 数值核心全部保留作参考；新代码默认不再硬编码 16 个腿目标。

## 文件

| 文件 | 作用 |
|---|---|
| [robot_config.hpp](robot_config.hpp) | 物理尺寸、17 个 link 的质量/质心/惯量、关节范围、方向/零位、执行器力矩/速度/模式、控制周期/超时、默认站姿 |
| [robot_observation.hpp](robot_observation.hpp) | 原始观测：四元数、世界系速度、活动关节位置/速度/力矩、轮接触位图、饱和位图、采样时刻 |
| [robot_state.hpp](robot_state.hpp) | 估计状态：机体系速度、姿态角、观测年龄、关节反馈、接触/饱和位图、valid |
| [motion_command.hpp](motion_command.hpp) | 上层运动指令（idle / body_velocity / 急停），当前速度控制器只支持 x 向前 |
| [robot_action.hpp](robot_action.hpp) | 执行器级位置/速度/力矩目标，按 `RobotConfig::joints[i].control_mode` 解释 |
| [controller.hpp](controller.hpp) | `Controller` 虚接口、`ControlStatus` 状态码 |
| [state_estimator.hpp](state_estimator.hpp) | 无状态最小估计器：校验原始观测、四元数转姿态、世界系速度投影到机体系 |
| [velocity_controller.hpp](velocity_controller.hpp) / [velocity_controller.cpp](velocity_controller.cpp) | 迁移后的速度控制器，实现 `Controller::update` |
| [controller_c_api.cpp](controller_c_api.cpp) + [wheelleg_controller.h](../../include/kairtos/wheelleg_controller.h) | 统一接口的 C ABI，默认 12-DOF，可创建 12/16-DOF 句柄 |
| [leg_geometry.hpp](leg_geometry.hpp) | 从 `mjcf_12dof` 逐腿提取的真实固定偏移、两处安装旋转与轮心偏移；由 `RobotConfig::leg_geometry` 持有 |
| [kinematics.hpp](kinematics.hpp) / [kinematics.cpp](kinematics.cpp) | 12-DOF 单腿/整机正运动学：8 个髋/膝角 -> 四个轮心相对 `base_link` 的三维坐标 |
| [kinematics_c_api.cpp](kinematics_c_api.cpp) + [wheelleg_kinematics.h](../../include/kairtos/wheelleg_kinematics.h) | FK/微分/IK 与轨迹 C ABI（默认几何、单腿、整机、周期执行），不分配动态内存 |
| [trajectory.hpp](trajectory.hpp) / [trajectory.cpp](trajectory.cpp) | Day 6 五次多项式纯采样与带状态周期执行器：外部时间驱动、IK→限位/限速→FK回代、成功才提交参考角 |
| [wheelleg_trajectory.h](../../include/kairtos/wheelleg_trajectory.h) | 轨迹 C ABI v2：双时间/双标志执行状态、首帧姿态一致性、原始 mask/0-1标志严格校验与 `sample/step` 入口 |
| [joint_tracking.hpp](joint_tracking.hpp) / [joint_tracking.cpp](joint_tracking.cpp) | Day 7 C++ 关节跟踪状态机：参考/位置/速度/变化率/误差保护/急停，复用 RobotConfig/State/Action/TrajectoryStepResult，不叠加位置 PD |
| [joint_tracking_c_api.cpp](joint_tracking_c_api.cpp) + [wheelleg_joint_tracking.h](../../include/kairtos/wheelleg_joint_tracking.h) | 关节跟踪 C ABI v3：显式action_written诊断、无效状态/NaN与超时统一自动停车/锁存/恢复、独立request_emergency_stop、急停与非法配置/观测解耦、故障reset平滑重使能、锁存保持目标、参考丢失区分、原始0/1严格校验 |
| [velocity.hpp](velocity.hpp) / [velocity.cpp](velocity.cpp) / [velocity_c_api.cpp](velocity_c_api.cpp) | **v0.1 原始实现未改写**，保留作为数值对照；旧 `wheelleg_velocity.h` 仍可调用 |
| [velocity.mk](velocity.mk) | 把旧/新对象编译进同一个动态库、原生架构测试和 Python 回归入口 |

## 12-DOF 与 16-DOF

`make_wheelleg_12dof_config()` 的主动关节顺序固定为：

```text
0 FL_hip_pitch, 1 FL_knee
2 FR_hip_pitch, 3 FR_knee
4 RL_hip_pitch, 5 RL_knee
6 RR_hip_pitch, 7 RR_knee
8 FL_wheel, 9 FR_wheel, 10 RL_wheel, 11 RR_wheel
```

`make_wheelleg_16dof_config()` 仍表达旧的“每条腿外展/髋俯仰/膝 + 4 轮”16 个主动关节，默认站姿、关节范围和 17 个 link 惯量来自同一份 `RobotConfig`。四个髋外展 link 在 12-DOF 仿真里通过固定连接保留，质量和惯量没有删除；派生 MJCF 与生成规则见 [12-DOF 模型说明](../../hal/sim/wheelleg/mjcf_12dof/README.md)。

## 正运动学（Day 3）

`forward_kinematics(const RobotState&, const RobotConfig&, KinematicsResult&)` 只接受 12-DOF 拓扑与有效状态，计算顺序为 `FL/FR/RL/RR` 的髋俯仰、膝角 `q ∈ R^8`，输出四个**轮碰撞圆柱几何中心**相对 `base_link` 原点的 `P ∈ R^(4×3)`。坐标定义为 X 前、Y 左、Z 上；`base_link` 原点/几何中心/质心不重合，不能混用。四条腿使用 `leg_geometry.hpp` 中各自真实的三维偏移与固定安装四元数，不能用理想腿复制或只取偏航投影。

单腿理想公式先作为数学 sanity check：`x=-L1 sinθ1-L2 sin(θ1+θ2)`，`z=-L1 cosθ1-L2 cos(θ1+θ2)`；真实三维链 `T_B_Ci = T(base→abd)·T(abd→hip)·R(hip_q)·Ry(θ1)·T(hip→knee)·R(knee_q)·Ry(θ2)·T(knee→wheel)·T(wheel→center)` 在 `kinematics.cpp` 用栈上 3×3 位姿复合实现。NaN/Inf、非法四元数、无效状态、主动髋外展或 16-DOF 拓扑都返回 false 且不写输出。

`forward_kinematics()` 会在整机入口检查 `state.age_s` 是否在 `RobotConfig::observation_timeout_s` 内（默认 0.10 s，等于边界接受、超过拒绝）；`forward_leg_kinematics()` 保持无状态数学函数，可离线计算历史角度。C ABI 为 v2，状态含 `age_s`、配置含 `observation_timeout_s`。关节拓扑由 [robot_topology.hpp](robot_topology.hpp) 的 `valid_robot_topology()` 统一校验 `id/leg/role/name` 与顺序，速度控制器和运动学共用；交换 FL/FR 整组关节配置会被同时拒绝。

详细坐标/几何表、C ABI、零分配约束与交叉验证见[轮腿正运动学与坐标系规范](../../docs/architecture/wheelleg_kinematics.md)。1000 组随机关节角（4000 个轮心）与 MuJoCo `mj_forward()` 的最大误差约 `7.581e-13 mm`，低于 `0.1 mm` 验收门槛；默认站姿四轮坐标与给定参考一致。

### 微分运动学与几何雅可比（Day 4）

`compute_leg_jacobian()` 输出 3×2 `LegJacobian`（行 x/y/z、列 [髋,膝]，单位 m/rad），`compute_wheel_velocity()` 计算 `v=J·qdot` 的机体系轮心相对速度（m/s），`differential_kinematics()` 对有效未超时 12-DOF 状态输出四腿 J 与四轮心 v。三者均由 `LegKinematicChain` 与 Day 3 FK 共享同一三维链，使用旋转关节公式 `J_j=a_j×(p_c-p_j)`，保留安装偏角导致的 y 分量；不含机身运动和轮自转。`differential_kinematics()` 复用共享拓扑/状态时效检查，拒绝 NaN/Inf 角速度或 16-DOF，失败不改输出，实时路径零分配。

C ABI 保持既有 v2 兼容，仅新增 `wheelleg_kinematics_leg_jacobian/wheel_velocity/differential` 及新结构体；Python 适配新增 `leg_jacobian()`、`wheel_velocity_from_jacobian()`、`differential_kinematics()`，并在构造时检查三个新增符号，遇到旧版 v2 库会抛出明确的 `KinematicsLibraryError`。原生中心差分最大元素误差 `1.731e-10 m/rad`（目标 `<1e-7`），MuJoCo `mj_jacGeom` 24000 个元素最大误差 `7.216e-16 m/rad`（目标 `<1e-8`），`mj_objectVelocity` 4000 个轮心速度最大误差 `1.998e-15 m/s`（目标 `<1e-7`）；单关节隔离覆盖全部八个髋/膝关节。推导和结果见[微分运动学与几何雅可比](../../docs/architecture/wheelleg_jacobian.md)。

### 逆运动学（Day 5）

`inverse_leg_kinematics()` 以参考角和余弦定理双分支为候选，使用真实 FK 与几何雅可比做阻尼最小二乘（DLS）修正，输出 `LegIKResult`（髋/膝角、回代位置、受约束轴误差、迭代次数、状态）；多解优先靠近参考姿态，关节角始终夹在 `RobotConfig`/`JointLimits` 内。每条腿只有两个角度自由度，三个目标坐标通常不在可达曲面上；`LegIKTarget.free_axes_mask` 可按轴放开约束（抬轮实验放开 Y，只约束 X/Z）。`inverse_kinematics()` 复用共享拓扑/Age 检查；任一腿失败则四腿整机结果不更新。

状态码包括 `ok/invalid_argument/invalid_config/invalid_state/stale_state/target_too_far/unreachable/joint_limit/not_converged/numeric_error/discontinuous_solution`；支持最大迭代硬上限、NaN/Inf 拒绝、完全伸直正阻尼处理。新增独立最终输出连续性门限 `max_solution_delta_rad`（默认 0.05 rad/每关节）和 `branch_switch_allowed`（默认 false）：接近伸直奇异时若只能跳到另一分支，返回 `discontinuous_solution`，不输出突跳；独立全局回代可显式允许切换。自由轴在解析初值前由参考姿态 FK 填充，占位值不参与种子。C ABI 以**追加** `WheelLegKinematicsIKContinuityConfig`、`default_ik_continuity_config/inverse_leg_with_continuity/inverse_with_continuity/ik_abi_version` 提供连续性，旧4字段 `IKSolverConfig` 与旧 `inverse_leg/inverse` 原样保留；Python 新适配器使用扩展函数，并在进入 ctypes 前严格校验整数类型/范围（`max_iterations 1..10000`、mask `0..6`，拒绝浮点/大整数回绕）。随机 1000 组 ×4 腿 FK→IK→FK 回代 4000/4000 成功、最大误差 `9.97e-4 mm`、0 越限；10000 次 IK 零堆分配。FR 跨伸直严格模式接受189步后 `discontinuous_solution`，允许切换时251/251成功且最大跳变0.121047 rad；FL 连续抬轮100×1 mm最大误差 `3.944e-8 mm`、Y自然漂移 `0.1625 mm`、无分支切换。详见[轮腿逆运动学与连续抬轮](../../docs/architecture/wheelleg_ik.md)。

### 末端轨迹规划（Day 6）

`sample_trajectory()` 在外部传入的相对时间上对每段五次多项式 `s(u)=10u³−15u⁴+6u⁵` 求位置、速度、加速度；`t≥T` 返回终点且速度/加速度为零。默认配置限制峰值线速度 `0.25 m/s`、峰值线加速度 `1 m/s²`、关节角速度 `12 rad/s` 与 XZ FK 回代误差 `0.1 mm`；过快轨迹以 `limit_exceeded` 明确拒绝，不自动重规划时间。`execute_trajectory_step()` 顺序执行“采样→首帧初始姿态一致性→IK→关节位置限位→以实际指令时刻为基准的独立关节速度检查→独立 FK 回代”，全部通过才更新 `TrajectoryExecutionState` 的参考角、成功时刻和实际指令时刻。失败帧保留参考角、成功时刻与结果，但实际指令时刻推进到本周期（控制器保持旧指令），并保留 IK 诊断 `last_ik_status`；速度分母封顶一个 `control_period_s`，连续失败/暂停重试不会累积额度。首帧目标与初始参考角 FK 的受约束位置超过 IK 位置容差时返回 `initial_pose_mismatch`，不再以零速度接受3 mm首帧偏移。`max_solution_delta_rad` 只做 IK 连续性，不能代替关节速度检查。

审计回归：`max_joint_speed_rad_s=1.0` 的标准抬升在 t=0.32 s 首次拒绝，t=0.34 s 同目标重试、连续重试、暂停0.5 s 后重试均仍拒绝；仅实际指令时刻推进，参考角和成功时刻保持 t=0.30 s 的有效值。C ABI v2 在窄化前拒绝原始 `free_axes_mask` 值 7/256/258/262/263/`UINT32_MAX`（`validate/sample/step` 全部 `INVALID_CONFIG`），`branch_switch_allowed`、`state.valid`、`hip_abduction_actuated`、`has_success`、`has_command` 仅接受0/1。

Python `TrajectoryAdapter`/`TrajectoryState` 通过追加的轨迹 C ABI v2 调用同一 C++ 核心。`FL Wheel Lift and Return` 实验覆盖 0–0.5 s 站立、0.5–1.5 s 抬升、1.5–2.0 s 保持、2.0–3.0 s 放下、3.0–3.5 s 恢复，共 176 点：IK `176/176` 成功、最终约束位置误差 `1.461e-13 m`、最大 XZ FK 误差 `7.629e-8 mm`、髋/膝最大速度 `0.5443/1.2625 rad/s`、0 关节越限/超速、0 膝分支切换、重复执行176点完全一致。核心采样10000次与执行1000次零堆分配。推导、接口、状态码、异常原子性与结果见[轮腿末端轨迹规划](../../docs/architecture/wheelleg_trajectory.md)。

### 关节轨迹跟踪与真实动力学（Day 7）

`JointTrackingController::update()` 复用统一 `RobotState`、`RobotConfig`、`RobotAction` 和 `TrajectoryStepResult`：校验 12-DOF/观测年龄/有限性，映射单腿轨迹目标与角速度，计算 `e_q=q_ref−q_actual`、`e_qdot=qdot_ref−qdot_actual`，检查机械位置限位、腿/轮目标速度、指令变化率与连续误差；腿成功输出位置目标、4轮保留速度目标。C++ 不重复计算位置 PD；MuJoCo 腿执行器继续使用原 Kp=50/Kd=1.5、轮Kd=1.0、17 N·m，控制周期20 ms/物理0.002 s×10。

降级与保护（三轮审计修复）：进入保持只锁存一次有效腿部目标，后续恒持不随实际q漂移。无效状态(valid=false/NaN/结构错)与观测超时统一为观测故障：首次即用上一有效指令/默认站姿锁存目标并写四轮0，`action_written=1`；未达阈值返回`invalid_state`/`stale_observation`可恢复，达到`max_observation_loss_cycles=5`统一升级`persistent_observation_loss`锁存到reset，绝不读取损坏/过期状态关节位置。急停先于普通RobotConfig/JointTrackingConfig校验和valid/age；非法rate=0+急停仍锁存急停/写停车动作；独立C ABI/Python `request_emergency_stop()`不依赖普通配置；Python update的合法急停在普通参数非法时不抛ValueError；省略now_s用独立monotonic检测同一时间戳冻结观测。故障reset后若此前有锁存/保持/急停则置rearm_required：下一有效观测同步实际角为起点，用三次平滑插值s(u)=3u²−2u³按每关节min(v_command,v_tracking,v_joint)限速(1.6余量)恢复站姿，期间轮速0并检查位置/速度误差；`rearm_in_progress=16`达标且误差合格后才`ok`并允许运动。C ABI v3显式诊断action_written，所有可定位错误同步last_status/update_count，原始0/1严格校验；短时参考丢失可恢复/持续升级persistent_reference_loss，tracking_error_exceeded和emergency_stop各自锁存；逐关节变化率统一min(max_command_rate,max_joint_speed,joint.max_velocity)。 本轮追加：C ABI在任何普通提前返回前同时检查配置急停请求与控制器内部急停锁存，独立request后注入原始非法参考/非法配置仍优先写停车动作；Python在普通观测/配置解析前先锁存急停，损坏观测或`None`参数不再阻断并同周期写轮速0；重使能每个周期按当前限速重校验候选步长，超限时从上一有效指令重规划剩余三次平滑轨迹（3→0.5rad/s收紧无超限）；保护实验每场景新建独立适配器，实验顺序无关。 最终保护优先级：指针→主动/锁存急停→无效/超时/锁存观测故障→非法参考/参考丢失→限位/跟踪误差→正常控制。原始非法参考不再提前返回，而写轮速0保持并`action_written=1`；无主动急停的NaN/超时+非法参考仍由观测故障优先停车。报告/保护CSV新增`max_forward_displacement_mm`、`time_to_peak_displacement_s`、`body_settling_time_s`、`wheel_settling_time_s`，用2ms物理步长测NaN/超时前冲44.315mm@260ms/稳定2.596s、轮速2.104s，独立急停40.402mm@236ms/2.576s/2.134s；`moving_emergency_stop`后10场景1785周期。 D11接触观测/分析：WheelLegObservation新增wheel_center_body_m/world_m、wheel_ground_gap_m，以及MuJoCo geom_xpos真值、A-B残差、独立接触flags；D11双路径与间隙定义见文档；三实验603周期残差最大1.111e-12mm，轮地间隙-8.097…95.558mm；稳态lift严格phase hold_lifted25帧t1.52–2.00s，free RMSE0.0966231rad；contact analysis SVG/JSON五阶段四子图及四事件。 构建依赖修复：wheelleg-experiment/wheelleg-sim依赖速度控制器库+运动学库；wheelleg-controller-test也依赖运动学库；Windows启动脚本先建两库。16DOF observation将12DOF路径A标记不可用并置None，仅保留MuJoCo路径B真值，避免忽略髋外展。 D12新增纯C++17 support_geometry.hpp/cpp/C ABI：compute_support_polygon()单调链凸包(四点/三点有效、线段/点/空/共线/重复点显式退化)与compute_static_stability_margin()内正外负有符号最小边距；不依赖MuJoCo/动态内存。Python SupportGeometryAdapter复用同库；模型观测新增四轮法向力/加权接触中心与双路径CoM；五图及结论见wheelleg_support.md。 P1修复：支撑裕度None的JSON null/CSV空/SVG断线及四种退化报告回归；D12事件/结论全数据驱动，固定参考只在测试；新增世界接触力z分量的wheel_vertical_support_force_n与wheel_support_mask（向上法线+竖直支撑阈值），墙面接触不计地面支撑。 P1/P2修复：D11/D12共用可选事件检测，不强制RR；ground vertical support与all-env vertical分离；稳态CoM敏感性正式写入JSON/文档。 D13公开接口：probe.hpp/C ABI describe fixed-capacity external-time ProbeMode/ProbeState/waveform; concrete strategy implementation is kept local private and not pushed. 整改：公开make check/wheelleg-probe-test仅运行不依赖具体策略的地形/传感器测试；策略C++与私有实验测试在ignored tests/private，私有实现缺失时make目标显式提示。

真实 MuJoCo 三项主实验（原增益/限幅不变）：静态站立251周期；固定机身抬轮176周期（FL持续离地101/176、最大XZ轮心误差11.90mm）；自由机身抬轮176周期（倾角22.17°、同步接触真值FL全程0/176离地、RR83周期，捕获`goal_not_achieved`）；抬轮稳态窗口为实际保持[1.5,2.0]s（固定RMSE0.03919、自由0.09600rad）。10个2–5s保护动力学1785周期全部通过：急停后1s/2s高度404.90/404.06mm；持续IK锁存、短时参考/观测丢失可恢复；仅观测超时无急停自动轮速0，预轮速3rad/s、过期3s→FL实际0.000728rad/s、前向位移-2.098mm（旧2.967rad/s、868.96mm）；活动腿部编码器NaN注入151周期→4 invalid_state+147 persistent_observation_loss，151写轮速0保持且同路径停车；短暂观测丢失后恢复驱动；故障reset后2周期`rearm_in_progress`(最高率2.1419rad/s<3、无command_rate_exceeded)→`ok`，随后FL实际轮速2.9766rad/s，全段最大倾角0.812°、力矩7.5706N·m；非法配置+急停仍优先。主603+保护1785周期零指令位置/速度越限、非有限输出、力矩饱和；重复运行主CSV/JSON/保护CSV/4SVG字节一致；跟踪update10000次零分配。详见[轮腿关节轨迹跟踪与真实动力学验证](../../docs/architecture/wheelleg_joint_tracking.md)。

Python 旧观测布局仍为 12 腿槽位 + 4 轮，12-DOF 的四个固定外展槽位补 `0`；统一适配层 [unified_controller.py](../../hal/sim/wheelleg/unified_controller.py) 使用 [ACTIVE_16DOF_REFERENCE_INDICES](../../hal/sim/wheelleg/constants.py) 取出 8 个活动腿量 + 4 个轮量，旧 [cpp_controller.py](../../hal/sim/wheelleg/cpp_controller.py) 只作为旧 C ABI 对照。

## 速度控制律与错误处理

`VelocityController` 采用与 v0.1 相同的物理公式，但所有参数从 `RobotConfig` 读取：

```text
feedforward = target_vx_mps / wheel_radius_m
feedback    = clamp(velocity_kp * (target_vx_mps - state.vx_body), -correction_limit_rad_s, +correction_limit_rad_s)
wheel_cmd   = clamp(feedforward + feedback, -wheel_speed_limit_rad_s, +wheel_speed_limit_rad_s)
```

12-DOF 下 8 个位置模式腿关节取 `default_joint_positions_rad`，4 个速度模式轮取 `wheel_cmd`。默认 `Kp=2.0 (rad/s)/(m/s)`、校正上限 `2.0 rad/s`、轮速上限 `13.0 rad/s`、轮半径 `0.10 m`、控制周期 `0.02 s`、观测超时 `0.10 s`。

`update` 返回统一状态码，**失败时不写 `RobotAction`**：`invalid_config`、`valid=false`/NaN/长度不符的 `invalid_state`、`age_s > observation_timeout_s` 的 `stale_observation`、非有限 `invalid_command`、横向/偏航/未知模式的 `unsupported_command`、中间溢出的 `numeric_error`。C ABI 句柄只在 `wheelleg_controller_create` 分配一次；10,000 次 `VelocityController::update` 和 1,000 次 C ABI 更新的 `operator new` 计数均为 0。

## 构建与验证

Linux/WSL 项目根目录：

```bash
make wheelleg-controller-lib       # build/libwheelleg_velocity.so，含旧/新 C ABI
make wheelleg-controller-test      # 旧基线原生测试 + 新架构原生测试 + Python 回归
make wheelleg-kinematics-lib       # build/libwheelleg_kinematics.so
make wheelleg-kinematics-test      # FK/IK/轨迹/关节跟踪原生+MuJoCo交叉验证+三项真实动力学实验
make wheelleg-experiment           # 12-DOF + 统一控制器固定 10 组实验
python3 -m hal.sim.wheelleg        # 默认 12-DOF / unified 后端
```

Windows：

```powershell
powershell -ExecutionPolicy Bypass -File .\build_wheelleg_controller.ps1
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1
```

Windows DLL 链接必须使用 `-Wl,--exclude-all-symbols`；MinGW 默认导出 CRT/libstdc++ 符号会干扰同进程 MuJoCo 的模型加载。统一 C ABI 也不使用全局 `operator new`，句柄用 `malloc + placement new` 显式管理，实时 `update` 无分配。默认启动脚本使用 12-DOF `unified`；`-Controller reference` / `cpp` 保留旧基线对照。

原生架构验收在 [wheelleg_controller_architecture_test.cpp](../../tests/wheelleg_controller_architecture_test.cpp)，Python 适配/真实闭环在 [wheelleg_unified_controller_test.py](../../tests/wheelleg_unified_controller_test.py)，状态估计、过期观测、旧新输出与零分配均有对应断言。v0.1 的原始 16-DOF 记录保存在 Git 标签 `wheelleg-v0.1`。

## 容易踩的坑

- 不要把 `RobotConfig::joint_count`、旧的 12 腿观测布局和 MuJoCo 原始 XML 顺序混为一谈：三者用途不同；新活动顺序以 `RobotConfig` 为准。
- 不要把旧 `velocity.hpp` 改写成新接口的薄壳；它必须保持 v0.1 数值，才能做旧新对照。
- 12-DOF 只是取消主动髋外展；不能删除对应 link 的质量/惯量或把整机变轻。
- 当前没有实现转向、运动学/动力学模型、LQR/MPC/RL 或真机 STM32/CAN；接口与数据字段已预留，但真实执行仍只有直线速度控制。

D15：`body_height.hpp/cpp` 实现固定容量四腿协调、五次高度前馈、外部时钟与 IK/限位/独立 FK 回代事务，每周期只调用一次 `JointTrackingController::update`；`body_height_c_api.cpp` 与 `include/kairtos/wheelleg_body_height.h` 提供独立 ABI v1 并编入既有运动学库。急停/观测保护优先于普通参数校验，规划失败冻结该段并要求新序号重起，`reset` 不解除跟踪器锁存。详细状态机、G01–G16 与 H/P 回归见 [D15 架构文档](../../docs/architecture/wheelleg_body_height.md)。
