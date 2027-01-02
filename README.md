# KaiRTOS

**面向机器人控制与计算协同设计的 Linux 用户态实时控制运行时**

[系统架构](docs/architecture/README.md) · [公共接口](include/kairtos/README.md) · [实验手册](docs/experiments/README.md) · [硬件路线](docs/hardware/README.md) · [轮腿仿真](#轮腿机器人-mujoco-仿真) · [参与贡献](CONTRIBUTING.md)

一个每 5 ms 运行一次的控制器，可能一直在使用 40 ms 前的传感器数据。即使每次计算都按时完成，机器人仍可能因反馈滞后而失去平衡。

KaiRTOS 将周期调度、带时间戳的观测缓冲、控制算法和设备接口集成在同一个控制循环中。每次输出都能追溯到对应的采样时刻、控制器请求值和实际施加值。研究者可以固定模型与控制器，单独改变观测延迟，量化时序变化对闭环性能的影响。

当前版本提供 **C11 运行时库、C++17 反馈控制器、倒立摆仿真和 Linux 计时工具**，并附带可选的 **轮腿机器人 MuJoCo 仿真**：默认 12-DOF 主动方案，保留 16-DOF 参考模型，统一 C++17 `RobotConfig / RobotObservation / RobotState / MotionCommand / RobotAction / Controller` 接口、迁移后的速度控制器及 12-DOF 正运动学。C 示例可在普通 Linux 主机上运行，无需机器人硬件。

## 系统架构

Linux 决定应用线程何时获得 CPU。KaiRTOS 在线程内决定哪些任务到期、控制器使用哪一帧观测，以及何时向设备提交动作。

```mermaid
flowchart TD
    Clock["虚拟时间或 Linux 单调时钟"] --> Scheduler["周期调度器"]
    subgraph Runtime["KaiRTOS 运行时"]
        Scheduler -->|"每 1 ms"| Sample["采样任务"]
        Scheduler -->|"每 5 ms"| Control["控制任务"]
        Sample --> History["带时间戳的观测缓冲"]
        History -->|"观测与数据年龄"| Control
        Check["数值检查与输出限幅"]
    end
    Control -->|"调用"| Algorithm["可替换控制器"]
    Algorithm -->|"请求力"| Check
    Check -->|"写入动作"| HAL["设备接口 · 仿真小车"]
    HAL -->|"读取状态"| Sample
```

图中周期来自[默认实验配置](configs/demo.h)。当采样与控制同时到期，运行时先采样，再根据目标时间选取观测。两次控制更新之间，仿真设备保持上一次施力。

| 组件 | 职责 | 接入点 |
|---|---|---|
| [周期调度](runtime/scheduler/scheduler.c) | 按周期和注册顺序调用任务 | `kr_every`、`kr_tick` |
| [观测缓冲](runtime/buffer/history.c) | 在固定容量的历史记录中查找不晚于目标时刻的最新帧 | `kr_push`、`kr_at` |
| [控制循环](runtime/loop/loop.c) | 检查数据年龄、执行控制、限制输出，故障时请求停用设备 | `kr_init`、`kr_step`、`kr_stop` |
| [控制器](controllers/balance/balance.cpp) | 根据观测及其年龄计算动作，支持通过 C 接口接入 C++ 算法 | `kr_control_fn` |
| [硬件抽象层](hal/sim/cart.c) | 封装设备读取、动作写入与停用操作 | `kr_cart_io` |
| [Linux 时钟](platform/linux/clock.c) | 读取单调时钟，按绝对目标时刻唤醒线程 | `kr_clock_ns`、`kr_wait_until_ns` |

## 构建与运行

支持 Linux 和 WSL。构建需要 GNU Make、GCC、G++ 和 ar。完整测试使用 Python 3.8+ 标准库。

```bash
# 在仓库根目录执行
make check      # 构建并运行单元测试和集成测试
make compare    # 比较 0、40、80 ms 三组观测延迟
```

构建产物包括静态库 `build/libkairtos.a`、闭环仿真程序 `build/kairtos` 和主机计时工具 `build/timing`。静态库包含调度、缓冲与控制循环，应用在链接时选择控制器、设备实现和时钟后端。

## 轮腿机器人 MuJoCo 仿真

![RC_WheelLeg 16 自由度轮腿机器人在 MuJoCo 中直线行驶](docs/wheelleg_sim.gif)

*上图为原始 16-DOF 展示渲染：从默认站姿加速到 `0.20 m/s` 并直行。当前默认仿真已改为由同一模型派生的 12-DOF 主动方案。*

[轮腿仿真模块](hal/sim/wheelleg/README.md) 引入上游 RC_WheelLeg 模型，原始 16-DOF 的 19 项文件仍逐字节保留在 [mjcf](hal/sim/wheelleg/mjcf/MANIFEST.json)。按减配示意图，当前默认 [12-DOF 派生模型](hal/sim/wheelleg/mjcf_12dof/README.md) 固定四条腿的髋外展（保留固定 link 的质量/惯量），每条腿保留髋俯仰、膝和驱动轮，即 8 个腿关节电机 + 4 个轮电机；`nq=19, nv=18, nu=12`，总质量仍 `18.0377 kg`。16-DOF 模型可用 `--profile 16dof_reference` 或 `WheelLegModel(profile="16dof_reference")` 加载。

仿真是独立于小车 C 闭环的 Python HAL 层：物理步长沿用模型 `2 ms`，控制器 `50 Hz`。默认控制路径为 [统一 C++ 接口](docs/architecture/wheelleg_control_interface.md)：`RobotObservation -> WheelLegStateEstimator -> RobotState`，再与 `MotionCommand` 和集中了质量/惯量/关节/执行器/控制参数的 `RobotConfig` 一起送入 `Controller::update -> RobotAction`。当前迁移的速度控制器继续做默认站姿、轮速前馈、车身速度反馈、两级限幅和诊断；v0.1 原始实现与旧 C ABI 保留作同输入比较，旧 Python 参考控制器也可用 `--controller reference` 选择。`--delay-ms` 保持“最新不晚于目标时刻”的延迟语义，`--csv` 逐周期记录真值状态、选中观测、目标和诊断。

正运动学由 [kinematics.cpp](controllers/wheelleg/kinematics.cpp) 独立计算 8 个髋/膝角到四个轮心相对 `base_link` 的坐标；真实逐腿几何见 [leg_geometry.hpp](controllers/wheelleg/leg_geometry.hpp)，坐标系/公式/验证结果见[轮腿正运动学与坐标系规范](docs/architecture/wheelleg_kinematics.md)。1000 组随机关节角、4000 个轮心与 MuJoCo `mj_forward()` 的最大误差约 `7.581e-13 mm`，且实时计算零堆分配。

微分运动学在同一三维链上计算 3×2 几何雅可比 `J` 与轮心相对 base_link 的线速度 `v=J·qdot`；不含机身运动或轮自转。原生中心有限差分最大元素误差 `1.731e-10 m/rad`，1000 组 MuJoCo `mj_jacGeom` 的 24000 个元素最大误差 `7.216e-16 m/rad`，`mj_objectVelocity` 的轮心速度最大误差 `1.998e-15 m/s`。推导、C ABI v2 兼容扩展与结果见[轮腿微分运动学与几何雅可比](docs/architecture/wheelleg_jacobian.md)。

逆运动学在同一真实三维链上用理想二连杆余弦定理解析双分支初值 + 阻尼最小二乘（DLS）修正，多解优先选择靠近当前/上一次姿态的分支；支持关节限位、自由轴掩码、迭代上限和明确失败状态。最终输出另有独立连续性门限 `max_solution_delta_rad`（默认0.05 rad）与 `branch_switch_allowed=false`，跨越伸直奇异时返回 `discontinuous_solution` 而不是无提示跳分支；自由轴解析初值由参考姿态FK填充，占位值不影响结果；Python在ctypes前严格检查整数类型/范围。1000组随机FK目标共4000次单腿回代全部成功，最大误差 `9.97e-4 mm`、0越限；FL轮心连续抬高100×1 mm离线实验中最大误差 `3.944e-8 mm`，无膝分支切换。推导、C ABI/Python接口与实验曲线见[轮腿逆运动学与连续抬轮](docs/architecture/wheelleg_ik.md)。

Day 6 末端轨迹规划在同一 C++ 核心新增 `sample_trajectory()` 与 `execute_trajectory_step()`：五次多项式由外部时间驱动，输出目标轮心位置/速度/加速度；每周期在 IK 后独立检查关节位置、相邻实际指令时刻的角速度 Δq/Δt（失败/暂停不累积额度） 和独立 FK 回代误差，全部通过才更新参考角，失败帧保留上一有效结果/参考角和成功时刻、但推进实际指令时刻。默认峰值线速度/加速度 `0.25 m/s` / `1 m/s²`，100 mm/1 s 抬升参考表与解析导数在原生/Python 测试逐项核对。`FL Wheel Lift and Return` 按 50 Hz 覆盖 3.5 s、176 个采样点，IK `176/176` 成功、最终约束误差 `1.461e-13 m`、最大 XZ FK 误差 `7.629e-8 mm`、髋/膝最大角速度 `0.5443/1.2625 rad/s`、无关节越限/超速、重复输出完全一致。数学模型、轨迹 C ABI v2、失败重试/首帧偏移/原始C ABI整数注入回归、异常测试与四组 SVG 结果见[轮腿末端轨迹规划](docs/architecture/wheelleg_trajectory.md)。

Day 7 关节轨迹跟踪与真实动力学验证：C++ JointTrackingController 复用 RobotConfig/RobotState/RobotAction/TrajectoryStepResult，不重复叠加位置PD（保留Kp50/Kd1.5、轮Kd1.0、17N·m、50Hz）。审计修复：保持状态只锁存一次目标；急停先于普通配置与观测valid/age，非法跟踪配置(rate=0)+急停同周期仍锁存急停/写轮速0；无效状态(valid=false/NaN)与观测超时统一为观测故障停车，首次即写腿保持/轮速0并`action_written=1`，持续丢失升级`persistent_observation_loss`锁存，短暂有效观测恢复；独立C ABI/Python `request_emergency_stop()`不依赖普通配置；Python省略now_s用独立monotonic检测冻结旧观测；故障reset后2周期平滑限速重使能(`rearm_in_progress`→`ok`)后才恢复驱动，不再连续`command_rate_exceeded`。C ABI v3显式action_written，逐关节变化率=min(v_command,v_tracking,v_joint)，接触先mj_forward，稳态取保持阶段。三项主实验603周期；10个2–5s保护动力学1785周期全部通过：急停1s/2s高度404.90/404.06mm；行驶预轮速3rad/s、过期3s无急停→FL实际0.000728rad/s、前向-2.098mm（旧2.967rad/s、868.96mm）；活动腿部编码器NaN注入151周期同路径停车；短暂观测丢失恢复；重使能最高率2.1419rad/s<3、结束后FL实际2.9766rad/s。详见[轮腿关节轨迹跟踪与真实动力学验证](docs/architecture/wheelleg_joint_tracking.md)。 追加修复：C ABI提前返回同时检查内部急停锁存，独立`request_emergency_stop()`后注入原始`reference.valid=2`仍写轮速0急停；Python先锁存急停再做普通观测/配置解析，急停+`max_command_rate_rad_s=None`或15元素力矩数组不再抛异常并同周期停车；重使能每周期按当前限速重校验，恢复中途3→0.5rad/s收紧会自动重规划剩余三次平滑轨迹且无超限；保护实验每场景新建控制器，单独运行与整套顺序运行的`moving_nan`摘要完全一致。 最终P0/P2修复：C ABI取消原始非法参考提前返回，使它进入C++参考故障并写轮速0保持；无主动急停时NaN/过期观测 + 非法参考仍优先走观测故障停车（旧868.96mm前冲不再出现）；报告补齐2ms停车性能字段：NaN/超时最大前冲44.315mm@260ms、机身稳定2.596s、轮速2.104s；独立急停40.402mm@236ms、2.576s、2.134s；新增`moving_emergency_stop`场景后共10场景1785周期。 D11接触观测：observe()不推进时间，静止/步进后同态重复读取完全一致；路径A用实际关节FK(含各轮约40.7mm碰撞中心偏心)+机身位姿得四轮世界坐标，路径B独立取MuJoCo geom_xpos；三实验603周期最大FK-geom残差1.111e-12mm。新增wheel_center_world_m/wheel_center_body_m/wheel_ground_gap_m及几何真值/残差/独立接触flag；地面间隙按实际圆柱朝向/半径0.1m/半长0.015m最低点减地面z，范围-8.097…95.558mm，与接触mask独立。稳态按phase=="hold_lifted"严格25帧1.52–2.00s（static仍最后1s 51帧）；自由稳态RMSE0.0966231rad，固定0.0391931rad。输出wheelleg_contact_analysis.svg四子图+五阶段+事件注释与wheelleg_contact_report.json：FL开始收腿0.52s、RR首次离地1.04s、最大倾角22.17°@1.70s、RR重新接触2.70s；解释指令抬FL却卸载RR、FL0周期离地/RR83周期。 依赖修复：`make wheelleg-experiment`/`wheelleg-sim`显式依赖控制器库与`wheelleg-kinematics-lib`，`wheelleg-controller-test`也补运动学库，Windows start_wheelleg.ps1无条件先准备运动学DLL（D11 observe首次FK按需加载），空build可直接跑实验/启动；16DOF参考模型明确`wheel_fk_available=false`、路径A FK字段None，但保留MuJoCo几何真值（髋外展0.2rad时FL真值间隙+24.946mm、mask14），不再套错12DOF FK。 D12整机动力学分析：WheelLegObservation新增四轮轮地法向力/接触点计数/总力、法向力加权接触中心、body_mass*xipos路径A与MuJoCo subtree_com路径B双路径整机CoM、机身系/水平投影。仅累计轮碰撞圆柱-外部环境接触，多接触点累加，非轮接触排除，无接触为0，observe不推进时间；603周期CoM双路径最大残差2.238e-16m。C++17新增support_geometry.hpp/cpp/支撑C ABI+Python适配：单调链凸包、面积、有符号静态稳定裕度；四点/三点有效，二点线段/一点/无支撑/共线/重复点显式退化且不伪造裕度。重放三项D7实验保持原参数；静态自由稳态平均总法向力176.949809N vs Mg176.949837N相对误差1.587e-07；自由FL法向力初始44.70N→hold_lifted83.26N，CoM移向前左，当前数据测得RR1.04s先卸载至0N而FL仍8.27N；去掉FL的FR/RL/RR三角初始CoM在其外0.1417mm（结论由实际数据条件生成，并附反例测试），需向后右移入三角（5mm裕度约5.14mm位移），仅准静态几何必要条件。输出wheelleg_support_report.json及五组SVG（法向力/CoM/五快照支撑俯视/有符号S/姿态-力-接触同步）。详见[整机质心、接触力与支撑稳定性](docs/architecture/wheelleg_support.md)。 P1修复：退化支撑裕度全链路可空：JSON null、CSV空、SVG在无效区间断开且不把0当无效裕度；两轮/单轮/腾空/共线报告生成回归通过。D12报告删除固定参考/硬编码结论：首次离地、重接、最大倾角、收腿时刻从实际数据检测，文字与verified_conclusions按实际载荷/CoM/接触条件生成，数据改8.27→12.27N或反向FL载荷趋势时报告随之更新并可推翻原假设。新增wheel_vertical_support_force_n/total_vertical_support_force_n/wheel_support_mask与向上法线筛选；墙面水平法线即使normal>1N也因竖直支撑0/法线不向上而不进入支撑mask，斜面/台阶适用范围已文档化。 P1统一事件修复：D11与D12共用_detect_free_body_events()，不强制RR离地/重接，缺失事件JSON为null、SVG省略并显式no event；完整run_tracking_experiments入口用注入反事实worker输出的测试覆盖四轮始终接地、FL先离地/RR始终接地、RR离地不重接。P2-1新增wheel_ground_support_force_n/total_ground_support_force_n，wheel_support_mask只由向上法线地表正竖直分力筛选，保留wheel_vertical_support_force_n作为所有环境接触竖直合力，地面86.436N/墙面摩擦-85.489N反例不再漏支撑。P2-2新增steady_state_com_sensitivity：排除FL的S在0.20/0.50/0.20–0.50均值/静态4–5s均值=-7.326/-0.142/-3.028/-3.867mm，到+5mm需移动12.326/5.142/8.028/8.867mm；每状态先验证FR/RL/RR确有效支撑。 D13通用基础（公开部分）：新增terrain.py冻结TerrainConfig并仅在指定WheelLegModel实例修改floor/四轮编译摩擦，非法/NaN/Inf/负值拒绝，实际接触参数从data.contact读取；sensor_observation.py明确区分可部署候选通道与仿真真值标签；提供C++主动激励POD接口/C ABI和Python ProbeAdapter（steady、uniform_acceleration、front_wheel_pulse；外部时间、sin²、固定容量、stop/reset、非法配置原子拒绝）。15工况实机式预实验驱动、具体策略实现、核心CSV/JSON/SVG/SQLite与实验结论按隐私要求只存本地ignored目录，不提交不公开；公开README/测试不披露环境辨识结果。 P2遗留修复：fl_lift_com_geometry与steady_state_com_sensitivity共用0.50s状态；FR/RL/RR任一缺有效地表支撑时三角形/面积/S/移动建议/投影全部无效null，不再从缺失轮零坐标生成假三角形。 整改P1/P2：公开测试只验证独立地形/传感器接口并纳入make check，策略依赖测试移至ignored私有区；摩擦校验改为逐接触min/max/最大误差/逐轮异常全匹配，不再用min掩盖单轮异常；特征提取拒绝truth标签并通过修改全部真值字段的反事实测试证明结果逐位不变；ProbeMode入C ABI前严格拒绝bool/float/越界整数。 D14公开基础：新增sensor_noise.py通用传感器噪声模型与运行时validate_sensor_observation校验（默认拒绝四轮/三轴异常长度、非有限值）；tests/wheelleg_sensor_noise_test.py覆盖N01–N15并加入make check，包括逐16通道均值/std、通道间相关近0、非默认独立std配置、显式故障注入路径。D14 已完成通用传感器噪声模型、逐通道统计及可复现性验证。环境辨识实验与研究分析由独立私有工作区维护，公开仓库仅提供通用仿真基础设施。

**Windows 一键启动**：首次运行会自动创建项目内的 `.venv` 并安装依赖，之后直接打开查看器。

```powershell
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1
# 旧基线对照可按需选择
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1 -Controller cpp
```

**手动运行或无窗口实验**：

```bash
python3 -m pip install -r hal/sim/wheelleg/requirements.txt
python3 -m hal.sim.wheelleg --info
mkdir -p results
python3 -m hal.sim.wheelleg --seconds 5 --vx 0.2 --csv results/wheelleg.csv
python3 -m hal.sim.wheelleg --viewer
# 构建 C ABI 动态库；默认已是 12-DOF + unified C++ 控制器
make wheelleg-controller-lib
python3 -m hal.sim.wheelleg --controller unified --seconds 5 --vx 0.2 --csv results/wheelleg.csv
# 重跑 12-DOF 统一控制器的 10 组基线实验
python3 -m hal.sim.wheelleg.experiments --output results/wheelleg_phase1
```

当前统一控制器只做站姿保持与直线速度控制，不包含转向、trot、越障、动力学、LQR/MPC/RL 或策略权重回放，也尚未接入 C 的 `kr_loop` 或真机执行器。模型一致性边界见[轮腿仿真说明](hal/sim/wheelleg/README.md)，数据流和旧新对照见[统一接口架构](docs/architecture/wheelleg_control_interface.md)，10 组结果与验收边界见[Phase-1 基线实验](docs/experiments/wheelleg_phase1.md)。

Windows 下可直接运行真实 MuJoCo 测试脚本：先构建 DLL、检查依赖、运行故障注入回归和全部 10 组实验，再**默认打开 MuJoCo 窗口逐组播放轮腿机器人**。窗口左上角实时显示工况、目标速度、延迟、仿真计时、实测速度/倾角/最低高度和 PASS/FAIL；每组结束停留显示结果，然后自动进入下一组。`N` 在结果结束后切到下一组，`R` 从头重播，关闭窗口退出。服务器或 CI 可加 `-Headless` 只跑数据测试：

```powershell
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

如果项目 `.venv` 由 `uv` 创建且其 `pyvenv.cfg` 的 `home` 指向 `WindowsApps` 下的商店 Python 临时别名，脚本会在启动 `python.exe` 前自动改用同主次版本的稳定安装路径，避免第二个子进程偶发报 `Unable to create process using ...` 并以 101 退出。修复逻辑见 [wheelleg_venv.ps1](wheelleg_venv.ps1)，不会改系统 Python 或全局 PATH。

## 基准实验 · 观测延迟如何影响平衡

[小车倒立摆模型](hal/sim/cart.c) 从竖直静止状态开始，在第 1 秒受到 1 rad/s 的角速度扰动。实验保持控制器增益、5 ms 控制周期和 ±20 N 施力上限不变，仅改变观测延迟。倾角绝对值达到 30° 或仿真时间达到 7 秒时停止。

| 观测延迟 | 峰值倾角 | 停止时刻 | 结果 |
|---:|---:|---:|---|
| 0 ms | 4.256° | 7.000 s | 未达到倾倒阈值 |
| 40 ms | 6.109° | 7.000 s | 未达到倾倒阈值 |
| 80 ms | 30.209° | 1.653 s | 达到倾倒阈值 |

以下命令分别导出控制轨迹和主机唤醒记录。

```bash
mkdir -p results
./build/kairtos --delay-ms 40 --csv > results/control.csv
./build/timing --csv > results/wakeup.csv
```

在 40 ms 延迟组中，扰动发生于 1000 ms。控制器到 1040 ms 才首次读到受扰时的角速度，并请求 6.95 N 的水平力。此时摆杆已倾斜 2.33°，而控制器看到的倾角仍为 0°。

**测量范围**　表中数值来自固定步长仿真。`make timing` 独立测量 Linux 线程唤醒偏差。`make paced` 按主机时钟推进仿真，仍保持 1 ms 的模型步长。当前版本不会自动把主机抖动注入闭环，以上结果仅适用于给定模型和实验条件。

## 项目状态与路线

KaiRTOS 目前处于软件原型阶段。运行时采用单线程非抢占式调度，依赖 Linux 管理线程、内存和硬件资源，尚无硬实时保证。现有 C 设备接口仍使用小车水平力；轮腿机器人目前通过独立的 MuJoCo 12-DOF 仿真、统一 C++ 控制器/状态/动作接口和迁移后的速度控制器验证，尚未接入 C 运行时和真机执行器。

后续工作围绕三个可验证的目标展开。

- **调度与控制协同**　引入任务计算开销和截止时间，在相同负载下比较不同调度策略的控制误差与逾期率。
- **时序回放**　将树莓派上的实测时序映射到仿真的观测到达与动作生效时刻，分别评估感知和执行延迟。
- **轮腿平台接入**　已完成原模型引入、MuJoCo 仿真、12-DOF 减配派生、统一 RobotState/MotionCommand/RobotConfig/RobotAction 接口、最小状态估计器和速度控制器迁移；下一步实现运动学、动力学、姿态控制等算法，再定义实物 HAL、完成 STM32/CAN 离线报文与板端测试。

## 参与贡献

欢迎通过 Issue 提交可复现的实验结果、故障案例或接口提案。提交代码前请运行 `make check`。涉及性能的改动，请附上测试平台、负载、参数和对照结果。详见[贡献指南](CONTRIBUTING.md)。

D15 已完成自由机身高度与四腿协调运动：C++ 五次轨迹/四腿 IK/独立 FK 回代/单一关节跟踪器、独立 C ABI v1、Python 仿真与实验、G01–G16 原生回归、P01–P05 动力学故障回归，以及 H01–H05 五组各 401 行实测和六张 SVG。第一轮验收修复已补齐 Python 异常观测急停优先、轨迹终点机器精度容差、真实 16-DOF 模型拒绝、方向/参考独立判定、汇总工况集合与运行标识绑定；CI 已把 H01–H05/P01–P05 纳入自动验收。实现说明与实测结果见 [D15 架构文档](docs/architecture/wheelleg_body_height.md)；构建验证命令为 `make wheelleg-body-height-test`、`make wheelleg-body-height-experiment` 和 `make -j2 check`。本轮仅完成 12-DOF 平地仿真，不包含 D16 高度外环。
