# 架构决策 · 我们到底在做哪一层

[首页](../../README.md) · [公共接口](../../include/kairtos/README.md)

轮腿机器人从 v0.1 的单一速度函数扩展为 `RobotConfig + RobotObservation + RobotState + MotionCommand + Controller + RobotAction` 统一接口，并默认运行 12-DOF（每条腿固定髋外展，保留髋俯仰、膝、驱动轮）仿真。数据流、16/12 自由度映射、状态码、旧实现对照和实时零分配约束见[轮腿统一控制接口与 12-DOF 架构](wheelleg_control_interface.md)。

12-DOF 正运动学把 8 个髋/膝角 `q ∈ R^8` 映射到四个轮心相对 `base_link` 的 `P ∈ R^(4×3)`。世界系/机身系/髋关节系/轮心系的定义、四条腿从 MJCF 提取的非对称几何、理想二连杆与真实齐次变换链、C ABI 及 1000 组 MuJoCo 交叉验证见[轮腿正运动学与坐标系规范](wheelleg_kinematics.md)。

微分运动学在同一三维机械链上把髋/膝角速度映射为轮心相对 `base_link` 的线速度 `v=J(q)qdot`：3×2 几何雅可比由旋转关节公式 `J_j=a_j×(p_c-p_j)` 得到，保留安装偏角产生的 y 分量。理想二连杆解析解、中心有限差分、静止/仅轮自转/逐个八关节隔离运动、奇异姿态、C ABI v2 向后兼容扩展，以及 1000 组 `mj_jacGeom` / `mj_objectVelocity` 交叉验证见[轮腿微分运动学与几何雅可比](wheelleg_jacobian.md)。

逆运动学 `IK: p→q` 用理想二连杆余弦定理/`atan2` 解析双分支初值，再对真实三维 FK/几何雅可比做固定上限的阻尼最小二乘（DLS）修正；多解选靠近当前/上一次姿态者，自由轴先由参考姿态 FK 填充，最终输出另受独立 `max_solution_delta_rad` 连续性门限保护（默认0.05 rad，`branch_switch_allowed=false`）。FR 跨越伸直姿态的回归默认在189步后返回 `discontinuous_solution`，不再无提示跳分支；显式允许切换时251/251成功并测量到0.121047 rad分支跳变。每条腿仅2个位置自由度，三轴全约束只适用于可达二维曲面目标；1000组随机FK目标共4000次单腿回代成功率100%，最大误差 `9.97e-4 mm`；FL连续抬轮100×1 mm实验最大误差 `3.94e-8 mm` 且无膝分支切换。推导、状态码、异常处理、C ABI v2 兼容扩展与结果见[轮腿逆运动学与连续抬轮](wheelleg_ik.md)。

Day 6 末端轨迹用每段五次多项式 `s(u)=10u³−15u⁴+6u⁵` 生成位置、速度、加速度，外部时间驱动且核心无 sleep/动态分配。带状态的周期执行器按“采样→首帧初始姿态一致性→IK→关节位置限位→以实际指令时刻为基准的独立角速度 Δq/Δt→独立 FK 回代”检查，全部成功才提交新参考角；失败保留上一有效结果/参考角与成功时刻，但推进实际指令时刻且不累积速度额度。首帧3 mm偏移返回 `initial_pose_mismatch`；C ABI v2 在窄化前严格校验原始 `free_axes_mask`（0..6）和所有0/1标志。50 Hz `FL Wheel Lift and Return` 共176点（0.5 s 站姿 + 1 s 抬升 + 0.5 s 保持 + 1 s 放下 + 0.5 s 恢复），IK 100%、最终约束误差 `1.461e-13 m`、最大 XZ FK 误差 `7.629e-8 mm`、无关节越限/超速/膝分支切换，重复输出完全一致。数学推导、轨迹 C ABI v2、四组 SVG、异常原子性、重试/暂停/首帧审计回归与结果见[轮腿末端轨迹规划](wheelleg_trajectory.md)。

Day 7 在真实 MuJoCo 动力学中验证关节轨迹跟踪。C++ JointTrackingController 不重复叠加位置PD（保留Kp50/Kd1.5/轮Kd1.0/17N·m/50Hz），检查误差/限位/指令变化率/保护。审计修复：保持状态只锁存一次有效目标；急停先于普通配置与观测valid/age，非法rate=0+急停仍锁存急停/写轮速0；无效状态(valid=false/NaN/损坏编码器)与观测超时统一为观测故障，首次即写轮速0保持并`action_written=1`，持续→`persistent_observation_loss`锁存、短暂有效观测恢复；独立C ABI/Python `request_emergency_stop()`；Python默认now_s用独立monotonic检测冻结旧观测；故障reset后三次平滑插值限速重使能(`rearm_in_progress`→`ok`)并检查误差，随后才允许运动；参考丢失/跟踪误差/急停各自锁存；C ABI v3显式action_written。主实验603周期；十个2–5s保护动力学1785周期全部通过：急停1s/2s高度404.90/404.06mm；行驶预轮速3rad/s、过期3s或NaN注入且无急停→FL实际0.000728rad/s、前向-2.098mm（旧2.967rad/s、868.96mm）；NaN4 invalid_state后锁存；故障reset后2周期rearm(最高2.1419rad/s<3、无command_rate_exceeded)→ok后FL实际2.9766rad/s。详见[轮腿关节轨迹跟踪与真实动力学验证](wheelleg_joint_tracking.md)。 追加修复：C ABI检查控制器内部急停锁存，独立request后非法参考/非法配置仍优先急停写轮速0；Python先急停后解析普通观测/配置，损坏观测与`None`参数不再阻断；重使能逐周期按当前限速重校验并在收紧时重规划剩余平滑轨迹；保护场景独立控制器，单独/整套顺序运行指标一致。 最终修复：取消C ABI非法参考提前返回，按统一优先级观测故障先于参考故障；非法参考本身也写轮速0保持；报告新增2ms停车性能，NaN/超时前冲44.315mm@260ms、稳定2.596s、轮速2.104s；独立急停40.402mm@236ms、2.576s、2.134s；10场景1785周期。 D11：新增四轮世界系/机身系坐标、轮地间隙、FK与MuJoCo geom_xpos双路径、A-B残差和独立接触标志；稳态按phase hold_lifted严格25帧；新增四子图contact_analysis.svg与contact_report.json（五阶段、FL收腿/RR离地/最大倾角/RR重接触事件）；FL0离地RR83周期的失败解释见文档。 依赖修复：实验/查看器/测试目标显式依赖运动学库，Windows启动先建运动学DLL；16DOF参考模型路径A明确不可用，不复用12DOF FK，保留MuJoCo真值。 D12整机质心、四轮法向力、支撑多边形与静态稳定裕度：新增support_geometry C++核心/C ABI/Python适配、模型接触力与双路径CoM观测、五组重放实验图与量化解释；静态总力相对Mg误差1.587e-07，双路径CoM残差2.238e-16m；RR先离地/FL重新承载的已验证证据与待验证力矩因果见[轮腿支撑稳定性分析](wheelleg_support.md)。 P1修复：退化支撑裕度以JSON null/CSV空/SVG断线表达，无0替代；D12事件/文字/verified_conclusions完全由数据生成，固定参考留在回归测试，数据反例可推翻原FL载荷增加/RR先离地假设；新增wheel_vertical_support_force_n与wheel_support_mask，按世界接触力方向与向上法线筛选地面支撑，墙面水平接触不进入支撑多边形，斜面/台阶局限已注明。 P1/P2修复：D11与D12统一可选事件检测（无RR强制，完整入口反事实测试）；新增wheel_ground_support_force_n按向上地表分力筛选mask，保留总环境竖直合力；稳态CoM敏感性四状态纳入JSON与文档。 D13隐私边界：公开仅通用TerrainConfig、候选传感器观测/激励接口与不含实验结论的接口回归；具体策略实现、15工况数据集、汇总图与active-probing实验记录仅本地ignored，不随公开仓库发布。 P2遗留修复：原FL假想剩余三角形与稳态敏感性共用有效性；缺RR等任一支撑时原几何建议也无效。 D13整改：公开测试/check仅依赖公共terrain/sensor接口，具体策略测试与数据保持私有；未公开副本缺失时给明确依赖提示。逐接触/逐轮摩擦异常不可被汇总min掩盖；特征只接收无真值结构并有反事实一致回归；ProbeMode严格校验。 D14 已完成通用传感器噪声模型、逐通道统计及可复现性验证。环境辨识实验与研究分析由独立私有工作区维护，公开仓库仅提供通用仿真基础设施。

## 推荐的项目介绍

KaiRTOS 是一个运行在 Linux 用户空间的机器人实时控制运行时，集成周期任务调度、带时间戳的数据传递、可替换控制器与硬件抽象接口，用于研究计算时序对闭环控制的影响。

这里的“实时”描述设计目标。当前版本适合做功能验证和测量，尚未建立任何硬实时保证。

| 名词 | 在本项目里的含义 |
|---|---|
| Linux 内核 | 实际分配 CPU 执行时间，管理地址空间、系统调用和设备驱动 |
| 控制运行时 | 一个链接进应用的 C 库。调用者给出时间，库触发相应任务 |
| 中间件 | 宽泛分类也说得通。当前关键能力是驱动控制循环，首版没有跨进程消息总线或服务发现 |
| 微内核 | 涉及内核权限、隔离与底层资源管理。本工程只运行在进程内 |
| RTOS | 借用周期任务、数据缓冲、时钟和错误处置等常见机制。没有独立 RTOS 内核，也没有内置 FreeRTOS |
| HAL | Hardware Abstraction Layer，硬件抽象层。设备按照约定提供读、写、停用操作 |

## 一次执行的具体关系

```mermaid
sequenceDiagram
    participant App as 应用
    participant Run as C 运行时
    participant HAL as 仿真设备
    participant Buf as 历史缓冲
    participant Ctrl as 控制器
    App->>Run: kr_step(1040)
    Run->>HAL: read
    HAL-->>Run: 1040 ms 观测
    Run->>Buf: 写入新帧
    Run->>Buf: 查找不晚于 1000 ms 的帧
    Buf-->>Run: 1000 ms 观测
    Run->>Ctrl: compute(观测, 40 ms)
    Ctrl-->>Run: 请求水平力
    Run->>Run: 检查有限值和限幅
    Run->>HAL: write
    App->>HAL: 推进模型 1 ms
```

1. [应用入口](../../apps/demo.c) 选择虚拟时间或 Linux 时钟，创建设备、算法和配置。
2. [闭环](../../runtime/loop/loop.c) 先注册采样，再注册控制。注册顺序保持先读后算。新增调度策略时要维护这项依赖。
3. [调度器](../../runtime/scheduler/scheduler.c) 只知道时间、周期、回调和上下文。回调耗时过长时，后续任务只能等待。
4. [控制器](../../controllers/balance/balance.cpp) 看见选中帧及其年龄。仿真真值只能用于评估。
5. [模拟设备](../../hal/sim/cart.c) 在两次控制之间保持上次施力。停用后拒绝继续读写。

## 两层调度

例程是 Linux 进程中的一个线程。Linux 决定该线程什么时候获得 CPU。线程运行到 kr_tick 时，KaiRTOS 决定这一刻依次调用哪些回调。给回调增加优先级无法自动提升整个线程的 Linux 调度优先级。硬件时间、进程唤醒和虚拟时间要分别记录。

## 设计边界

- 运行时源文件仅依赖标准 C 库和公开头文件。控制器、HAL、时钟由应用组装，运行时可用假设备做单元测试。
- 编译得到静态库 `build/libkairtos.a`，含调度、缓冲和闭环。Linux 时钟单独链接。各对象由调用方持有，控制路径没有显式堆分配。系统调用、缓存与缺页仍可能影响耗时。
- 每个 kr_loop 都独占一份历史和调度器。它不是线程安全容器，禁止递归进入回调或在其他线程改写它。
- 当前闭环和消息面向小车，泛用的是周期调度机制。接轮腿时增加带单位的观测、动作以及对应循环。先有第二个对象再提炼公共部分，避免让一种结构体同时表示牛顿与牛米。

## 两条可以独立演进的路线

**树莓派主线**　Linux 时钟与设备接入 → 记录端到端时间 → 测试过载和数据过期策略 → 在固定工作负载上对照不同算法。

**下位机分支**　先验证离线报文和断联处理。若确需在 MCU 运行独立 RTOS，可用它负责本地快速环和故障保护。上位机和下位机约定一套命令有效期、状态回报和时钟映射，避免两边同时争用执行器。

参考阅读可从 [Linux 调度概览](https://man7.org/linux/man-pages/man7/sched.7.html)、[OSTEP](https://pages.cs.wisc.edu/~remzi/OSTEP/) 和 [seL4 FAQ](https://docs.sel4.systems/projects/sel4/frequently-asked-questions.html) 开始。
- [D15 自由机身高度控制与四腿协调运动](wheelleg_body_height.md)：C++接口、几何前馈、状态机/保护、H01–H05实测、P01–P05及六张图。
