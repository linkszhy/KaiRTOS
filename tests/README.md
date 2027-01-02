# 测试入口与失败定位

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 全员

先做模块验证，再做跨语言和系统验证。提交 PR 时请附命令、报错或通过摘要，以及新增的边界用例。

## 从哪里读

| 命令 | 测什么 |
|---|---|
| `make c-test` | [纯 C 测试](test_runtime.c)，调度次数、边界、历史覆盖、假设备失败、数值检查与停用 |
| `make all` 后运行 `python3 tests/system_test.py` | [系统测试](system_test.py)，仿真回归、CLI、时间戳、400 个主机样本 |
| `python3 tests/docs_test.py` | [文档检查](docs_test.py)，项目目录 README、相对链接和代码围栏 |
| `make check` | 合并运行上面所有检查 |
| `python3 tests/wheelleg_model_test.py` | [轮腿模型来源与结构测试](wheelleg_model_test.py)，核对原始 16-DOF 哈希/质量，以及 12-DOF 只删四处髋外展铰链/执行器；不需要 MuJoCo |
| `make wheelleg-check` | 额外运行[轮腿仿真测试](wheelleg_sim_test.py)；缺少可选依赖时打印 SKIP |
| `make wheelleg-controller-test` | [旧 C++ 控制律测试](wheelleg_velocity_test.cpp)、[统一架构原生测试](wheelleg_controller_architecture_test.cpp)、[旧 ABI 集成](wheelleg_controller_test.py)、[12-DOF 统一接口集成](wheelleg_unified_controller_test.py)、[验收/末步故障注入](wheelleg_acceptance_test.py)和[可视化状态机回归](wheelleg_visual_session_test.py)；覆盖旧新同输入一致、非法状态/过期观测、零分配 update 与真实 12-DOF 闭环 |
| `python3 -m hal.sim.wheelleg.experiments` | 当前默认 12-DOF + 统一控制器的固定 10 组基线及验收，输出到 `results/wheelleg_phase1/` |
| `make wheelleg-kinematics-test` | [C++ 正运动学/微分运动学测试](wheelleg_kinematics_test.cpp)（真实几何、二连杆解析式与解析雅可比、默认站姿、1000 组中心有限差分、静止/仅轮自转/逐个 8 个髋膝关节隔离运动、奇异姿态、非法输入、C ABI v2、零分配）、[1000 组 MuJoCo 交叉验证](wheelleg_kinematics_test.py)、[轨迹原生测试](wheelleg_trajectory_test.cpp)与 [176 点 FL Lift & Return 回归](wheelleg_trajectory_test.py)、[关节跟踪原生测试](wheelleg_joint_tracking_test.cpp)与 [Day 7 真实动力学实验](wheelleg_joint_tracking_test.py) |
| `powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1` | Windows 一键运行全部真实 MuJoCo 测试和 10 组实验，随后在 MuJoCo 窗口里逐组实时驱动轮腿并显示 HUD；`-Headless` 可只跑数据测试 |

文档检查跳过生成目录 build、results、缓存和隐藏目录。不要在临时可见目录放个人数据。

## 动手验证

先执行 `make clean` 和 `make -j2 check`。在个人分支临时改错一个测试期望值，确认能定位到对应文件和行，再恢复并重跑。

## 容易踩的坑

测试需要 Python 默认模式，请勿加 -O 禁用断言。Linux 测试只检查数据一致性，避免让机器负载影响通过与否。真实设备、线程抢占和硬实时保证不在验证范围。

缺少 NumPy/MuJoCo 时，本地直接运行轮腿仿真测试会打印 `SKIP` 并以 0 退出；设置环境变量 `KAIRTOS_REQUIRE_SIM_DEPS=1` 后，任何这类跳过都会打印 `FAIL` 并以 2 退出。CI 显式安装依赖并设置该变量，然后运行完整检查与 10 组实验，因此不会出现“没有执行仿真测试却显示绿色”的情况。观测延迟验收要求实际稳态年龄等于按物理步长量化后的设定值，并统计从达到该延迟起所有控制周期的年龄偏差；`wheelleg_acceptance_test.py` 会注入“始终使用最新帧”故障确认验收器能拒绝。

统一接口的原生测试会覆盖全局 `operator new` 并统计实时路径分配：直接 `VelocityController::update` 10,000 次和 C ABI `wheelleg_controller_update` 1,000 次都必须为零。Windows 下动态库必须带 `-Wl,--exclude-all-symbols`，防止 MinGW/libstdc++ 静态符号干扰随后加载的 MuJoCo 模型；回归会在加载 DLL 前后各建模一次来抓这个原生兼容问题。

审计回归另外覆盖：C ABI mode=256/257 必须返回 `unsupported_command` 且不写动作；在独立 10 cm 高平台上四轮接触位图仍为 `1111`；将四个轮实际 `forcerange` 改为 ±2 N·m 后饱和位图置位；20° 俯仰下 CSV `observed_vx_mps` 与 C++ 控制器诊断同为 `0.15374 m/s`，世界系 `vx_mps` 仍为 `0.20000 m/s`；CLI `--profile 16dof_reference` 必须创建 dof=16 的统一控制器，`12dof` 创建 dof=12。

正运动学测试输出 `results/wheelleg_kinematics_report.json`，记录随机种子、1000 组/4000 位置、最大/RMS 误差、默认站姿坐标和通过状态。0.1 mm 是仿真几何一致性门槛，不是实测加工精度。

微分运动学测试同时输出 `results/wheelleg_jacobian_report.json`：原生中心差分 `ε=1e-6 rad` 最大元素误差实测 `1.731e-10 m/rad`（门槛 `<1e-7`）；MuJoCo `mj_jacGeom` 机体系雅可比最大元素误差 `7.216e-16 m/rad`（门槛 `<1e-8`）；`mj_objectVelocity` 轮心相对速度最大误差 `1.998e-15 m/s`（门槛 `<1e-7`）。既有速度实验仍 10/10。

工程验收回归还覆盖：文档不把被忽略的运行产物写成 Markdown 链接，缺少 MuJoCo 或 `results/` 时文档检查仍通过；新版 Python 适配器加载缺少雅可比/轮心速度/微分或 IK 符号的旧 v2 模拟库时，必须抛出带缺失符号和重建提示的 `KinematicsLibraryError`。

逆运动学回归：`tests/wheelleg_kinematics_test.py` 增加 1000 组随机 FK 目标 ×4 腿 =4000 次 IK 回代，输出 `results/wheelleg_ik_report.json`；C++ 原生测试覆盖理想二连杆解析 IK、双分支、奇异完全伸直、限位、不可达、NaN/过期、整机原子失败与 10000 次零堆分配。[wheelleg_ik_lift_test.py](wheelleg_ik_lift_test.py) 运行 FL X 固定、Z 每步 +1 mm 共 100 mm 的连续实验，输出 `results/wheelleg_ik_lift.csv`、`wheelleg_ik_lift_angles.svg`、`wheelleg_ik_lift_report.json`，并验收误差、Y 自然变化与无分支跳变。

逆运动学审计回归：FR 髋固定0.55 rad、膝从-0.125 rad到+0.125 rad每步+0.001 rad跨越伸直姿态。默认严格连续模式接受189步后返回 `discontinuous_solution`，连续段最大单步0.001397 rad；显式 `branch_switch_allowed=true` 时251/251成功且暴露0.121047 rad跳变。FL固定XZ，只改变自由Y占位值0.198917/0/0.4/-7.5，输出角度/位置/迭代必须完全一致。Python在ctypes前拒绝非整数/越界参数：`2.9`、`4294967360`、整机mask含`2.9/4294967297/2.0/True` 等；新适配器还通过 `wheelleg_kinematics_ik_abi_version()` 检测缺少连续性字段的上一版IK动态库。

C ABI 兼容性：旧4字段 `WheelLegKinematicsIKSolverConfig` 与旧 `default_ik_config/inverse_leg/inverse` 保持布局和行为；连续性使用追加的 `WheelLegKinematicsIKContinuityConfig` 与 `*_with_continuity` 函数。原生测试同时验证旧入口仍可成功求解，手工复验了上一提交的 Python 适配器加载新 DLL 仍正常。

Day 6 轨迹回归：`tests/wheelleg_trajectory_test.cpp` 验证五次多项式100 mm/1 s参考表与解析导数、时长零/负、NaN/Inf、负/NaN时间、`t≥T` 钳位、峰值限幅、176点序列逐样本重复一致、IK/关节速度/回代失败原子性与零动态分配（采样10000次+执行1000次）。`tests/wheelleg_trajectory_test.py` 运行 `FL Wheel Lift and Return`：0–0.5 s站姿、0.5–1.5 s抬升、1.5–2.0 s保持、2.0–3.0 s放下、3.0–3.5 s恢复，输出 `results/wheelleg_trajectory.csv`、`wheelleg_trajectory_report.json`、`wheelleg_trajectory_positions.svg`、`wheelleg_trajectory_velocity_acceleration.svg`、`wheelleg_trajectory_joint_angles.svg`、`wheelleg_trajectory_joint_velocities.svg`。验收 IK 100%、最终约束误差 `<1e-9 m`、FK XZ `<0.1 mm`、关节位置/速度0违规、重复运行文件字节一致；并验证 Python/ctypes 的过快轨迹、超速与不可达 IK 失败不推进参考角/成功时刻但推进实际指令时刻。审计回归追加：1 rad/s 限速 t=0.32 s 首次拒绝，同目标下一周期、连续失败、暂停0.5 s后重试都不累积速度额度；首帧Z+3 mm偏移返回 `initial_pose_mismatch`，自由Y+3 mm可接受，匹配初始姿态目标可初始化；直接C ABI注入原始 `free_axes_mask` 7/256/258/262/263/`UINT32_MAX` 与 `branch_switch_allowed` 等布尔值2/`UINT32_MAX` 均拒绝且输出不变。详见[轮腿末端轨迹规划](../docs/architecture/wheelleg_trajectory.md)。

Day 7 关节跟踪回归：`tests/wheelleg_joint_tracking_test.cpp` 验证默认/轮速目标、误差、NaN/Inf、无效状态(valid=false/NaN)与观测超时统一首次即写锁存保持/四轮0并`action_written=1`、连续超时/无效升级`persistent_observation_loss`锁存、短暂有效观测恢复清零计数、行驶中仅观测超时/NaN仍自动停车、`max_observation_loss_cycles`/`max_reference_loss_cycles`/`max_tracking_error_cycles`周期、短时参考丢失→恢复/阈值→`persistent_reference_loss`锁存、跟踪误差保护与急停区分、保持目标只锁存一次、急停先于普通配置与观测valid/age、非法跟踪配置rate=0+急停同周期仍锁存并写轮速0、独立C ABI `request_emergency_stop`、故障reset后限速平滑重使能(`rearm_in_progress`→`ok`)与误差/变化率检查、C ABI v3显式`action_written`与原始0/1标志/错误路径诊断一致、10000次update零分配。`tests/wheelleg_joint_tracking_test.py` 还验证NaN观测、Python独立急停/非法配置+急停优先、默认now_s独立monotonic冻结检测，并运行三项真实MuJoCo主实验与十个保护动力学场景输出`results/wheelleg_tracking.csv`、`wheelleg_tracking_report.json`、十个SVG（D11五项+D12五组）与`wheelleg_tracking_protection.csv`（1785行）。结果：静态251、固定抬轮176（FL离地101）、自由抬轮176（倾角22.17°、FL0离地、RR83离地，`goal_not_achieved`）；急停1s/2s高度404.90/404.06mm；行驶中过期3s无急停→FL实际0.000728rad/s、位移-2.098mm，NaN注入151周期同路径停车；短暂观测丢失恢复驱动；故障reset后2周期平滑重使能(最高率2.1419rad/s<3、无command_rate_exceeded)→`ok`后FL实际轮速2.9766rad/s；非法配置+急停优先。验收检查主CSV+保护CSV完整字段/单位/真值来源、原增益限幅不变、零指令位置/速度越限/非有限/饱和、同初始条件重复运行SHA-256一致。详见[轮腿关节轨迹跟踪与真实动力学验证](../docs/architecture/wheelleg_joint_tracking.md)。 追加回归：独立急停锁存后原始非法参考/非法配置仍急停写轮速0；Python急停+`None`普通参数不抛TypeError、急停+长度15力矩数组不抛ValueError且同周期停车；重使能中途3→0.5rad/s收紧逐周期校验实际变化率并重规划到达站姿；每保护场景全新适配器，`moving_nan`独立子进程与十场景整套顺序运行摘要完全相等、首帧目标3rad/s。 最终回归补充：NaN/超时+非法参考无主动急停时观测故障优先写轮速0；单一非法参考按新契约写轮速0保持且action_written=true（旧“不写动作”测试已更新）；2ms停车性能字段与NaN/超时44.315mm@260ms/2.596s/2.104s、独立急停40.402mm@236ms/2.576s/2.134s；10场景1785周期。 D11新增回归：observe不推进时间/qpos/qvel、静止和步进后重复读取逐字段一致、机身/关节/力矩/geom真值同刻一致；四轮世界坐标/间隙/残差有限；FK与geom残差<1e-6mm(实测1.111e-12mm)；contact flag逐周期等于mask；lift稳态严格25帧t1.52–2.00s、free RMSE0.0966231rad；固定/自由均输出轮地间隙；contact SVG四子图/五阶段/事件与JSON报告；603周期、1785保护周期、10 SVG重复SHA-256一致。 依赖修复回归：make图明确wheelleg-experiment/wheelleg-sim/wheelleg-controller-test依赖运动学库；16DOF FL髋外展0.2rad probe验证wheel_fk_available=false/路径A四字段None，几何真值FL间隙+24.935846mm、mask14。 D12新增tests/wheelleg_support_geometry_test.cpp（纯C++数学+ABI）与tests/wheelleg_support_test.py（Python ABI+真实MuJoCo+603行产物）：四轮法向力参考值、双接触累计、非轮负载排除、无接触0、observe不推进；双路径CoM<1e-8m与曲线连续；四/三/线/点/空/共线/重复点退化、内/边/外S符号；五组SVG/JSON、静态总力<1%及FL44.70→83.26N、CoM/支撑结论。 P1新增回归：两轮/单轮/腾空/共线支撑报告JSON null、CSV空、SVG断线且不替0；FL8.27→12.27N数据变化传播到快照/文字/已验证结论；反向FL载荷趋势推翻原假设；FL短暂离地/最大倾角改时由事件检测得到；水平墙面normal>1N但vertical0且wheel_support_mask0，斜面/台阶局限写入文档。 P1/P2新增：D11可选事件与完整报告入口三组反事实；混合地墙面掩码按ground support；稳态CoM敏感性四状态与三支撑输入验证；无RR强制回归。 D13公开接口测试tests/wheelleg_probe_test.py独立于私有策略与数据，仅验证TerrainConfig、实际contact.friction逐接触min/max/最大误差/逐轮异常注入、SensorObservation候选通道、ProbeMode严格类型范围校验及私有库缺失提示；已加入make check。依赖波形的C++测试、急停/五特征反事实泄漏与15工况测试迁移到ignored tests/private/wheelleg_probe_private_test.*；公开副本缺私有实现时make wheelleg-probe-private-test或wheelleg-probe-experiment给出明确依赖提示并失败，不再出现找不到make规则或ModuleNotFoundError。 P2遗留回归：0.50s注入RR缺支撑时原fl_lift_com_geometry与敏感性均无效，不返回5.142mm建议或零坐标三角形。

第二轮运动学审计回归覆盖：`forward_kinematics()` 对 `age_s=0.10 s` 接受、对 `0.100001 s/1.0 s/NaN/负数` 拒绝且不改输出；C ABI v2 的 `age_s/observation_timeout_s` 边界；`valid_robot_topology()` 拒绝交换 FL/FR 整组配置；每个异常用例从干净状态初始化，不再残留前一项的 Inf；Python 交叉验证在 C++ 或 MuJoCo 坐标/误差出现 NaN/Inf 时立即失败，并显式注入 NaN/Inf 参考坐标证明守卫有效。

Windows 一键脚本调用 [wheelleg_venv.ps1](../wheelleg_venv.ps1) 检查 `.venv/pyvenv.cfg`。若 `uv` 把 `home` 指向 `WindowsApps` 下的商店 Python 别名，启动器可能在连续子进程间偶发返回 101（`Unable to create process using ...`）；脚本会把 `home` 改成 `py` 启动器找到的同主次版本稳定安装目录，并用虚拟环境 `python.exe` 探测一次。修复失败会恢复原 `pyvenv.cfg`，运行命令只重试一次 101，不改变测试断言或验收标准。

所有命令从项目根目录执行。

D14公开传感器噪声回归：`tests/wheelleg_sensor_noise_test.py`覆盖N01–N15：N01关闭原对象一致/N02全std与零偏为0一致/N03同种子全一致/N04异种子不同/N05负std拒绝/N06NaN-Inf拒绝/N07不改原观测/N08同实验固定零偏不变/N09 10000次白噪声统计/N10 reset同种子重放且seed=None reset生成新随机流/N11逐16通道逐通道均值与std/N12通道间Pearson相关近0/N13非默认独立std配置逐通道校验/N14四轮与三轴异常长度或嵌套维度默认拒绝/N15 NaN与Inf默认拒绝且独立显式故障注入路径保留非有限原值；已加入make check。F1–F8窗口、周期对齐、45组配对噪声与科研报告在ignored research_private/和results中，不公开数据/结论。

D15：`wheelleg_body_height_test.cpp` 覆盖 G01–G16、C ABI 与规划/跟踪双锁存，304 个断言全部通过，含 1 s/5 s × 300 起始时刻 × 整数/相对时钟的 1200 个终点精度扫描、1 ns 提前拒绝，以及 5000/86400/1.8e9 s 长绝对时钟下提前量仍不得吸附为 finished；`wheelleg_body_height_test.py` 覆盖 ctypes/ABI、负/溢出序号、非法 `valid` 类型/范围、`observation=None`、急停叠加 NaN/非法维度/非法时间戳、真实 16-DOF 拒绝、P 子报告原运行编号校验、同一进程连续 `run_all()` 新编号、汇总工况集合/缺项/重复/旧运行标识与 P01–P05 真实 MuJoCo 故障回归。`make wheelleg-body-height-test` 同时运行原生 C++、Python 回归并写原生报告；`make wheelleg-body-height-experiment` 绑定本次 `experiment_run_id`/提交重跑原生与 H01–H05、P01–P05、生成六张 SVG，并在汇总中严格校验 H/P 工况集合。详见 [D15 架构文档](../docs/architecture/wheelleg_body_height.md)。
