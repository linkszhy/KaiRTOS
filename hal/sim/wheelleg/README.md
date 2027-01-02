# 轮腿机器人 MuJoCo 仿真

[首页](../../../README.md) · [仿真设备](../README.md) · [统一控制接口架构](../../../docs/architecture/wheelleg_control_interface.md) · [测试](../../../tests/README.md)

这里把 RC_WheelLeg 的原始 16-DOF 模型逐字节引入 KaiRTOS，并**默认使用按其减配派生的 12-DOF 主动模型 + C++ 统一接口速度控制器**做 MuJoCo 闭环仿真。12-DOF 固定四条腿的髋外展，保留髋俯仰、膝和驱动轮（8 个腿电机 + 4 个轮电机）；原始 16-DOF 模型仍可显式加载作参考，不做删除或改写。

![轮腿机器人 MuJoCo 渲染动图](../../../docs/wheelleg_sim.gif)

*上方动图来自原始 16-DOF v0.1 展示；当前默认 12-DOF 模型沿用同一机身、网格、质量、惯量和执行器增益，只固定四个髋外展主动自由度。*

## 模型文件与 12-DOF 派生

原始模型来自 `RC_WheelLeg-main.zip` 的训练目录，[mjcf/](mjcf/README.md) 中的 `scene.xml`、`wheelleg.xml`、17 个 STL 和 [MANIFEST.json](mjcf/MANIFEST.json) 共 19 项保持源 ZIP 的 SHA-256，整机质量 `18.0377 kg`。真机部署目录中的旧 MJCF（12.3 kg）和历史姿态常量没有采用。

当前默认模型在 [mjcf_12dof/](mjcf_12dof/README.md) 中，由 [derive_12dof.py](derive_12dof.py) 从原始 MJCF 可重复生成：

- 删除四个 `*_hip_abduction_joint` 及其执行器；对应 hip abduction link 作为固定连接保留，质量/惯量不变。
- 12 个主动关节：每条腿髋俯仰、膝，共 8 个腿关节；再加 4 个驱动轮。
- `nq=19`、`nv=18`、`nu=12`，总质量仍 `18.0377 kg`，17 个网格全部复用。
- `WheelLegModel()` 默认 `profile="12dof"`；`WheelLegModel(profile="16dof_reference")` 加载原始 `mjcf/` 参考场景（`nq=23, nv=22, nu=16`）。

| 项目 | 当前默认 12-DOF | 16-DOF 参考 |
|---|---|---|
| 腿关节 | 8：每条腿髋俯仰、膝 | 12：每条腿外展、髋俯仰、膝 |
| 驱动轮 | 4 | 4 |
| 编译维度 | `nq=19, nv=18, nu=12` | `nq=23, nv=22, nu=16` |
| 髋外展 | 固定连接，不主动控制 | 主动位置控制 |
| 物理步长 / 控制周期 | `0.002 s` / `0.02 s`（50 Hz） | 相同 |
| 腿部执行器 | 位置 PD `Kp=50`、`Kd=1.5`、力矩 `±17 N·m` | 相同，但多四个外展腿 |
| 轮部执行器 | 速度控制 `Kd=1.0`、力矩 `±17 N·m` | 相同 |
| 默认站姿 | 髋俯仰 `0.550 rad`、膝 `-1.125 rad`、机身 `0.42 m` | 相同，外展固定/初始为 0 |
| 最大轮速目标 | `13 rad/s` | 相同 |

Python 的 `WheelLegObservation.leg_joint_positions_rad` 仍保持旧 12 腿槽位 + 4 轮布局；12-DOF 的固定外展槽位为 `0`，活动腿/轮来自真实模型。统一 C++ 适配层按 [constants.py](constants.py) 的 `ACTIVE_16DOF_REFERENCE_INDICES` 取 8 个活动腿量 + 4 个轮量。[model.py](model.py) 的 `policy_observation()`/`PolicyActionMapper` 仍保留旧 53 维/16 维训练接口用于参考对照，不是当前 12-DOF 控制契约。

## 统一数据流与控制器

```text
RobotObservation -> WheelLegStateEstimator -> RobotState
RobotState + MotionCommand + RobotConfig -> Controller::update -> RobotAction
RobotAction -> MuJoCo / 未来 STM32 -> 下一次 RobotObservation
```

- [robot_config.hpp](../../../controllers/wheelleg/robot_config.hpp)：集中管理几何、17 个 link 的质量/惯量、关节/执行器属性、控制周期/超时和站姿，默认生成 12-DOF 机器人描述。
- [robot_observation.hpp](../../../controllers/wheelleg/robot_observation.hpp)：原始四元数、世界系速度、活动关节位置/速度/力矩、轮接地位图、关节饱和位图、采样时刻。
- [robot_state.hpp](../../../controllers/wheelleg/robot_state.hpp)：估计后的机体系速度、姿态角、观测年龄、关节反馈与接触/饱和位图。
- [motion_command.hpp](../../../controllers/wheelleg/motion_command.hpp) / [robot_action.hpp](../../../controllers/wheelleg/robot_action.hpp)：上层运动命令与执行器指令。
- [velocity_controller.hpp](../../../controllers/wheelleg/velocity_controller.hpp) / [velocity_controller.cpp](../../../controllers/wheelleg/velocity_controller.cpp)：实现统一 `Controller` 的速度算法。
- [unified_controller.py](unified_controller.py) 调用新 C ABI；[cpp_controller.py](cpp_controller.py) 保留为 v0.1 旧 ABI 对照。

控制器只依赖 `RobotState + MotionCommand + RobotConfig`，不依赖 MuJoCo/Python。状态无效、长度不符、NaN、观测年龄超时会返回明确状态码，失败时不写动作；控制器 `update` 没有堆分配。完整架构见[轮腿统一控制接口与 12-DOF 架构](../../../docs/architecture/wheelleg_control_interface.md)。

`wheel_contact_mask` 记录轮 link 与机器人本体之外任意外部 geom（floor、台阶、平台）的接触，不再按 `floor` 名字过滤；`motor_saturated_mask` 按每个执行器编译后的实际 `actuator_forcerange` 判断，不假设所有电机都是 17 N·m。逐周期 CSV 保留世界系 `vx_mps/vy_mps`，另记录真值机体系 `body_vx_mps/body_vy_mps/body_vz_mps`；`observed_vx_mps` 直接取控制器诊断实际使用的反馈速度，`forward_vx_mps` 为真值机体系 x 速度的兼容列名。CLI 先按 `--profile` 建模型，再以同一 `dof` 创建统一控制器，支持 12/16-DOF 对照。

## 安装与运行

依赖固定为 [requirements.txt](requirements.txt) 中的 `mujoco==3.17.0`、`numpy==2.5.5`，CI 与 Windows 一键脚本使用 Python 3.13。

```bash
python3 -m pip install -r hal/sim/wheelleg/requirements.txt
python3 -m hal.sim.wheelleg --info
```

无窗口运行默认就是 12-DOF + 统一 C++ 控制器；`--controller reference` 为旧 Python 站立参考，`--controller cpp` 为 v0.1 旧 C ABI，`--profile 16dof_reference` 可切回完整参考模型：

```bash
mkdir -p results
python3 -m hal.sim.wheelleg --seconds 5 --vx 0.2 --csv results/wheelleg.csv
python3 -m hal.sim.wheelleg --controller unified --profile 12dof --seconds 5 --vx 0.2
python3 -m hal.sim.wheelleg --controller reference --profile 16dof_reference --seconds 5 --vx 0.2
```

固定 10 组实验（当前默认 12-DOF/统一控制器）：

```bash
python3 -m hal.sim.wheelleg.experiments --output results/wheelleg_phase1
```

查看器（`W`/`S` 前后速度 `±0.1 m/s`，`R` 重新初始站姿）：

```bash
python3 -m hal.sim.wheelleg --viewer
```

逐组观看正式 10 组工况的可视化测试：窗口 HUD 显示工况名、目标/实际速度、延迟、计时、倾角、最低高度和 PASS/FAIL；每组停留 1.5 s 后自动进入下一组，`N` 在结果结束后切下一组，`R` 重播：

```bash
python3 -m hal.sim.wheelleg.visual_tests --dwell-s 1.5
```

Windows 下 [start_wheelleg.ps1](../../../start_wheelleg.ps1) 默认 `-Controller unified`（12-DOF）；[run_wheelleg_simulation_tests.ps1](../../../run_wheelleg_simulation_tests.ps1) 默认先跑真实回归再打开可视化测试，`-Headless` 只跑数据。脚本调用 [wheelleg_venv.ps1](../../../wheelleg_venv.ps1) 自动修复 uv 虚拟环境偶发的 `WindowsApps` 基础解释器路径问题，并调用 [build_wheelleg_controller.ps1](../../../build_wheelleg_controller.ps1) 构建 DLL。

```powershell
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

`--delay-ms 40` 按“取不晚于目标时刻的最新帧”延迟观测。例如：

```bash
python3 -m hal.sim.wheelleg --seconds 3 --vx 0.2 --delay-ms 40 --csv results/wheelleg_d40.csv
```

当前只做站姿保持与直线速度控制，没有转向、trot、越障、动力学、LQR/MPC/RL 或真机 HAL。

## 代码入口

| 文件 | 作用 |
|---|---|
| [constants.py](constants.py) | 上游名称、12-DOF 活动映射、稳定旧布局和仿真常量 |
| [derive_12dof.py](derive_12dof.py) | 从原始 MJCF 生成 `mjcf_12dof/`（只删髋外展铰链/执行器） |
| [model.py](model.py) | 默认加载 12-DOF 模型；保留 16-DOF profile、执行器配置、观测、接触/力矩/饱和位图 | D11：observe不推进时间；FK+机身位姿路径A世界轮心(含40.7mm碰撞中心偏移)、MuJoCo geom_xpos路径B真值、实际圆柱朝向轮地间隙、独立接触flags、残差；同态重复读取一致。 16DOF profile不可用12DOF路径A时明确wheel_fk_available=false/路径A None；MuJoCo几何真值路径B仍可用。 D12：四轮轮地法向力/接触点计数/总力/加权接触中心；机器人body_mass*xipos与subtree_com双路径CoM、机身系、投影和残差。 P1：新增wheel_vertical_support_force_n/total_vertical_support_force_n/wheel_support_mask/wheel_support_contact_center_world_m；世界力变换处理geom1/geom2受力方向，墙面水平法线排除，仅向上法线且竖直分力≥1N的轮进入地面支撑。 P1/P2：新增wheel_ground_support_force_n/total_ground_support_force_n及compute_wheel_support_mask()；mask仅用向上法线地表正竖直支撑力，保留总竖直合力用于动力学。 D13公开：WheelLegModel(terrain=TerrainConfig)仅修改本实例摩擦；terrain.py验证并读取实际contact.friction；sensor_observation.py显式标记IMU仿真代理候选；probe.py为C++波形C ABI适配；私有probe_experiments/数据/doc不公开。
| [terrain.py](terrain.py) | D13公开：frozen `TerrainConfig`(滑动/扭转/滚动)，0.2/0.5/0.9预设，非负有限校验；仅指定实例floor+四轮geom应用并从`data.contact.friction`读取实际摩擦 | 整改：逐接触返回min_friction/max_friction/max_absolute_error/all_contacts_match及逐轮min/误差；单轮0.9异常不被聚合min掩盖。
| [sensor_observation.py](sensor_observation.py) | D13公开：冻结候选观测接口；编码器轮速/电机反馈力矩/IMU加速度陀螺仪代理/roll-pitch，全部仿真代理显式标记，不含摩擦/接触力真值 |
| [probe.py](probe.py) | D13公开：C++固定容量波形C ABI的Python适配；外部时间、三种模式、stop/reset/非法配置拒绝 | 整改：ProbeMode进入C ABI前拒绝bool/float/越界整数；私有共享库缺失给明确依赖提示。
| [sensor_noise.py](sensor_noise.py) | D14公开：冻结`SensorNoiseConfig`默认关闭，所有噪声/零偏std有限非负校验；`SensorNoiseModel(config,seed)`用本地`numpy.random.default_rng`，每实验固定零偏一次+逐周期白噪声，四轮/三轴独立采样，返回新冻结`SensorObservation`，不改时间戳/来源/原观测 | 审计：`validate_sensor_observation`与`apply`默认拒绝轮速/力矩非4、加速度/陀螺非3、嵌套维度及NaN/Inf；仅`allow_nonfinite_fault_injection=True`独立测试路径保留非有限值。
| [support_geometry.py](support_geometry.py) | D12 C ABI适配器：`SupportGeometryAdapter.compute_polygon()`四/三/线/点/空退化凸包，`compute_static_stability_margin()`内正外负S；核心算法在C++共享库，Python不依赖MuJoCo |
| [cpp_controller.py](cpp_controller.py) | v0.1 旧 C ABI 适配，保留对照 |
| [unified_controller.py](unified_controller.py) | 新统一 C ABI 适配：原始观测、状态估计、动作、诊断与句柄生命周期 |
| [kinematics.py](kinematics.py) | FK/微分/逆运动学 C ABI 适配：轮心坐标 `(4,3)`、雅可比 `(4,3,2)`、轮心速度 `(4,3)`，以及单腿/整机 IK 与 `KinematicsSolveError` 状态 |
| [ik_experiments.py](ik_experiments.py) | FL 轮心 X 固定、Z 每步 +1 mm 共 100 mm 的离线 IK 连续抬轮实验，写 CSV/JSON/SVG 关节曲线 |
| [trajectory.py](trajectory.py) | 轨迹 C ABI v2 适配：五次多项式采样、显式 `TrajectoryState`、带状态周期执行器与 `TrajectoryError` |
| [trajectory_experiments.py](trajectory_experiments.py) | 50 Hz FL Wheel Lift and Return：176 点、五阶段、CSV/JSON 与四组 SVG 曲线 |
| [joint_tracking.py](joint_tracking.py) | Day 7 关节跟踪 C ABI v3 的 ctypes 适配：统一观测/动作布局、锁存保持/急停/参考/观测丢失停车/诊断、独立`request_emergency_stop()`、默认now_s独立monotonic冻结检测、显式`action_written` |
| [tracking_experiments.py](tracking_experiments.py) | 三项真实MuJoCo动力学实验+十个2–5s保护场景（急停/持续IK/短时参考恢复/静止观测超时/行驶观测超时/行驶NaN无效观测/短暂观测恢复/故障reset重使能/急停+超时）、科研CSV/JSON/四SVG；每实验隔离子进程控制内存，接触通过`mj_forward`与积分状态对齐 |
| [simulation.py](simulation.py) | 500 Hz 物理循环、50 Hz 控制、延迟历史、CSV 与查看器；把延迟帧年龄送入控制器 |
| [experiments.py](experiments.py) | 固定 10 组 12-DOF 基线、严格延迟验收、CSV/JSON 汇总 |
| [visual_tests.py](visual_tests.py) | 在 MuJoCo 窗口里逐组播放 10 组真实实验并显示 HUD |
| [control.py](control.py) | 旧 Python 站立/直行参考与训练动作映射，作为回归对照 |
| [__main__.py](__main__.py) | `python3 -m hal.sim.wheelleg` 命令行入口 |
| [controllers/wheelleg/README.md](../../../controllers/wheelleg/README.md) | C++ 统一接口、12/16-DOF 描述、旧新对照、C ABI 与构建 |
| [requirements.txt](requirements.txt) | 固定的 NumPy/MuJoCo 基线版本 |

## 验证

```bash
make wheelleg-check     # 构建库 + C++ 旧/新原生测试 + Python 真实仿真回归 + 10 组实验
```

`make wheelleg-controller-test` 覆盖：旧 Phase-1 数值公式、12-DOF `RobotConfig`/整机质量与 17 link 惯量、四元数速度投影、活动关节数量、旧新同输入输出一致、非法状态/过期观测拒绝、失败动作不变、统一 C ABI，以及 `operator new` 计数确认实时 `update` 零堆分配。Python 回归同时验证 12-DOF 模型四轮接地、旧 16-DOF 模型不变、统一适配、严格观测年龄和 CSV 诊断。

正运动学由独立目标 `make wheelleg-kinematics-test` 验证：1000 组随机合法髋/膝角 × 4 轮 = 4000 个位置，对比自写 C++ 输出与 MuJoCo `mj_forward()` 的轮**碰撞圆柱几何中心**转换到 `base_link` 系后的坐标；本次最大误差 `7.581e-13 mm`。完整坐标规范、逐腿几何与默认站姿见[轮腿正运动学与坐标系规范](../../../docs/architecture/wheelleg_kinematics.md)。

同一目标还验证 `J` 与轮心相对速度：原生中心有限差分 1000 组 × 4 腿最大元素误差 `1.731e-10 m/rad`；MuJoCo `mj_jacGeom` 取轮碰撞圆柱中心位置雅可比并按腿的髋/膝 DOF 列与 `R_base^T` 旋转，4000 个矩阵/24000 个元素最大误差 `7.216e-16 m/rad`；`mj_objectVelocity` 的 4000 个轮心相对速度最大误差 `1.998e-15 m/s`。详细定义、C ABI v2 兼容扩展与报告见[轮腿微分运动学与几何雅可比](../../../docs/architecture/wheelleg_jacobian.md)。

IK 由同一目标的扩展和 `tests/wheelleg_ik_lift_test.py` 验证：1000 组随机合法角度 ⇒ FK 目标 ⇒ 单腿 IK（4000 次）全部成功、最大回代误差 `9.997e-4 mm`、关节越限 0；FL 连续抬轮 100 步（每步 1 mm）最大受约束误差 `3.944e-8 mm`、X 误差 `1.131e-9 mm`、Y 自由漂移 `0.1625 mm`、最大单步髋/膝变化 `0.2126°/0.4823°`、无膝分支切换。FR 跨伸直姿态回归验证最终输出连续性门限：默认严格模式接受189步后返回 `discontinuous_solution`，显式 `branch_switch_allowed=true` 时251/251成功并测量到0.121047 rad跳变；Python参数严格检查，自由Y占位值不再影响求解结果。详见[轮腿逆运动学与连续抬轮](../../../docs/architecture/wheelleg_ik.md)，报告为 `results/wheelleg_ik_report.json` 与 `results/wheelleg_ik_lift_report.json`。

Day 6 轨迹由 `tests/wheelleg_trajectory_test.py` 验证：`TrajectoryAdapter` 通过追加的轨迹 C ABI v2 调 C++ 五次多项式与周期执行器；`FL Wheel Lift and Return` 在 base_link 系、50 Hz 下运行 0–3.5 s 共176点（含初始），仅 FL 动、X/Z约束、Y自由、其他三腿默认。IK 176/176 成功、最终约束位置误差 `1.461e-13 m`、最大 XZ FK 误差 `7.629e-8 mm`、最大髋/膝角速度 `0.5443/1.2625 rad/s`、0位置/速度违规、0膝分支切换；CSV/JSON/四组 SVG 在 `results/wheelleg_trajectory*`，重复运行完全一致。Python审计回归覆盖1 rad/s限速失败重试/连续失败/暂停重试仍拒绝、成功时刻与指令时刻分离、首帧3 mm偏移 `initial_pose_mismatch`、自由Y偏移接受，以及直接C ABI原始整数/布尔严格校验。详见[轮腿末端轨迹规划](../../../docs/architecture/wheelleg_trajectory.md)。

Day 7 由 `tests/wheelleg_joint_tracking_test.py` 验证：联合C++ JointTracking/共享状态估计/MuJoCo原执行器保持Kp50/Kd1.5、轮Kd1.0、17N·m、50Hz；先`mj_forward`对齐接触再记录观测。主实验603周期：静态251、固定抬轮176（FL离地101）、自由抬轮176（倾角22.17°、FL同步真值0/176离地、RR83离地，`goal_not_achieved`）。保护动力学`results/wheelleg_tracking_protection.csv`为十场景1785周期：急停锁存首次目标后1s/2s高度404.90/404.06mm；持续IK丢失锁存、短时恢复；仅观测超时无急停锁存保持并写轮速0（`action_written=1`）；行驶中预轮速3rad/s、过期3s→FL实际0.000728rad/s、前向位移-2.098mm（旧2.967rad/s、868.96mm）；活动腿部编码器NaN注入151周期→4 invalid_state+147 persistent_observation_loss同路径停车；短暂恢复有效观测后清零计数；故障锁存后reset→2周期`rearm_in_progress`（最高率2.1419rad/s<3、无command_rate_exceeded）→`ok`，随后FL实际轮速2.9766rad/s；非法配置rate=0+急停仍锁存急停/写轮速0。C ABI v3显式action_written、独立`request_emergency_stop()`、Python默认now_s用独立monotonic检测冻结旧观测。详见[轮腿关节轨迹跟踪与真实动力学验证](../../../docs/architecture/wheelleg_joint_tracking.md)。 追加修复：C ABI检查内部急停锁存优先于非法参考/配置提前返回；Python先急停后解析，`max_command_rate_rad_s=None`/15元素力矩数组不再阻断停车；重使能每周期按当前收紧限速重校验并重规划；每保护场景新建控制器，单独与整套顺序运行摘要完全一致（首帧3rad/s无残留）。 最终修复：C ABI非法参考不再提前返回，无主动急停时观测故障优先于非法参考；2ms停车性能报告字段`max_forward_displacement_mm/time_to_peak_displacement_s/body_settling_time_s/wheel_settling_time_s`，NaN/超时44.315mm@260ms/2.596s/2.104s，独立急停40.402mm@236ms/2.576s/2.134s；新增`moving_emergency_stop`后10场景1785周期。

真实仿真固定条件为 `2 ms` 物理步长、`50 Hz` 控制、4 s/组。观测延迟验收不仅要求实际最大年龄达到按物理步长量化的设定值，还要求达到该延迟后的每个控制周期年龄都与期望一致；`tests/wheelleg_acceptance_test.py` 会注入“始终使用最新帧”故障确认能拒绝。`run_headless()` 会把最后一步后的最终状态纳入峰值倾角、最低高度和倾倒判定。结果和验收门槛见 [Phase-1 基线实验](../../../docs/experiments/wheelleg_phase1.md)。

本地缺少 NumPy/MuJoCo 时按旧约定 `SKIP`；CI 设置 `KAIRTOS_REQUIRE_SIM_DEPS=1`，任何跳过都以 2 退出失败。CI 还会显式安装固定依赖并运行完整 10 组实验。

## 容易踩的坑

- 不要把 12-DOF 当成了删掉机身/腿部质量：只是取消四个髋外展主动自由度，总质量仍 `18.0377 kg`。
- 不要把 Python 旧 12 腿槽位、C++ `RobotConfig` 活动顺序和 MuJoCo XML 执行器原始顺序混用；新逻辑关节顺序以 `robot_config.hpp` 为准。
- 不要在 Windows MinGW DLL 中恢复默认全符号导出。`-Wl,--exclude-all-symbols` 只导出 `wheelleg_*` C ABI；否则 libstdc++ 静态符号会干扰同进程 MuJoCo 模型加载。C ABI 句柄也使用 `malloc + placement new`，不在控制周期调用全局 new/delete。
- 不要把 `kp` 当成轮执行器的 `Kd`；它是外环车身速度比例增益。前馈 `target_vx / radius` 来自无滑动滚动 `v=Rω`。
- 80 ms 名义仿真能保持直立不代表真机或所有路面安全；当前没有硬实时保证或实物验证。

D15：`body_height.py` 是机身高度 C ABI ctypes 适配并复用既有运动学库；`body_height_experiments.py` 通过新增 C++ 接口运行 H01–H05 五组自由机身实验（各 401 行，共 2005 行）及 P01–P05 故障回归，生成 CSV、JSON 和六张 SVG，Python 不实现 IK 或高度控制。每个 MuJoCo 工况在独立子进程运行，避免模型资源跨工况滞留；运行时测试先构造 `WheelLegModel` 再加载运动学 DLL。详见 [D15 架构文档](../../../docs/architecture/wheelleg_body_height.md)。
