# D15 自由机身高度控制与四腿协调运动

## 1. 范围、基线与约束

- 代码基线：`5efd41feb0e7de93c7e072c146968155305774ca`；实际工作树保留本次 D15 未提交改动，不推送远端。
- 仅支持 12-DOF、固定髋外展、默认平地、自由浮动基座和零轮速目标的仿真。
- 保持现有关节位置伺服与保护参数：腿 `Kp=50`、`Kd=1.5`，轮 `Kd=1.0`，力矩上限 `17 N·m`，物理步长 2 ms，50 Hz 控制。
- 不固定机身、不在运行中改写浮动基位姿、不施加辅助力、不修改 MuJoCo 模型参数。
- 本轮只做几何前馈：不引入机身高度反馈、姿态补偿或经验增益；不按预实验增益缩放。

实现入口：

| 文件 | 职责 |
|---|---|
| [`body_height.hpp`](../../controllers/wheelleg/body_height.hpp)、[`body_height.cpp`](../../controllers/wheelleg/body_height.cpp) | 固定容量状态、五次轨迹、四腿 IK/限位/FK 事务、唯一跟踪器 |
| [`body_height_c_api.cpp`](../../controllers/wheelleg/body_height_c_api.cpp)、[`wheelleg_body_height.h`](../../include/kairtos/wheelleg_body_height.h) | 独立 ABI v1、固定宽度结构、生命周期和状态映射 |
| [`body_height.py`](../../hal/sim/wheelleg/body_height.py) | ctypes 绑定、观测/输出解码；不实现 IK 或高度控制器 |
| [`body_height_experiments.py`](../../hal/sim/wheelleg/body_height_experiments.py) | H01–H05、P01–P05、CSV/JSON/六张 SVG |
| [`wheelleg_body_height_test.cpp`](../../tests/wheelleg_body_height_test.cpp)、[`wheelleg_body_height_test.py`](../../tests/wheelleg_body_height_test.py) | G01–G16、C ABI、Python 与动力学故障回归 |

## 2. 冻结基准与几何前馈

控制基准 `q0` 是初始化时已成功下发的八个腿关节目标，取自 `RobotConfig.default_joint_positions_rad`，本任务默认：

- 髋俯仰 `0.550 rad`，膝 `-1.125 rad`。
- 用四条腿各自真实几何做 FK，一次冻结 `p0`；代码不取负载下的实际关节角作为控制基准。
- 初始 FK 核对值（机体系轮心，m）：

| 轮位 | X | Y | Z | 期望 +20 mm 后 Z |
|---|---:|---:|---:|---:|
| FL | 0.370451 | 0.196290 | -0.327529 | -0.347529 |
| FR | 0.369076 | -0.205256 | -0.325167 | -0.345167 |
| RL | -0.111243 | 0.191503 | -0.328097 | -0.348097 |
| RR | -0.111894 | -0.191123 | -0.327813 | -0.347813 |

每个受控末端：

```text
p_Wi        = p_WB + R_WB * p_Bi
p_Bi_ref(t) = p_Bi_0 - [0, 0, h_d(t)]
targets[i].free_axes_mask = kIKFreeY
```

`h_d` 是相对冻结站姿的绝对高度偏移，正升负降。因此 `+20 mm` 命令使四个机体系 Z 目标各减 `0.020 m`，X 保持各自基准，Y 释放并仅记录偏移。每帧都从 `p0` 生成目标，禁止把上一帧当前轮心当作下一帧的偏移基准。

测量基准 `h0` 只用于评价：取静站 `k=125–149` 的 25 帧 `base_link` 世界高度均值。它绝不写回控制参考，也不覆盖位置指令。

## 3. 轨迹、时钟与指令状态机

统一使用相对高度偏移。每段是五次多项式，复用现有 `validate_trajectory` / `sample_trajectory`：

```text
u   = (t - t_start) / T        （先检查时间，再归一化；不把倒退时钟 clamp 成合法）
s   = 10u^3 - 15u^4 + 6u^5
h_d = h_s + (h_g - h_s) s
v_peak = 1.875 |h_g - h_s| / T
a_peak = (10 sqrt(3) / 3) |h_g - h_s| / T^2
```

- 轨迹段以 `TrajectorySegment` 的 Z 表示高度偏移，X/Y 为 0，使用任务的峰速 `0.05 m/s`、峰加速度 `0.20 m/s²` 与 FK 回差 `0.1 mm`。
- 段内时间由外部控制时刻累计，不由墙钟驱动。每周期只从上次评估时刻推进增量；保护期间冻结段内时间。
- 段内时间累计后、调用严格采样器前，若 `candidate_elapsed` 落在 `duration` 以下且差值不超过 `1024 × ε × max(1, duration, elapsed, planned_elapsed)` 的机器精度容差，则吸附到 `duration`。容差只随相对段内时间/段长增长，不随绝对控制时钟增长；长时间运行后“提前 1 ns”（1.8e9 s 处为可表示的大约 100 us）仍必须保持未完成。真实时间倒退仍由严格时钟检查拒绝，不额外多等一个控制周期。
- `start(command, now_s, config)` 只在给定外部时刻锚定新段，不调用跟踪器、不推进物理或时间。
- 指令序号语义：
  - 相同序号且 `height_offset_m`、`duration_s` 完全相同：幂等返回 `ok`，不重置当前段时间。
  - 相同序号但内容冲突：`invalid_command`。
  - 旧序号：`invalid_command`。
  - 运动中收到新的合法普通目标：`busy`，原段继续。
  - 到达终点并保持后，可用新序号启动回程。
  - 超上/下高度限值：`height_limit_exceeded`；不截断、不改变已接受目标。
  - 轨迹峰速或峰加速度超限：`trajectory_limit_exceeded`；不截断。
- 算例边界：
  - `0 → +20 mm / 1 s`：峰速 `0.03750 m/s`、峰加速度 `0.11547 m/s²`，接受。
  - `+20 → -20 mm / 1 s`：`40 mm` 段峰加速度 `0.23094 m/s²`，拒绝。
  - `0 → +20 mm / 0.2 s`：峰速 `0.18750 m/s`、峰加速度 `2.88675 m/s²`，拒绝。

## 4. 每周期控制事务

`BodyHeightController::update(state, robot, now_s, config, tracking, output)` 的顺序：

1. **时间与输入**：先检查外部时刻有限且不倒退/不重复（新 `start` 可在同一时刻锚定后紧接着 update 一次）；检查 12-DOF 固定髋外展拓扑、状态有效性、年龄、有限值。即使普通参数失败，仍把状态交给唯一跟踪器，急停和观测保护不被提前绕过。
2. **采样**：`active` 时从冻结的段起点与 `segment_planned_elapsed` 采样，得到 `h_d`、解析速度和加速度；空闲时保持最近成功提交的偏移；规划失败冻结时只做安全保持并保留失败状态。
3. **四腿目标**：`p0 - [0,0,h_d]`，`kIKFreeY`。
4. **IK**：用“最近成功提交的八关节参考”构造独立种子状态，真实观测原样送跟踪器；调用现有 `inverse_kinematics` 一次求四腿。
5. **候选校验**：逐关节位置限位、差分速度/指令变化率、独立 FK 回代 XZ `hypot` 误差；Y 只记录。任一轮位失败，整组候选拒绝；差分步长取相邻提交间隔与 `0.020 s` 的较小值，失败/暂停不放大下一周期额度。
6. **唯一一次跟踪器调用**：构造 `joint_count=12` 的完整 `JointReference`，前 8 槽为四腿髋/膝目标及差分速度，后 4 槽轮速恒为 0；只调用一次 `JointTrackingController::update`。严禁循环调用单腿参考构造器。
7. **提交判定**：仅当规划有效、`tracking_status == ok`、`action_written == true` 时才提交新规划状态与八关节参考。规划失败时向跟踪器传 `valid=false` 的完整参考；跟踪器输出安全保持动作时照常应用，但不把缓存动作伪装成本周期新动作。
8. **冻结与恢复**：IK/限位/回代失败后规划段冻结，`segment_faulted=true`，**必须用新序号 `start` 或 `reset` 显式重新起段**；不自动推进或伪装成功。急停、观测丢失和 `rearm_in_progress` 走现有跟踪器保护，规划不提交，保护恢复后按冻结时间继续（观测丢失锁存时则持续到显式恢复）。

规划状态与输出语义：

- `ok`：当前规划/保持正常。
- `finished`：当前段到达终点、解析速度和加速度为零，并保持目标；到达终点本身是合法采样。
- `busy`：仅由 `start` 返回；不改变原段。
- `emergency_stop`：最高优先级；即使普通 `BodyHeightConfig` 非法、外部时刻非有限或观测无效，仍写腿保持/四轮 0 动作。
- `reset()` 只清规划状态，**不解除**跟踪器急停/故障锁存。
- `reset_for_recovery()` 清规划并 reset 跟踪器；之后仍须有效观测 `initialize`，下一有效观测会进入现有 `rearm_in_progress` 限速平滑恢复。

## 5. C ABI 与 Python 边界

C ABI 版本独立为 `WHEEL_LEG_BODY_HEIGHT_ABI_VERSION = 1`，符号编入既有 `libwheelleg_kinematics`（Windows 为同目录 DLL），不改变旧速度/跟踪 ABI 布局。

- 输入复用 `WheelLegControllerObservation`（16 槽旧稳定布局）与 `WheelLegControllerAction`；C ABI 内部通过 `WheelLegStateEstimator` 生成 `RobotState`，年龄由外部 `now_s - sample_time_s` 得出。
- 输出 `WheelLegBodyHeightOutput` 固定宽度，包含：
  - 规划状态、`active/finished/segment_faulted/action_written`、接受序号；
  - 期望高度/解析速度/加速度、四腿目标与独立 FK 结果、XZ 回差、Y 偏移；
  - IK 状态/逐腿状态/迭代次数、失败轮位 bitmask；
  - 传给跟踪器的 `JointReference`；
  - 真实 `WheelLegControllerAction` 与 `WheelLegJointTrackingDiagnostics`（含急停/观测/参考/跟踪锁存、误差、变化率）；
  - 初始化冻结的 `p0` 与规划段内时间。
- 入口：`abi_version`、`default_config`、`create/destroy`、`reset`、`reset_for_recovery`、`request_emergency_stop`、`initialize`、`start`、`update`、`status_name`。
- 空指针、`observation.valid > 1`、错误拓扑、非有限值均有明确状态；`valid > 1` 进入观测故障保护而不是伪装普通有效帧。
- Python `BodyHeightAdapter` 只做观测字段整理、ABI 调用与输出解码。`observation_struct` 保留普通数据转换接口的严格维度/有限性检查；`update` 遇到 `observation is None`、缺失属性或普通观测转换失败时构造 `valid=0` 的显式无效观测交给 C++，由跟踪器执行急停优先/观测保持，绝不吞掉异常后沿用上一帧运动指令。真实 16-DOF 参考模型（`wheel_fk_available=False`/`wheel_fk_profile=None`）及未知拓扑在适配层以 `ModelTopologyError` 明确拒绝。
- Python 指令序号在写入 `uint64_t` 前严格检查整数类型和 `[0, 2^64-1]` 范围；负数、溢出、浮点或布尔值在进入 ABI 前以 `ValueError` 拒绝，不会回绕后阻塞后续正常序号。
- `valid` 标志在写入 `uint32_t` 前严格检查整数类型和 `[0, 2^32-1]` 范围，禁止 `1.5` 截断、`inf`/`OverflowError` 和大整数 ctypes 回绕；控制循环收到非法标志时统一进入无效观测保护。
- `body_height_experiments.py` 只做 MuJoCo 步进、动作写回、逐帧落盘、统计和 SVG。控制周期内不分配、不做文件 I/O、不读墙钟。

## 6. 仿真工况与实测结果

固定参数与时间轴：默认平地、自由浮动基、零轮速、关闭观测噪声、默认执行器。每组从全新模型/控制器开始：

| 阶段 | 整数帧 k | 指令与观测 |
|---|---|---|
| 静站 | 0–149 | 默认站姿；125–149 的 25 帧平均为 h0 |
| 升降 | 150–199 | k=150 启动，五次轨迹 |
| 目标保持 | 200–249 | k=200 到达终点；225–249 均值算稳态误差 |
| 回零 | 250–299 | 从已接受偏移回 0，时长 1 s |
| 恢复 | 300–400 | 376–400 为末尾 25 帧，含 8 s 终点 |

`t=k×0.020 s`，每帧先 `observe()` 再算控制；k=400 保留观测和参考但不继续积分。H01–H05 各 401 行，共 2005 行。

实测（本次新增 C++ 接口从头运行；不是预实验数字）：

| 工况 | 指令 mm | 实际稳态 mm | 稳态误差 mm | 回零末窗 abs mm | 动作段 RMSE mm | 全程 RMSE mm | 峰值倾角 ° | 最小静态裕度 mm | 支撑率 | 增益 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| H01 | 0 | -0.0450 | -0.0450 | 0.0427 | 0.0533 | 0.4528 | 0.1933 | 193.157 | 100% | null（零指令） |
| H02 | +10 | +11.2725 | +1.2725 | 0.0553 | 1.1349 | 0.8915 | 0.2514 | 193.082 | 100% | 1.12725 |
| H03 | -10 | -11.3029 | -1.3029 | 0.0280 | 1.1795 | 0.9158 | 0.2299 | 193.129 | 100% | 1.13029 |
| H04 | +20 | +22.6351 | +2.6351 | 0.0483 | 2.2712 | 1.6153 | 0.3034 | 192.997 | 100% | 1.13175 |
| H05 | -20 | -22.5145 | -2.5145 | 0.0340 | 2.3052 | 1.6142 | 0.2621 | 193.101 | 100% | 1.12572 |

补充实测：

- 全部五组 k=150–400：`support_mask == 0xF`、支撑多边形有效、静态裕度 >0、IK 成功、`max_fk_error ≤ 0.1 mm`、`reference_valid=1`、`action_written=1`、无急停/故障锁存。
- 最大 XZ 回代误差约 `0.000999 mm`（H04）；最大 Y 偏移约 `0.153 mm`（H04）。
- 峰值参考关节角速度约 `0.3412 rad/s`（H04），实测关节约 `0.3583 rad/s`。
- 最小静态裕度约 `193.0 mm`；它是支撑几何裕度，不是动态抗倾覆证明。
- 稳态高度误差呈系统性约 1.13 倍局部增益；本轮不调伺服参数、不除以该增益，留待 D16 设计高度外环。

结果文件（本地生成，位于被忽略的 `results/wheelleg_body_height/`）：

- `height_trials.csv`（2005 行 × 完整字段）、`protection_trials.csv`（P01–P05 共 1728 行）
- `config.json`、`height_summary.json`、`protection_summary.json`、`acceptance_summary.json`
- `figures/body_height_tracking.svg`、`body_height_error.svg`、`body_height_joint_tracking.svg`、`body_height_support.svg`、`body_height_stability.svg`、`body_height_kinematics.svg`
- `logs/`、`execution.log`、`native_summary.json`

`height_trials.csv` 字段按组包括：实验运行标识/身份因果与状态、机身高度/速度/姿态/水平位移、八关节目标与实际角/角速度/力矩/跟踪误差、四轮目标速度、机体系目标与 FK 世界系轮心、IK 状态/迭代、失败轮位 `failed_leg_mask`、XZ 回差/Y 偏移、contact/support 位图、四轮支撑力/间隙、CoM 投影/静态裕度。数组顺序固定在列名中：轮位 FL/FR/RL/RR，关节髋/膝，单位见 `config.json`。

每次 `run_all` 调用生成新的唯一 `experiment_run_id`（只有显式传入同一标识才复用），在开始前删除 D15 自有的旧汇总/分区/图/日志，再以同一运行标识和当前 `git HEAD` 重新运行原生回归、H01–H05 与 P01–P05；H/P 行、每个 P 子报告、`config.json`、`height_summary.json` 与 `acceptance_summary.json` 都带该标识。父进程先校验每个 P 子报告原有的 `experiment_run_id` 与本次一致后才采信，禁止把旧子报告直接改写为当前编号。`acceptance_summary.json` 只在 H01–H05 编号集合完整且唯一、每个 PASS 为真、P01–P05 编号集合完整且为真，且每项统计的 `experiment_run_id` 与本次运行一致时才把 `all_experiment_checks_pass` 置为真；原生报告还必须匹配本次运行和提交才采信 G 组结果。

六张 SVG 均由导出后的 `height_trials.csv` 重新读取绘制，保留原始逐帧折线，不替换异常点；图中标出静站/上升/保持/回零/恢复阶段及保护事件摘要。

## 7. 自动断言与故障回归

### 7.1 G01–G16 原生/接口回归（304 个断言，全部 PASS）

| 编号 | 覆盖 |
|---|---|
| G01–G03 | 零/正/负偏移，零参考连续，升降方向正确，四腿独立基准 |
| G04 | 四个不同起点连续起段，每段从上一个已提交端点开始 |
| G05 | 五次轨迹起点、半程、终点的位置/解析速度/加速度 |
| G06–G09 | NaN/Inf、非正时长、高度超限、峰速/峰加速度超限；旧目标不改变、不截断；G09 加入 1 s/5 s × 300 个起始时刻 × 整数帧/相对时钟共 1200 个终点扫描，并断言提前 1 ns 不会被吸附、精确终点不需额外等待一个周期；另覆盖 0/5000/86400/1.8e9 s 长时间运行，提前 1 ns/约 100 us 均不得变成 finished |
| G10 | 16-DOF、主动髋外展、错误状态拓扑拒绝 |
| G11 | 仅 RR 髋限位注入失败：失败轮位 RR、整组不提交、规划段冻结、须新序号重起 |
| G12 | 人工收紧 FK 阈值注入：`fk_error_exceeded`、参考无效、段冻结 |
| G13 | 重复/倒退时钟显式 `invalid_time`，安全保持动作仍四轮 0 |
| G14 | 过期观测首次停车、连续 5 帧锁存、显式复位前持续 |
| G15 | 同序同内容幂等、不重置时钟；同序冲突拒绝；终点不累计 |
| G16 | 规划 reset 不解除急停/观测锁存；`reset_for_recovery` 后 rearm 限速返回 `ok` |
| C ABI / Python | 空指针、默认配置、版本、结构映射、`valid>1` 进入观测保护；Python 端负/溢出序号拒绝、`valid` 严格类型/范围、None/非法标志/NaN/非法维度与急停叠加进入保护、真实 16-DOF 模型拒绝 |

原生测试入口：

```powershell
build\wheelleg_body_height_test.exe results\wheelleg_body_height\native_summary.json
```

### 7.2 P01–P05 真实动力学故障回归（全部 PASS，1728 行）

每个故障在独立进程、独立模型/控制器初始化：

- **P01**：上升中 `k=160` 急停，同时叠加 NaN 新目标、非法普通配置和非有限外部时刻；同周期起保护，四轮动作 0，之后锁存保持。
- **P02 short**：下降中一帧观测失效，首次停车且未锁存；下一有效观测恢复跟踪。
- **P02 long**：`k=190–194` 连续 5 帧观测失效，第五帧锁存；恢复有效观测仍锁存；仅规划 reset 不解除锁存；`reset_for_recovery`+initialize 后观察到 `rearm_in_progress`，限速（最大指令变化率约 `2.663 rad/s ≤ 3 rad/s`）恢复 `ok`，随后新指令正常应用。
- **P03**：运动中送高度超限目标（`8`）、新普通目标（`busy=2`）、NaN（`5`）；原段序号/目标不被覆盖，最终在 k=200 到终点。
- **P04**：运动前送 `20 mm / 0.2 s`，返回 `trajectory_limit_exceeded=9`，无接受指令、期望参考/关节目标不跳变。
- **P05**：三次连续升降与回零（每次指令/回零各 1 s），末段 25 帧均值误差约 `-0.58 mm`，三次均 ≤1 mm，基准不漂移；支持始终 0xF。

## 8. 构建、运行与 Windows 说明

在仓库根目录（Linux/WSL 或提供 `make` 与 Python 的环境）：

```bash
make wheelleg-body-height-test
make wheelleg-body-height-experiment
make -j2 check
```

Windows PowerShell（脚本已接入 D15；本机已分别验证 D15 构建与回归）：

```powershell
powershell -ExecutionPolicy Bypass -File .\build_wheelleg_kinematics.ps1 -Force
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

- `build_wheelleg_kinematics.ps1` 已加入 D15 源文件/头文件并保持 UTF-8 BOM，避免 Windows PowerShell 5.1 解析中文导致构建脚本静默失效。
- `run_wheelleg_simulation_tests.ps1` 已加入 D15 原生编译/运行、D15 Python 故障回归与 H01–H05 实验条目。本机实际启动了该脚本的无窗口模式，D15 原生回归已先通过，随后在既有 `wheelleg_acceptance_test.py` 用例处停滞（约 2 GB 私有内存），因此没有等到该脚本执行到 D15 Python/H 条目；D15 Python 与 H 回归已由等价独立命令完整验证。
- CI 的 Linux 工作流在 `make -j2 check` 之后新增 `make wheelleg-body-height-experiment`，把 H01–H05 与 P01–P05 自动验收纳入每次 push/PR。
- 本机验证环境：Windows 11、Python 3.13.5、NumPy 2.5.5、MuJoCo 3.17.0、TDM-GCC g++。本机未安装 `make`，所以没有直接运行 `make -j2 check`，而是逐项执行了等价的 C++/Python 命令与 Windows D15 脚本步骤。
- 本机 Windows 实测：**先构造 `WheelLegModel` 再加载 `libwheelleg_kinematics`**，可避免加载顺序导致的异常慢模型编译；测试入口与子进程驱动均按此顺序安排，核心控制 ABI 不依赖该顺序。

### 8.1 本机验证边界

- **通过**：D15 原生 G01–G16/C ABI（304 断言，含 1200 个终点扫描场景和长绝对时钟提前量回归）；D15 Python ABI/None/非法 valid/急停异常观测/16-DOF 拒绝/汇总集合/连续 run_all 新编号与 P01–P05；D15 H01–H05 五组 2005 行与六张 SVG；`wheelleg_kinematics_test`、`wheelleg_trajectory_test`、`wheelleg_joint_tracking_test`、`wheelleg_support_geometry_test`、`wheelleg_velocity_test`、`wheelleg_controller_architecture_test` 原生可执行；`docs_test.py`、`wheelleg_model_test.py`、`wheelleg_sensor_noise_test.py`、`wheelleg_probe_test.py`、`wheelleg_trajectory_test.py`、`wheelleg_ik_lift_test.py`。
- **干净临时构建**：在独立 `build/d15_clean_verify/` 目录从头编译 `libwheelleg_kinematics.dll` 与 D15 原生测试，304 断言通过；随后以该临时 DLL 通过 ctypes 加载 ABI v1 并完成 10 帧上升闭环冒烟。
- **未完成**：`make -j2 check`（本机无 `make`）；`tests/system_test.py`（需要 Linux `build/kairtos` 与 `timing`，本机未构建）；完整 `run_wheelleg_simulation_tests.ps1 -Headless` 与其余历史 MuJoCo Python 用例（在本机既有 acceptance 用例处停滞）；Linux `Makefile` 目标未在本机执行。
- 以上未完成项不应被解读为通过；D15 的核心代码、G/P 故障矩阵、H01–H05 实测和图表均有本次本地证据。

## 9. 局限与 D16 待办

- 仅 12-DOF 平地仿真；没有真机、CAN、硬实时和外部扰动验证。
- 控制器是开环几何前馈，当前高度偏差来自现有位置伺服在负载下的变形；静态裕度只评价支撑几何，不能替代动态稳定性证明。
- 未实现的后续范围：D16 使用本次测得高度偏差设计高度外环/姿态补偿；转向、复杂地形、飞行/跳跃、RL/LQR/MPC 均不在本轮。
- 本轮修复没有修改伺服增益、模型参数、历史 ABI 或验收阈值，不引入 D16 高度反馈；修复提交推送 `origin/main`。
