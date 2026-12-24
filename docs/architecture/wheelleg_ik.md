# 12-DOF 轮腿逆运动学：解析推导、DLS 修正与连续抬轮验证

[架构入口](README.md) · [正运动学与坐标系规范](wheelleg_kinematics.md) · [微分运动学与几何雅可比](wheelleg_jacobian.md) · [C++ 实现](../../controllers/wheelleg/kinematics.cpp)

Day 3 建立了 `FK: q → p`，Day 4 建立了 `ṗ = J(q)q̇`；今天建立逆向映射 `IK: p → q`。目标是：给定轮心目标位置，计算髋俯仰角与膝角，使正运动学回代的轮心落到目标容差内；多解时优先保持当前/上一次姿态所在分支。今天只做运动学离线求解，不在动力学仿真里主动抬腿。

## 1. 二连杆逆运动学数学推导

### 1.1 理想平面二连杆

当前模型的名义大腿 `L1=0.25 m`、小腿 `L2=0.20 m`。忽略安装偏角后，轴为 +Y 右手旋转，FK 为：

```text
x = -L1 sin θ1 - L2 sin(θ1+θ2)
z = -L1 cos θ1 - L2 cos(θ1+θ2)
y = 0
```

给定 `(x,z)`，记 `r²=x²+z²`。对膝角使用余弦定理：

```text
cos θ2 = (r² - L1² - L2²) / (2 L1 L2) = c2
```

因此有两组形式解：

```text
θ2 = +acos(c2)        # 膝向一侧
θ2 = -acos(c2)        # 膝向另一侧
```

每个膝分支对应的髋角为：

```text
θ1 = atan2(-x, -z) - atan2(L2 sin θ2, L1 + L2 cos θ2)
```

`atan2` 保留象限信息，角度正方向与当前 FK 的 +Y 右手方向一致（原生测试用解析分支回代 FK 与目标逐点比对到 `1e-12 m`）。

### 1.2 可达性、多解与奇异

理想二连杆的可达区域是平面上的圆环：

```text
|L1 - L2| <= r <= L1 + L2
```

- `r > L1 + L2`：超过最大腿长，返回 `target_too_far`。
- `r < |L1 - L2|`：位于内不可达区，返回 `unreachable`。
- `r` 在圆环内：一般有两个膝分支解；它们对应同一轮心位置。选择靠近 `reference` 的解，优先保持连续性。
- `r = L1 + L2` 对应 `θ2=0` 的完全伸直奇异边界；`r = |L1-L2|` 对应完全折叠。DLS 使用正阻尼，避免奇异处数值发散；可达的伸直目标仍应有限收敛。

### 1.3 真实模型不是平面二连杆

真实 12-DOF 每条腿的 `base_to_abduction`、`abduction_to_hip`、`hip_to_knee`、`knee_to_wheel`、`wheel_to_center` 偏移与 `hip_rotation/knee_rotation` 固定安装四元数都逐腿不同。因此：

1. 解析公式仅作为初值和解析 sanity check，不直接作为最终答案；
2. 必须用真实三维链 `forward_leg_kinematics()` 回代计算真实位置；
3. 必须用真实几何雅可比 `compute_leg_jacobian()` 进行迭代修正；
4. 不能假设四条腿镜像或忽略安装偏角造成的 y 分量。

## 2. 求解方法选择与自由度结论

### 2.1 为什么选“解析初值 + DLS”

| 方法 | 优点 | 本模型中的局限 | 本方案用途 |
|---|---|---|---|
| 解析逆解 | 快、确定 | 真实安装偏置与非对称下需复杂推导 | 理想二连杆解析参考；真实模型只用作候选初值 |
| 雅可比伪逆 | 概念直接 | 全伸直/全折叠附近病态，伪逆会不稳定 | 未直接使用 |
| 阻尼最小二乘 DLS | 对奇异更温和、通用、固定迭代次数 | 需迭代，依赖初值与收敛阈值 | 对真实 FK/J 做修正，有限最大迭代 |

每条腿只有两个主动关节（髋俯仰、膝）却要指定三维轮心位置。**两个角度一般不能任意指定三维目标**：轮心可达集合是三维空间中的二维曲面（在理想平面模型里退化为 XZ 平面上的圆环），而不是任意三维区域。因此接口保留三个目标坐标与 `free_axes_mask`：

- 三个坐标都受约束（mask=0）时，目标是 FK 可达曲面上的点；MuJoCo 随机 FK 产生的目标就属于这一类。
- 允许某一轴自由（例如抬轮时 `kIKFreeY` / `free_axes_mask=2`）时，只要求其余两个坐标达到目标，自由轴取真实 FK 回代值。抬轮实验用 X、Z 受约束，Y 自然变化。
- 三轴全自由无意义，返回 `invalid_argument`。

### 2.2 求解流程

1. 校验几何、拓扑/状态时效、目标有限性、自由轴 mask、关节限位、求解器配置。
2. 目标三轴全受约束时做径向粗检查：超过 `|l1|+|l2|` 返回 `target_too_far`，小于 `||l1|-|l2||` 返回 `unreachable`。
3. 用参考姿态 FK 的结果填充**自由轴**后构造解析目标；调用者给自由轴填的占位值不能改变种子、分支选择或成败。当前/上一次关节角 `reference` 作为第一候选；再用余弦定理生成两个解析膝分支初值。
4. 每个候选做固定上限的 DLS。只使用受约束轴对应的 Jacobian 行：`Jw = mask · J`，残差 `r = mask · (p_target - FK(q))`；`2×2` 正规方程为 `(JwᵀJw + λ²I) Δq = Jwᵀr`。
5. 每次迭代后把关节角夹到机械限位内，记录是否碰限位；位置误差满足 `position_tolerance_m` 才算成功。
6. 所有成功候选中选 `‖q - reference‖₂` 最小者；某一分支失败不影响其他分支。若默认 `branch_switch_allowed=false`，还要求最终解每个关节相对 reference 的变化不超过 `max_solution_delta_rad`，否则不输出该解并返回 `discontinuous_solution`。
7. 全部候选失败时返回明确状态：`discontinuous_solution`、`joint_limit`、`numeric_error` 或 `not_converged`；不写回任何越限、跳分支或半更新结果。

默认求解配置：

| 字段 | 默认值 | 说明 |
|---|---:|---|
| `max_iterations` | `64` | 每个候选种子的最大 DLS 更新次数，硬上限 10000 |
| `position_tolerance_m` | `1e-6 m` | 受约束轴残差阈值，约 0.001 mm |
| `damping` | `1e-4` | DLS 阻尼 λ（`m/rad` 量纲）；避免奇异处发散 |
| `max_step_rad` | `0.3 rad` | **DLS 内部单次迭代**每关节最大变化，防数值大步 |
| `max_solution_delta_rad` | `0.05 rad`（约 2.86°） | **最终输出**相对参考角的每关节最大变化独立性门限 |
| `branch_switch_allowed` | `false` | 默认禁止跨分支大跳；独立全局求解可显式设 true |

## 3. C++ 接口与状态码

[kinematics.hpp](../../controllers/wheelleg/kinematics.hpp) 新增：

```cpp
enum class IKStatus : std::uint8_t {
    ok = 0, invalid_argument = 1, invalid_config = 2,
    invalid_state = 3, stale_state = 4, target_too_far = 5,
    unreachable = 6, joint_limit = 7, not_converged = 8, numeric_error = 9,
    discontinuous_solution = 10
};

struct LegIKTarget {
    WheelPosition position_m{};
    std::uint8_t free_axes_mask = 0U;  // bit0/1/2 = x/y/z 自由
};
struct IKSolverConfig {
    std::uint32_t max_iterations = 64U;
    double position_tolerance_m = 1e-6;
    double damping = 1e-4;
    double max_step_rad = 0.3;
    double max_solution_delta_rad = 0.05;
    bool branch_switch_allowed = false;
};
struct LegIKResult {
    double hip_angle_rad = 0.0;
    double knee_angle_rad = 0.0;
    WheelPosition achieved_position_m{};
    double position_error_m = 0.0;
    std::uint32_t iterations = 0U;
    IKStatus status = IKStatus::invalid_argument;
};
struct InverseKinematicsResult {
    std::array<LegIKResult, kLegCount> legs{};
};
```

核心函数：

```cpp
IKStatus inverse_leg_kinematics(
    const LegGeometry& geometry, const JointLimits& hip_limits,
    const JointLimits& knee_limits, const LegIKTarget& target,
    double reference_hip_angle_rad, double reference_knee_angle_rad,
    const IKSolverConfig& config, LegIKResult& result) noexcept;

IKStatus inverse_kinematics(
    const RobotState& state, const RobotConfig& config,
    const std::array<LegIKTarget, kLegCount>& targets,
    const IKSolverConfig& solver, InverseKinematicsResult& result) noexcept;
```

`inverse_kinematics()` 复用 `RobotConfig` 的真实四条腿几何、关节限位、共享 `valid_robot_topology()` 与 `valid_kinematics_state()` 时效检查；参考角取 `RobotState` 当前关节角。任一腿失败时整机结果不更新。

失败语义：所有函数返回 `IKStatus`，只有 `ok` 时写输出；`LegIKResult.status` 成功时为 `ok`，调用者初始化的结果在失败时保持原值。

## 4. 异常场景与处理

| 异常场景 | 处理 | 测试 |
|---|---|---|
| 目标超过最大腿长 | 返回 `target_too_far`，不求解 | 实际三轴目标超出 `|l1|+|l2|` |
| 目标陷入内不可达区 | 返回 `unreachable` | 目标等于髋原点 |
| 腿部完全伸直 | 正阻尼 DLS 有限收敛，无 NaN/Inf | 理想腿 `q2=0` 目标 |
| 存在两组可行解 | 参考角优先 + 算子化分支代价，选靠近当前姿态的解 | 两个解析分支分别选回自身 |
| 关节角超限 | 夹到限位并追踪；无合法解返回 `joint_limit`，不写输出 | 收紧膝限位的目标 |
| 输入 NaN/Inf | `invalid_argument` / `invalid_config` | 目标、参考角、四元数等 |
| 状态过期 | `stale_state` | 整机 age=0.100001 s |
| 迭代不收敛 | `not_converged` | 收紧迭代/容差 |
| 接近奇异/伸直时分支跳变 | 默认返回 `discontinuous_solution`，保持上一姿态；上层轨迹规划重新处理 | FR 膝 -0.125→+0.125 rad 每步 0.001 |
| 自由轴占位值改变 | 解析初值用参考姿态 FK 填充自由轴，占位值不影响结果 | FL 固定 XZ，改变 Y=0.198917/0/0.4/-7.5 |
| 四腿之一失败 | 整机不更新，返回该腿状态 | 第三腿超远目标 |
| 16-DOF | `invalid_config` | 真实 16-DOF 配置 |

连续性：`max_step_rad` 只是 DLS 单次内部步长，不能单独约束最终输出；因此新增独立的 `max_solution_delta_rad` 和 `branch_switch_allowed`。当前/上一次解作为第一候选并按到参考角的欧氏距离选分支；默认任何关节的最终变化超过 `0.05 rad` 就把控制交给上层，返回 `discontinuous_solution`，不输出突跳。连续抬轮实验最大单步变化约 `0.00842 rad`，没有膝分支符号切换。

## 5. C ABI v2 与 Python 适配

[wheelleg_kinematics.h](../../include/kairtos/wheelleg_kinematics.h) 仍保持 v2 兼容：现有结构体/函数/`abi_version()==2`、包括 Day 5 的 `WheelLegKinematicsIKSolverConfig`（仍只有原来4字段）及 `default_ik_config/inverse_leg/inverse` 完全不变。旧 IK 入口继续保留此前的允许分支切换行为，旧 Python 适配器加载新库仍可工作。

连续性约束以**追加的新类型/新函数**提供，不修改旧结构体布局：

- `WheelLegKinematicsIKContinuityConfig`：旧四项 + `max_solution_delta_rad`、`branch_switch_allowed`
- `wheelleg_kinematics_default_ik_continuity_config()`
- `wheelleg_kinematics_inverse_leg_with_continuity()`
- `wheelleg_kinematics_inverse_with_continuity()`
- `wheelleg_kinematics_ik_abi_version()`：连续性扩展 ABI 版本为 2；上一版 IK 动态库没有这些符号，新适配器会明确拒绝并要求重建
- `WHEEL_LEG_IK_*` 数值状态码（含 `DISCONTINUOUS_SOLUTION=10`）与 `WHEEL_LEG_IK_FREE_*` 掩码

Python [kinematics.py](../../hal/sim/wheelleg/kinematics.py) 保留原有 FK/雅可比方法，新增：

- `inverse_leg_kinematics(leg_index, target_position_m, reference_hip_angle_rad, reference_knee_angle_rad, free_axes_mask=0, solver_config=None)`
- `inverse_kinematics(target_positions_m, reference_leg_angles_rad, free_axes_mask=0, state_age_s=0.0, solver_config=None)`
- 非零状态抛出带 `status` / `status_name` 的 `KinematicsSolveError`

新适配器使用 `*_with_continuity` 与 `IKContinuityConfig`（默认0.05 rad、禁止分支切换）；构造时检查旧版缺少雅可比/IK 符号或缺少连续性扩展符号的动态库，旧库不会被静默接受。旧适配器继续调用旧函数与旧配置，不受扩展影响。

Python 参数在进入 ctypes 前严格验证：`max_iterations` 必须是非 bool 整数且 `1..10000`；`free_axes_mask` 必须是整数 `0..6`（全自由7拒绝）；整机掩码的四个原始元素逐个验证，不会先把浮点/大整数数组截断成整数。`branch_switch_allowed` 只接受 bool 或 0/1。测试覆盖 `2.9`、`4294967360`、整机列表含 `2.9/4294967297/2.0/True` 等异常注入。

## 6. 原生测试与 MuJoCo/FK 回代验收

扩展 [wheelleg_kinematics_test.cpp](../../tests/wheelleg_kinematics_test.cpp)：

| 验收项 | 实测 |
|---|---:|
| 理想二连杆解析 IK（两分支） | 回代 FK 与目标一致 `1e-12 m` |
| 两个解析分支选择 | 参考近负膝分支选负膝；近正膝分支选正膝 |
| 默认站姿 | 求解/回代有限 |
| 随机器关节配置 | 1000 组 × 4 腿，4000 次单腿 IK |
| 可达目标求解成功率 | `4000/4000 = 100%` |
| 最大轮心回代误差 | `9.970e-4 mm`，目标 `<0.1 mm` |
| 关节越限输出 | `0` |
| 最大迭代次数（默认 64） | 观测最大 `35` |
| FR 跨伸直连续性（默认严格） | 接受 189 步后返回 `discontinuous_solution`，连续段最大单步 `0.001397 rad` |
| FR 跨伸直（显式允许分支切换） | 251/251 成功，最大跳变 `0.121047 rad`（约 6.94°），回代误差 `9.856e-4 mm` |
| 自由轴占位值不变性 | FL XZ 固定，Y=0.198917/0/0.4/-7.5 输出角度、位置、迭代完全一致 |
| 完全伸直奇异 | 有限收敛，无 NaN/Inf |
| 非法目标 / mask / 参考角 / 解法配置 / 过期 / 16-DOF | 明确拒绝，输出不变 |
| 整机一条腿失败 | 四条腿结果均不变 |
| 旧 v2 IK C ABI 兼容 | 旧 4 字段 config + 旧 `inverse_leg/inverse` 仍可成功并保持原允许分支切换行为 |
| 连续 IK 10000 次 | 零动态分配（全局 operator new 计数） |
| 既有 FK / 中心差分 / 雅可比 / 速度实验 | 全部通过；速度实验 10/10 |

Python [wheelleg_kinematics_test.py](../../tests/wheelleg_kinematics_test.py) 还用适配器跑同样 1000 组 × 4 腿：

- `4000/4000` 成功，最大回代误差 `9.997e-4 mm`，最大迭代 `43`，`joint_limit_violations=0`；
- 输出 `results/wheelleg_ik_report.json`；
- 独立检查 `adapter.forward_leg` 回代位置、报告误差、默认 `position_tolerance_m`、角度限位和整机原子失败。

独立随机目标验证使用 `branch_switch_allowed=true`（因为每个目标不是连续轨迹上的下一帧）；控制器连续运动必须保持默认 `false`。

FK 目标来源由既有 `mj_forward` 交叉验证覆盖（1000 组 ×4 轮，最大位置误差 `7.581e-13 mm`）；雅可比回归仍通过 `mj_jacGeom` 24000 个元素最大误差 `7.216e-16 m/rad` 与 `mj_objectVelocity` 4000 条轮心速度最大误差 `1.998e-15 m/s`。

## 7. 第一个实际应用实验：FL 连续抬高 100 mm

运行 [ik_experiments.py](../../hal/sim/wheelleg/ik_experiments.py) 的 `run_lift_experiment()`（`tests/wheelleg_ik_lift_test.py` 验证）：

- 保持默认站姿起始：`q_hip=0.550 rad, q_knee=-1.125 rad`；
- FL 轮心 X 坐标固定，Y 自由（`free_axes_mask=2`），目标 Z 每步 +1 mm，共 100 步；
- 每一步以上一次 IK 解作为参考角与第一初值；
- 记录髋角、膝角、目标/实际轮心、Y 漂移、Z 抬升与位置误差；
- 不修改 MuJoCo 动力学状态，不要求机器人在动力学中实际抬腿。

实测结果（`results/wheelleg_ik_lift_report.json`）：

| 指标 | 实测值 |
|---|---:|
| 步数 / 行数（含初始） | 100 / 101 |
| 最终目标抬升 | `100.0 mm` |
| 最终实际轮心抬升 | `100.0000000022 mm` |
| 最大受约束位置误差 | `3.944e-8 mm` |
| 最大 X 误差 | `1.131e-9 mm` |
| Y 自然漂移最大值 | `0.162533 mm` |
| 单步最大髋变化 | `0.212644 deg` |
| 单步最大膝变化 | `0.482331 deg` |
| 膝符号切换次数 | `0` |
| 髋角度范围 | `31.513° .. 48.149°` |
| 膝角度范围 | `-103.347° .. -64.458°` |
| 关节越限次数 | `0` |
| 每步 IK 最大迭代 | `2` |

曲线检查：`results/wheelleg_ik_lift_angles.svg` 含两条独立关节角度曲线，单步变化远小于连续性阈值 `0.05 rad`（约 `2.86°`），没有突跳或膝分支切换。CSV 在 `results/wheelleg_ik_lift.csv`。这些是离线几何一致性，不代表真实抬腿动力学或硬件性能。

## 8. 复现与工程收尾

```bash
make wheelleg-kinematics-lib
make wheelleg-kinematics-test     # 原生 FK/雅可比/IK + Python MuJoCo/FK 回代 + 抬轮实验
python3 -m hal.sim.wheelleg.ik_experiments
```

Windows 使用 [build_wheelleg_kinematics.ps1](../../build_wheelleg_kinematics.ps1) 与 [run_wheelleg_simulation_tests.ps1](../../run_wheelleg_simulation_tests.ps1)。`make check`、`make wheelleg-check` 和 GitHub Actions 已包含新增 IK 原生/交叉/抬轮测试。
