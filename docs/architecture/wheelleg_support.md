# D12：整机质心、轮地接触力与支撑稳定性分析

本文记录 D12 的观测定义、C++ 支撑几何接口、三项真实 MuJoCo 重放实验和证据边界。控制参数、轨迹、增益、力矩上限均未修改。

## 1. 数据流与架构边界

```text
MuJoCo真实接触/刚体质心 ──真值观测──> WheelLegObservation
                                           │
接触力世界变换 ──> 法向力(全方向)
                ├─> 所有环境接触竖直合力(含墙面摩擦，动力学总量)
                └─> 仅向上法线的地表正竖直支撑力 ─> wheel_support_mask/中心
                                                           │
                                       C++凸包/有符号边距/敏感性
                                           │
                          CSV / JSON / 五组SVG / 结论与假设
```

- MuJoCo提供的接触力、接触位置、`xipos`/`subtree_com`是本仿真的精确真值；
- 凸包、面积、有符号稳定裕度是纯C++17几何算法，不包含MuJoCo/Python依赖，未来实物控制器也能复用；
- 没有把MuJoCo链接进C++控制器，也没有修改控制律。

主要文件：

- [support_geometry.hpp](../../controllers/wheelleg/support_geometry.hpp)：`SupportPoint2`、`SupportPolygon`、`SupportState`、两个核心函数；
- [support_geometry.cpp](../../controllers/wheelleg/support_geometry.cpp)：单调链凸包、面积、有符号边距和退化处理；
- [wheelleg_support_geometry.h](../../include/kairtos/wheelleg_support_geometry.h)：支撑几何C ABI；
- [support_geometry.py](../../hal/sim/wheelleg/support_geometry.py)：Python适配，调用同一C++实现；
- [model.py](../../hal/sim/wheelleg/model.py)：D12接触力/CoM观测；
- [tracking_experiments.py](../../hal/sim/wheelleg/tracking_experiments.py)：重放、CSV/JSON/五组SVG。

## 2. D12.1 轮-环境接触法向力、竖直支撑分力与支撑mask

`WheelLegModel.observe()`在同一物理时刻的`mj_forward()`之后遍历`data.contact`：

1. 只把“轮碰撞圆柱geom与机器人外部环境geom（floor/平台/台阶等）”的接触计入；
2. 机器人自碰、非轮部件碰地/夹具体接触明确排除；
3. 对每个轮地接触调用`mujoco.mj_contactForce(model,data,i,force6)`；`contact.frame.reshape(3,3)`各行是接触系轴在世界系的方向，力在接触系中给出且MuJoCo约定力作用于geom2；
4. 若轮是geom2，`R^T f[0:3]`就是机器人受的世界接触力；若轮是geom1，要对世界力和法线方向取反。由此正确得到作用在机器人上的法向方向与世界三轴接触力；
5. `wheel_normal_force_n`累计所有轮-环境接触的`|force6[0]|`，与方向无关；
6. `wheel_vertical_support_force_n`累计**作用在机器人上的世界接触力z分量**（向上正、向下负），包含切向摩擦的z分量；
7. 仅当接触世界法线在机器人上的z分量`>normal_min_upward_z=1e-6`时是向上地表候选；这些接触的正竖直分量单独累计为`wheel_ground_support_force_n`，并用其加权中心作为地面支撑点；
8. `wheel_support_mask`只由`wheel_ground_support_force_n>=1N`且该轮有向上法线地表接触决定；不再由包含墙面摩擦的所有环境竖直代数和决定；
9. 同一个轮多个接触点全部累计；无接触时力、计数严格为0；CSV/JSON记录阈值1N与法线门槛。

新增观测/CSV字段：

| 字段 | 形状/单位 | 定义 |
|---|---|---|
| `wheel_normal_force_n` / `wheel_normal_force_n_i` | (4,)/N | FL/FR/RL/RR轮-环境接触法向力大小之和，不区分法线方向 |
| `wheel_contact_count` / `wheel_contact_count_i` | (4,)/个 | 每轮轮地接触点数；可为0/1/2等 |
| `total_normal_force_n` | N | 四轮法向力之和 |
| `wheel_vertical_support_force_n` / CSV `wheel_vertical_support_force_n_i` | (4,)/N | 轮→机器人世界接触力的+z竖直分量之和；可能为负，包含切向摩擦 |
| `total_vertical_support_force_n` | N | 四轮竖直支撑分力代数和 |
| `wheel_ground_support_force_n` / CSV `wheel_ground_support_force_n_i` | (4,)/N | 仅向上法线地表接触的`max(0,F_z)`之和；不含水平墙面摩擦 |
| `total_ground_support_force_n` | N | 四轮向上地表支撑力之和 |
| `wheel_contact_center_world_m` | (4,3)/m | 全部轮-环境接触按法向力大小加权的中心；无接触保持0 |
| `wheel_support_contact_center_world_m` / CSV平铺`wheel_support_contact_center_world_{x,y,z}_m_i` | (4,3)/m | 仅向上法线接触、按正竖直分力加权的世界中心；用于支撑点 |
| `wheel_support_mask` | 4bit整数 | 由`wheel_ground_support_force_n`≥阈值且有向上法线接触筛选的地面支撑mask；CSV另保留`support_mask`为同一值别名 |

普通接触中心为`Σ(|f_normal| p)/Σ|f_normal|`；地面支撑中心为`Σ(max(0,F_z)p)/Σmax(0,F_z)`，仅对向上法线候选；若满足方向但竖直权重为零才退化为候选点均值，避免除零。

D11字段完整保留：`wheel_contact_mask`、`wheel_contact_flags`、轮地间隙、双路径轮心及残差。D12读取均不推进仿真时间，也不修改`qpos/qvel`。

### 审计参考回归

自由机身实验中，独立累计值（四舍五入至0.01N）与任务给定参考一致：

| 时间 | FL | FR | RL | RR | 合计 |
|---|---:|---:|---:|---:|---:|
| 0.50 s | 42.85 N | 38.29 N | 47.22 N | 49.07 N | 177.43 N |
| 1.04 s | 8.27 N | 85.84 N | 88.54 N | 0 N | 182.65 N |
| 1.70 s | 84.73 N | 42.96 N | 50.16 N | 0 N | 177.85 N |
| 2.70 s | 14.14 N | 81.53 N | 53.62 N | 55.99 N | 205.29 N |

全部33个参考分量与给定两位小数最大差约`0.00494 N`（只来自原参考四舍五入）。这些固定期望值只保留在回归测试，不在科学报告里当结果来源。每个轮在静止初始姿态有2个接触点，测试验证两个接触点的法向相加，而非只取第一个。另将机器人降低0.26m制造非轮部件主动碰地，验证法向/竖直与接触计数只包含轮碰撞圆柱，不把夹具/大腿等非轮接触混入。

### 水平墙面不应成为地面支撑

回归用临时场景把机器人抬高0.04m使四轮均离地（FL真值间隙32.46mm），并在FL侧面放竖直墙。接触力世界转换后：

- FL轮碰撞圆柱与墙有2个接触点；
- `wheel_normal_force_n[FL] = 63.303 N`，确实不是0；
- 接触法线在世界系完全水平，`wheel_vertical_support_force_n[FL] = 0 N`；
- `wheel_support_mask = 0`，`wheel_support_contact_center_world_m`全零；
- D11 `wheel_contact_mask`仍保留FL接触bit，因为它是几何接触真值，不是地面支撑mask。

若墙面有摩擦，其切向摩擦的z分量可能使`wheel_vertical_support_force_n`为正；因此**不能只看竖直分力**：还必须结合法线方向（机器人受法线向上分量）才进入`wheel_support_mask`。墙面法线z≈0或向下都被排除，切向摩擦不能单独制造地面支撑顶点。

### P2-1：混合地面+墙面接触必须分开两套竖直量

旧逻辑用`wheel_vertical_support_force_n`（所有环境接触竖直代数和）同时做动力学总量和支撑阈值；若FL同时被地面向上+86.436N支撑、又被竖直墙面摩擦-85.489N向下作用，总和只有+0.947N<1N，会错误漏掉FL真实的大载荷地面接触。

现在明确区分：

1. `wheel_vertical_support_force_n` / `total_vertical_support_force_n`保留所有轮-环境接触的世界竖直代数和，供动力学、力平衡合成使用；
2. `wheel_ground_support_force_n` / `total_ground_support_force_n`只累计法线向上的地表接触正竖直分量，不含墙面摩擦；
3. `wheel_support_mask`与代表支撑中心只按第2项和向上法线条件生成。

`compute_wheel_support_mask()`是独立纯函数并用于观测：同一合成输入地面86.436N、总竖直0.947N、阈值1N时，地面支撑mask保留FL；若错误拿总竖直0.947N则会被排除。又构造真实MuJoCo混合接触：FL同时压地并侧碰墙，实测法向力173.317N、所有环境竖直合力32.381N、向上地表支撑力105.833N（两者差>1N），FL在`wheel_support_mask`中保留。水平墙与摩擦方向不再影响地面支撑资格。

## 3. D12.2 整机质心与投影

只统计`base_link`根节点下的机器人隶属body，排除`world`、floor、外部夹具/环境。

### 路径A：body_mass与xipos质量加权

```text
M = Σ_{b∈robot bodies} body_mass[b]
pCoM^A = Σ body_mass[b] * xipos[b] / M
```

### 路径B：MuJoCo根节点subtree_com

```text
pCoM^B = data.subtree_com[base_link body id]
```

两者均为`mj_forward()`后同一时刻的数据；路径A的`com_body_m`=四元数旋转转置×(`com_world_m`−机身位置)。`com_projection_xy_m`是世界系CoM在水平地面XY上的正交投影。

| 字段 | 形状/单位 | 定义 |
|---|---|---|
| `robot_mass_kg` | kg | 机器人所属body质量之和，当前12DOF约`18.0377 kg` |
| `com_world_m` | (3,)/m | 路径A世界系质心 |
| `com_subtree_world_m` / CSV `com_subtree_world_x_m...` | (3,)/m | 路径B `subtree_com`真值 |
| `com_body_m` | (3,)/m | 路径A CoM相对base_link的机身系坐标 |
| `com_projection_xy_m` | (2,)/m | CoM在世界水平面的XY投影 |
| `com_path_residual_m` | m | `‖路径A−路径B‖₂` |

三实验603周期路径A/B最大残差仅`2.238e-16 m`，远小于`1e-8 m`；静止单态实测约`6.23e-17 m`。质心曲线在连续控制周期之间的最大位移：静态约1.36mm、固定约0.70mm、自由约7.63mm/20ms，无NaN或跳变断点，自由重接地瞬间最大但低于10mm连续性阈值。机身原点`base_link`不是整机CoM：初始约向前0.136m、向机身下方0.054m。

## 4. D12.3 支撑多边形

### 有效支撑点选择

每轮地面代表点为D12.1的`wheel_support_contact_center_world_m` XY（仅向上法线候选按正竖直分力加权）。只有同时满足：

```text
wheel_contact_count > 0
存在世界法线在机器人上的z分量 > 1e-6 的轮-环境接触
wheel_ground_support_force_n >= 1.0 N
```

的轮才进入支撑集合；`wheel_support_mask`记录对应FL/FR/RL/RR bit，`support_mask`是用于凸包的同一值别名。阈值写入每行`support_force_threshold_n`、报告`force_threshold_n`；法线门槛写入报告`normal_min_upward_z`。选择1N是为了排除MuJoCo接触求解中接近0的数值/卸载轮；不是修改接触真值。平地上`wheel_normal_force_n == wheel_vertical_support_force_n == wheel_ground_support_force_n`，所以当前主实验四个时刻的mask与D11接触mask一致；有墙面/斜面时三者不能混用。

**适用范围**：当前支撑多边形把代表点投影到水平世界XY并求平面凸包，严格适用于近似水平、共面、以向上法线受压的轮地接触。斜面若法线仍向上可能通过筛选，但未建模接触面倾斜对应的转动/摩擦锥与三维稳定；台阶/凸块会有不同高度接触点、边角法线和局部接触，不能直接用单水平多边形判定；竖直墙/天花板接触由法线方向排除。墙/台阶等需后续三维支撑、摩擦锥与动力学分析。

输入点数组`SupportPoint2 points[count]`及mask交给`compute_support_polygon()`，返回CCW、无重复闭合点的凸包、顶点数和面积。

### 数据结构和接口

```cpp
struct SupportPolygon {
    uint32_t input_count, unique_count, vertex_count, support_mask;
    std::array<SupportPoint2, 16> vertices;
    double area_m2;
    bool valid, degenerate;
};
struct SupportState {
    double stability_margin_m;  // 无效/退化=NaN
    double support_area_m2;
    uint8_t support_mask, support_count;
    bool valid;
};
SupportPolygon compute_support_polygon(
    const SupportPoint2* points, std::size_t count,
    std::uint32_t support_mask = 0) noexcept;
SupportState compute_static_stability_margin(
    const SupportPolygon& polygon,
    const SupportPoint2& com_projection) noexcept;
```

- `compute_support_polygon()`：单调链凸包、删除重复点、方向判断、鞋带面积；不分配动态内存；
- `compute_static_stability_margin()`：对CCW凸包逐边计算CoM投影的有符号距离取最小；
- C ABI在`wheelleg_kinematics`共享库中导出`wheelleg_support_geometry_abi_version()`、`wheelleg_support_geometry_compute_polygon()`、`wheelleg_support_geometry_compute_stability()`；版本为1；
- Python `SupportGeometryAdapter`读取同一个库，返回JSON友好字典；无效裕度为`None`而不是伪0；
- C ABI错误码：0成功、1空必需指针/容量越界、2非有限坐标；退化多边形本身返回成功但`valid=0, degenerate=1`。

输入容量16是为数学/重复点测试留余量；实际主实验每帧最多4个不同轮支撑点。

### 凸包与退化规则

| 输入情况 | 顶点/面积/valid | 稳定裕度 |
|---|---|---|
| 4个非共线、互异点 | 4点凸包（排序可能重排为FL等实际极值点）、正面积、valid=true | 正常计算 |
| 3个非共线点 | 三角形、正面积、valid=true | 正常计算 |
| 2个不同点 | 2端点线段、面积0、valid=false、degenerate=true | 不计算，NaN/None |
| 1点 | 1个顶点、面积0、valid=false | 不计算，NaN/None |
| 0点 | 0顶点、面积0、valid=false | 无支撑，NaN/None |
| 3+共线 | 保留两端、面积0、valid=false | 不计算，NaN/None |
| 重复点 | 先去重；如四角+重复角仍为有效四边形 | 取决于去重后的非共线面积 |
| NaN/Inf/超过容量 | C++返回无效；C ABI返回错误2/1 | 不伪造裕度 |

`support_count`为去重后的有效代表点数（对4个不同轮即4/3/2/1/0）。`support_area_m2`在退化时为0；`compute_static_stability_margin`在无效/退化时`valid=false`且`stability_margin_m=NaN`（Python为`None`），绝不返回“看起来正常”的非负裕度。

**退化状态的报告约定（P1-1）**：`None/NaN`不能在文本格式化、乘1000或SVG坐标中当数值使用。JSON严格写`null`（`allow_nan=False`）；CSV写空字符串；Python内部`None`；SVG在所有无效采样处拆成多个`<polyline>`，曲线在无效区间断开，不用0代替（0有明确边界物理意义）。图3退化凸包按实际顶点数绘制：两点为不填充的虚线线段，一点为空心圆，空集没有多边形；标注`DEGENERATE`、`S=invalid`，面积0但裕度仍null/空/None。`_build_support_analysis`也允许无效/退化裕度，不执行`None*1000`或以其他数值代替。

回归将1.04s行分别改成：

- 仅2个有效支撑点（FL+FR）：线段、area0、S=null、support_count2；
- 仅1个支撑点（FL）：点退化、area0、S=null、support_count1；
- 腾空：mask0、无点/无面积/无S、support_count0；
- 3点共线：保留两端线段、vertex_count2、area0、S=null、support_count3；

四种情况都完整生成D12 JSON、CSV空裕度与SVG，XML可解析且无`nan`；图4三项实验仍可绘制，自由实验在无效采样处断开。

## 5. D12.4 有符号静态稳定裕度

对CCW凸包每条有向边`a→b`：

```text
dx = b.x-a.x; dy = b.y-a.y; length = hypot(dx,dy)
d_i = (dx*(p.y-a.y) - dy*(p.x-a.x)) / length
S = min_i d_i
```

内部在每条CCW边左侧，因此内正外负：

- `S>0`：CoM投影严格位于支撑凸包内部；
- `S=0`：在边界直线/边上；
- `S<0`：在支撑区域外（但当凸包几何有效时`SupportState.valid`仍为true，表示裕度有定义，不等于稳定）。
- 退化/无效输入：`valid=false`、`S=NaN/None`。

方框`[-1,1]²`人工测试：中心`S=+1m`，边中点`(1,0)`为`0m`，外部`(2,0)`为`-1m`；三角形三支撑也通过。四点、三点、线段、点、空集、共线、重复点由C++原生测试与Python ABI测试共同覆盖。

**限制**：该量只描述准静态几何稳定性。存在明显加速度、惯性、轮地滚动和摩擦时，必须结合接触力、动量等，不能单独据此判断机器人一定会倾倒/不会倾倒。

## 6. D12.5 三项动力学实验重放

保持D7原参数：Kp=50、Kd=1.5、最大腿力矩17N·m、50Hz控制、500Hz物理、FL目标抬升100mm；静态5s、抬/放轨迹各3.5s，仍然三实验603周期（251/176/176），逐周期全部有控制输出。未修改轨迹、控制律、增益、质量、摩擦或力矩限制。

固定机身实验使用临时world→base weld/夹具约束，它提供额外载荷路径，因此**不要求四轮法向力/竖直支撑分力之和等于整机重力**，也不能把其支撑裕度当成自由机身抗倾倒预测。固定实验平均总法向力约108.41N，且几何S最小值约−5.86mm（几何有定义、值为外负），报告如实保留并不强求非负。

### 静态自由站立向上地表支撑力平衡

自由静态站立稳态最后1s（51帧）平均总向上地表支撑力（平地等于总竖直/总法向力；报告同时保留三个均值，Mg平衡门限用向上地表支撑）：

```text
实测 mean = 176.9498089205 N
Mg = 18.0377 kg * 9.81 m/s² = 176.949837 N
相对误差 = |mean-Mg|/Mg = 1.58686e-7   (0.0000159% << 1%)
```

### 自由抬轮五时刻

| 时间 | 阶段 | FL/FR/RL/RR法向力(平地=竖直支撑) N | wheel_support_mask/count | 面积 m² | S mm | CoM投影XY m |
|---:|---|---:|---:|---:|---:|---:|
| 0.50s | 初始站立 | 42.85/38.29/47.22/49.07 | 15 / 4 | 0.188711 | +193.16 | (0.11095, -0.00101) |
| 1.04s | RR首次离地 | 8.27/85.84/88.54/0.00 | 7 / 3 | 0.094568 | +15.00 | (0.12744, 0.02087) |
| 1.70s | 最大机身倾角 | 84.73/42.96/50.16/0.00 | 7 / 3 | 0.101738 | +112.46 | (0.22130, 0.10578) |
| 2.00s | 抬轮保持结束 | 80.99/51.85/45.06/0.00 | 7 / 3 | 0.103968 | +118.53 | (0.24916, 0.09982) |
| 2.70s | RR重新接地 | 14.14/81.53/53.62/55.99 | 15 / 4 | 0.195989 | +199.16 | (0.16932, 0.01445) |

- 自由抬轮支持mask：四轮`15`共93帧；RR离地的FL/FR/RL三角`7`共83帧；
- 固定抬轮：四轮`15`共75帧；FL离地后的FR/RL/RR三角`14`共101帧；
- 三实验603帧支撑凸包均`valid=true, degenerate=false`；固定实验负S是有效几何输出，不是退化；
- CSV逐行保留`wheel_normal_force_n_i/wheel_vertical_support_force_n_i/total_vertical_support_force_n/wheel_ground_support_force_n_i/total_ground_support_force_n/wheel_support_mask/wheel_support_contact_center_world_*`及`support_mask(别名)/support_count/support_area_m2/support_valid/support_degenerate/support_polygon_vertex_count/stability_margin_m(可空)/support_force_threshold_n`。

### 五组SVG

`results/`为生成目录不提交；均由[tracking_experiments.py](../../hal/sim/wheelleg/tracking_experiments.py)写入：

| 图 | 文件 | 内容 |
|---:|---|---|
| 图1 | `results/wheelleg_support_normal_forces.svg` | 三项实验四轮法向力随时间（3面板，12条曲线） |
| 图2 | `results/wheelleg_support_com.svg` | 三项实验整机CoM XYZ随时间（3面板×3轴，mm） |
| 图3 | `results/wheelleg_support_polygons.svg` | 自由抬轮0.50/1.04/1.70/2.00/2.70s五快照，世界XY俯视：有效支撑凸包、四轮支撑点、CoM投影、mask/面积/S |
| 图4 | `results/wheelleg_support_margin.svg` | 三项实验有符号稳定裕度随时间（S mm，0边界线） |
| 图5 | `results/wheelleg_support_sync.svg` | 自由抬轮机身roll/pitch/tilt、四轮法向力、接触flags、S及五阶段/四事件同步对照 |

同时输出：`results/wheelleg_tracking.csv`（603行，D12新增字段）、`results/wheelleg_tracking_report.json`（含`support_analysis`）、`results/wheelleg_support_report.json`（独立D12报告、快照与证据/假设）。

## 7. 核心科学结论与证据边界

以下数值是当前仓库固定模型/固定参数下，从实际逐周期数据计算得到的本轮测量结论，不是代码内常量。报告生成器按数据条件决定肯定、否定或“假设不被支持”；换成不同摩擦、增益、质量或轨迹后，文字、事件和`verified_conclusions`会随测量值改变，允许得出相反结论。

### 7.1 为什么左前腿收缩，左前轮最终承担的载荷反而增加？

**已由观测支持的结论**：在0.20–0.50s初始站立，FL平均法向力`44.7027N`；在`phase=="hold_lifted"`的25帧，FL平均`83.2607N`，增加到约`1.8625倍`（+86.25%）。与此同时，自由机身整机CoM投影从初始约(x,y)=(0.11095,−0.00101)m移动到最大倾角1.70s的(0.22130,0.10578)m，即向FL所在的前左方向显著移动；支撑三角面积从初始占地的0.0946–0.1017m²维持，CoM在主动FL/FR/RL三角内的S从1.04s的15.00mm扩大到1.70s的112.46mm。FL最终接触力约84.73N、高于初始，说明腿收缩的早期卸载并未持续成成功抬轮，反而随姿态/载荷重分配又由FL承担更多准静态重量。

**证据等级**：接触力、CoM移动和支撑几何的同步关系已经由独立数据验证；但“哪一条关节力矩/腿长变化通过何种动力学路径造成此CoM移动”尚需受控扰动/力矩归因或central centroidal momentum分析，本日不把相关性冒充完整动力学因果证明。

### 7.2 为什么最先离地的是右后轮？

**直接观测**：1.04s RR法向力先降到0且RR接触flags=0，而此时FL仍有8.27N、FR85.84N、RL88.54N。去掉RR后FL/FR/RL三角面积约0.09457m²、CoM投影仍在内部且S=+15.00mm；FL在整个自由抬轮176周期从未离地（airborne=0），RR离地83周期。固定机身重放也显示指令抬FL时真正离地的是FL（固定支架下101周期），但自由机身则RR先卸载，说明并非“指令目标=接触卸载”的简单一一对应。

**结论等级**：RR最先卸载/离地、FL仍接地是接触力与接触状态的直接实测序列；由FL收腿到机身姿态耦合、CoM向左前移动再使对角RR支撑减载的机制与数据一致，但仍属于需要更细力矩/载荷转移实验验证的动力学解释。

### 7.3 如果希望FL真正离地，CoM应如何调整？

把FL排除，仅保留FR/RL/RR三支撑，在初始站姿接触点构成三角形（mask14），面积`0.0919899m²`。初始CoM投影对该三支撑有符号裕度为：

```text
S_without_FL = -0.000141700240 m = -0.14170 mm
```

即初始CoM投影在该三支撑三角形外约0.1417mm，准静态地无法把FL法向力可靠降为0。两条边中限值最近的是FR→RL斜边；CCW内侧法向单位向量约：

```text
n_inward = (-0.63521496, -0.77233539)   (世界x为前、y为左)
```

所以应向**后、右**（负x、负y，朝FR/RL/RR三角内部）移动CoM，把投影从“朝FL的前左方向”改为“远离FL的后右方向”。若仅要求进入三角形，最少沿内向移动`0.1417mm`；若希望先有5mm正裕度，建议移动`0.0051417m ≈5.14mm`，对应投影约：

```text
(0.10767955, -0.00497795) m  （相对初始几何；这是准静态几何示例，不是控制指令）
```

实际自由抬轮CoM却从初始(0.11095,−0.00101)m移动到1.70s(0.22130,0.10578)m，方向与“远离FL进入三支撑”相反，反而更深地进入包含FL的FL/FR/RL三角，因此FL载荷增加而不是离地。

### P2-2：稳态CoM敏感性（排除FL的FR/RL/RR假想支撑）

单一0.50s快照的负裕度仅−0.142mm、+5mm目标需移动5.142mm，但这是接近边界的敏感瞬时值。报告新增`steady_state_com_sensitivity`，比较4种初始条件/统计方式；每个样本先验证`wheel_support_mask`确实包含FR/RL/RR三bit、实际支撑有效、三个地表支撑中心有限，再对所选窗口的支撑中心与CoM投影取均值，构造排除FL的假想FR/RL/RR三角形（mask14）并用同一C++算法求S。任何所需轮缺支撑时该状态明确`valid=false`，不构建假想三角形、不发明移量。

| 初始状态选取 | 样本数 | 确认FR/RL/RR有效 | 排除FL的S | 到+5mm所需内向移动 |
|---|---:|---|---:|---:|
| free_lift 0.20s瞬时 | 1 | 是 | `-7.3255 mm` | `12.3255 mm` |
| free_lift 0.50s瞬时（原基线） | 1 | 是 | `-0.1417 mm` | `5.1417 mm` |
| free_lift 0.20–0.50s均值 | 16 | 全部样本是 | `-3.0277 mm` | `8.0277 mm` |
| static stance 4–5s充分稳定均值 | 51 | 全部样本是 | `-3.8672 mm` | `8.8672 mm` |

因此充分稳定站姿的5mm目标CoM移动约 `8.867mm`，明显大于仅取0.50s快照的5.142mm；只依赖单一瞬时快照会低估所需重心转移。报告同时记录每个状态的均值CoM投影、三个均值支撑点、三角形顶点/面积、临界边内法向、到边界最小移动、目标移量及目标投影。它们都只是**准静态平均几何的规划依据**，不是控制器指令；动态摩擦/惯量/可执行性仍需后续重心转移控制验证。当前报告值在真实数据中全部状态有效，但生成逻辑也覆盖支撑缺失导致无法构造假想区域的情况。

回归还把初始0.20s的RR从有效支撑mask移除：该状态`sensitivity.valid=false`、三角形顶点/面积/S/所需移量全部`null`，原因明确为“not every selected sample confirms ...”，`verified_conclusions`声明没有伪造三角形；同一窗口均值状态也因包含缺失支撑样本而无效。只有所有选中样本均有FR/RL/RR三bit与有效实际支撑时才会进入均值假想几何计算。

**P2遗留修复**：原`fl_lift_com_geometry`已取消独立构造，直接取`steady_state_com_sensitivity`的`free_lift_0.50s`状态作为唯一有效性来源。0.50s若FR/RL/RR任一轮缺有效地表支撑（例如RR注入缺支撑后mask=7），则`fl_lift_com_geometry.remaining_triangle_valid=false`，三角形顶点/面积、初始S、内向法向、所需移动与建议投影全部`null/None`；答案状态为`undefined_degenerate_remaining_support_geometry`，不会再返回`5.142mm`或利用缺失轮的零坐标给出有效三角形。敏感性与原几何建议现在不可能再互相矛盾。

**证据等级**：上述是刚体、准静态、接触几何的必要条件推导，并由C++通用算法在初始几何上算出，不依赖MuJoCo内部状态；它**不保证**动态过程中一定能抬轮。加速度/惯性、滚动/摩擦、执行器动力学、现有12DOF是否能把CoM实际移动到目标位置，都仍需后续主动试验/控制器验证。本日不设计新控制器、不改PD或轨迹，只提供可复用的整机分析模块与可证伪的下一步预测。

### 7.5 报告数据驱动、事件检测与P1-2修复

- 生产代码不保留任务给定的固定参考力/期望值，不做“参考值匹配”验收，也不生成`force_reference_checks`；给定0.50/1.04/1.70/2.70s的参考数值只存在于`tests/wheelleg_support_test.py`，用于当前冻结数据的回归比对；
- `_detect_free_body_events(rows)`扫描实际`wheel_contact_i`的1→0跳变找首次离地（记录真实轮名/时刻/样本/力），随后扫描该轮0→1跳变找首次重接，取实际`base_tilt_rad`最大行找最大倾角，取目标高度首次升高帧找收腿开始，并统计每轮实际离地帧数；
- 图3的五个时刻、颜色标签、事件注释都由检测结果产生；例如数据把FL在0.60s短暂离地时，报告写“First liftoff is FL at ...”，不会再写固定RR叙事；
- `answers`由实际数值和条件布尔值组装：`load_increased`仅当hold_lifted均值相对初始>1.01才为真，`com_moved_toward_FL`按初始/最大倾角CoM到FL支撑点距离判断，`observed_fl_hypothesis_supported=load_increased and com_moved_toward_fl`；否则观测文字说“falls/approximately unchanged”，`verified_conclusions`明确写假设未被支持；
- 若首次离地轮不是RR，结论追加“name, not RR, is detected first-liftoff wheel; the claim ... is refuted”；若没有1→0事件，报告明确写未检测到离地而不崩溃；最大倾角仅由实际数据argmax得到；
- `verified_conclusions`全部由真实测量/阈值条件生成；`still_hypotheses_or_limits`明确区分力矩级因果、动态倾倒、CoM调节可行性、夹具约束和斜面/台阶适用范围；
- D12报告不再复制D11硬编码RR事件作为自身事件，JSON写入用`allow_nan=False`保证无效裕度只能是`null`。

**P1统一事件修复（D11与D12）**：`_build_contact_analysis()`不再强制要求RR离地或重接，也不再自行写一套RR专用扫描，而是调用同一个`_detect_free_body_events()`；D12主报告与D11`event_detection`使用同一结果。D11 `events`保留通用`first_liftoff/first_recontact`，同时保留兼容键`rr_first_liftoff/rr_recontact`——只有首个离地轮确实是RR时才指向事件，否则为`None`。`fl_retraction_start`、两个通用离地/重接、两个RR兼容键都存在，缺失事件值为`None`；最大倾角由实际数据argmax。D11叙述按实际首轮和四轮离地计数生成：始终接地时写“未检测到任何轮离地”，FL先离地并重接时明确写“实际首个离地是FL而不是RR”，RR离地不重接时写重接`None`，不再抛`RuntimeError`。D11/D12 SVG副标题只标实际发生事件，缺失时写`no wheel liftoff detected`或`no RR recontact detected`，不再画/写不存在的RR注释。当前RR先离地83周期的固定期望继续只放在基线回归断言中。

回归逐项验证：

1. 将1.04s FL法向/竖直支撑力从8.27N改为12.27N并把FR减4N保持总力：JSON快照、JSON数值字段、生成的首次离地证据/正文必须写12.270N，旧8.270N不得出现在报告答案；
2. 将hold_lifted 25帧FL改为20N（低于初始均值）：`load_increased=false`、文字“falls”、`hypothesis_not_supported_by_observed_force_and_com_direction`，已验证列表不得保留“增加/支持”原结论；
3. 在0.60s让FL短暂接触0、下一帧恢复，并把1.60s行倾角改为新的最大：动态检测首次离地=FL、重接≈0.62s、最大倾角时刻移到≈1.60s，文字/列表明确推翻“RR first”；
4. 墙接触、四种退化支撑也分别生成可解析JSON/CSV/SVG，不用0或NaN补缺。
5. **完整实验报告入口反事实测试**：不直接调用D11局部函数，而是调用完整`run_tracking_experiments(output_dir=临时目录)`；仅把隔离子进程的worker输出替换为反事实逐周期行，包括静态/固定/保护基线数据，让汇总、D11/D12 JSON、全部SVG、验收走完整生产路径。分别注入（a）四轮始终接地→first_liftoff/first_recontact/rr键全None、SVG无RR注释；（b）FL在1.04s离地2.70s重接、RR始终接地→首轮FL且D11/D12/SVG一致否定RR first；（c）RR离地后从不重接→first_recontact/rr_recontact为None、SVG写no RR recontact detected。三个反事实完整报告均正常生成并passed，证明未来真的抬FL或短暂腾空时不会再被旧D11“必须RR离地/重接”卡死。

### 7.4 哪些已证实，哪些仍是假设？

已证实（数据/数学直接）：

- 四轮独立法向力、双接触点累计、世界力转换/向上法线筛选、非轮接触排除、无接触归零、观察不推进时间；
- 静态自由站立稳态平均总竖直支撑力与Mg相对误差约1.59e-7<1%；平地场合法向力等于竖直支撑；
- 双路径CoM在三实验一致到2.24e-16m<1e-8m，腿运动曲线连续；
- FL均值44.70N→83.26N、CoM向前左移动、RR先卸载而FL接地，以及四/三支撑mask与面积/S；
- 退化和人工内部/边界/外部稳定裕度数学测试通过；
- 原D11事件、603周期、控制参数、原回归不意外变化。

仍待验证/不能声称：

- 具体哪条执行器力矩、腿部运动学/惯性项对CoM移动和RR卸载的定量因果贡献；
- 动态稳定/必不会倾倒，或CoM移动后FL必能持续离地100mm；
- 现有12DOF结构/当前控制器能实现所需CoM后右移动的可行范围与时序；
- 固定机身夹具下轮地力不满足Mg是物理正确现象，不可拿它指责力观测漏计，也不可用固定夹具S直接推断自由机身倾倒。

## 8. 测试、产物与复现

- `tests/wheelleg_support_geometry_test.cpp`：纯C++数学+C ABI，四点/三点/共线/重复/退化、内/边/外S符号、错误码、NaN；
- `tests/wheelleg_support_test.py`：Python ABI数学交叉验证；真实MuJoCo法向力/竖直支撑力（双接触累计、非轮负载排除、无接触零、重复读取不推进、墙面水平法线排除）和双路径CoM；603行产物、仅测试端的审计参考力、五图SVG/JSON/连续性/验收；两轮/单轮/腾空/共线退化报告JSON null/CSV空/SVG断线；改力/改接触/改倾角的报告一致性及相反结论测试；
- 原生测试链接只含`support_geometry.cpp`+C ABI，不链接MuJoCo；Python/MuJoCo交叉验证才加载模型；
- Windows `build_wheelleg_kinematics.ps1`已加入两个支撑源文件和新头文件；`run_wheelleg_simulation_tests.ps1`已追加D12测试；
- `controllers/wheelleg/kinematics.mk`已加入新对象、原生测试目标和`tests/wheelleg_support_test.py`；
- 生成产物：主CSV603行（含D12全部旧列与`wheel_vertical_support_force_n_i/total_vertical_support_force_n/wheel_support_mask/wheel_support_contact_center_world_*`）、主报告JSON、D12独立JSON、五组D12 SVG；重复运行逐字节SHA-256一致由Day7回归覆盖。

一键验证：

```powershell
powershell -ExecutionPolicy Bypass -File .\build_wheelleg_kinematics.ps1 -Force
.\.venv\Scripts\python.exe tests\wheelleg_support_test.py
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

Linux：

```bash
make wheelleg-kinematics-test
```

D12只新增分析/观测/测试/文档，不修改控制参数和轨迹。
