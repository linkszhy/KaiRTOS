# 12-DOF 轮腿微分运动学与几何雅可比

[架构入口](README.md) · [正运动学与坐标系规范](wheelleg_kinematics.md) · [统一控制接口](wheelleg_control_interface.md) · [C++ 运动学实现](../../controllers/wheelleg/kinematics.cpp)

Day 3 建立了位置映射 `p = f(q)`；Day 4 建立同一套三维机械链上的微分映射 `ṗ = J(q) q̇`。今天的输入是每条腿的髋/膝角与角速度，输出是该腿轮心**相对机身**的线速度；不包含机身自身运动，也不包含驱动轮绕自身轴的自转。逆运动学、雅可比转置力矩映射、动力学和姿态控制仍留给后续阶段。

## 1. 输入输出、坐标系与单位

每条腿 `i ∈ {FL, FR, RL, RR}`：

```text
q_i = [θ_hip_i, θ_knee_i]^T             单位 rad
p_i = [x_i, y_i, z_i]^T                 轮碰撞圆柱几何中心相对 base_link 的位置，单位 m
q̇_i = [θ̇_hip_i, θ̇_knee_i]^T             单位 rad/s
J_i = [∂p_i/∂θ_hip_i, ∂p_i/∂θ_knee_i]   3×2 矩阵，单位 m/rad
v_i = J_i q̇_i                             轮心相对 base_link 的机体系线速度，单位 m/s
```

坐标仍为 `base_link` 系：**X 机器人前方，Y 机器人左方，Z 机器人上方**。`J_i` 的行顺序是 `x/y/z`，列顺序是 `[髋俯仰, 膝俯仰]`。真实模型中前腿有安装偏角，后腿固定旋转为单位四元数；因为使用三维旋转矩阵，雅可比的 **y 行也必须保留**，不能假设为零。

关键语义：

- 这是**轮心相对于机身**的速度，不是世界系绝对速度；机器人以 `0.4 m/s` 行驶但腿部关节角不变时，本计算给出零。
- 驱动轮绕轮轴自转不改变轮轴上的轮心位置，因此轮关节角速度不进入 `q̇_i`，也不会产生轮心相对平移速度。
- 本阶段只完成运动学映射；`τ = J^T F` 的力映射矩阵属于后续阶段，今天没有实现。

## 2. 理想二连杆解析参考

对无安装偏置、无外展偏置的平面二连杆 `L1=0.25 m, L2=0.20 m`：

```text
x = -L1 sin θ1 - L2 sin(θ1+θ2)
z = -L1 cos θ1 - L2 cos(θ1+θ2)
y = 0
```

分别求偏导：

```text
∂x/∂θ1 = -L1 cos θ1 - L2 cos(θ1+θ2)      ∂x/∂θ2 = -L2 cos(θ1+θ2)
∂y/∂θ1 = 0                                ∂y/∂θ2 = 0
∂z/∂θ1 =  L1 sin θ1 + L2 sin(θ1+θ2)      ∂z/∂θ2 =  L2 sin(θ1+θ2)
```

原生测试对 `θ1=0.3, θ2=-0.4 rad` 与上述解析矩阵逐元素比较；这是一份独立于三维几何实现的解析 sanity check。

## 3. 真实三维几何雅可比推导

旋转关节的几何雅可比（相对 base_link）：

```text
J_j = a_j × (p_c - p_j)
```

其中 `a_j` 是该关节旋转轴在机身坐标系中的方向，`p_j` 是关节原点在机身系的位置，`p_c` 是轮心在机身系的位置。单腿组合为：

```text
J_i = [ a_h × (p_c - p_h)    a_k × (p_c - p_k) ]    (3×2)
```

实现没有直接对数值正运动学求差，而是把 Day 3 的位姿链拆成共享的内部 `LegKinematicChain`：

```text
hip_origin, knee_origin, wheel_center, hip_axis, knee_axis
```

- 先施加 `base→abduction`、`abduction→hip` 的固定平移与 `hip_rotation`；髋原点与髋轴由该位姿给出。
- 施加主动 `Ry(θ1)`、`hip→knee` 平移与 `knee_rotation`；膝原点与膝轴由该位姿给出。
- 再施加 `Ry(θ2)`、膝轴到轮轴偏移、轮轴到轮碰撞圆柱中心偏移；最终平移就是 `wheel_center`。
- 轴取对应姿态旋转矩阵的 `+Y` 列，`a` 会因前腿固定安装小角度旋转而在机身系里带有 x/z 分量；因此 `J` 的 y 行由叉乘自然得到，不会丢掉安装偏角影响。

正运动学 `forward_leg_kinematics()` 和雅可比 `compute_leg_jacobian()` 复用同一个 `build_leg_kinematic_chain()`，避免两套公式随几何修改而漂移。`a_h/a_k` 是单位向量，`J` 元素单位 `m/rad`。

轮心相对速度：

```text
v_x = J[0][0] θ̇1 + J[0][1] θ̇2
v_y = J[1][0] θ̇1 + J[1][1] θ̇2
v_z = J[2][0] θ̇1 + J[2][1] θ̇2
```

奇异或接近奇异姿态（例如理想腿完全伸直）仍返回有限雅可比和有限速度，可能矩阵降秩；本阶段不要求做伪逆、阻尼或奇异检测，只需要不产生 NaN/Inf。

## 4. C++ 接口

[kinematics.hpp](../../controllers/wheelleg/kinematics.hpp) 新增：

```cpp
struct LegJacobian { double data[3][2]{}; };
struct WheelVelocity { double x = 0.0, y = 0.0, z = 0.0; };
struct DifferentialKinematicsResult {
    std::array<LegJacobian, kLegCount> jacobians{};
    std::array<WheelVelocity, kLegCount> wheel_velocities{};
};

bool compute_leg_jacobian(
    const LegGeometry& geometry, double hip_angle_rad,
    double knee_angle_rad, LegJacobian& jacobian) noexcept;
bool compute_wheel_velocity(
    const LegJacobian& jacobian, double hip_velocity_rad_s,
    double knee_velocity_rad_s, WheelVelocity& velocity) noexcept;
bool differential_kinematics(
    const RobotState& state, const RobotConfig& config,
    DifferentialKinematicsResult& result) noexcept;
```

约束：

- C++17，固定容量栈上数组，实时路径零动态分配。
- 复用 `RobotConfig` 的逐腿真实几何与 `RobotState` 的关节位置/速度。
- 复用 `valid_robot_topology()` 与 `valid_kinematics_state()`，只有 12-DOF、状态有效、年龄未超时、全部关节量与结果有限才成功。
- 任何失败（非法几何、NaN/Inf 角度或角速度、过期状态、16-DOF、输出不合法）都不修改输出。
- `compute_leg_jacobian()` 与 `compute_wheel_velocity()` 是离线纯数学函数，不接收 `RobotState`，可脱离状态年龄单独使用。

## 5. C ABI v2 向后兼容扩展

[wheelleg_kinematics.h](../../include/kairtos/wheelleg_kinematics.h) 保留既有 v2 结构体布局、既有 `forward`/`forward_leg`/`default_config` 接口和 `abi_version()==2` 不变，新增：

- `WheelLegKinematicsLegJacobian`、`WheelLegKinematicsWheelVelocity`
- `WheelLegKinematicsDifferentialState`（含 `age_s`、位置与速度，不修改旧 `WheelLegKinematicsState`）
- `WheelLegKinematicsDifferentialResult`
- `wheelleg_kinematics_leg_jacobian()`
- `wheelleg_kinematics_wheel_velocity()`
- `wheelleg_kinematics_differential()`

Python [kinematics.py](../../hal/sim/wheelleg/kinematics.py) 保留原 `forward/forward_leg`，新增 `leg_jacobian()`、`wheel_velocity_from_jacobian()`、`differential_kinematics()`。

旧版 v2 动态库与新库版本号同为 2，但缺少新增的三个符号；适配器构造时会显式检查全部所需符号，发现旧库时抛出 `KinematicsLibraryError` 并列出缺失符号、提示重新构建，而不是把 ctypes 的裸 `AttributeError` 泄漏给调用方。

## 6. 原生验证结果

扩展 [wheelleg_kinematics_test.cpp](../../tests/wheelleg_kinematics_test.cpp)：

| 项目 | 实际结果 |
|---|---:|
| 理想二连杆解析解 | 逐元素一致 |
| 默认站姿四腿输出 | 全部有限，静止关节速度为零 |
| 随机四腿关节角 | 1000 组 × 4 腿 |
| 中心差分 `ε=1e-6 rad` 最大元素误差 | `1.731e-10 m/rad`（目标 `<1e-7`） |
| 关节静止 | 轮心相对速度为零 |
| 仅驱动轮自转 | 轮心相对速度为零 |
| 逐个隔离 8 个髋/膝关节 | 每个关节的结果等于对应 J 列乘其角速度，其余三腿速度为零 |
| 奇异姿态（理想腿完全伸直） | 有限、可降秩，无 NaN/Inf |
| 非法角速度 / 过期状态 / 16-DOF | 拒绝且输出不变 |
| 连续 10000 次微分运动学 | 零堆分配 |
| 既有速度实验 | 10/10 |

## 7. MuJoCo 独立交叉验证与报告

[wheelleg_kinematics_test.py](../../tests/wheelleg_kinematics_test.py) 在每组随机配置中：

1. 随机浮动基位置/四元数、8 个腿角及角速度、4 个轮自转角速度；
2. 调 `mj_forward()` 得到轮碰撞圆柱中心坐标；
3. 调 **`mj_jacGeom()`** 获取该 geom 的世界系位置雅可比，按每条腿的 `hip_pitch_joint`/`knee_joint` 的 `jnt_dofadr` 取两列，再左乘 `R_base^T` 转到机体系；
4. C++ 输出 `differential_kinematics()` 的 `J` 与其比较；
5. 调用 **`mj_objectVelocity()`** 取轮心世界线速度，乘 `R_base^T` 并与 C++ `J·q̇` 比较；底座 `qvel=0`，所以该速度就是相对 base_link 的速度；
6. 保持轮自转随机，验证自转不进入轮心相对平移速度。

本次结果来自 `results/wheelleg_jacobian_report.json`（seed `20261223`）：

| 指标 | 实测值 | 目标 |
|---|---:|---:|
| 随机配置 | 1000 | 1000 |
| 验证雅可比矩阵 | 4000 | 4000 |
| 验证矩阵元素 | 24000 | 24000 |
| 最大雅可比元素绝对误差 | `7.216e-16 m/rad` | `< 1e-8 m/rad` |
| 轮心相对速度最大误差 | `1.998e-15 m/s` | `< 1e-7 m/s` |
| 原有 FK 最大位置误差 | `7.581e-13 mm` | `< 0.1 mm` |
| 非有限结果守卫 | 对坐标、雅可比、速度注入 NaN/Inf 均失败 | 必须失败 |
| 原有速度实验 | 10/10 | 10/10 |

所有误差只是软件几何与 MuJoCo 的数学一致性，不代表实物标定或加工精度。

## 8. 复现

```bash
make wheelleg-kinematics-lib
make wheelleg-kinematics-test
```

Windows 使用 [build_wheelleg_kinematics.ps1](../../build_wheelleg_kinematics.ps1) 与 [run_wheelleg_simulation_tests.ps1](../../run_wheelleg_simulation_tests.ps1)。测试同时生成 `results/wheelleg_kinematics_report.json` 与 `results/wheelleg_jacobian_report.json`，并已纳入 `make check`、`make wheelleg-check` 与 GitHub Actions。
