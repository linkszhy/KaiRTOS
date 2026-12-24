# 12-DOF 轮腿正运动学与坐标系规范

[架构入口](README.md) · [统一控制接口](wheelleg_control_interface.md) · [微分运动学与几何雅可比](wheelleg_jacobian.md) · [C++ 几何描述](../../controllers/wheelleg/leg_geometry.hpp)

今天建立的第一条运动学映射是：给定每条腿的髋俯仰角 `θ1`、膝角 `θ2` 共 8 个关节角 `q ∈ R^8`，用自己编写的 C++17 算法计算四个轮心相对 `base_link` 的三维坐标 `P ∈ R^(4×3)`。这是后续逆运动学、雅可比、腿部轨迹、姿态控制和主动越障的共同底座；今天没有进入动力学或 LQR。

## 1. 坐标系统一

| 坐标系 | 符号 | 原点 | 正方向/单位 |
|---|---|---|---|
| 世界系 | `W` | MuJoCo 世界原点 | 仿真的世界坐标，位置 m、角度 rad |
| 机身系 | `B` | `base_link` body 原点 | **X：机器人前方；Y：机器人左方；Z：机器人上方**，m |
| 髋俯仰关节系 | `H_i` | 第 i 条腿的 `hip_pitch_joint` 原点 | 与机身同轴语义，绕 +Y 右手旋转；m |
| 轮心系 | `C_i` | 第 i 个轮碰撞圆柱的**几何中心** | 输出为相对 B 的三维位置；轮自转不改变轮心 |

`i ∈ {FL, FR, RL, RR}`。`base_link` 原点、机器人几何中心和整机质心**并不重合**；本运动学输出全部以 `B` 为参考，不把质心当轮心参考点，也没有把轮轴 body 原点误当轮心。轮心取 MJCF 中 `wheel_Link` 的碰撞圆柱几何中心：本模型的 `wheel_to_center` 是轮轴原点再沿 ±Y 偏移约 40.7 mm，并非零。

## 2. 从真实 12-DOF MJCF 提取的几何

几何逐项来自 [wheelleg_12dof.xml](../../hal/sim/wheelleg/mjcf_12dof/wheelleg_12dof.xml)，由 [leg_geometry.hpp](../../controllers/wheelleg/leg_geometry.hpp) 的 `kRobotLegGeometry` 持有，并由 [robot_config.hpp](../../controllers/wheelleg/robot_config.hpp) 的 `RobotConfig::leg_geometry[4]` 引用。它不是四份完全镜像的常数：四条腿的 x/y/z 偏移、前腿两处小角度固定旋转都不一样。以下平移单位均为 m。

| 腿 | base→abduction | abduction→hip | hip→knee | knee→wheel | wheel→center |
|---|---|---|---|---|---|
| FL | `(0.32826, 0.066172, 0.053981)` | `(0.06389, -0.027344, 0.00010727)` | `(0, 0.1035, -0.25)` | `(0, 0.014699, -0.20011)` | `(0, 0.04074, 0)` |
| FR | `(0.32826, -0.065853, 0.054034)` | `(0.06389, 0.027311, -0.00036027)` | `(-0.00075079, -0.1035, -0.25)` | `(0, -0.018447, -0.1998)` | `(0, -0.040735, 0)` |
| RL | `(-0.024743, 0.066141, 0.054034)` | `(-0.06389, -0.027309, 0.00045509)` | `(0, 0.099459, -0.25163)` | `(0, 0.012475, -0.20027)` | `(0, 0.040737, 0)` |
| RR | `(-0.024743, -0.065884, 0.053981)` | `(-0.06389, 0.027341, 0.00041625)` | `(-0.00075079, -0.099408, -0.25165)` | `(0, -0.012435, -0.20027)` | `(0, -0.040737, 0)` |

固定旋转四元数（wxyz）：

| 腿 | `hip_rotation` | `knee_rotation` |
|---|---|---|
| FL | `(0.999997, -0.0025023, 0, 0)` | `(0.999997, 0.0025023, 0, 0)` |
| FR | `(0.999976, -0.00686995, 0, 0)` | `(0.999976, 0.00686995, 0, 0)` |
| RL | `(1, 0, 0, 0)`（MJCF 缺省单位四元数） | `(1, 0, 0, 0)` |
| RR | `(1, 0, 0, 0)` | `(1, 0, 0, 0)` |

`0.25 m / 0.20 m` 只是名义竖直腿长；精确三维计算必须使用上表逐腿真实偏移与安装旋转，不能在代码里直接假设完全镜像对称。

## 3. 单腿理想公式与三维变换链

先把一条腿视为无安装偏置的平面二连杆：大腿 `L1=0.25 m`，小腿 `L2=0.20 m`，两关节正方向与当前模型一致（右手绕 +Y）：

```text
x = -L1 * sin(θ1) - L2 * sin(θ1 + θ2)
z = -L1 * cos(θ1) - L2 * cos(θ1 + θ2)
y = 0
```

从模型提取的精确三维链为：

```text
T_B_Ci(θ) =
  T(base_to_abduction_i)
  · T(abduction_to_hip_i) · R(hip_rotation_i) · Ry(θ1_i)
  · T(hip_to_knee_i)      · R(knee_rotation_i) · Ry(θ2_i)
  · T(knee_to_wheel_i)    · T(wheel_to_center_i)
```

`T(p)` 是平移，`R(q)` 是把 wxyz 四元数归一化后得到的旋转矩阵，`Ry(θ)` 是按当前 MuJoCo 关节轴 `0 1 0` 的 +Y 右手旋转。`T_B_Ci` 的平移列就是 `C_i` 相对 `base_link` 原点的坐标；轮子绕自身轴的转角不进入轮心位置（轮心偏移沿旋转轴，绕 +Y 自转不改变它）。实现位于 [kinematics.cpp](../../controllers/wheelleg/kinematics.cpp)，只用栈上 3×3/位姿结构。

输入顺序固定：`[FL_hip, FL_knee, FR_hip, FR_knee, RL_hip, RL_knee, RR_hip, RR_knee]`；输出固定：`[FL, FR, RL, RR]`。本阶段只接受 12-DOF 主动拓扑，16-DOF 参考配置、主动髋外展或任何非有限/无效状态一律拒绝，失败时不写半更新结果。

拓扑合法性不再只检查角色：共享的 [robot_topology.hpp](../../controllers/wheelleg/robot_topology.hpp) `valid_robot_topology()` 对每个逻辑槽位同时核对 `joint.id`、`joint.leg`、`joint.role`、`joint.name` 与数组顺序。速度控制器和正运动学都调用同一个函数，因此交换 FL/FR 整组配置（即使角色仍为髋/膝）会被两者拒绝。

## 4. C++ 与 C ABI 入口

- [kinematics.hpp](../../controllers/wheelleg/kinematics.hpp)：`WheelPosition`、`KinematicsResult`、`forward_leg_kinematics()`、`forward_kinematics()`。
- [kinematics.cpp](../../controllers/wheelleg/kinematics.cpp)：单腿/整机 C++17 实现、几何/状态校验、统一 `+Y` 关节约定。
- [wheelleg_kinematics.h](../../include/kairtos/wheelleg_kinematics.h) 与 [kinematics_c_api.cpp](../../controllers/wheelleg/kinematics_c_api.cpp)：稳定 C ABI，供 Python 交叉验证和后续固件调用。
- [kinematics.py](../../hal/sim/wheelleg/kinematics.py)：ctypes 适配，输入 8 个角度与可选 `state_age_s`、输出 `(4,3)` 数组，不复制公式。

接口约束：C++17；控制计算路径零动态分配；不依赖 MuJoCo/Python；SI 单位；NaN/Inf、无效几何、无效/过期状态与不支持拓扑返回失败且不写输出。

时效语义：

- `forward_leg_kinematics()` 是纯数学单腿函数，不接收 `RobotState`，可用于离线计算历史关节角；
- `forward_kinematics()` 要求 `state.valid=true`、`joint_count=12`、`sample_time_s/age_s` 有限、`age_s` 在 `[0, config.observation_timeout_s]`；默认阈值 0.10 s，`100 ms` 接受，`100.001 ms` 与 `1 s` 拒绝，失败不写结果；
- C ABI 已升为 **v2**：`WheelLegKinematicsConfig` 增加 `observation_timeout_s`，`WheelLegKinematicsState` 增加 `age_s`，默认配置由 `wheelleg_kinematics_default_config()` 一并填入 0.10 s。`wheelleg_kinematics_forward()` 在 C ABI 内同样执行时效检查；`wheelleg_kinematics_forward_leg()` 保持离线无时效语义。

Day 4 在同一 v2 上**向后兼容地新增**雅可比/轮心速度结构体与 `wheelleg_kinematics_leg_jacobian`、`wheelleg_kinematics_wheel_velocity`、`wheelleg_kinematics_differential`，既有 v2 结构布局与函数不变。接口、推导和验证见[轮腿微分运动学与几何雅可比](wheelleg_jacobian.md)。

## 5. MuJoCo 独立交叉验证

[wheelleg_kinematics_test.py](../../tests/wheelleg_kinematics_test.py) 对 1000 组随机合法髋/膝角（髋 `[-2.58,2.58] rad`、膝 `[-2.65,2.65] rad`，固定随机种子 `20261223`）执行：

1. C++ 正运动学由 `forward_kinematics()` 计算 4 个轮心；
2. MuJoCo 独立设置 8 个关节角、随机 base position/四元数与随机轮自转，执行 `mj_forward()`；
3. 读取四个轮**碰撞圆柱几何中心**的 `geom_xpos`，再用 base 姿态转换到 `base_link` 系；
4. 计算每个位置的欧氏误差 `e_i = ||p_i^FK - p_i^MuJoCo||_2`。

本次实际结果（`results/wheelleg_kinematics_report.json`）：

| 指标 | 实际值 | 验收目标 |
|---|---:|---:|
| 随机组合 | 1000 | 1000 |
| 验证位置 | 4000 | 4000 |
| 最大位置误差 | `7.581e-13 mm` | `< 0.1 mm` |
| RMS 位置误差 | `1.934e-13 mm` | 记录 |
| 默认站姿误差（四舍五入参考表） | `5.96e-4 mm` | `< 0.1 mm` |
| 非法输入/过期状态拒绝 | 100%（100 ms 接受、100.001 ms/1 s 拒绝） | 100% |
| NaN/Inf 注入误差守卫 | 注入参考坐标 NaN/Inf 均失败 | 必须失败 |
| 实时计算动态内存分配 | 0（10000 次 C++/1000 次 C ABI） | 0 |
| 原有速度实验 | 10/10 | 10/10 |

默认站姿（髋 `0.550 rad`、膝 `-1.125 rad`）的 C++ 输出与题目参考值一致（单位 mm，四舍五入 3 位）：

| 轮 | X/mm | Y/mm | Z/mm |
|---|---:|---:|---:|
| FL | 370.451 | 196.290 | -327.529 |
| FR | 369.076 | -205.256 | -325.167 |
| RL | -111.243 | 191.503 | -328.097 |
| RR | -111.894 | -191.123 | -327.813 |

0.1 mm 是本次建议的仿真几何一致性门槛，不代表真实加工和测量精度；所有随机误差都只是数学/MJCF 一致性，不是实物标定结果。

## 6. 构建、测试与复现

```bash
make wheelleg-kinematics-lib      # build/libwheelleg_kinematics.so
make wheelleg-kinematics-test     # C++ 原生测试 + 1000 组 MuJoCo 交叉验证
```

Windows 可用 [build_wheelleg_kinematics.ps1](../../build_wheelleg_kinematics.ps1) 与 [run_wheelleg_simulation_tests.ps1](../../run_wheelleg_simulation_tests.ps1) 构建/运行；报告写到 `results/wheelleg_kinematics_report.json`。`make check`、`make wheelleg-check` 和 GitHub Actions 已包含 `wheelleg-kinematics-test`。
