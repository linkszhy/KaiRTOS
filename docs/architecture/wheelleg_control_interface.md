# 轮腿统一控制接口与 12-DOF 架构

[架构入口](README.md) · [控制器说明](../../controllers/wheelleg/README.md) · [12-DOF 仿真模型](../../hal/sim/wheelleg/mjcf_12dof/README.md) · [12-DOF 实验](../experiments/wheelleg_phase1.md)

这一层为后续运动学、动力学、LQR、MPC、强化学习和实物部署提供同一个 C++17 调用边界：上层只提交“期望运动”，控制器只读取“估计状态 + 本体配置”，输出执行器级动作。当前真正执行的算法仍然只有速度控制；其余算法预留在接口外，不在今天伪装成已实现。

## 数据流

```text
RobotObservation ──► WheelLegStateEstimator ──► RobotState ─┐
                                                             ├─► Controller::update ─► RobotAction
MotionCommand ───────────────────────────────────────────────┤
RobotConfig ─────────────────────────────────────────────────┘

RobotAction ─► MuJoCo / 未来 STM32 执行器
MuJoCo 状态/接触/力矩 ─► 下一次 RobotObservation（带采样时刻）
```

`RobotObservation` 是原始观测（四元数、世界系速度、活动关节位置/速度/力矩、轮接地位图、关节力矩饱和位图、采样时刻）。`WheelLegStateEstimator` 校验并转换为 `RobotState`：投影到机体系的线速度、姿态欧拉角、观测年龄 `age_s` 等。控制器不直接读取 MuJoCo 或真实传感器。

## 文件职责

| 文件 | 职责 |
|---|---|
| [robot_config.hpp](../../controllers/wheelleg/robot_config.hpp) | 物理、质量/惯量、关节、执行器、控制周期/超时和默认站姿的唯一配置源 |
| [robot_observation.hpp](../../controllers/wheelleg/robot_observation.hpp) | 原始传感器/仿真观测 |
| [robot_state.hpp](../../controllers/wheelleg/robot_state.hpp) | 估计后的控制器输入状态，含观测年龄、接触/饱和位图 |
| [motion_command.hpp](../../controllers/wheelleg/motion_command.hpp) | 上层运动命令（idle、body_velocity、急停等） |
| [robot_action.hpp](../../controllers/wheelleg/robot_action.hpp) | 执行器级位置/速度/力矩目标 |
| [controller.hpp](../../controllers/wheelleg/controller.hpp) | 虚基类 `Controller::update` 与统一状态码 |
| [state_estimator.hpp](../../controllers/wheelleg/state_estimator.hpp) | 无状态最小估计器（四元数校验、机体系速度投影、姿态角） |
| [velocity_controller.hpp](../../controllers/wheelleg/velocity_controller.hpp) / [velocity_controller.cpp](../../controllers/wheelleg/velocity_controller.cpp) | 迁移后的速度控制器（实现统一 `Controller`） |
| [velocity.hpp](../../controllers/wheelleg/velocity.hpp) / [velocity.cpp](../../controllers/wheelleg/velocity.cpp) | v0.1 原始速度核心，保留作为数值对照 |
| [controller_c_api.cpp](../../controllers/wheelleg/controller_c_api.cpp) + [wheelleg_controller.h](../../include/kairtos/wheelleg_controller.h) | 统一接口的 Python/固件 C ABI；创建句柄、更新观测/状态、诊断 |
| [cpp_controller.py](../../hal/sim/wheelleg/cpp_controller.py) | v0.1 旧 C ABI 的对照适配层 |
| [unified_controller.py](../../hal/sim/wheelleg/unified_controller.py) | 统一 C ABI 的仿真适配层，默认 12-DOF |

## RobotConfig：本体与控制的单一来源

`RobotConfig` 集中管理以下五类参数，文件不依赖 MuJoCo：

- 机械结构：大腿/小腿名义长度、轮半径、轴距、名义轮距、机身高度。
- 质量属性：17 个有质量 link 的质量、质心、六分量惯性张量和整机 `18.0377 kg`。
- 关节属性：逻辑编号、名称、所属腿、关节角色、方向、零位偏置、位置限制。
- 执行器属性：最大力矩、最大速度、位置/速度/力矩控制模式。
- 控制属性：`control_period_s=0.02`、`observation_timeout_s=0.10`、速度环 `Kp=2.0`、反馈上限 `2.0 rad/s`、轮速上限 `13 rad/s`。

`RobotConfig::leg_geometry[4]` 还持有从 MJCF 提取的逐腿固定偏移、髋/膝安装四元数和轮心偏移，供[正运动学](wheelleg_kinematics.md)直接使用；四条腿几何不互为简单镜像。

`make_wheelleg_12dof_config()` 和 `make_wheelleg_16dof_config()` 生成两份描述，二者共用质量/惯量和物理长度：

| 项目 | 12-DOF 当前方案 | 16-DOF 参考方案 |
|---|---|---|
| 腿关节 | 每条腿髋俯仰 + 膝，共 8 | 每条腿髋外展 + 髋俯仰 + 膝，共 12 |
| 驱动轮 | 4 | 4 |
| `joint_count` | 12 | 16 |
| 髋外展 | 固定连接，不主动控制 | 主动位置控制 |
| 逻辑顺序 | FL 髋俯仰/膝、FR、RL、RR，再 FL/FR/RL/RR 四个轮 | 每条腿外展/髋俯仰/膝，再四个轮 |

12-DOF 不是把原模型删成另一台较轻的机器人：四个髋外展 link 的质量、惯量、碰撞体仍作为固定连接保留在机身树上，只取消对应铰链和执行器。派生的 [12-DOF MJCF](../../hal/sim/wheelleg/mjcf_12dof/README.md) 由原始 16-DOF MJCF 生成；原始文件与其 19 项 SHA-256 清单保持不变。

## 统一控制器与状态码

```cpp
class Controller {
 public:
  virtual ~Controller() noexcept = default;
  virtual void reset() noexcept = 0;
  virtual ControlStatus update(
      const RobotState& state,
      const MotionCommand& command,
      const RobotConfig& config,
      RobotAction& action) noexcept = 0;
};
```

`VelocityController` 实现该接口，`update` 内只使用栈上局部变量和固定容量数组。`RobotAction` 成功后写入，失败时不变；失败不会留下半更新动作。统一状态码包括 `invalid_config`、`invalid_state`、`stale_observation`、`invalid_command`、`unsupported_command`、`numeric_error` 和 C ABI 用的 `invalid_argument`。

当前速度控制器接受 `idle`、`body_velocity`（只支持 x 向前）和急停；横向/垂向速度、偏航请求及未知模式会返回 `unsupported_command`，不会被静默忽略。未来转向控制器应实现同一 `Controller` 接口，而不是修改旧速度核心。

## 12-DOF 仿真与旧布局

- [WheelLegModel](../../hal/sim/wheelleg/model.py) 默认 `profile="12dof"`，加载 `mjcf_12dof/scene.xml`；编译维数为 `nq=19, nv=18, nu=12`，执行 `set_action` 时忽略四个固定髋外展位。
- `WheelLegModel(profile="16dof_reference")` 仍加载原始场景，`nq=23, nv=22, nu=16`，用于旧控制器和训练资产核对。
- 为了不破坏已有 CSV、参考控制器与 53 维观测接口，Python 的 `WheelLegObservation.leg_joint_positions_rad` 仍返回旧 12 腿布局；12-DOF 的四个固定外展位置为 `0`。统一 C++ 适配层按 `ACTIVE_16DOF_REFERENCE_INDICES` 取 8 个活动腿量 + 4 个轮量。
- `RobotObservation` 额外保留 `joint_torques_nm`、`wheel_contact_mask`（bit0..3 = FL/FR/RL/RR）和 `motor_saturated_mask`（bit 对应活动关节）；`RobotState.age_s` 由仿真延迟帧的采样时刻计算。真实真值永远不会传入新控制器，它只使用延迟观测。

## 旧实现对照与验证

旧 [velocity.hpp](../../controllers/wheelleg/velocity.hpp) 的 `compute/evaluate` 完全没有改写；它和旧 [wheelleg_velocity.h](../../include/kairtos/wheelleg_velocity.h) 是 v0.1 数值基线。新 `VelocityController` 使用 `RobotConfig`，原生测试对 12-DOF 与 16-DOF 多组输入逐项比较新旧物理目标一致，旧版仍可被旧 Python/ctypes 测试驱动。

原生测试 [wheelleg_controller_architecture_test.cpp](../../tests/wheelleg_controller_architecture_test.cpp) 覆盖：配置/整机质量、惯量、状态估计四元数与速度投影、观测超时/NaN/长度错误、非法与不支持指令、失败不写动作、C ABI、以及用全局 `operator new` 计数确认 10000 次 `VelocityController::update` 和 1000 次 C ABI 更新零堆分配。C ABI 句柄只在 `wheelleg_controller_create` 时分配，`update` 不分配。

C ABI 的 `uint32_t mode` 与 `MotionMode` 都使用 32 位底层类型，桥接层还会先验证数值，因此 256/257 不会被截成 0/1 而误判为 idle/body_velocity。Python 适配层的接地检测按“轮 link 与机器人本体之外的其他 geom 接触”判断，适用于地面、台阶和高台；力矩饱和按每个执行器编译后实际的 `actuator_forcerange` 比较，不用全局 17 N·m 常量。日志的 `observed_vx_mps` 直接取控制器诊断，真值另存机体系 `body_vx/vy/vz` 并保留原世界系 `vx/vy`。

关节拓扑由 [robot_topology.hpp](../../controllers/wheelleg/robot_topology.hpp) 的 `valid_robot_topology()` 统一校验；速度控制器和[正运动学](wheelleg_kinematics.md)共用它，逐项检查逻辑 `id`、所属腿、角色、名称与数组顺序，防止 FL/FR 配置交换后因角色仍匹配而漏检。

旧版 16-DOF 与新版 12-DOF 的名义 MuJoCo 固定 10 组都通过验收门槛；当前 [12-DOF 基线实验](../experiments/wheelleg_phase1.md) 记录了实际数值。v0.1 原始实验和提交保存在 Git 标签 `wheelleg-v0.1`。
