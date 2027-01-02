# 接口速查与对象生命周期

[首页](../../README.md) · [分工与首个 PR](../../docs/team/README.md) · 主责 全员

把三份头文件看作三份约定。C++ 使用方通过 extern "C" 共享 C 函数声明，跨边界只传普通结构体、数字和指针。

## 从哪里读

| 头文件 | 主要类型与函数 |
|---|---|
| [runtime.h](runtime.h) | kr_scheduler、kr_every、kr_tick、kr_sample、kr_history、kr_at |
| [control.h](control.h) | kr_cart_io、kr_controller、kr_config、kr_frame、kr_loop |
| [clock.h](clock.h) | kr_clock_ns、kr_wait_until_ns，单位为纳秒 |
| [wheelleg_velocity.h](wheelleg_velocity.h) | WheelLegVelocityConfig、Observation、Action、Diagnostics、wheelleg_velocity_compute |
| [wheelleg_controller.h](wheelleg_controller.h) | 统一 12/16-DOF 控制器：Observation、State、MotionCommand、Action、Info；create/reset/estimate/update |
| [wheelleg_kinematics.h](wheelleg_kinematics.h) | 12-DOF FK/微分/逆运动学 C ABI v2：既有结构/旧 IK 函数保持不变，向后兼容新增 Jacobian/WheelVelocity/DifferentialState/Result、IKTarget/LegIKResult/InverseResult、IKContinuityConfig（max_solution_delta_rad/branch_switch_allowed）及 `default_ik_continuity_config/inverse_leg_with_continuity/inverse_with_continuity` 与 `ik_abi_version()==2` 能力检测 |
| [wheelleg_trajectory.h](wheelleg_trajectory.h) | Day 6 轨迹 C ABI v2：双时间/双标志执行状态、首帧姿态一致性 `initial_pose_mismatch`、原始 mask/0-1标志先校验后窄化、失败推进指令时刻但保留参考角；版本 `trajectory_abi_version()==2` |
| [wheelleg_joint_tracking.h](wheelleg_joint_tracking.h) | Day 7 关节跟踪 C ABI v3：显式`action_written`诊断、无效状态/NaN与超时统一观测故障停车、独立`wheelleg_joint_tracking_request_emergency_stop()`、故障reset后平滑限速`rearm_in_progress=16`、一次性锁存保持目标、参考丢失区分、每关节变化率统一；版本`joint_tracking_abi_version()==3`（新函数向后兼容追加） | 本轮C ABI提前返回同时检查内部急停锁存；Python接口先急停后解析损坏观测/配置；重使能逐周期校验当前限速并可重规划。 最终契约：无主动急停时无效/过期观测优先于非法参考；原始参考标志2不再提前返回而由C++写保持/轮速0并action_written=1；报告新增2ms停车性能字段。
| [wheelleg_body_height.h](wheelleg_body_height.h) | D15 自由机身高度 C ABI v1：配置/指令/输出、`create/destroy`、`reset/reset_for_recovery`、急停、`initialize/start/update`；复用 `WheelLegControllerObservation` 与 `WheelLegControllerAction`，独立版本 `wheelleg_body_height_abi_version()==1`，符号编入既有运动学库 |

**坐标**　小车位移 x_m 和速度 v_mps 向右为正。摆杆竖直时 pitch_rad 为零，向右倾斜为正，rate_rad_s 是角速度。sampled_ms 为同一运行起点下的毫秒。输出仅表示水平力 N。

**生命周期**　把对象置零，保持设备和控制器上下文有效。kr_init 成功后传入从零开始连续的时刻。运行期间避免复制或移动 kr_loop，因为回调保存了原地址。结束时调用 kr_stop，再释放上下文。初始化失败应由调用者释放自己已持有的资源。旧轮腿 C ABI 不分配资源：先调用 `wheelleg_velocity_default_config`，每次把只读配置、观测与调用者自己的输出结构体传给 `wheelleg_velocity_compute`；非零返回码表示失败，输出不被修改。统一轮腿 C ABI 用 `wheelleg_controller_create(12/16)` 创建不透明句柄一次，`wheelleg_controller_update_observation` 在实时周期内不分配内存，结束时 `wheelleg_controller_destroy`；任何非零返回码都不表示动作已更新。

D15 机身高度句柄由 `wheelleg_body_height_create` 一次性创建；`update` 每周期完整重写输出，只有 `action_written=1` 时 `action` 有效。普通 `reset` 只清规划状态，跟踪器急停/故障锁存必须经 `reset_for_recovery` 显式恢复，之后仍需有效观测 `initialize`。

## 动手验证

打开 [假设备测试](../../tests/test_runtime.c)，找到 kr_config 的函数指针，逐个对照类型。返回 int 的公共调用以 0 表示成功。

## 容易踩的坑

模型姿态的弧度、CSV 的度、控制时钟的毫秒和主机计时的纳秒需要显式换算。跨语言函数不能泄漏 C++ 异常。

所有命令从项目根目录执行。
