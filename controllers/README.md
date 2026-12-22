# 控制器扩展入口

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 负责人

把状态到动作的算法保存在这个目录。当前 [balance](balance/README.md) 是 C++17 示例，运行时只依赖 C 头文件声明的函数类型；[wheelleg](wheelleg/README.md) 是轮腿机器人 12-DOF 统一控制架构与迁移后的速度控制基线。

## 轮腿控制器

[controllers/wheelleg](wheelleg/README.md) 现在是 `RobotConfig + RobotObservation + RobotState + MotionCommand + RobotAction + Controller` 的统一 C++17 接口：默认 12-DOF（固定髋外展，保留 8 个腿关节 + 4 个轮），同时保留 16-DOF 参考与 v0.1 旧实现做对照。经 [统一 C ABI 公共头](../include/kairtos/wheelleg_controller.h) 构建为 `build/libwheelleg_velocity.so`，由 MuJoCo Python 仿真用 `ctypes` 默认调用；旧 [C ABI](../include/kairtos/wheelleg_velocity.h) 与原始 `velocity.cpp` 继续保留。数据流和状态码见[统一接口架构](../docs/architecture/wheelleg_control_interface.md)，固定 10 组 12-DOF 实验见[实验记录](../docs/experiments/wheelleg_phase1.md)。

```bash
make wheelleg-controller-test
python3 -m hal.sim.wheelleg --controller unified --seconds 3 --vx 0.2
```

## 从哪里读

参照 [kr_control_fn](../include/kairtos/control.h)。算法收到上下文、只读观测、观测年龄和输出指针。写出请求力后返回 0。失败返回非零。带内部状态的算法应让应用创建对象，并通过 context 传入。

## 动手验证

复制一份示例到独立子目录，提供不同函数名，把新对象登记在 Makefile 的 DEMO 列表。在 [应用装配处](../apps/demo.c) 替换 .controller 对应的回调，再跑 `make compare`。保留原基线用于比较。

## 容易踩的坑

算法不应读取模拟真值、休眠或做磁盘 I/O。C++ 控制器自行处理异常。单次实验重新初始化状态，以免上次运行的积分量泄漏到下次。

所有命令从项目根目录执行。
