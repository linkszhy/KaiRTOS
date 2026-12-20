# 仿真设备

[首页](../../README.md) · [分工与首个 PR](../../docs/team/README.md) · 主责 负责人

这里有两个互相独立的仿真设备：小车/倒立摆用于验证 C 运行时的观测延迟链路；轮腿机器人用原始 MuJoCo 模型验证机器人的建模与控制契约。

## 轮腿机器人 MuJoCo 仿真

[hal/sim/wheelleg](wheelleg/README.md) 引入 RC_WheelLeg 的原始 MJCF、STL 与控制参数，文件校验记录在 [MANIFEST.json](wheelleg/mjcf/MANIFEST.json)。它是可选依赖的 Python 仿真，不改变现有 C 运行时，也不替代下面的小车模型。

```bash
python3 -m pip install -r hal/sim/wheelleg/requirements.txt
python3 -m hal.sim.wheelleg --seconds 5 --vx 0.2
python3 -m hal.sim.wheelleg --viewer
```

## 仿真小车设备

这里把无摩擦小车和点质量倒立摆包装成一个软件设备，控制器可以通过统一接口读取观测并发出施力请求。

## 从哪里读

在 [cart.c](cart.c) 先看 sim_interface 构造的三个回调，再看 sim_advance_1ms 如何推进物理。小车质量 1 kg，摆端质量 0.8 kg，杆长 0.28 m，重力加速度 9.81 m/s²。每 1 ms 先更新速度，再更新位置。扰动由 [应用](../../apps/demo.c) 注入。

## 动手验证

在个人分支固定初始状态为竖直静止，检查零输入时状态保持不变。施加向右的水平力后，小车速度应为正，摆杆相对小车向左倾。然后恢复默认值做回归。

## 容易踩的坑

模型不包含轮胎接触、腿部关节、地面滑移或电机响应。参考实验只能检验代码和这个教学模型的行为。

所有命令从项目根目录执行。
