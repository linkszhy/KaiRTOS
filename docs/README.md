# 文档入口

[回到首页](../README.md)

| 我现在想做的事 | 推荐路径 |
|---|---|
| 刚学完 C，看不懂函数指针 | [第一课与排错](start/README.md) |
| 想知道 Linux、KaiRTOS 和 RTOS 之间的关系 | [架构与取舍](architecture/README.md) |
| 给四个人派活，安排读书与验收 | [分工和首轮任务](team/README.md) |
| 复现 40 ms 的观测延迟 | [实验手册](experiments/README.md) |
| 运行默认 12-DOF（保留 16-DOF 参考）的轮腿 MuJoCo 仿真 | [轮腿仿真](../hal/sim/wheelleg/README.md) |
| 查看轮腿 Phase-1 速度控制器的 10 组基线与验收 | [轮腿控制器基线实验](experiments/wheelleg_phase1.md) |
| 准备树莓派和 STM32 | [硬件接入路线](hardware/README.md) |
| 准备发起 PR 或第一次推送 | [协作说明](../CONTRIBUTING.md) |

## 从上一版 KAIRO 迁过来

| 之前 | 当前 |
|---|---|
| kairtos/kernel/scheduler.hpp | [C 调度器](../runtime/scheduler/scheduler.c) |
| experiments/episode.hpp | [通用闭环](../runtime/loop/loop.c) 与 [应用入口](../apps/demo.c) |
| 控制周期才采样，使用 C++ deque | [每毫秒采样的 C 环形缓冲](../runtime/buffer/history.c) |
| control/feedback.hpp | [C++ 控制器](../controllers/balance/balance.cpp) |
| simulation/cartpole.hpp | [仿真设备](../hal/sim/cart.c) |
| 直接传数字参数 | `./build/kairtos --delay-ms 40` |

本版演示的延迟参数覆盖 0 到 100 的每个整数毫秒。旧版三组默认结果保留。整机机械设计和训练工程留在软件运行时的范围之外。
