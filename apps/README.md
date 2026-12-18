# 三个可运行程序

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 全员

程序入口负责选参数、装配模块和输出结果。在这里可以看懂谁创建了对象，以及对象何时停止使用。

## 从哪里读

| 入口 | 运行方式 | 作用 |
|---|---|---|
| [lesson.c](lesson.c) | `make lesson` | 看同一个函数如何扮演三个周期任务 |
| [demo.c](demo.c) | `make demo` | 组合 C 运行时、C++ 控制器、模拟设备 |
| [timing.c](timing.c) | `make timing` | 单独测主机定时唤醒 |

读 demo.c 时从 main 看起，先找到 config 的 io 和 controller，再找到 kr_step 与 sim_advance_1ms。

## 动手验证

`make all` 后执行 `./build/kairtos --delay-ms 7 --csv`。想单独研究计时，执行 `./build/timing --csv`。输出很多，建议按 [实验手册](../docs/experiments/README.md) 重定向保存。

## 容易踩的坑

仿真程序参数错误返回 2，执行故障返回 1，完成实验返回 0。观察到 FELL 也表明程序跑完了一次有效实验。

所有命令从项目根目录执行。
