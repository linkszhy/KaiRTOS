# C · Linux 定时与测量

[首页](../../README.md) · [分工与首个 PR](../../docs/team/README.md) · 主责 C

Linux 提供单调时钟和定时等待。时钟读数会推进，等待线程能否准时得到 CPU 则受系统当时的负载影响。

## 从哪里读

看 [clock.c](clock.c) 的 kr_clock_ns 与 kr_wait_until_ns，再读 [timing.c](../../apps/timing.c)。使用 CLOCK_MONOTONIC 维护时间轴。绝对等待被信号中断后，沿用同一个目标重试。400 次采完后才输出数据和排序。

## 动手验证

运行 `make timing`。按 [实验手册](../../docs/experiments/README.md) 导出 CSV，抽查第 1 行的 planned_ns 是否为 5000000，最后一行是否为 2000000000。按纳秒算差值，再将摘要换算为微秒。

## 容易踩的坑

记录的是线程从等待返回时的偏差。计算完控制动作的时刻还要额外打点。不要用一次最大值代表最坏情况。详见 [clock_nanosleep](https://man7.org/linux/man-pages/man2/clock_nanosleep.2.html)。

所有命令从项目根目录执行。
