# 硬件抽象层 HAL

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 B、C

把设备访问封装成三个操作，让运行时只依赖 [kr_cart_io](../include/kairtos/control.h)。第一版以仿真小车展示如何替换设备。

## 从哪里读

| 操作 | 输入和输出 | 例子 |
|---|---|---|
| read | 当前时刻和输出指针，返回一帧观测 | [模拟小车](sim/cart.c) |
| write | 已限幅的水平力 N，返回执行状态 | 更新保持力 |
| disable | 停用请求，结束实验或故障时调用 | 清零保持力并标记禁用 |

[模拟设备](sim/README.md) 已运行。[STM32](stm32/README.md) 仅记录后续协议设计。

## 动手验证

看 [测试假设备](../tests/test_runtime.c) 如何用 fake 上下文替换模拟小车。让 write 返回错误，检查 disable 只调用一次。

## 容易踩的坑

模拟设备用主机逻辑时钟标记生成的帧。真实设备应保留原始采样时间。物理硬件要设计独立保护与明确的故障回报，见 [板端路线](../docs/hardware/README.md)。

所有命令从项目根目录执行。
