# 运行时核心

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 负责人、A、B

运行时被编译成 `build/libkairtos.a`。这是静态库，应用程序链接后才能运行。库内部不创建线程，不访问串口，也不等待 Linux 时钟。

## 从哪里读

- [scheduler](scheduler/README.md) 判断哪个回调到期。
- [buffer](buffer/README.md) 保存观测历史，按时间戳查找。
- [loop](loop/README.md) 组合设备、缓冲、算法与检查逻辑。

读代码的顺序建议从 lesson 开始，理解执行顺序后再看 loop 中的两个回调。

## 动手验证

执行 `make c-test`，再用 `ar t build/libkairtos.a` 列出三个对象文件。此目标不需要编译 C++ 控制器。

## 容易踩的坑

库没有自己的独立时间来源。虚拟时间推进很快，实际耗时短不等于按真实 1 ms 周期调度成功。

所有命令从项目根目录执行。
