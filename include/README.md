# 公共头文件入口

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 全员

头文件把调用方法公开给其他模块。函数的实现仍然放在各自的 .c 或 .cpp 文件中。目录层级与 include 路径一致。

## 从哪里读

先看 [kairtos](kairtos/README.md)。Makefile 传入 `-Iinclude`，因此编译器能解析 `#include "kairtos/runtime.h"`。运行时和跨语言控制器的公共 C ABI 放在这里；仅内部使用的 C++ 接口与模拟设备头文件保留在对应模块旁。

## 动手验证

用 `gcc -std=c11 -Iinclude -fsyntax-only apps/lesson.c` 单独检查语法。去掉 -Iinclude，观察编译器如何报告缺失的头文件。

## 容易踩的坑

声明函数不等于提供了实现。语法检查通过后仍要运行 `make lesson` 检查链接和执行。

所有命令从项目根目录执行。
