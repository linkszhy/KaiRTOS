# 第一课 · 只会 C 也能跑起来

[首页](../../README.md) · [领取任务](../team/README.md)

## 1. 先确认你在哪里

在 Linux 终端或 Windows 的 WSL 终端中，切到项目根目录。输入 `ls` 应看到 Makefile、apps 和 runtime。若错进了 docs，先返回上级目录。

```bash
gcc --version
make --version
make lesson
```

第一次运行先出现编译命令，再出现任务记录。末尾应该是下面四行。

```text
20 ms  sensor    #21
20 ms  control   #5
20 ms  log       #2
sensor=21 control=5 log=2
```

为什么 20 ms 里跑了 21 次传感器？打开 [lesson.c](../../apps/lesson.c)，看 for 循环的起点和终点。这里我们数的是 0、1、2 一直到 20 共 21 个时刻。0 本身也是 5 和 20 的整数倍。三个任务完全可以在同一个线程里依次调用。

## 2. 拆一次函数调用

```c
kr_every(&s, 5, show, &control)
```

| 参数 | 译成日常语言 |
|---|---|
| &s | 把调度器地址交给函数，函数可以修改它 |
| 5 | 这个任务每 5 个虚拟毫秒到期 |
| show | 传函数的地址。先保存，到期后再调用 |
| &control | 传入该任务自己的计数器地址 |

读 [scheduler.c](../../runtime/scheduler/scheduler.c) 时，找到 `task->run(task->context, now_ms)`。这里才真的调用 show。`void *` 让调度器可以接受不同类型的对象，调用方必须传对类型，并确保对象一直存在。C 代码中 0 表示成功，`if (kr_every(...))` 进入的是失败分支。

## 3. 第一次改动

1. 只把 `kr_every(&s, 20, show, &log)` 中的 20 改成 10，暂时别改循环终点。
2. 先预测输出，再跑 `make lesson`。日志在 0、10、20 ms 出现，末行应变成 `sensor=21 control=5 log=3`。
3. 把周期改为 0。观察程序退出状态，找到拒绝零周期的判断。运行 `./build/lesson` 后立刻执行 `echo $?`。
4. 手动把周期恢复成 20。运行 `make c-test`。不熟 C++ 可以先到这里。

## 4. 在调试器里跟一次

若已安装 gdb，在根目录执行下列命令。默认带调试符号，若变量被优化掉，可先 `make clean` 再执行 `make CFLAGS="-O0 -g" lesson`。

```bash
gdb ./build/lesson
```

在 gdb 中依次输入 `break show`、`run`、`print t`、`bt`、`continue` 和 `quit`。观察第一次和第二次进入 show 的调用栈。两个任务都能在 t=0 执行。

## 5. 看完整闭环

```bash
make check
make compare
```

接着看 [实验手册](../experiments/README.md)。重点找到 1040 ms 这一行，解释为什么控制器用的是 1000 ms 的数据。

## 常见故障

| 现象 | 先检查什么 |
|---|---|
| No rule to make target | `pwd` 和 `ls`，确认在项目根目录 |
| gcc、g++、ar 或 make 找不到 | Ubuntu / Debian 可用 `sudo apt install build-essential python3` |
| 找不到 kairtos/runtime.h | 使用根目录 Makefile，它会添加 -Iinclude |
| undefined reference | 声明存在，但实现可能没链接进来。检查 Makefile 对象列表和 C/C++ 的 extern "C" |
| missing separator | Makefile 命令行开头应使用 Tab |
| 改编译参数后结果没变 | 先 `make clean`，再重新构建 |
| CSV 混进了提示信息 | 正常数据在 stdout，摘要在 stderr，避免使用 2>&1 合并 |
| 计时数字每次不一致 | 记录主机、系统和负载。WSL 数据只能代表该环境 |
