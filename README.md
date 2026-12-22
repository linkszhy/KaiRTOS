# KaiRTOS

**面向机器人控制与计算协同设计的 Linux 用户态实时控制运行时**

[系统架构](docs/architecture/README.md) · [公共接口](include/kairtos/README.md) · [实验手册](docs/experiments/README.md) · [硬件路线](docs/hardware/README.md) · [轮腿仿真](#轮腿机器人-mujoco-仿真) · [参与贡献](CONTRIBUTING.md)

一个每 5 ms 运行一次的控制器，可能一直在使用 40 ms 前的传感器数据。即使每次计算都按时完成，机器人仍可能因反馈滞后而失去平衡。

KaiRTOS 将周期调度、带时间戳的观测缓冲、控制算法和设备接口集成在同一个控制循环中。每次输出都能追溯到对应的采样时刻、控制器请求值和实际施加值。研究者可以固定模型与控制器，单独改变观测延迟，量化时序变化对闭环性能的影响。

当前版本提供 **C11 运行时库、C++17 反馈控制器、倒立摆仿真和 Linux 计时工具**，并附带可选的 **16 自由度轮腿机器人 MuJoCo 仿真及 Phase-1 C++17 速度控制器**。C 示例可在普通 Linux 主机上运行，无需机器人硬件。

## 系统架构

Linux 决定应用线程何时获得 CPU。KaiRTOS 在线程内决定哪些任务到期、控制器使用哪一帧观测，以及何时向设备提交动作。

```mermaid
flowchart TD
    Clock["虚拟时间或 Linux 单调时钟"] --> Scheduler["周期调度器"]
    subgraph Runtime["KaiRTOS 运行时"]
        Scheduler -->|"每 1 ms"| Sample["采样任务"]
        Scheduler -->|"每 5 ms"| Control["控制任务"]
        Sample --> History["带时间戳的观测缓冲"]
        History -->|"观测与数据年龄"| Control
        Check["数值检查与输出限幅"]
    end
    Control -->|"调用"| Algorithm["可替换控制器"]
    Algorithm -->|"请求力"| Check
    Check -->|"写入动作"| HAL["设备接口 · 仿真小车"]
    HAL -->|"读取状态"| Sample
```

图中周期来自[默认实验配置](configs/demo.h)。当采样与控制同时到期，运行时先采样，再根据目标时间选取观测。两次控制更新之间，仿真设备保持上一次施力。

| 组件 | 职责 | 接入点 |
|---|---|---|
| [周期调度](runtime/scheduler/scheduler.c) | 按周期和注册顺序调用任务 | `kr_every`、`kr_tick` |
| [观测缓冲](runtime/buffer/history.c) | 在固定容量的历史记录中查找不晚于目标时刻的最新帧 | `kr_push`、`kr_at` |
| [控制循环](runtime/loop/loop.c) | 检查数据年龄、执行控制、限制输出，故障时请求停用设备 | `kr_init`、`kr_step`、`kr_stop` |
| [控制器](controllers/balance/balance.cpp) | 根据观测及其年龄计算动作，支持通过 C 接口接入 C++ 算法 | `kr_control_fn` |
| [硬件抽象层](hal/sim/cart.c) | 封装设备读取、动作写入与停用操作 | `kr_cart_io` |
| [Linux 时钟](platform/linux/clock.c) | 读取单调时钟，按绝对目标时刻唤醒线程 | `kr_clock_ns`、`kr_wait_until_ns` |

## 构建与运行

支持 Linux 和 WSL。构建需要 GNU Make、GCC、G++ 和 ar。完整测试使用 Python 3.8+ 标准库。

```bash
# 在仓库根目录执行
make check      # 构建并运行单元测试和集成测试
make compare    # 比较 0、40、80 ms 三组观测延迟
```

构建产物包括静态库 `build/libkairtos.a`、闭环仿真程序 `build/kairtos` 和主机计时工具 `build/timing`。静态库包含调度、缓冲与控制循环，应用在链接时选择控制器、设备实现和时钟后端。

## 轮腿机器人 MuJoCo 仿真

![RC_WheelLeg 16 自由度轮腿机器人在 MuJoCo 中直线行驶](docs/wheelleg_sim.gif)

*图为 MuJoCo 实际渲染：机器人从默认站姿加速到 `0.20 m/s` 并直行。*

[轮腿仿真模块](hal/sim/wheelleg/README.md) 将 RC_WheelLeg 的 16 自由度机器人接入了 KaiRTOS。机器人没有重新建模：17 个 STL 网格、原始场景与 MJCF 从上游训练目录逐字节复制，总质量 `18.0377 kg`。默认站姿、腿/轮执行器、关节顺序，以及 53 维观测 / 16 维动作契约，都按当前训练与 Sim2Sim 配置加载；每个模型文件的来源和 SHA-256 记录在[校验清单](hal/sim/wheelleg/mjcf/MANIFEST.json)。

仿真是独立于小车 C 闭环的 Python HAL 层：物理步长沿用模型的 `2 ms`，控制器以 `50 Hz` 运行。默认仍使用纯 Python 的站姿/直行参考控制器；新增的 [轮腿速度控制器](controllers/wheelleg/README.md) 用 C++17 实现默认站姿保持、轮速前馈、车身速度比例反馈、校正量与轮速双重限幅、非法输入检测和诊断输出，并通过 C ABI 动态库供仿真调用。`--delay-ms` 按“取不晚于目标时刻的最新帧”的语义延迟观测；`--csv` 逐控制周期记录真实状态、选中观测、轮速目标以及 C++ 控制器的前馈/反馈/饱和诊断。

**Windows 一键启动**：首次运行会自动创建项目内的 `.venv` 并安装依赖，之后直接打开查看器。

```powershell
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1
# 可选：使用 Phase-1 C++ 控制器（需要 PATH 中有 g++）
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1 -Controller cpp
```

**手动运行或无窗口实验**：

```bash
python3 -m pip install -r hal/sim/wheelleg/requirements.txt
python3 -m hal.sim.wheelleg --info
mkdir -p results
python3 -m hal.sim.wheelleg --seconds 5 --vx 0.2 --csv results/wheelleg.csv
python3 -m hal.sim.wheelleg --viewer
# 构建 C ABI 动态库并改用 C++ 控制器
make wheelleg-controller-lib
python3 -m hal.sim.wheelleg --controller cpp --seconds 5 --vx 0.2 --csv results/wheelleg_cpp.csv
# 重跑固定的 10 组 Phase-1 实验
python3 -m hal.sim.wheelleg.experiments --output results/wheelleg_phase1
```

默认的纯 Python 参考控制器只做站立和直线行驶；Phase-1 C++ 控制器同样只做站姿保持与直线速度控制，不包含转向、trot 或策略权重回放，也尚未接入 C 的 `kr_loop` 或真机执行器。模型选择理由、一致性边界和完整测试见[轮腿仿真说明](hal/sim/wheelleg/README.md)，10 组结果与验收边界见[Phase-1 基线实验](docs/experiments/wheelleg_phase1.md)。

Windows 下可直接运行真实 MuJoCo 测试脚本：先构建 DLL、检查依赖、运行故障注入回归和全部 10 组实验，再**默认打开 MuJoCo 窗口逐组播放轮腿机器人**。窗口左上角实时显示工况、目标速度、延迟、仿真计时、实测速度/倾角/最低高度和 PASS/FAIL；每组结束停留显示结果，然后自动进入下一组。`N` 在结果结束后切到下一组，`R` 从头重播，关闭窗口退出。服务器或 CI 可加 `-Headless` 只跑数据测试：

```powershell
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1
powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
```

如果项目 `.venv` 由 `uv` 创建且其 `pyvenv.cfg` 的 `home` 指向 `WindowsApps` 下的商店 Python 临时别名，脚本会在启动 `python.exe` 前自动改用同主次版本的稳定安装路径，避免第二个子进程偶发报 `Unable to create process using ...` 并以 101 退出。修复逻辑见 [wheelleg_venv.ps1](wheelleg_venv.ps1)，不会改系统 Python 或全局 PATH。

## 基准实验 · 观测延迟如何影响平衡

[小车倒立摆模型](hal/sim/cart.c) 从竖直静止状态开始，在第 1 秒受到 1 rad/s 的角速度扰动。实验保持控制器增益、5 ms 控制周期和 ±20 N 施力上限不变，仅改变观测延迟。倾角绝对值达到 30° 或仿真时间达到 7 秒时停止。

| 观测延迟 | 峰值倾角 | 停止时刻 | 结果 |
|---:|---:|---:|---|
| 0 ms | 4.256° | 7.000 s | 未达到倾倒阈值 |
| 40 ms | 6.109° | 7.000 s | 未达到倾倒阈值 |
| 80 ms | 30.209° | 1.653 s | 达到倾倒阈值 |

以下命令分别导出控制轨迹和主机唤醒记录。

```bash
mkdir -p results
./build/kairtos --delay-ms 40 --csv > results/control.csv
./build/timing --csv > results/wakeup.csv
```

在 40 ms 延迟组中，扰动发生于 1000 ms。控制器到 1040 ms 才首次读到受扰时的角速度，并请求 6.95 N 的水平力。此时摆杆已倾斜 2.33°，而控制器看到的倾角仍为 0°。

**测量范围**　表中数值来自固定步长仿真。`make timing` 独立测量 Linux 线程唤醒偏差。`make paced` 按主机时钟推进仿真，仍保持 1 ms 的模型步长。当前版本不会自动把主机抖动注入闭环，以上结果仅适用于给定模型和实验条件。

## 项目状态与路线

KaiRTOS 目前处于软件原型阶段。运行时采用单线程非抢占式调度，依赖 Linux 管理线程、内存和硬件资源，尚无硬实时保证。现有 C 设备接口仍使用小车水平力；轮腿机器人目前通过独立的 MuJoCo 仿真、16 维动作契约和 Phase-1 C++ 速度控制器验证，尚未接入 C 运行时和真机执行器。

后续工作围绕三个可验证的目标展开。

- **调度与控制协同**　引入任务计算开销和截止时间，在相同负载下比较不同调度策略的控制误差与逾期率。
- **时序回放**　将树莓派上的实测时序映射到仿真的观测到达与动作生效时刻，分别评估感知和执行延迟。
- **轮腿平台接入**　已完成原模型引入、MuJoCo 仿真与 Phase-1 速度控制基线；下一步补齐运动学、状态估计和轮腿统一接口，再定义实物 HAL、完成 STM32/CAN 离线报文与板端测试。

## 参与贡献

欢迎通过 Issue 提交可复现的实验结果、故障案例或接口提案。提交代码前请运行 `make check`。涉及性能的改动，请附上测试平台、负载、参数和对照结果。详见[贡献指南](CONTRIBUTING.md)。
