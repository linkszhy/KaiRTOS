# 轮腿机器人 MuJoCo 仿真

[首页](../../../README.md) · [仿真设备](../README.md) · [测试](../../../tests/README.md)

这里把 RC_WheelLeg 的 16 自由度轮腿机器人原样引入 KaiRTOS，并提供独立的 MuJoCo 闭环仿真。机器人的几何、质量、惯量、关节顺序与限位直接来自上游模型文件，不在本仓库重新建模。

![轮腿机器人 MuJoCo 渲染动图](../../../docs/wheelleg_sim.gif)

*动图为 MuJoCo 实际渲染：从默认站姿加速到 `0.20 m/s` 并直行；静态截图见 [wheelleg_sim.png](../../../docs/wheelleg_sim.png)。*

## 模型文件从哪里来

模型文件来自 `RC_WheelLeg-main.zip` 的训练目录：

```text
05_software/train/rc_mjlab/mjcf/
├─ scene.xml
├─ wheelleg.xml
└─ meshes/*.STL
```

本仓库保留同样的 `mjcf/` 结构，见 [mjcf 说明](mjcf/README.md)、[网格说明](mjcf/meshes/README.md) 和 [校验清单](mjcf/MANIFEST.json)。19 个文件逐字节复制，SHA-256 与源 ZIP 一致。

选择训练目录而不是 `real/sim2real*` 目录，是因为只有训练目录对应 18.0377 kg 的当前机器人。真机部署目录里的旧 MJCF 仍是 12.3 kg；上游旧工具中的 `ROBOT_MASS=12.3`、默认姿态 `0.666/-1.546` 也属于历史值。本仿真没有采用这些旧常量。

## 与上游保持一致的边界

| 项目 | 本仿真的取值 | 来源 |
|---|---|---|
| 机器人模型 | 原始 `scene.xml` / `wheelleg.xml` / 17 个 STL | 训练目录，逐字节保留 |
| 总质量 | `18.0377 kg` | 当前 MJCF 的惯量 |
| 模型维度 | `nq=23`、`nv=22`、`nu=16` | 1 个浮动基座 + 16 个转动关节 |
| 物理步长 | `0.002 s`（500 Hz） | 原始 `scene.xml` 的 `option` |
| 控制周期 | `0.02 s`（50 Hz） | 当前训练配置 |
| 腿部执行器 | 位置 PD，`Kp=50`、`Kd=1.5`、力矩限幅 `17 Nm` | 当前训练 / Sim2Sim 配置 |
| 轮部执行器 | 速度控制，`Kd=1.0`、力矩限幅 `17 Nm` | 当前训练 / Sim2Sim 配置 |
| 默认站姿 | 髋俯仰 `0.550 rad`、膝 `-1.125 rad`、机身高度 `0.42 m` | 当前 `robot_cfg.py` |
| 策略观测 | 53 维 | 当前 `env_cfgs.py` 的 actor 观测项 |
| 策略动作 | 16 维：12 个腿目标位置 + 4 个轮目标速度 | 当前训练 / 部署契约 |

原 MJCF 自带的 `general` 执行器控制含义与本仿真不同。上游训练和 `sim2sim/interface/mujoco_io.py` 都会在运行时重建执行器，本仿真采用相同的 `50/1.5/1.0` 配置；这不会改写磁盘上的 XML。当前 MJCF 的接触参数、网格、惯量和关节限位保持不变。

上游训练在 `env_cfgs.py` 中把物理步长设为 `0.005 s`，而 `scene.xml` 和 Sim2Sim 使用 `0.002 s`。本仿真保留模型文件自带的 `0.002 s`，没有在运行时覆盖模型选项。

动作和观测的顺序不是 MuJoCo 原始执行器数组顺序，而是当前训练契约：

```text
腿: FL(abduction, hip_pitch, knee), FR(...), RL(...), RR(...)  共 12
轮: FL, FR, RL, RR                                            共 4
```

[model.py](model.py) 中的 `policy_observation()` 按此顺序生成 53 维 actor 观测；[control.py](control.py) 中的 `PolicyActionMapper` 按训练配置先低通原始动作，再缩放并叠加默认站姿。`robot_cfg.py` 的动作缩放是外展 `0.125 rad`、其余腿关节 `0.25 rad`、轮 `5.0 rad/s`，低通截止频率为腿 `5 Hz`、轮 `15 Hz`。

## 安装与运行

依赖只有可选的 MuJoCo Python 绑定和 NumPy：

```bash
python3 -m pip install -r hal/sim/wheelleg/requirements.txt
```

查看从哪里加载了哪些模型、质量与执行器参数：

```bash
python3 -m hal.sim.wheelleg --info
```

无窗口运行并导出 CSV：

```bash
mkdir -p results
python3 -m hal.sim.wheelleg --seconds 5 --vx 0.2 --csv results/wheelleg.csv
```

改用 Phase-1 C++17 速度控制器。它通过稳定 C ABI 动态库接入，控制律、默认参数与构建边界见[控制器说明](../../../controllers/wheelleg/README.md)：

```bash
make wheelleg-controller-lib
python3 -m hal.sim.wheelleg --controller cpp --seconds 5 --vx 0.2 --csv results/wheelleg_cpp.csv
```

`--controller reference`（默认）仍使用下面的纯 Python 参考控制器；`--controller cpp` 使用 C++ 核心。若动态库不在默认的 `build/libwheelleg_velocity.so`，可用 `--library PATH` 指定。固定 10 组基线实验可直接重跑：

```bash
python3 -m hal.sim.wheelleg.experiments --output results/wheelleg_phase1
```

从头开始站立：

```bash
python3 -m hal.sim.wheelleg --seconds 5
```

查看器（`W`/`S` 前后速度 `±0.1 m/s`，`R` 重新初始站姿）：

```bash
python3 -m hal.sim.wheelleg --viewer
```

如果希望在仿真窗口中逐组观看正式实验，而不是只手动驾驶，可运行可视化测试：它会在同一个 MuJoCo 窗口里按 10 组 Phase-1 工况实时驱动轮腿，并在左上角 HUD 显示工况名、目标/实际速度、延迟、计时、倾角、最低高度和 PASS/FAIL。每组结果默认停留 1.5 s 后自动进入下一组；按 `N` 在当前组结果结束后跳到下一组，按 `R` 从头重播：

```bash
python3 -m hal.sim.wheelleg.visual_tests --dwell-s 1.5
```

Windows 下可以直接运行项目根目录的 [start_wheelleg.ps1](../../../start_wheelleg.ps1)。脚本首次运行会在项目内创建 `.venv` 并安装上面的依赖，之后只需再次运行脚本即可打开查看器：

```powershell
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1
```

该一键启动默认仍用 `reference`，不改变旧部署。需要加载 C++ 控制器时显式加 `-Controller cpp`；脚本会调用 [build_wheelleg_controller.ps1](../../../build_wheelleg_controller.ps1)，用 PATH 中的 `g++` 增量构建 `build/libwheelleg_velocity.dll`：

```powershell
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1 -Controller cpp
```

`--delay-ms 40` 可以把控制器使用的观测推迟 40 ms。历史查询采用“取不晚于目标时刻的最新帧”的语义，启动阶段目标时刻钳在 0，与小车实验一致。例如：

```bash
python3 -m hal.sim.wheelleg --seconds 3 --vx 0.2 --delay-ms 40 --csv results/wheelleg_d40.csv
```

默认参考控制器只做站立和直线行驶，不做转向或 trot：固定训练站姿，四个轮按 `vx / 0.10` 给速度目标。Phase-1 C++ 控制器在同一训练契约上增加车身速度反馈、校正量与轮速双重限幅、输入检查和诊断，仍只做直行速度控制；转向、trot 和神经网络回放留给后续接入 16 维动作接口的控制器。

## 代码入口

| 文件 | 作用 |
|---|---|
| [constants.py](constants.py) | 上游名称、站姿、关节/执行器顺序与控制契约常量 |
| [model.py](model.py) | 加载原 MJCF、配置训练执行器、重置、读取状态和 53 维观测 |
| [control.py](control.py) | 站立/直行参考控制器与策略动作缩放、低通映射 |
| [cpp_controller.py](cpp_controller.py) | 用 `ctypes` 加载 C ABI 动态库，把延迟观测的车身前进速度交给 C++，取回 16 维动作并保存诊断 |
| [simulation.py](simulation.py) | 500 Hz 物理循环、50 Hz 控制、观测历史、CSV 与查看器 |
| [experiments.py](experiments.py) | 固定 10 组 Phase-1 基线、验收判定和 CSV/JSON 汇总 |
| [visual_tests.py](visual_tests.py) | 在 MuJoCo 窗口里实时逐组播放 10 组实验，HUD 显示实时指标和 PASS/FAIL；状态机也可无窗口运行 |
| [__main__.py](__main__.py) | `python3 -m hal.sim.wheelleg` 命令行入口 |
| [../../../controllers/wheelleg/README.md](../../../controllers/wheelleg/README.md) | C++ 控制律、默认配置、C ABI 构建与动态库调用边界 |
| [requirements.txt](requirements.txt) | 可选仿真依赖 |

## 验证

```bash
make wheelleg-check
```

`make wheelleg-check` 会先构建动态库并运行 `make wheelleg-controller-test`：原生 C++ 测试覆盖前馈/反馈公式、校正限幅、轮速限幅、非法输入和 C ABI；Python 测试覆盖动态库加载、车身速度投影、异常输入、40 ms 延迟与逐周期 CSV 诊断。模型来源测试不依赖 MuJoCo，核对文件哈希、XML 结构、关节限位、执行器数量与质量。仿真测试在没有 MuJoCo 时打印 `SKIP` 并正常退出；安装依赖后检查编译后的总质量、执行器配置、默认姿态、53 维观测、动作映射、站立、前进、后退、观测延迟和最大年龄限制。

10 组固定实验的验收门槛与结果见 [Phase-1 基线实验](../../../docs/experiments/wheelleg_phase1.md)。它们仍然是名义 MuJoCo 仿真，不是硬件实测。

观测延迟验收要求每个稳态控制周期实际使用的观测年龄都等于按 `2 ms` 物理步长量化后的设定延迟，而不只是“不超过上限”；[验收回归测试](../../../tests/wheelleg_acceptance_test.py) 会注入“始终使用最新帧”故障确认它能被拒绝。`run_headless()` 在最后一个物理步之后也会把最终状态纳入峰值、最低高度和倾倒判定。Windows 下可用根目录的 [一键仿真测试脚本](../../../run_wheelleg_simulation_tests.ps1) 一次运行这些真实回归和全部 10 组实验，随后默认打开 MuJoCo 窗口实时逐组播放轮腿机器人并显示 HUD；`-Headless` 只跑无窗口数据测试。可视化状态机与正式无窗口实验的一致性由[可视化会话回归](../../../tests/wheelleg_visual_session_test.py)检查。

本地缺少 NumPy/MuJoCo 时测试仍可按旧约定打印 `SKIP`；设置 `KAIRTOS_REQUIRE_SIM_DEPS=1` 会把任何跳过变成非零失败。CI 会显式安装依赖、设置该变量并运行完整实验集，避免浅绿色的假通过。

若 `uv` 生成的 `.venv/pyvenv.cfg` 把 `home` 指向 `WindowsApps` 的商店 Python 别名，Windows 可能偶发报 `Unable to create process using ...` 并以 101 退出。一键脚本会自动把该路径修为同主次版本的稳定 Python 安装目录并验证，逻辑在 [wheelleg_venv.ps1](../../../wheelleg_venv.ps1)；无需手工删除或重建 `.venv`。

## 容易踩的坑

- 不要把 `hal/sim/wheelleg/mjcf/` 改成简化模型。改变质量、惯量、碰撞体或关节轴后，CSV 中的结果就不再能标为“上游模型”。
- 不要把旧 `12.3 kg` 或旧 `0.666/-1.546` 常量带回来。它们是 `mujoco_sim` 历史快照的参数，不是当前训练模型。
- 延迟只作用于观测历史，且仿真在 Python 中运行；新的 C++ 控制器经 C ABI 被 Python 调用，但尚未接入 C 的 `kr_loop`/调度器。`cpp_controller.py` 是仿真适配层，不是实物 HAL；STM32/CAN、动作生效延迟和策略推理仍是后续工作。
- 查看器需要可用的显示和 OpenGL。没有桌面的 Linux 环境请使用默认的无窗口模式；查看器启动失败不会影响无窗口仿真。
