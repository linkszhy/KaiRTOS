# 轮腿速度控制器 · Phase 1 基线

[控制器入口](../README.md) · [仿真适配说明](../../hal/sim/wheelleg/README.md) · [实验记录](../../docs/experiments/wheelleg_phase1.md)

这里是 `KaiRTOS WheelLeg Controller v0.1` 的 C++17 速度控制基线，实现 P8 的默认站姿保持、车身速度闭环、轮速前馈、输出限幅、非法输入检测、仿真适配、自动化测试和逐周期数据记录。算法不依赖 Python 或 MuJoCo，仿真和未来真机必须共用这一份控制律。

## 文件与边界

| 文件 | 作用 |
|---|---|
| [velocity.hpp](velocity.hpp) | `Config`、`Observation`、`Action`、`Diagnostics` 与无异常 C++ 入口 |
| [velocity.cpp](velocity.cpp) | 默认参数、校验、前馈 + 比例反馈、限幅和诊断计算 |
| [velocity_c_api.cpp](velocity_c_api.cpp) | C ABI 转换层，只拷贝普通结构体，不分配内存、不阻塞、不抛异常 |
| [wheelleg_velocity.h](../../include/kairtos/wheelleg_velocity.h) | Python `ctypes` 与未来固件使用的稳定 C ABI |
| [velocity.mk](velocity.mk) | 动态库和原生测试的构建规则，由根目录 Makefile 包含 |

仿真侧由 [cpp_controller.py](../../hal/sim/wheelleg/cpp_controller.py) 加载 `build/libwheelleg_velocity.so`（Windows 本地为同名 `.dll`）。真机 C++ 程序以后可以直接包含 [velocity.hpp](velocity.hpp) 并编译 `velocity.cpp`，省去动态库和 Python；本阶段尚未实现 STM32/CAN 真机 HAL。

## 控制律

每个控制周期的计算顺序固定如下，全部采用 SI 单位：

```text
feedforward_rad_s  = target_vx_mps / radius_m
error_mps          = target_vx_mps - observed_vx_mps
feedback_rad_s     = clamp(kp * error_mps, -correction_limit_rad_s, +correction_limit_rad_s)
wheel_command      = clamp(feedforward_rad_s + feedback_rad_s, -wheel_limit_rad_s, +wheel_limit_rad_s)
leg_target[0..11]  = stance_rad[0..11]
wheel_target[0..3] = wheel_command
```

先限制反馈单独能提供的修正量，再限制最终轮速目标；负 Kp、负校正上限、非正轮半径或轮速上限都不是合法配置。`kp = 0` 且 `correction_limit_rad_s = 0` 是允许的纯前馈消融配置。

默认参数与现有训练模型一致：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `radius_m` | `0.10 m` | 轮半径，前馈把车身速度换成轮角速度 |
| `kp` | `2.0 (rad/s)/(m/s)` | 外环车身速度比例增益，不是执行器 Kd |
| `correction_limit_rad_s` | `2.0 rad/s` | 反馈对前馈的最大修正幅度 |
| `wheel_limit_rad_s` | `13.0 rad/s` | 最终轮速目标的上下限 |
| `stance_rad[12]` | `(0, 0.550, -1.125) × 4` | FL、FR、RL、RR 的默认站姿，顺序与训练契约一致 |

`compute()` 是最简入口；`evaluate()` 可额外返回前馈、限幅后的反馈、限幅前轮速和最终轮是否饱和。任何校验或中间运算失败时返回 `false`，不修改调用者传入的动作或诊断量。C ABI 使用非零状态码报告配置、观测、目标、空指针或数值溢出错误；Python 适配层把它转成可定位的异常。

## 输入、输出与仿真适配

内部 `Observation` 目前只有车身前进速度 `vx_mps`。仿真适配层读取的是历史队列选中的延迟观测，并按偏航角把世界系线速度投影到车身 x 轴：

```text
vx_forward = cos(yaw_rad) * world_vx + sin(yaw_rad) * world_vy
```

`Action.leg_rad[12]` 始终使用配置站姿，`Action.wheel_rad_s[4]` 暂为四个轮相同的直行目标。转向、trot、关节反馈和状态估计不在 Phase 1 中，后续扩展观测时应保持运动学/估计与这一速度控制层分离。

## 构建、运行与验证

在 Linux/WSL 项目根目录：

```bash
make wheelleg-controller-lib       # build/libwheelleg_velocity.so
make wheelleg-controller-test      # 原生 C++/C ABI 测试 + Python/ctypes 集成测试
python3 -m hal.sim.wheelleg --controller cpp --seconds 3 --vx 0.2 --csv results/wheelleg_cpp.csv
```

Windows 本地可用 [build_wheelleg_controller.ps1](../../build_wheelleg_controller.ps1) 生成 DLL；[start_wheelleg.ps1](../../start_wheelleg.ps1) 默认仍使用旧的 `reference` 后端，只有显式传入 `-Controller cpp` 才会构建并加载 C++ 控制器，因此不破坏原来的启动方式。

```powershell
powershell -ExecutionPolicy Bypass -File .\build_wheelleg_controller.ps1
powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1 -Controller cpp
```

逐周期 CSV 的旧 18 列保持顺序不变，末尾追加真值车身速度、目标速度、实际使用的延迟观测速度、前馈、反馈、限幅前轮速与饱和标志。Phase-1 的固定 10 组实验、验收门槛和结果见[实验记录](../../docs/experiments/wheelleg_phase1.md)。

## 容易踩的坑

- 不要把 `kp` 当成轮执行器内部的 `Kd`；这里是外环车身速度反馈。
- 不要绕过 C++ 核心在 Python 里重写一份公式，否则仿真与真机可能悄悄分叉。
- 不要把旧版纯 Python `StanceDriveController` 删掉；它保留为回归对照，CLI 默认后端也仍是它。
- 80 ms 延迟在给定名义仿真中仍能 UPRIGHT，不等于真机或所有路面上都稳定。
