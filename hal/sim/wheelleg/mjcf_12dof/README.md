# 12-DOF 轮腿派生模型

[轮腿仿真入口](../README.md) · [原始 16-DOF 模型清单](../mjcf/MANIFEST.json) · [C++ 本体描述](../../../../controllers/wheelleg/robot_config.hpp)

本目录是按减配示意图从上游 16-DOF 模型派生的**主动 12 自由度** MuJoCo 场景。它不是从零重新建模，也不是把原始资产改成另一份：原始 [mjcf](../mjcf/README.md) 中的 17 个 STL、场景和机器人 XML 继续逐字节保留，作为 16-DOF 参考和来源校验。

## 派生规则

- 保持全部 17 个有质量 link、质心、惯性、碰撞体和网格不变；整机质量仍为 `18.0377 kg`。
- 取消每条腿的**髋外展主动自由度**：删除四个 `*_hip_abduction_joint` 铰链。对应 hip abduction link 变为相对机身的固定连接，不再消耗主动自由度。
- 删除四个对应的 `<general>` 执行器；每条腿保留髋俯仰、膝关节，再加一个驱动轮。
- 主动关节从 `12 腿 + 4 轮 = 16` 变为 `8 腿 + 4 轮 = 12`。编译维数为 `nq=19`、`nv=18`、`nu=12`。
- `wheelleg_12dof.xml` 的 `meshdir` 指向 `../mjcf/meshes/`，不复制网格。

## 与代码的关系

- [robot_config.hpp](../../../../controllers/wheelleg/robot_config.hpp) 中的 `make_wheelleg_12dof_config()` 是主动关节顺序、范围、力矩、速度、默认站姿的单一来源；`make_wheelleg_16dof_config()` 仍保留原 16-DOF 参考描述。
- Python [model.py](../model.py) 默认加载本目录的 `scene.xml`；`WheelLegModel(profile="16dof_reference")` 显式加载原始 16-DOF 场景做对照。
- Python 对外仍返回稳定的旧 16 布局观测：12 个腿位置中四个固定外展位补 `0`，轮和活动腿数据照常给出。新统一 C++ 适配层会按 [constants.py](../constants.py) 的 `ACTIVE_16DOF_REFERENCE_INDICES` 提取 12 个主动量。

## 重新生成

```bash
python -m hal.sim.wheelleg.derive_12dof
```

派生文件只由原始 `../mjcf/wheelleg.xml` 与 `../mjcf/scene.xml` 生成，不要在派生 XML 里单独调质量或增益；修改需求应回到源模型或生成规则。
