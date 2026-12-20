# 原始 MJCF 与校验清单

[轮腿仿真说明](../README.md)

本目录是 `RC_WheelLeg-main.zip` 中训练工程 `05_software/train/rc_mjlab/mjcf/` 的逐字节副本：

- [scene.xml](scene.xml)：地面、灯光、纹理与 `include file="wheelleg.xml"`；物理步长 `0.002 s`。
- [wheelleg.xml](wheelleg.xml)：机器人本体、17 个网格引用、惯性、关节限位和 16 个执行器。
- [meshes](meshes/README.md)：17 个 STL 文件。
- [MANIFEST.json](MANIFEST.json)：源文件路径、每个文件的 SHA-256/字节数、编译事实和控制契约。

本目录不重新生成 XML，也不对质量、惯量、碰撞体、关节轴或限位做“近似”修改。`model.py` 在加载后只重置执行器参数，以匹配上游训练与 Sim2Sim 的控制语义。

目录选择了训练工程中的当前版本。`real/sim2real` 和 `real/sim2real_v2` 的同名文件总质量仍为 `12.3 kg`，不用于本仿真。详见 [轮腿仿真说明](../README.md) 的“模型文件从哪里来”。
