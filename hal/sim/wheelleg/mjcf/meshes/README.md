# 机器人网格文件

[MJCF 说明](../README.md)

本目录包含 17 个与上游完全一致的 STL 网格：

- `base_link.STL`：机身。
- `fl_*`、`fr_*`、`rl_*`、`rr_*`：每条腿的髋外展、髋俯仰、膝关节和轮子，各 4 个。

`wheelleg.xml` 通过 `meshdir="meshes/"` 引用这些文件。不要单独替换某个网格来“修正”显示效果；质量与惯量已经写在 MJCF 中，替换几何会破坏建模一致性。每个文件的 SHA-256 和字节数记录在 [MANIFEST.json](../MANIFEST.json)，`tests/wheelleg_model_test.py` 会逐一核对。
