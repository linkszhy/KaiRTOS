# 测试入口与失败定位

[首页](../README.md) · [分工与首个 PR](../docs/team/README.md) · 主责 全员

先做模块验证，再做跨语言和系统验证。提交 PR 时请附命令、报错或通过摘要，以及新增的边界用例。

## 从哪里读

| 命令 | 测什么 |
|---|---|
| `make c-test` | [纯 C 测试](test_runtime.c)，调度次数、边界、历史覆盖、假设备失败、数值检查与停用 |
| `make all` 后运行 `python3 tests/system_test.py` | [系统测试](system_test.py)，仿真回归、CLI、时间戳、400 个主机样本 |
| `python3 tests/docs_test.py` | [文档检查](docs_test.py)，项目目录 README、相对链接和代码围栏 |
| `make check` | 合并运行上面所有检查 |
| `python3 tests/wheelleg_model_test.py` | [轮腿模型来源与结构测试](wheelleg_model_test.py)，核对哈希、XML、质量、关节与执行器，不需要 MuJoCo |
| `make wheelleg-check` | 额外运行[轮腿仿真测试](wheelleg_sim_test.py)；缺少可选依赖时打印 SKIP |

文档检查跳过生成目录 build、results、缓存和隐藏目录。不要在临时可见目录放个人数据。

## 动手验证

先执行 `make clean` 和 `make -j2 check`。在个人分支临时改错一个测试期望值，确认能定位到对应文件和行，再恢复并重跑。

## 容易踩的坑

测试需要 Python 默认模式，请勿加 -O 禁用断言。Linux 测试只检查数据一致性，避免让机器负载影响通过与否。真实设备、线程抢占和硬实时保证不在验证范围。

所有命令从项目根目录执行。
