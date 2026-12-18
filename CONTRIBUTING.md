# 参与 KaiRTOS 开发

[回到首页](README.md) · [选择首个任务](docs/team/README.md)

## 负责人首次建仓

压缩包只包含可跟踪的源文件。解压后先进入含 Makefile 的 kairtos 目录，避免把外层目录一并发布。在 GitHub 创建空仓库时可先选择私有，等团队确认公开范围和许可证后再考虑公开。

```bash
make check
git init -b main
git status --short
git add .
git diff --cached --stat
git commit -m "Add KaiRTOS runtime and simulated control loop"
```

已经初始化的仓库跳过 git init。先核对暂存文件，确认没有凭证、本地数据和不应公开的材料。远端为空时将下列 OWNER 替换为实际用户名或组织名。

```bash
git remote add origin https://github.com/OWNER/kairtos.git
git push -u origin main
```

有远端时先运行 `git remote -v`。若远端已有历史，先克隆到新目录，将代码复制进去并保留隐藏的 .github、.gitignore 和 .gitattributes，核对差异后提交。避免覆盖别人的提交。

## 组员第一次改代码

1. 克隆团队仓库，按 [新人入口](docs/start/README.md) 跑通基线。
2. 从 [首轮任务](docs/team/README.md) 挑一个，创建 Issue，写清验收例子和复核人。
3. 用下面的例子创建短分支。每个分支专注于一个行为，按实际内容修改路径和提交说明。

```bash
git switch main
git pull --ff-only
git switch -c feat/scheduler-phase
# 修改代码和测试后
make check
git diff
git add runtime/scheduler include/kairtos/runtime.h tests/test_runtime.c
git diff --cached
git commit -m "Support an optional task phase"
git push -u origin feat/scheduler-phase
```

4. 在 GitHub 打开 Pull Request（PR，合并请求），填好模板，附测试结果，请另一位组员复跑。合并前看 Actions 结果。若团队暂未启用 Actions，保留本地运行记录。

## 评审最关心的四件事

- 时间单位、坐标系或数据生命周期变了吗？跨模块接口改动要同时检查使用方。
- 空输入、容量边界、时钟错误和失败返回值有对应测试吗？
- 新增控制回调里是否引入了等待、日志写盘、堆分配？如有，解释理由并测量影响。
- 实验结论附有硬件、负载、参数和代码版本吗？功能回归不使用固定的 Linux 唤醒时间门槛。

## 代码习惯

运行时使用 C11，公共函数使用 kr_ 前缀，控制算法可以用 C++17。公共类型放 include/kairtos。命名携带单位，如 sampled_ms、force_N。建议新源码目录附中文 README，写清用途、输入输出、最小实验和失败情况。新增 .c 文件后要在 Makefile 中登记相应目标。
