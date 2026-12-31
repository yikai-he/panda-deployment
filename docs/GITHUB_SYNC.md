# 双机同步与现场文件

先停止运动，确认现场静止并退出发送端和控制器。在开发机和两台实验室电脑的仓库根目录分别核对版本。

```bash
git status -sb
git rev-parse HEAD
git remote -v
```

先在开发机运行 `git ls-tree -r --name-only HEAD -- configs/lab_cad configs/lab_yolo_registry.json`，确认待部署提交包含六个 OBJ、manifest.json 和登记表。只同步已审核的提交。确认远端和分支、备份现场改动、工作区干净后，在跟踪同一部署分支的目标机运行 `git pull --ff-only`。再次比对提交和工作区。未提交或未推送的改动不会随 pull 到达目标机。

| 内容 | 同步方式 |
|---|---|
| 部署代码、[六个 SAC Expert](../experts/manifest.json)、任务模板、[CAD](../configs/lab_cad/manifest.json)、[YOLO 登记表](../configs/lab_yolo_registry.json) | 同一版本的 Git 仓库 |
| 4090 | 单独迁移 [六份权重](../models/README.md)、额外的 SAC 或 BC 单文件，单独迁移 `configs/local/foundationpose.yaml`，核实 FoundationPose 仓库、编译目录、两组权重和 SDK |
| 现场私有配置 | 分机备份 `configs/local/`。核对网络、路径、标定、目标、回合和限位，勿用模板覆盖实测值 |
| 日志和原始测量 | 现场保留并记录提交号、模型摘要和任务。不要加入 Git |

## Lab 名称迁移

- [任务注册表](../src/panda_deployment/tasks/__init__.py) 中七个 ROS 策略标识的 `-lab-v3` 段改为 `-lab`。其余后缀标识具体权重和姿态，仍需匹配。旧 ID 没有兼容别名。复查历史原始日志时请使用记录该回合时的代码，避免改写日志。
- 日常命令 `./scripts/lab TASK ...` 保持不变。任务手册移至 [LAB_TASKS_CN.md](LAB_TASKS_CN.md)。使用独立 Reach 模板的脚本请更新为 [policy_reach_lab.example.yaml](../configs/policy_reach_lab.example.yaml)。目录式离线模型路径改为 `artifacts/panda-reach-lab` 和 `artifacts/panda-push-cube-lab`，旧版导出需使用新版工具重新生成。随仓六个 Expert 路径不变。
- 保留权重原始 schema、物理契约、训练包导入路径和 CAD 文件摘要。无需改写模型或修改现场实测标定。

## 提交前检查

保留任务定义、配置模板、六个仿真 OBJ、YOLO 登记表和回归测试依赖的固定 CSV。实验图、其他权重、原始日志和现场实测文件留在本机。在 4090 上从 [Reader 模板](../configs/lab.env.example) 建立私有副本。已有 lab.env 不必覆盖。

```bash
git status --short --untracked-files=all
git ls-files -ci --exclude-standard
git diff --cached --stat
```

第二条命令列出已跟踪但命中忽略规则的文件。若发现模型或现场文件，先核实并从索引移除。提交前复核新增文件，确保本地测试依赖的公共模块都已包含。

按[现场预检](LAB_SETUP_CN.md)补齐缺项。两机分别检查不会自动比对 TCP 偏移或 Hammer 插值表，须核对一致。回到[日常启动](DAILY_STARTUP.md)重新做只读验证。

## 轻量部署包

在 Linux 开发机的完整 Git 仓库使用 Bash、Git、tar 和 Python 3 打包。两种包都从当前 HEAD 读取已提交的文件，并排除 `configs/local/`。未提交的现场配置和模型需单独准备。

| 用途 | 命令 | 输出文件 |
|---|---|---|
| 日常实验 | `./tools/package_lab.sh --daily` | `dist/panda-lab-<短提交号>-daily.tar.gz` |
| 含全部维护资料 | `./tools/package_lab.sh` | `dist/panda-lab-<短提交号>.tar.gz` |

两种命令都可以在末尾追加输出目录。两种包都包含 Lab、六个 SAC Expert、CAD、配置模板、现场手册、标定与诊断工具、复位路线预检和 Push Cuboid 摆放图纸。需要独立 Home 回放、单轴或工作空间测试、历史维护文档和其他摆放图纸时，使用含全部维护资料的包。

将同一份压缩包复制到两台机器。各自在空目录用 `tar -xzf 包路径` 解压，进入包内目录，核对 `cat LAB_COMMIT` 与开发机 `git rev-parse HEAD` 一致。实验日志记录来源提交，包内后续修改无法用 Git 检测。

包内 Markdown 保留本地相对链接。指向未随包导出文件或目录的链接会改为 GitHub 上对应提交的地址。打包无需联网，打开这些外部链接需要网络、仓库访问权限和已推送的提交。测试、历史实验、旧版工具与配置、开发分析工具的命令仍需在完整仓库中运行。

现场文件按上表另行准备。保留原部署目录，核对新目录中的绝对路径、配置权限及 SDK 和模型位置。按[首次配置](LAB_SETUP_CN.md)完成现场检查后再用原有 Lab 命令。更新时重新导出并解压到新目录。已有 Git 工作区仍可沿用原同步流程。
