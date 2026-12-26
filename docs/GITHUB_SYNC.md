# 双机同步与现场文件

先停止运动，确认现场静止并退出发送端和控制器。在开发机和两台实验室电脑的仓库根目录分别核对版本。

```bash
git status -sb
git rev-parse HEAD
git remote -v
```

先在开发机运行 `git ls-tree -r --name-only HEAD -- configs/lab_cad configs/lab_yolo_registry.json`，确认待部署提交包含六个 OBJ、manifest.json 和登记表。只同步已审核的提交。确认远端和分支、备份现场改动、工作区干净后，在跟踪 main 的目标机运行 `git pull --ff-only origin main`。再次比对提交和工作区。未提交或未推送的改动不会随 pull 到达目标机。

| 内容 | 同步方式 |
|---|---|
| 部署代码、[五个 SAC Expert](../experts/manifest.json)、任务模板、[CAD](../configs/lab_cad/manifest.json)、[YOLO 登记表](../configs/lab_yolo_registry.json) | 同一版本的 Git 仓库 |
| 4090 | 单独迁移 [六份权重](../models/README.md)、额外的 SAC 或 BC 单文件，单独迁移 `configs/local/foundationpose.yaml`，核实 FoundationPose 仓库、编译目录、两组权重和 SDK |
| 现场私有配置 | 分机备份 `configs/local/`。核对网络、路径、标定、目标、回合和限位，勿用模板覆盖实测值 |
| 日志和原始测量 | 现场保留并记录提交号、模型摘要和任务。不要加入 Git |

## 提交前检查

保留任务定义、配置模板、六个仿真 OBJ、YOLO 登记表和回归测试依赖的固定 CSV。实验图、其他权重、原始日志和现场实测文件留在本机。在 4090 上从 [Reader 模板](../configs/lab.env.example) 建立私有副本。已有 lab.env 不必覆盖。

```bash
git status --short --untracked-files=all
git ls-files -ci --exclude-standard
git diff --cached --stat
```

第二条命令列出已跟踪但命中忽略规则的文件。若发现模型或现场文件，先核实并从索引移除。提交前复核新增文件，确保本地测试依赖的公共模块都已包含。

按[现场预检](LAB_SETUP_CN.md)补齐缺项。两机分别检查不会自动比对 TCP 偏移或 Hammer 插值表，须核对一致。回到[日常启动](DAILY_STARTUP.md)重新做只读验证。
