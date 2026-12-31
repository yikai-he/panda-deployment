# Panda 实机部署 · Lab

**[日常启动与停止](docs/DAILY_STARTUP.md)** · [配置索引](configs/README.md) · [首次配置](docs/LAB_SETUP_CN.md) · [实机操作与停机](docs/REAL_DEPLOYMENT_CN.md) · [任务手册](docs/LAB_TASKS_CN.md)

日常实验可用 `./tools/package_lab.sh --daily` 导出[轻量部署包](docs/GITHUB_SYNC.md#轻量部署包)。需要全部维护工具和图纸时省略 `--daily`。

4090 负责 L515 感知和 8 Hz 策略推理，Opti 负责本地授权和实机监督。七个任务支持离线检查，其中六个提供实机入口。SAC Expert 与确定性 BC 共用 39 维观测和同一套部署工具。

**双机同步更新**　任务系列统一称为 Lab。ROS 策略标识和内置配置路径已去掉 Lab 版本号，例如 `panda-reach-lab` 和 `builtin://lab/reach`。Opti 和 4090 必须切换到同一提交并重启相关进程。旧标识不能直接驱动新版控制器。训练契约和具体模型版本保持原值，见[同步说明](docs/GITHUB_SYNC.md)。

旧版任务执行、独立 XYZ、单次本机运动和交互复位已退役。外部脚本迁移见[控制器入口与兼容性](docs/architecture/LAB_CONTROLLER_PATHS_CN.md)。

| 任务 | 主要观测 | 起始夹爪 | 实机入口 |
|---|---|---|---|
| reach | 方块 | 闭合 | 支持 |
| push_cuboid | 长方体 | 张开 | 支持 |
| button | 按钮帽 | 固定闭合，Base +X | 支持 |
| [window_open](docs/TASK_SETUP_CN.md#window-open) | 红标换算把手中心 | 张开，Jaw90 | 待现场验证 |
| [window_close](docs/TASK_SETUP_CN.md#window-close) | 红标换算把手中心 | 张开，Jaw90 | 待现场验证 |
| hammer | 整锤与钉盘 | 张开 | 支持 |
| push_cube | 方块 | 闭合 | 仅离线 |

**更新前先停稳并退出旧进程。** 全部 Lab 实机任务和独立回零共用 0.05 转腕因子。策略流姿态偏差上限统一为 3°。两端核对同一提交。此前发生过非预期多关节运动，实机仅使用[日常启动流程](docs/DAILY_STARTUP.md)及项目修补版 SDK。现场确认、负载、净空与急停检查仍须逐次执行。

Window Open Push V3 3.072M 从全关开始，沿 Base +X 开窗，目标行程 130 mm。Window Close Push V3 4.096M 从 80 mm 开度开始关窗。Button R8 4.5056M 不再使用动态开度，测试 100/100 触发，其中 93 局过压。开窗权重仅在仿真中验证，现场接触前须重新复核。双机同步更新，禁止与旧版策略混用。

日常实机入口为 `scripts/lab`。维护工具、旧版感知和历史实验分别见[代码与工具](#代码与工具)。

## 随 Git 同步的六个 SAC Expert

两台机器在停机后同步同一提交。4090 激活推理环境，在部署仓库根目录执行以下离线检查。无需连接硬件。

```bash
git pull --ff-only
conda activate metaworld
for task in reach push_cuboid window_open window_close button hammer; do
  ./scripts/panda_policy --task "$task" || break
done
```

每项应显示 `source=native_sac`、`inference_check=passed`，并指向 `experts/<任务>/best.pt`。首次加载会核对[权重摘要](experts/manifest.json)和训练契约。`scripts/lab` 正式会话固定使用对应任务的随仓 Expert。预检会核对 `configs/tasks/<任务>.yaml` 的权重路径。旧的 `configs/local/tasks` 覆盖文件不生效。独立检查 SAC 或 BC 时，可向 `scripts/panda_policy` 显式传入 `--checkpoint`，仅对当次调用有效。

Push Cube 需另配策略。YOLO、FoundationPose、相机标定和现场限位仍需[单独准备](docs/GITHUB_SYNC.md)。离线检查不启动控制器或授权运动。

## 从离线检查开始

在仓库根目录运行。第一条列出任务，后两条分别检查本地模型和现场配置。缺少私有文件时检查会报告缺项。三条命令均不连接硬件。

```bash
./scripts/panda_policy --list
python3 maintenance/check_lab_yolo.py
python3 scripts/lab_setup.py check --skip-policy
```

六项实机任务默认最多接纳 **200 步**，首次确认成功后最多再接纳 10 步。固定 200 步对比实验需在 4090 启动策略时设置 `PANDA_FIXED_HORIZON=1`。保护停止、故障和授权上限始终生效。分析时同时核对 [评估完整性](docs/LAB_TASKS_CN.md#实机步数上限与固定时域评估)和控制器停止记录。接口和离线检查通过不能代替现场验收。

**与 P15 候选版的区别**　六个实机任务默认[单轮自动启动](docs/LAB_TASKS_CN.md#自动初始化与单轮预授权)。控制器启动时夹爪和 Home 可能立即运动。看到 Opti 等待新策略后，4090 启动同任务 `policy` 即表示允许执行一轮，READY 通过就可能运动，每次启动最多一轮。独立 `run` 和手动授权命令已退役。两台主机须同步更新后再实验。仅预演时必须在 Opti 的 **controller 命令**加 `--preview-ready`，并确认显示 `PREVIEW ONLY`。不要沿用旧版预演流程。

正式会话由 `scripts/lab` 管理 Reader 和发送端，自动启用[实时画面](docs/LAB_TASKS_CN.md#实时目标显示)。启动策略前完成现场核验。评估自动写入[实验日志](docs/LAB_TASKS_CN.md#实验日志)。同一父目录下的 `summary.csv` 按回合汇总感知计分和控制器回执。

## 代码与工具

- 日常操作从 [scripts/lab](scripts/lab) 进入。会话管理已从 `reach_session.py` 更名为 [lab_session.py](scripts/lab_session.py)，六个实机任务共用。原有 `./scripts/reach` 改为 `./scripts/lab reach`，包括 `./scripts/lab reach stop`。
- [tools/](tools/) 存放离线验证、评估、CAD 导出和 Reach 诊断工具。原有命令将脚本路径前缀从 `scripts/` 换为 `tools/`，参数不变。
- [legacy/](legacy/README.md) 收纳旧版感知、推理与回放。旧调度器只供 [dry_run_sac_control.py](legacy/dry_run_sac_control.py) 使用。Reach 目录格式权重仍由主包的 [lab_policy.py](src/panda_deployment/lab_policy.py) 加载。
- [maintenance/](maintenance/README.md) 存放维护工具。离线路线检查继续使用 `./scripts/panda_reset --dry-run`。外部 Python 调用见[模块迁移表](docs/architecture/README.md#p5-p8-and-p9-module-migration)。
- [offline_experiments/](offline_experiments/README.md) 存放历史实验与分析。实机启动无需运行这些实验。

## 按用途选择依赖

基础包只依赖 NumPy 和 PyYAML。Python 3.10+ 的新环境可按下表选择 [可选依赖](pyproject.toml)。现场已有的 ROS、SDK 和 CUDA 环境请保留，详见[两端环境](docs/LAB_SETUP_CN.md#两端环境)。

| 用途 | 所需依赖 |
|---|---|
| Opti 控制端源码导入、离线限位预检 | 系统 Python、NumPy 和 PyYAML。实机还需要 ROS1、Robotiq 和项目修补版 Franky |
| 4090 上检查 SAC 或 BC 权重 | `.[policy]` |
| 检查 YOLO 文件和 CAD 摘要 | 基础包 |
| RGB-D 图像处理、网格和可视化 | `.[vision]` |
| 4090 完整感知与推理 | `.[policy,vision,yolo]`，另配 FoundationPose、CUDA 扩展和 L515 专用 SDK |
| 开发机基础离线测试 | `.[test]`，含 OpenCV。运行策略测试时再加 `policy` |

## 开发机验证

在独立的 Python 3.10+ 环境中安装[基础依赖](pyproject.toml)并运行[离线测试](tests/README.md)。已有感知环境请先核对依赖版本。L515 现场使用指定的 SDK 路径，详见[相机配置](docs/LAB_SETUP_CN.md)。

```bash
python3 -m pip install -e '.[test]'
PANDA_GPU_REGRESSION=0 python3 -m pytest -ra
```

## 文档导航

| 操作 | 文档 |
|---|---|
| 换机或更新版本 | [双机同步与私有文件](docs/GITHUB_SYNC.md) · [模型文件与来源](models/README.md) |
| 摆放与现场复核 | [Reach、Button、开窗和关窗](docs/TASK_SETUP_CN.md) · [任务手册](docs/LAB_TASKS_CN.md) |
| 复核 L515 外参、TCP、限位 | [标定和预检](docs/LAB_SETUP_CN.md) |
| 检查 YOLO、FoundationPose、回放、Mock 和成功判据 | [感知与诊断](docs/LAB_PERCEPTION_CN.md) |
| 连接 ROS、只读预览、授权和停止 | [控制器与 ROS](docs/REAL_DEPLOYMENT_CN.md#3-状态发布与启动检查) · [Franky 只读检查](docs/FRANKY_READONLY.md) |
| 控制与停机 | [控制参数](docs/CONTROLLER_CONFIGURATION_CN.md) · [Cartesian Home](docs/CONTROLLER_CONFIGURATION_CN.md#cartesian-home-与转腕) · [末步停车审计](docs/FINAL_STOP_AUDIT_CN.md) |
| 历史资料 | [阶段报告与旧测试](offline_experiments/README.md) · [旧版感知和推理](legacy/README.md) · [旧配置模板](legacy/configs/) |
| 理解数据流或追溯历史 | [当前架构](docs/architecture/README.md) |
