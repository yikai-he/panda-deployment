# Panda 实机部署 · Lab-v3

[每日启动](docs/DAILY_STARTUP.md) · [首次配置](docs/LAB_SETUP_CN.md) · [实机操作与停机](docs/REAL_DEPLOYMENT_CN.md) · [任务手册](docs/LAB_V3_TASKS_CN.md)

4090 负责 L515 感知和 8 Hz 策略推理，Opti 负责本地授权和实机监督。七个任务支持离线检查，其中六个提供实机入口。SAC Expert 与确定性 BC 共用 39 维观测和同一套部署工具。

| 任务 | 主要观测 | 起始夹爪 | 实机入口 |
|---|---|---|---|
| reach | 方块 | 闭合 | 支持 |
| push_cuboid | 长方体 | 张开 | 支持 |
| button | 按钮帽 | 固定闭合，Base +X | 支持 |
| [window_open](docs/WINDOW_OPEN_CN.md) | 红标换算把手中心 | 张开，Jaw90 | 待现场验证 |
| [window_close](docs/WINDOW_CLOSE_CN.md) | 红标换算把手中心 | 张开，Jaw90 | 支持 |
| hammer | 整锤与钉盘 | 张开 | 支持 |
| push_cube | 方块 | 闭合 | 仅离线 |

**更新前先停稳并退出旧进程。** Button 初始化和独立回零固定使用 0.05，旧环境变量已移除。其他任务的转腕因子仍为 0.003。两端核对同一提交。此前发生过非预期多关节运动，实机仅使用[经过复核的启动流程](docs/LAB_V3_TASKS_CN.md#六个-expert-共用的启动入口)及项目修补版 SDK。现场确认、负载、净空与急停检查仍须逐次执行。

Window Open Push V3 3.072M 从全关开始，沿 Base +X 开窗，目标行程 130 mm。Window Close Push V3 4.096M 从 80 mm 开度开始关窗。Button R8 4.5056M 不再使用动态开度，测试 100/100 触发，其中 93 局过压。开窗权重仅在仿真中验证，现场接触前须重新复核。双机同步更新，禁止与旧版策略混用。

## 随 Git 同步的六个 SAC Expert

两台机器在停机后同步同一提交。4090 激活推理环境，在部署仓库根目录执行以下离线检查。无需连接硬件。

```bash
git pull --ff-only
conda activate metaworld
for task in reach push_cuboid window_open window_close button hammer; do
  ./scripts/panda_policy --task "$task" || break
done
```

每项应显示 `source=native_sac`、`inference_check=passed`，并指向 `experts/<任务>/best.pt`。首次加载会核对[权重摘要](experts/manifest.json)和训练契约。正式推理也默认使用同一份权重。命令行 `--checkpoint` 优先，其次是 `configs/local/tasks/<任务>.yaml` 中的 `artifact`，最后是仓库默认值。切换 SAC 和 BC 前请核对实际路径。

Push Cube 需另配策略。YOLO、FoundationPose、相机标定和现场限位仍需[单独准备](docs/GITHUB_SYNC.md)。离线检查不启动控制器或授权运动。

## 从离线检查开始

在仓库根目录运行。第一条列出任务，后两条分别检查本地模型和现场配置。缺少私有文件时检查会报告缺项。三条命令均不连接硬件。

```bash
./scripts/panda_policy --list
python3 scripts/check_lab_yolo.py
python3 scripts/lab_setup.py check --skip-policy
```

正常评估运行 **200 个控制器接纳的动作**。成功只更新统计，硬件安全停止、故障和授权上限独立生效。分析时同时核对 [评估完整性](docs/LAB_V3_TASKS_CN.md#实机步数上限与固定时域评估)和控制器停止记录。接口和离线检查通过不能代替现场验收。

正式评估先进行[授权前初始化](docs/LAB_V3_TASKS_CN.md#授权前初始化)，稳定后冻结目标并保存现场图。加 `--visualize` 可[实时查看目标与误差](docs/LAB_V3_TASKS_CN.md#实时目标显示)。核对通过后再启动发送端和授权。评估自动写入[实验日志](docs/LAB_V3_TASKS_CN.md#实验日志)。同一父目录下的 `summary.csv` 按回合汇总感知计分和控制器回执。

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
| 复核 L515 外参、TCP、限位 | [标定和预检](docs/LAB_SETUP_CN.md) |
| 检查 YOLO、FoundationPose、回放、Mock 和成功判据 | [感知与诊断](docs/LAB_PERCEPTION_CN.md) |
| 连接 ROS、只读预览、授权和停止 | [控制器与 ROS](docs/PANDA_HARDWARE_ROS.md) · [Franky 只读检查](docs/FRANKY_READONLY.md) |
| 独立硬件操作 | [控制参数](docs/CONTROLLER_CONFIGURATION_CN.md) · [运动测试](docs/MOTION_TEST_CN.md) · [Cartesian Home](docs/CARTESIAN_HOME_CN.md) |
| 理解数据流或追溯历史 | [当前架构](docs/architecture/README.md) |
