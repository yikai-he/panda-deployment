> **Motion quarantine following unexpected multi-joint movement**
> Do not start a controller, reset, recover, or run an experiment. Earlier motion instructions are suspended.
> This patch blocks the lab controller and run commands and Home execution. It also blocks the shared open_robot connection, including state-only mode. It does not stop existing processes or interlock other clients.
> Follow the site incident procedure and preserve controller logs for review.

# Panda 实机部署 · Lab-v3

[每日启动](docs/DAILY_STARTUP.md) · [首次配置](docs/LAB_SETUP_CN.md) · [实机操作与停机](docs/REAL_DEPLOYMENT_CN.md) · [七任务运行手册](docs/LAB_V3_TASKS_CN.md)

七任务共用 L515 RGB-D、目标分割、位姿估计、39 维观测和 8 Hz 决策。4090 运行感知与推理，OptiPlex 负责硬件监督与本地授权。SAC Expert 和从 fm-state-replay 导出的确定性 BC GeneralPolicy 共用同一入口，实验室无需安装训练项目。

| 任务 | 观测对象 | 夹爪 |
|---|---|---|
| reach、push_cube | 方块 | 固定闭合 |
| push_cuboid、button | 长方体或按钮帽 | 策略控制 |
| window_open | 窗把手标记 | 固定闭合 |
| window_close | 窗把手标记 | 策略控制 |
| hammer | 整锤用 FoundationPose，钉盘用分割和对齐深度 | 策略控制，按实测开度计算 TCP |

**版本迁移** 以 ManiSkill 默认仿真为准。四个动态任务需要实测开度标定表和独立夹爪限位。Hammer 还要求已对齐的腕部起始姿态。请同步更新两台机器并核对[动态夹爪要求](docs/LAB_V3_TASKS_CN.md#hammer-动态夹爪)。

## 随 Git 同步的五个 SAC Expert

两台机器在停机后同步同一提交。4090 激活推理环境，在部署仓库根目录执行以下离线检查。无需连接硬件。

```bash
git pull --ff-only origin main
conda activate metaworld
for task in reach push_cuboid window_close button hammer; do
  ./scripts/panda_policy --task "$task" || break
done
```

每项应显示 `source=native_sac`、`inference_check=passed`，并指向 `experts/<任务>/best.pt`。首次加载会核对[权重摘要](experts/manifest.json)和训练契约。正式推理也默认使用同一份权重。命令行 `--checkpoint` 优先，其次是 `configs/local/tasks/<任务>.yaml` 中的 `artifact`，最后是仓库默认值。切换 SAC 和 BC 前请核对实际路径。

Push Cube 和 Window Open 需另配策略。YOLO、FoundationPose、相机标定和现场限位仍需[单独准备](docs/GITHUB_SYNC.md)。离线检查不启动控制器或授权运动。

## 从离线检查开始

在仓库根目录运行。第一条列出任务，后两条分别检查本地模型和现场配置。缺少私有文件时检查会报告缺项。三条命令均不连接硬件。

```bash
./scripts/panda_policy --list
python3 scripts/check_lab_yolo.py
python3 scripts/lab_setup.py check --skip-policy
```

正常评估运行 **200 个控制器接纳的动作**。成功只更新统计，硬件安全停止、故障和授权上限独立生效。分析时同时核对 [评估完整性](docs/LAB_V3_TASKS_CN.md#七任务固定时域评估)和控制器停止记录。接口和离线检查通过不能代替现场验收。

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
