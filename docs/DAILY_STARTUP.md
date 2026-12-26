# 实验室日常启动

首次部署或换机先做[文件迁移](GITHUB_SYNC.md)与[标定和预检](LAB_SETUP_CN.md)。以下以 Reach 为例，在各机仓库根目录执行。当天只做诊断时，完成第 3 步即可退出。

## 1. 离线核对

两端核对提交号、工作区改动、任务和现场参数。4090 在感知环境中运行下列命令。使用真实策略时，将最后一条的 `--skip-policy` 换为 `--checkpoint` 和可信权重路径。

```bash
conda activate metaworld
python3 scripts/check_lab_yolo.py
python3 scripts/lab_setup.py check --role gpu --task reach --skip-policy
```

OptiPlex 运行 `/usr/bin/python3 scripts/lab_setup.py check --role controller --task reach`。处理所有缺项，按[实机操作第 1 至 3 节](REAL_DEPLOYMENT_CN.md)检查工具、净空、急停、夹爪反馈，启动 Master 和只读状态发布。

## 2. 验证状态流

4090 独立终端运行 `bash scripts/start_ros_reader.sh`，保持前台运行。确认 `/panda_hardware/state` 持续更新，Reader 和回合读取同一个私有状态目录。若状态缺失、时间戳异常或反馈不符，先检查[双机 ROS 设置](PANDA_HARDWARE_ROS.md)。

## 3. 无运动诊断

4090 在另一个已激活 metaworld 的终端运行。每次使用新的输出目录，同时只允许一个进程占用 L515。

```bash
python3 scripts/lab_perception.py --task reach --live configs/local/camera.yaml \
  --episode configs/local/episodes/reach.yaml --mock-policy \
  --limit 200 --output outputs/reach_mock01
```

核对 `frames.jsonl` 中的目标位置、TCP、跟踪状态和动作方向。`--limit 200` 限制相机帧数。Mock 只验证接口。用真实权重替换 `--mock-policy` 为 `--checkpoint /models/best.pt` 后，再按[控制器只读预览](LAB_V3_TASKS_CN.md#七任务控制器只读预览)验证候选目标。切换控制器前退出原节点。

## 4. 已验收任务的正式评估

结束诊断进程后按[启动与授权](PANDA_HARDWARE_ROS.md#启动与授权)操作。每回合新建推理会话、日志目录和授权。结束后核对停稳回执、`episode.json` 和 [评估指标](LAB_PERCEPTION_CN.md#基于观测的成功判定)，按[停机与交接](REAL_DEPLOYMENT_CN.md#7-停止与交接)退出。遇险立即执行现场急停流程。
