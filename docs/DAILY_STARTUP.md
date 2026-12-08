# 实验室日常启动

适用于实验室 GPU 主机上已安装 ROS1 Noetic 和 `metaworld`、已有模型与验收配置的
`panda-deployment` 工作副本。ROS、手动状态和纯感知模式均为
`inference_only`。ROS Reader 只订阅 `/robot_cur_pose`。

## 首次配置

先获取代码并保留现场配置及资产。有 `configs/local/lab.env` 时沿用该文件。
在尚未配置的项目根目录运行以下命令，输入已验收 D456 YAML 的绝对路径。
有多份候选时，按验收记录确认文件。命令以私有权限创建配置，已有文件时停止。
[GitHub 首次迁移与更新](GITHUB_SYNC.md)

```bash
(
  set -e -o noclobber
  umask 077
  test -f configs/lab.env.example
  cfg=configs/local/lab.env
  if [[ -L configs/local || -e $cfg || -L $cfg ]]; then
    printf '请核对现有配置目录或配置文件 %s\n' "$cfg" >&2
    exit 1
  fi
  read -r -e -p '输入已验收 D456 感知 YAML 的绝对路径: ' live_cfg
  if [[ $live_cfg != /* || ! -f $live_cfg || ! -r $live_cfg ]]; then
    printf '需要可读取的绝对文件路径\n' >&2
    exit 1
  fi
  mkdir -p configs/local
  {
    sed '/^LIVE_CFG=/d' configs/lab.env.example
    printf '\nLIVE_CFG=%q\n' "$live_cfg"
  } > "$cfg"
)
```

`configs/local/lab.env` 由 Bash 加载且已被 Git 忽略。只保留自己维护、可信的内容。
打开刚创建的文件，填写 `LAB_ROOT`、`CONDA_SH`、`FOUNDATIONPOSE_REPO` 和
`CAMERA_SERIAL`，ROS 模式还需填写 `ROS_MASTER_URI` 和 `ROS_IP`。
核对 `ROS_SETUP` 与 `POLICY_CFG`，后者应指向已验收的手动状态策略 YAML。
`FOUNDATIONPOSE_REPO` 应指向现场已验收的 checkout。启动时核对感知 YAML，并检查
YOLO 权重、CAD 和 FoundationPose 预测器文件。
两个启动入口共用其中的 `ROS_STATE_DIR`，默认 `$LAB_ROOT/.runtime/panda-ros-state`。

如果 `mycpp` 在另一个 FoundationPose checkout 编译，在已有的 `configs/local/lab.env`
里添加 `FP_CPP_BUILD`，指向包含与当前 Conda Python 兼容的 `mycpp*.so` 的目录。
留空时使用 `$FOUNDATIONPOSE_REPO/mycpp/build`。可选的 `MAX_JOBS` 为正整数，限制
PyTorch CUDA 扩展通过 Ninja 编译时的并发数。

```bash
FP_CPP_BUILD="/path/to/compiled/FoundationPose/mycpp/build"
MAX_JOBS=2
```

## 双终端启动

Terminal A 以前台运行 Reader。脚本在干净的系统环境中加载 Noetic，检查 Master
和话题类型，再使用系统 Python 启动 Reader。ROS 本机日志写入私有运行目录下的
`ros-log/`。 [Noetic 日志实现](https://github.com/ros/ros_comm/blob/noetic-devel/tools/rosgraph/src/rosgraph/roslogging.py)

```bash
bash scripts/start_ros_reader.sh
```

Terminal B 初始化 `metaworld`，载入感知缓存设置，确认 Reader 已收到有效新鲜的
消息，并启动 D456、感知和策略。直接运行会持续显示和录制。首次现场验收可先加
`--max-frames 200`。

感知进程使用 `$LAB_ROOT/.cache/panda-deployment` 下现场已用的 PyTorch 扩展、Warp
内核和 Ultralytics 设置目录。 [PyTorch](https://github.com/pytorch/pytorch/blob/v2.4.1/torch/utils/cpp_extension.py) · [Warp](https://nvidia.github.io/warp/v1.18/user_guide/faq.html) · [Ultralytics](https://github.com/ultralytics/ultralytics/blob/main/ultralytics/utils/__init__.py)

脚本隔离 ROS Python 环境后设置 FoundationPose 和已编译扩展的搜索路径。在线进程
在初始化 FoundationPose 前导入并检查 `mycpp` 的文件来源和 `cluster_poses`，在终端及
`run.log` 中显示模块路径。部署使用已有 `mycpp` 构建。

```bash
bash scripts/start_live_policy.sh
```

```bash
bash scripts/start_live_policy.sh --max-frames 200
bash scripts/start_live_policy.sh --mode manual
bash scripts/start_live_policy.sh --mode perception
bash scripts/start_live_policy.sh --no-show
bash scripts/start_live_policy.sh --no-video --no-show
bash scripts/start_live_policy.sh --video-fps 30
bash scripts/start_live_policy.sh --help
```

`manual` 使用手动机器人状态，`perception` 仅运行感知。这两种模式只需 Terminal B。
`--no-show` 可在没有桌面时录制。`--video-fps` 设置播放帧率，D456 采集参数取自验收 YAML。
在 Terminal B 按 **Q**、**Esc**、关闭预览窗口或按 **Ctrl+C** 保存输出并退出。

## RealSense 启动验收

每次启动先等到连续 10 对有效 RGB-D 帧，再在同一相机会话中加载模型。默认每次尝试
等待有效帧最多 5 秒。超时后释放该会话，间隔 2.5 秒再试，最多 3 次。配置项位于验收
YAML 的 `live.camera`，可分别设置 `startup_warmup_frames`、`startup_frame_timeout_s`、
`startup_attempts` 和 `startup_retry_delay_s`。20 ms 同步阈值继续用于可比较的时间戳。

现场可先做四轮独立的纯感知启动，核对每轮是否处理满 60 帧，再做双终端 200 帧验收。

```bash
(
  set -e
  for run in 1 2 3 4; do
    printf '\nRealSense startup check %s/4\n' "$run"
    bash scripts/start_live_policy.sh --mode perception --max-frames 60 --no-show --no-video
    if [[ $run != 4 ]]; then sleep 2.5; fi
  done
)
```

每轮检查输出目录的 `run.log` 和 `live_metrics.json`，确认 `RealSense startup attempt`
有成功记录、`processed_frames` 为 60 且 `fatal_error` 为 `null`。如发生重试，查看
前一次的 `rejected` 计数及超时原因。 [RealSense 帧校验与诊断说明](LIVE_PERCEPTION.md#direct-usb-realsense)

## 结果与复现

每次启动打印 `Results:` 后的独立结果目录，位于 `$LAB_ROOT/results`。正常结束后
可检查 `run.log`、`live_results.jsonl`、`live_metrics.json` 和启用录制时的
`live_tracking.mp4`。`live_metrics.json` 中的 `policy` 和 JSONL 中的 `policy.action`
可用于核对诊断推理，`video_frame_index` 对应视频帧号。

同目录的 `config.yaml` 是现有 CLI 保存的感知配置，`camera.yaml` 固定本次 D456
序列号。策略模式另存 `policy_config.yaml`，其 artifact 路径为绝对路径。ROS 模式
用现有 ROS 模板替换 `robot_state`，填入固定 IPC 路径，沿用手动 YAML 的变换、手动
Goal 和其他字段。诊断标记为 `uncalibrated`、`ee_proxy` 和 `unverified`。
复跑时在项目根目录运行现有 `live_perception.py`，把这三份文件作为对应配置输入，
为 `--output` 指定新目录。ROS 配置需要当前 Reader，使用当时的新鲜状态。

## 停止、重启与排查

Terminal A 按 **Ctrl+C** 停止 Reader。原目录保留，运行中的 Terminal B 会在状态
无效时记录 `action: null`。在 Terminal A 再运行同一个启动命令即可用新会话恢复。
可在 JSONL 核对 `reader_session_id` 和 `history_reset_reason`，在 Metrics 核对
`policy.ros_state.reader_sessions`。更多字段见 [ROS1 状态说明](ROS_STATE_ACQUISITION.md)。

| 提示或现象 | 排查 |
| --- | --- |
| 缺少 `lab.env`、Conda 或 ROS setup 文件 | 按首次配置步骤确认文件和绝对路径。 |
| Master 不可访问或 `/robot_cur_pose` 类型错误 | 核对 `ROS_MASTER_URI`、`ROS_IP` 和网络。确认现有发布者正在发布 `std_msgs/Float32MultiArray`。 |
| `robot_state_unavailable`、`robot_state_stale` | 检查 Terminal A 的订阅提示，等有效消息到达后再启动 Terminal B。 |
| `ROS state Reader already running` | 同一目录已有 Reader 持锁。回到对应终端管理 Reader，保留 `reader.lock` 和 `latest.json`。 |
| IPC 路径或权限错误 | 选择当前用户拥有的本机私有目录。默认由 Reader 以 `0700` 创建，路径各级使用真实目录。 |
| 缺少资源或 FoundationPose 路径不符 | 查明报错路径，确认 `LIVE_CFG` 指向验收版本、私人 checkout 与其权重一致。 |
| `FoundationPose mycpp check failed` 或 `cluster_poses` 不可用 | 核对 `FP_CPP_BUILD` 指向现有扩展目录，确认扩展匹配当前 Conda Python，再查看终端输出中的实际模块路径。 |
| `RealSense startup failed after 3 attempts` | 查看每次尝试的拒绝类别与最长有效帧序列。`no_sdk_frame` 表示当次 SDK 轮询未返回帧组。 |
| OpenCV 显示失败 | 检查实验室桌面会话，或使用 `--no-show`。 |

可在项目根目录通过已有只读 CLI 检查本机快照。

```bash
(
  source configs/local/lab.env
  /usr/bin/python3 scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" --inspect
)
```
