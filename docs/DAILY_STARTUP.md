# 实验室日常启动

本页覆盖 4090 侧。OptiPlex、控制权交接与回合间复位见[实机部署总流程](REAL_DEPLOYMENT_CN.md)。使用 L515 时显式传 `--camera l515`，从 lab.env 选择匹配的私有任务配置。

适用于实验室 GPU 主机上已安装 ROS1 Noetic 和 `metaworld`、已有模型与验收配置的
`panda-deployment` 工作副本。ROS、手动状态和纯感知模式均为
`inference_only`。ROS Reader 默认订阅 `/robot_cur_pose`。双机读取自有 Controller 时设置
`ROS_STATE_TOPIC="/panda_hardware/state"`。 [双机只读验收](PANDA_HARDWARE_ROS.md#双机只读状态验收)

## 首次配置

先获取代码并保留现场配置及资产。有 `configs/local/lab.env` 时沿用该文件。
在尚未配置的项目根目录运行以下命令，输入已验收 D455 YAML 的绝对路径。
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
  read -r -e -p '输入已验收 D455 感知 YAML 的绝对路径: ' live_cfg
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
消息，并启动 D455、感知和策略。直接运行会持续显示和录制。首次现场验收可先加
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
`--no-show` 可在没有桌面时录制。`--video-fps` 设置播放帧率，采集参数取自验收 YAML。
在 Terminal B 按 **Q**、**Esc**、关闭预览窗口或按 **Ctrl+C** 保存输出并退出。

## L515 私人配置

D455 继续读取 `LIVE_CFG`、`CAMERA_SERIAL` 和 `POLICY_CFG`，沿用 `metaworld` 内的
`pyrealsense2 2.56.5.9235`。原有 `width` 和 `height` 仍同时为两路流提供默认尺寸。
L515 使用同一 Conda Python 与 GPU 依赖，从已有 `l515-test` venv 直接加载
`pyrealsense2 2.54.2.5684` 的包目录。[D455 SDK](https://pypi.org/project/pyrealsense2/2.56.5.9235/) · [L515 SDK 与 CPython 3.11 wheel](https://pypi.org/project/pyrealsense2/2.54.2.5684/)

用现有 venv 的实际路径替换下面的占位符，打印需要填入 YAML 的包目录。

```bash
/path/to/l515-test/bin/python -c 'from pathlib import Path; import sysconfig; print(Path(sysconfig.get_path("platlib")) / "pyrealsense2")'
```

1. 在 `configs/local/` 创建独立的 `perception_l515.yaml`。可用已验收 D455 感知 YAML
   作为起点，保留模型、感知和采集以外的设置，将其中的 `live.camera` 映射换成
   L515 模板的映射。将 `sdk_package_dir` 填为上一步打印的包目录，并核对模型与 CAD 路径。
   Hardware Reset 默认关闭。确认允许中断指定 L515 的采集后，可仅在此 YAML 设置
   `startup_hardware_reset: true`。[L515 相机模板](../configs/realsense_l515.yaml)
2. 如果运行 `manual` 或 `ros`，从公开诊断模板创建独立的
   `configs/local/policy_l515_diagnostic.yaml`。将 `artifact` 改为已验收策略权重目录的绝对
   路径，将 `calibration.camera_frame` 改为 `l515_color_optical_frame`。保留
   `status: uncalibrated`、诊断用的单位阵 `T_base_camera` 和手动状态配置。
   L515 需要独立的现场外参标定记录，当前策略输出仅用于 `inference_only` 链路检查。
   [公开策略诊断模板](../configs/policy_push_cube_smoke.yaml)
3. 在已有 `configs/local/lab.env` 添加以下设置，把占位符换成实际值。
   `L515_CAMERA_SERIAL` 可包含 ASCII 字母和数字，至少有一个数字，并保留设备报告的
   大小写。`CAMERA_SERIAL` 仍填写 D455 的纯数字序列号。
   `L515_POLICY_CFG` 只在使用策略的模式中必需。

```bash
L515_LIVE_CFG="/path/to/project/configs/local/perception_l515.yaml"
L515_CAMERA_SERIAL="REPLACE_WITH_L515_SERIAL"
L515_POLICY_CFG="/path/to/project/configs/local/policy_l515_diagnostic.yaml"
```

完成相机验收后，先运行 200 帧纯感知。验收完整链路时，在另一个终端启动
`bash scripts/start_ros_reader.sh`，等 Reader 接收状态后再执行 ROS 模式。
退出当前进程后可以切回 D455。每次启动都建立独立的 Python 进程。

```bash
bash scripts/start_live_policy.sh --camera l515 --mode perception --max-frames 200
bash scripts/start_live_policy.sh --camera l515 --mode ros --max-frames 200
bash scripts/start_live_policy.sh --camera d455
```

## RealSense 启动验收

每次启动先等到连续 10 对有效 RGB-D 帧，再在同一相机会话中加载模型。默认每次尝试
等待有效帧最多 5 秒。超时后释放该会话，间隔 2.5 秒再试，最多 3 次。配置项位于验收
YAML 的 `live.camera`，可分别设置 `startup_warmup_frames`、`startup_frame_timeout_s`、
`startup_attempts` 和 `startup_retry_delay_s`。20 ms 同步阈值继续用于可比较的时间戳。

Hardware Reset 默认关闭。要启用，在项目根目录执行下列命令打开现有感知 YAML。

```bash
(
  set -e
  source configs/local/lab.env
  "${EDITOR:-vi}" "$LIVE_CFG"
)
```

在已有的 `live.camera` 映射中补齐或修改以下键，保留其余相机参数。通常启动脚本会
用 `lab.env` 的 `CAMERA_SERIAL` 覆盖 YAML 中的序列号。

```yaml
live:
  camera:
    startup_hardware_reset: true
    hardware_reset_max_attempts: 1
    hardware_reset_settle_s: 5.0
    hardware_reset_reconnect_timeout_s: 20.0
```

每轮启动只在一次 warm-up 超时且全程没有 SDK 帧组时考虑重置。脚本释放失败会话后
按明确配置的序列号找到唯一设备。默认重置请求提交后先等 5 秒，再用最多 20 秒
重新枚举。只有下一次 warm-up 通过才算恢复。重置也使用现有的启动尝试上限。提交失败
或指定设备未重新出现时退出。启用该选项前，请确认这台相机可以中断采集。

以下命令做 10 次独立相机启动测试。每轮为单独进程，只加载相机后端。普通失败会
记录并继续下一轮，Ctrl+C 可结束验收。测试结束时会显示成功率和报告目录。

```bash
(
  set -e -o pipefail
  umask 077
  source configs/local/lab.env
  camera=d455  # L515 验收改为 l515
  live_cfg=$LIVE_CFG
  serial=$CAMERA_SERIAL
  if [[ $camera == l515 ]]; then
    live_cfg=${L515_LIVE_CFG:?}
    serial=${L515_CAMERA_SERIAL:?}
  fi
  unset PYTHONPATH PYTHONHOME
  source "$CONDA_SH"
  conda activate "$CONDA_ENV"
  unset PYTHONPATH PYTHONHOME
  export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
  mkdir -p -- "$LAB_ROOT/results"
  report=$(mktemp -d "$LAB_ROOT/results/${camera}-startup.XXXXXXXX")
  printf '验收报告 %s\n' "$report"
  passed=0
  for run in {01..10}; do
    status=0
    "$CONDA_PREFIX/bin/python" scripts/check_realsense_startup.py \
      --camera "$camera" --config "$live_cfg" --serial "$serial" \
      > "$report/run-$run.json" 2> "$report/run-$run.log" || status=$?
    if [[ $status == 0 ]]; then
      passed=$((passed + 1))
      outcome=PASS
    elif [[ $status == 130 ]]; then
      exit 130
    else
      outcome=FAIL
    fi
    printf 'Run %s %s (exit %s)\n' "$run" "$outcome" "$status" | tee -a "$report/summary.txt"
    if [[ $run != 10 ]]; then sleep 2.5; fi
  done
  printf '成功率 %s/10 (%s%%)\n' "$passed" "$((passed * 10))" | tee -a "$report/summary.txt"
)
```

`summary.txt` 汇总每轮结果。各轮 JSON 的 `camera_startup` 记录 `attempt_count`、
`hardware_reset_count`、`hardware_resets` 和最终状态。日志分别写出 `Hardware reset requested`、
`Camera reconnected` 和 `Camera ready`。最后跑完整双终端流程，在 Terminal A 运行
`bash scripts/start_ros_reader.sh`，在 Terminal B 运行 `bash scripts/start_live_policy.sh --max-frames 200`。
检查 `live_metrics.json` 的 `camera_startup.status` 为 `ready`、`processed_frames` 为 200、
`fatal_error` 为 `null`，以及 ROS 和策略输出。可以用 JSON 的
`camera_startup.sdk` 和 `camera_startup.profile` 核对实际模块路径、版本、帧尺寸、畸变模型和深度单位。
[RealSense 帧校验与诊断说明](LIVE_PERCEPTION.md#direct-usb-realsense)

L515 的 300 对诊断在同一个会话中读取 warm-up 之后的帧。保持私人 YAML 中
`live.camera.enable_global_time` 未设置或为 `false`，先记录 SDK 默认行为，再为另一轮
诊断显式请求 Global Time。两份报告写入私有结果目录。

```bash
(
  set -e
  source configs/local/lab.env
  unset PYTHONPATH PYTHONHOME
  source "$CONDA_SH"
  conda activate "$CONDA_ENV"
  unset PYTHONPATH PYTHONHOME
  export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
  umask 077
  mkdir -p "$LAB_ROOT/results"
  report=$(mktemp -d "$LAB_ROOT/results/l515-clock.XXXXXXXX")
  printf '验收报告 %s\n' "$report"
  check=("$CONDA_PREFIX/bin/python" scripts/check_realsense_startup.py --camera l515
         --config "$L515_LIVE_CFG" --serial "$L515_CAMERA_SERIAL" --frames 300)
  "${check[@]}" >"$report/sdk-default.json" 2>"$report/sdk-default.log"
  "${check[@]}" --enable-global-time >"$report/global-time.json" 2>"$report/global-time.log"
)
```

先核对 `received` 和两路唯一帧数均为 300，以及 RGB、原始 Z16、对齐深度的尺寸分别为
`[720, 1280, 3]`、`[480, 640]`、`[720, 1280]`。再检查这几组时间戳字段。

- `camera_startup.global_time` 记录两路选项支持情况和是否写入成功。
  `camera_startup.warmup_timestamp_domain` 记录最后一对 warm-up 帧的实际时间域。
- `capture.timestamp_domains` 统计采集帧对的实际时间域。确认本次 Global Time 已生效，
  应看到采集的两路帧都实际报告 `global_time`。设备可能先返回 `hardware_clock`。
- `capture.sync_validation` 为 `verified` 时，300 对已接收帧全部参与了 20 ms 时间差
  检查。`partial` 或 `unverified` 表示有帧对的时差未经验证，数量见
  `unverified_pairs`。这类帧对不计入 `pairs_within_threshold`，所有帧都不可比较时，
  中位时差及最大时差为 `null`。

确认现场 Global Time 可用后，可在 L515 的私人 YAML 中设置
`live.camera.enable_global_time: true`，让日常启动也请求同一选项。空间对齐精度
与 Brown-Conrady 校正仍需用现场标靶和已知距离验证。

## L515 桌面平面验证

`scripts/check_l515_table_plane.py` 沿用 L515 私人 YAML 的 SDK、warm-up 和 Hardware Reset
设置，从同一会话取一帧。它将原始 Depth Optical Frame 的 Z16 通过 SDK 反投影为米制点云，
然后释放相机。脚本读取外参并将点云转到机器人基座，在终端报告平面数据，在图窗展示点云及基座
坐标轴。相机参数来自现有私人 YAML，历史外参文件以只读方式打开。 [SDK 点云实现](https://github.com/realsenseai/librealsense/blob/v2.54.2/src/proc/pointcloud.cpp#L22-L39)

先根据历史标定记录确认矩阵的光学帧、方向和平移单位。TXT 应包含单个按行排列的 3×4 或
4×4 数值矩阵。支持空白或逗号分隔、方括号、空行和 `#` 注释，也可将矩阵按行展开为
单行或单列的 12 或 16 个数值。带字段名的历史文件须先导出单个数值矩阵。
`base-from-depth` 表示历史文件把原始 Depth 点变到基座，反向文件用 `depth-from-base`。
历史文件使用 Color 光学帧时，选择 `base-from-color` 或 `color-from-base`，脚本会组合
当前 SDK 的 Depth 到 Color 光学变换。以下示例适用于以米保存的 `base-from-depth` 矩阵。

```bash
(
  set -e
  source configs/local/lab.env
  unset PYTHONPATH PYTHONHOME
  source "$CONDA_SH"
  conda activate "$CONDA_ENV"
  unset PYTHONPATH PYTHONHOME
  export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
  "$CONDA_PREFIX/bin/python" scripts/check_l515_table_plane.py \
    --config "$L515_LIVE_CFG" --serial "$L515_CAMERA_SERIAL" \
    --extrinsic /path/to/extrinsic_L515.txt --transform base-from-depth --translation-unit m
)
```

在原始深度预览图中框选一块或多块无遮挡桌面，避开机器人、立方体和桌边。每框选一块后按
Enter 或空格确认，按 Esc 完成选择。三维图窗使用 Matplotlib，基座 X、Y、Z 分别为红、绿、
蓝，绿色点为桌面拟合内点。已知原始深度图中的像素坐标时，可重复传入 `--roi X Y W H`，
并加 `--no-show` 在无桌面环境中输出 JSON。

报告包括基座原点 XY 和内点中心 XY 处的桌面高度、向上的单位法向量、与基座 XY 面的夹角、
内点残差和点数。默认 RANSAC 内点阈值为 3 mm，可通过 `--threshold-mm` 调整。桌面有倾角
时，应在同一 XY 位置比较两种方法的高度。若基座原点在 ROI 之外，该处高度由平面外推。
桌面结果可以检验倾角和法向偏移。完整外参还需要独立几何约束来检验平面内平移和绕法向旋转。

## 结果与复现

每次启动打印 `Results:` 后的独立结果目录，位于 `$LAB_ROOT/results`。正常结束后
可检查 `run.log`、`live_results.jsonl`、`live_metrics.json` 和启用录制时的
`live_tracking.mp4`。`live_metrics.json` 中的 `policy` 和 JSONL 中的 `policy.action`
可用于核对诊断推理，`video_frame_index` 对应视频帧号。

同目录的 `config.yaml` 是现有 CLI 保存的感知配置，`camera.yaml` 固定本次 D456
序列号。策略模式另存 `policy_config.yaml`，其 artifact 路径为绝对路径。ROS 模式
用现有 ROS 模板替换 `robot_state`，填入固定 IPC 路径，沿用手动 YAML 的变换、手动
Goal 和其他字段。硬件状态源使用模板中尚未测量验证的历史 TCP 偏移，日志标记为
`ee_offset`。旧 ROS 状态源沿用 `ee_proxy`。 [TCP 与 ROS 状态](ROS_STATE_ACQUISITION.md)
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
