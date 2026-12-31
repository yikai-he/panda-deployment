# 实验室离线与 USB 感知快速开始

> 旧版工具资料，保留用于回放与兼容性检查。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

本页用于感知与推理验收。实机启动、动作测试和复位请从[实机部署总流程](../../docs/REAL_DEPLOYMENT_CN.md)进入。

## 迁移与环境

首次获取代码时保留现有实验室项目和资产，核验后切换到私有 GitHub 工作副本。
[首次迁移与日常更新](../../docs/GITHUB_SYNC.md)

Lab 日常启动见 [日常启动](../../docs/DAILY_STARTUP.md)。下列环境命令用于
在实验室主机上手动运行离线验收。先按日常启动文档建立或复用个人配置，再从项目根目录执行。

```bash
source configs/local/lab.env
source "$CONDA_SH"
conda activate "$CONDA_ENV"
unset PYTHONHOME
export PYTHONPATH="${FP_CPP_BUILD:-$FOUNDATIONPOSE_REPO/mycpp/build}:$FOUNDATIONPOSE_REPO"
if [[ -n ${MAX_JOBS:-} ]]; then export MAX_JOBS; fi
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export TORCH_EXTENSIONS_DIR="$LAB_ROOT/.cache/panda-deployment/torch-cu121-sm89"
export WARP_CACHE_PATH="$LAB_ROOT/.cache/panda-deployment/warp-sm89"
export YOLO_CONFIG_DIR="$LAB_ROOT/.cache/panda-deployment/ultralytics"
mkdir -p "$TORCH_EXTENSIONS_DIR" "$WARP_CACHE_PATH" "$YOLO_CONFIG_DIR"
set -o pipefail
nvidia-smi
python -m pip check
export EPISODE="$LAB_ROOT/data/task1/episode_000"
```

使用与现场驱动兼容的 Warp 构建，并复用通过预检的 PyTorch、CUDA 和 NumPy 环境。
[Warp 驱动要求](https://nvidia.github.io/warp/v1.18/user_guide/compatibility.html)

## 离线验收

一条命令依次检查真实 PyTorch CUDA、PyTorch3D KNN、NVDiffRast rasterization、FoundationPose 的 `mycpp` 和 Warp CUDA 深度滤波、预测器权重、CAD 尺寸与真实 YOLO 掩膜，然后调用现有回放 CLI。对已对齐到彩色网格且有非零 `plumb_bob` 畸变的归档，在该次输出目录内按同一套映射校正 RGB、depth 和已有 mask，并在可用时导入 `timestamps.csv`。像素映射保持原 K，深度和 mask 使用最近邻，源文件保留。使用其它数据时通过 `--input` 传入实际路径，事先确认标定、配对、单位和对齐。首次排查可加 `--preflight-only` 跳过全量回放。

```bash
python tools/validate_lab_perception.py --config "$LIVE_CFG" --input "$EPISODE" \
  --output-root "$LAB_ROOT/results" --save-visualization
```

终端输出唯一结果目录。查看 `run.log`、`yolo_mask.png` 和 `replay/{metrics.json,poses.npy,poses.csv,reproducibility_manifest.json}`。打开 `replay/tracking.mp4` 查看帧状态。如果一帧也未注册、从未进入有效跟踪或输出帧数与源数据不符，命令会返回失败。通过后检查有效率、漂移及恢复，必要时使用 `tools/render_pose_overlays.py`。绘制 CAD 时，与本次结果对应的输入是输出目录内的 `prepared_episode`（生成时），否则是原始记录目录。

## RealSense USB 验收

用日常启动脚本的 `--mode perception --max-frames 200` 做 D456 感知验收。
使用 `--mode manual --max-frames 200` 验收从 D456 到手动状态策略的完整链路。
在 `Results:` 所指目录核对有效位姿数、有效动作、录像和日志。
[启动参数和输出位置](../../docs/DAILY_STARTUP.md)

## Policy inference

按环境章节激活 `metaworld`，确认 `$LIVE_CFG` 是验收过的配置。离线验收及在线推理共用它的 FoundationPose 路径和模型配置。沿用现场已有的部署 artifact。 [Policy 部署资产](POLICY_INFERENCE.md#同步到实验室)

```bash
export PROJECT="$PWD"
set -o pipefail
export POLICY_ARTIFACT="$PROJECT/artifacts/panda-push-cube-1000448"
PYTHONPATH="$PROJECT/src" python - <<'PY'
import os
from pathlib import Path
import cv2, numpy as np, torch
from panda_deployment.lab_policy import CubePolicy, PARITY_TOLERANCE, sha256_file

path = Path(os.environ["POLICY_ARTIFACT"])
actor = CubePolicy(path)
assert sha256_file(path / "parity.npz") == actor.metadata["parity_sha256"]
with np.load(path / "parity.npz", allow_pickle=False) as data:
    actions = np.stack([actor.act(obs) for obs in data["observations"]])
    error = np.abs(actions - data["native_actions"])
    assert float(error.max()) <= PARITY_TOLERANCE
print("PyTorch", torch.__version__, "CUDA available", torch.cuda.is_available(),
      "OpenCV", cv2.__version__, "Policy parity", float(error.max()), float(error.mean()))
PY
```

为本次实验单独创建文件。以下 TCP、gripper 和 goal 都以训练的 policy world 为坐标系，位置单位是米。根据本次诊断修改手动值。相机测试外参显式为单位阵，记录为 `uncalibrated`。示例使用仿真的基座变换和中心对齐的 40 mm CAD。

```bash
mkdir -p configs/local "$LAB_ROOT/results"
export POLICY_RUN_CFG_DIR=$(mktemp -d "$PROJECT/configs/local/push-cube.XXXXXXXX")
export POLICY_CFG="$POLICY_RUN_CFG_DIR/policy.yaml"
python - <<'PY'
import os
from pathlib import Path
import yaml

cfg = yaml.safe_load(Path("legacy/configs/policy_push_cube_smoke.yaml").read_text())
cfg["artifact"] = os.environ["POLICY_ARTIFACT"]
cfg["robot_state"].update(tcp_m=[0.0, 0.60, 0.20], gripper_opening_ratio=0.60)
cfg["goal"]["position_m"] = [0.0, 0.80, 0.02]
cfg["calibration"].update(status="uncalibrated", T_base_camera=[
    [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]
])
Path(os.environ["POLICY_CFG"]).write_text(yaml.safe_dump(cfg, sort_keys=False))
PY
cat "$POLICY_CFG"
```

离线命令复用 GPU 预检、资产检查、原始归档校正及全量回放。在终端打印的独立输出目录下查看 `run.log` 和 `replay/{metrics.json,policy_results.jsonl,poses.csv}`。若已经保存这套数据的 `prepared_episode`，也可以直接用 `replay_perception.py --input /path/to/prepared_episode --config "$LIVE_CFG" --output /path/to/new/replay --policy-config "$POLICY_CFG"`。

```bash
export EPISODE="$LAB_ROOT/data/task1/episode_000"
export POLICY_OFFLINE_ROOT=$(mktemp -d "$LAB_ROOT/results/push-cube-offline.XXXXXXXX")
python tools/validate_lab_perception.py --config "$LIVE_CFG" --input "$EPISODE" \
  --output-root "$POLICY_OFFLINE_ROOT" --policy-config "$POLICY_CFG"
OFFLINE_JSONL=$(find "$POLICY_OFFLINE_ROOT" -name policy_results.jsonl -print -quit)
```

以下命令从离线 JSONL 各显示一条具有有效动作的记录和一条失败记录（存在时）。
可把参数换成日常启动输出目录中的 `live_results.jsonl`，视频帧号从零开始，与同一
JSONL 行对应。策略推理间隔受当前处理吞吐影响，训练的 20 Hz 是另一个时钟。

```bash
python - "$OFFLINE_JSONL" <<'PYLOG'
import json, sys

shown = set()
with open(sys.argv[1]) as rows:
    for line in rows:
        row = json.loads(line)
        p = row["policy"]
        valid = p["action_valid"]
        if valid not in shown:
            print(row["frame_number"], row.get("video_frame_index"), json.dumps(p))
            shown.add(valid)
        if len(shown) == 2:
            break
PYLOG
```

## 在线 ROS1 机器人状态

[双终端启动与 200 帧验收](../../docs/DAILY_STARTUP.md) ·
[状态接口与诊断字段](../../docs/ROS_STATE_ACQUISITION.md#数据流)

## 位置估计 Shadow Mode

默认关闭。现场沿用现有感知配置、相机覆盖和 ROS1 Reader。启用时只增加
独立的 `state_estimation.jsonl`，内含原始测量状态、XYZ 估计、速度、协方差、
预测年龄及拒绝原因。它只用于诊断，策略继续使用原有观测和动作门控。
初次对照可用录制回放，再使用现有在线验收函数。

```bash
KF_CFG=legacy/configs/state_estimation_shadow.yaml
python tools/validate_lab_perception.py --config "$LIVE_CFG" --input "$EPISODE" \
  --output-root "$LAB_ROOT/results" --state-estimation-config "$KF_CFG"
bash legacy/start_live_policy.sh --mode perception --max-frames 200 --state-estimation-config "$KF_CFG"
bash legacy/start_live_policy.sh --max-frames 200 --state-estimation-config "$KF_CFG"
```

离线验收的日志位于本次目录的 `replay/state_estimation.jsonl`。在线查看
终端 `Results:` 指向的目录中的 `state_estimation.jsonl`。
仅比较已有结果时，直接把上述日志传给 `tools/evaluate_state_estimation.py`
的 `--input`，使用新的 `--output`。可用带真值的合成实验先核验模型及门控。
[时间戳、配置与实验说明](../../docs/LAB_PERCEPTION_CN.md)
