# Panda Deployment — 实验室启动手册（GitHub 同步版）

更新：2026-12-08 ｜ 适用：实验室 RTX 4090 已完成软件、驱动及模型安装的环境。

> **个人现场使用文档，不要提交到 Public GitHub 仓库。** 本文包含实验室内网地址、机器路径与设备序列号。公开仓库中的 `configs/lab.env.example` 应继续保持脱敏。
>
> 当前仅支持 `inference_only`。相机外参仍为 `uncalibrated`，真实 EE 位置仅作为未验证的 `ee_proxy`，Goal 为手动配置。Action 只用于显示、记录和诊断，不能发送给机器人。不要启动、停止或修改实验室现有机器人控制器，也不要运行此前提供的控制器参考脚本（其初始化会驱动机器人）。

## 0. 每天到实验室时直接执行什么？

**如果已经完成第 2–3 节的 GitHub 迁移与一次性配置，只需要本节。** 不必重复安装、配置环境变量、复制 ROS IPC 路径或手动生成 YAML。

启动前：确认设备使用权限，控制电脑在线，D456 已接入，自己的旧程序已停止、相机和 GPU 可用。初次验收保持机器人静止，将红色立方体放在相机视野中，尽量移除纸盒等无关背景物体。

### 0.1 更新代码（停止自己的旧 Reader 和推理程序后执行）

```bash
cd /home/yxt/thesis/yikai/panda-deployment
git status --short --branch
git pull --ff-only
git log -1 --oneline
```

若存在未提交的 tracked 修改、冲突或拉取失败，先检查，不要执行强制覆盖或清理命令。实验室只负责验收，日常源代码开发在个人电脑进行。

### 0.2 Terminal A：启动只读 ROS State Reader

新开 Bash Terminal，直接执行（不需要手动激活 Conda 或 source ROS）：

```bash
cd /home/yxt/thesis/yikai/panda-deployment
bash scripts/start_ros_reader.sh
```

Reader 前台运行。保持 Terminal A 打开，等到正常订阅 `/robot_cur_pose` 并收到有效状态后再执行 B。

### 0.3 Terminal B：启动完整实时推理

另开一个可访问桌面显示环境的 Bash Terminal：

```bash
cd /home/yxt/thesis/yikai/panda-deployment
bash scripts/start_live_policy.sh
```

首次迁移后的验收建议改用（与上条二选一）：

```bash
bash scripts/start_live_policy.sh --max-frames 200
```

默认开启 ROS 状态、FoundationPose、真实 Policy、GUI 和 MP4 录制。脚本自动打印 `Results:` 后的本次输出目录。每次运行创建独立目录，不覆盖旧实验。

### 0.4 结束实验

1. Terminal B：按 Q、Esc、关闭窗口或 Ctrl+C，等程序完成文件保存。
2. 查看 `live_metrics.json` 和录像（第 5 节）。
3. Terminal A：Ctrl+C 停止自己的 Reader。

不需要删除 IPC 目录或重新设置环境变量。不要停止共享 ROS Master 或 `/robot_controller`。

## 1. 已知现场环境与路径（用于首次配置、排错）

| 项目 | 历史现场验收值 |
|---|---|
| GPU 电脑 / 用户 | `4090` / `yxt` |
| 系统 | Ubuntu 20.04.6 LTS，RTX 4090 24 GB，驱动 545.29.06 |
| 工作区 `LAB_ROOT` | `/home/yxt/thesis/yikai` |
| 项目 | `/home/yxt/thesis/yikai/panda-deployment` |
| 公开 GitHub | `https://github.com/yikai-he/panda-deployment.git` |
| 首次发布提交 | `41f31643bff9d6e9fff195180ceef0d3ea07bf0c`（不是日常更新的固定版本） |
| Conda 初始化 | `/home/yxt/miniforge3/etc/profile.d/conda.sh` |
| Conda 环境 | `metaworld`，Python 3.11，PyTorch 2.4.1+cu121 |
| 其他已装依赖 | NumPy 1.26.4，Warp 1.18.0+cu12，NVDiffRast 0.3.3，PyTorch3D 0.7.8，pyrealsense2 2.56.5.9235 |
| ROS | Noetic，`/opt/ros/noetic/setup.bash`，`/usr/bin/python3` 3.8.10 |
| ROS Master | `http://192.168.178.28:11311/` |
| ROS IP（4090） | `192.168.178.3` |
| 只读状态 Topic | `/robot_cur_pose`，`std_msgs/Float32MultiArray` |
| 相机 | RealSense D456，序列号 `308222300682`，640 × 480 @ 30 Hz，USB |
| 私人 FoundationPose | `/home/yxt/thesis/yikai/third_party/FoundationPose.69zxbSc2` |
| FoundationPose 权重 | 上述私人 checkout 的 `weights/` |
| YOLO 权重 | `/home/yxt/thesis/yikai/yolo/weights/red_cube_yoloseg_best.pt` |
| CAD | `/home/yxt/thesis/yikai/data/task1/episode_000/object/red_cube.obj` |
| 原始离线数据 | `/home/yxt/thesis/yikai/data/task1/episode_000` |
| Policy artifact | 项目内 `artifacts/panda-push-cube-1000448/` |
| Policy | `panda-push-cube-v3`，checkpoint `1000448`，CPU 确定性推理 |
| 结果目录 | `/home/yxt/thesis/yikai/results` |
| 默认私有 IPC 目录 | `/home/yxt/thesis/yikai/.runtime/panda-ros-state` |

历史值用于复用现有环境，并不意味着本次已核验。若 IP、设备或路径变化，先向实验室负责人确认。

当前数据流：

```text
机器人控制电脑 → ROS1 /robot_cur_pose
                         ↓
Terminal A：系统 Python 3.8 / ROS Reader
                         ↓
            固定私有 IPC / latest.json
                         ↓
Terminal B：Conda metaworld / Python 3.11
    D456 → YOLO-Seg → FoundationPose → Object Pose
    ROS Robot State + Object Pose + Manual Goal
                         ↓
                  39D Observation
                         ↓
                  Trained SAC Policy
                         ↓
              4D Action 或 null → HUD / JSONL / MP4
```

## 2. 实验室首次迁移到 GitHub（仅一次）

如果实验室项目已经从新 Public 仓库克隆，并且个人配置与模型完整，跳过本节。先查看：

```bash
cd /home/yxt/thesis/yikai/panda-deployment
git remote -v
git status --short --branch
```

如果仍指向旧 `kuka-deployment`、没有 `.git`，或者是原先手动复制的工作树，执行以下迁移。不要直接删除旧项目或把新仓库强制合并到旧历史。

### 2.1 在旁边克隆新工作副本并保留资产

以下使用 Codex 已演练的迁移方案。**在同一个 Bash Terminal 完成 2.1 和 2.2**。原目录仍可用，直到正式切换。

```bash
cd /home/yxt/thesis/yikai/panda-deployment
old_project=$(pwd -P)
lab_parent=${old_project%/*}
new_project=$(mktemp -d "$lab_parent/.panda-deployment-new.XXXXXXXX")
(
  set -e
  test "${old_project##*/}" = panda-deployment
  test -n "$new_project" && test -d "$new_project"
  git clone --branch main --single-branch \
    https://github.com/yikai-he/panda-deployment.git "$new_project"
  git -C "$new_project" config --local branch.main.mergeOptions --no-overwrite-ignore
  test -z "$(git -C "$new_project" ls-files -- configs/local artifacts)"
  for path in configs/local artifacts; do
    if [[ -e $old_project/$path || -L $old_project/$path ]]; then
      test ! -e "$new_project/$path" && test ! -L "$new_project/$path"
      mkdir -p -- "$(dirname -- "$new_project/$path")"
      cp -a -- "$old_project/$path" "$new_project/$path"
    fi
  done
  git -C "$new_project" status --short --branch
  printf '待切换工作副本 %s\n' "$new_project"
)
```

只有上述命令成功才继续。如果失败，旧项目不受影响。检查新副本，确认已有本机配置及三份 artifact 都已复制：

```bash
ls -lah "$new_project/configs/local"
ls -lah "$new_project/artifacts/panda-push-cube-1000448"
git -C "$new_project" log -1 --oneline
```

若 `lab.env` 引用项目内其他自定义文件，先按相同相对路径迁移这些文件。项目外的 FoundationPose、Conda、ROS、YOLO、CAD、数据、结果与缓存原样保留。`cp -a` 保留符号链接，仍须在切换后验证实际目标。

### 2.2 停止自己的运行程序，保留备份并切换项目

使用下方 Codex 提供的路径/资产校验逻辑。它在切换前后检查现有 `lab.env` 所引用的配置和模型实际路径，并在校验失败时恢复旧项目。若没有 `lab.env`，该校验跳过，切换后必须完成第 3 节。只 source 自己信任的本机配置。

```bash
(
  set -e
  test "${old_project##*/}" = panda-deployment
  test -d "$new_project/.git"
  test -f "$new_project/scripts/start_ros_reader.sh"
  test -f "$new_project/scripts/start_live_policy.sh"
  check_inputs() (
    set -e
    cd -- "$old_project"
    if [[ ! -f configs/local/lab.env ]]; then exit 0; fi
    source configs/local/lab.env || exit 1
    realpath -e -- "$LAB_ROOT" "$CONDA_SH" "$ROS_SETUP" || exit 1
    unset PYTHONPATH PYTHONHOME
    source "$CONDA_SH" >&2 || exit 1
    conda activate "$CONDA_ENV" >&2 || exit 1
    unset PYTHONPATH PYTHONHOME
    PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 "$CONDA_PREFIX/bin/python" - \
      "$LIVE_CFG" "$POLICY_CFG" "$FOUNDATIONPOSE_REPO" <<'PY'
import hashlib
import sys
from pathlib import Path
import yaml
sys.path.insert(0, str(Path.cwd() / 'src'))
from panda_deployment.perception.foundationpose import foundationpose_model_files
live, policy, expected_fp = (Path(arg).resolve(strict=True) for arg in sys.argv[1:])
for path in (live, policy):
    print(path, hashlib.sha256(path.read_bytes()).hexdigest())
models = yaml.safe_load(live.read_bytes())['models']
repository = Path(models['foundationpose_repository']).expanduser().resolve(strict=True)
if repository != expected_fp:
    raise SystemExit(f'FoundationPose checkout mismatch: {repository}')
weights = Path(models['foundationpose_weights']).expanduser().resolve(strict=True)
artifact = policy.parent / Path(yaml.safe_load(policy.read_bytes())['artifact']).expanduser()
assets = [repository / 'estimater.py', Path(models['yolo_weights']), Path(models['mesh'])]
assets.extend(foundationpose_model_files(repository, weights))
assets.extend(artifact / name for name in ('manifest.json', 'model.npz', 'parity.npz'))
for path in assets:
    resolved = path.resolve(strict=True)
    if not resolved.is_file():
        raise SystemExit(f'Expected a regular asset file: {resolved}')
    print(resolved, resolved.stat().st_size)
PY
  )
  expected=$(check_inputs)
  backup=$(mktemp -d "$lab_parent/.panda-deployment-backup.XXXXXXXX")
  printf '旧项目备份路径 %s\n' "$backup/panda-deployment"
  cd -- "$lab_parent"
  mv -T -- "$old_project" "$backup/panda-deployment"
  if ! mv -T -- "$new_project" "$old_project"; then
    mv -T -- "$backup/panda-deployment" "$old_project"
    exit 1
  fi
  if ! actual=$(check_inputs) || [[ $actual != "$expected" ]]; then
    printf '配置或资产路径校验未通过，恢复旧项目\n' >&2
    mv -T -- "$old_project" "$new_project"
    mv -T -- "$backup/panda-deployment" "$old_project"
    exit 1
  fi
)
cd "$old_project"
git status --short --branch
git remote -v
```

预期 remote 为公开 HTTPS 仓库，分支 `main` 跟踪 `origin/main`。保留打印的备份路径，直到完成真实 200 帧验收。若路径校验失败，不要放宽校验或强制覆盖，先确认旧配置、链接或模型文件。公开仓库不包含模型本身。

## 3. 一次性配置 `lab.env`（已经有正确配置时跳过）

固定环境变量现在持久化到 `configs/local/lab.env`，由两个启动脚本自动加载。请勿修改共享 `~/.bashrc` 或系统配置。`lab.env` 是 Bash 可执行配置，只使用自己信任、维护的版本。

### 3.1 查找已验收 YAML

```bash
cd /home/yxt/thesis/yikai/panda-deployment
ls -lah configs/local/
find configs/local /home/yxt/thesis/yikai/results -type f \
  \( -name '*.yaml' -o -name '*.yml' \) \
  -exec grep -lF '/home/yxt/thesis/yikai/third_party/FoundationPose.69zxbSc2' {} + \
  2>/dev/null
```

此前使用过 `configs/local/perception_d456.k35wukkj.yaml`；只是候选名，必须确认实际存在且为成功验收的 D456 配置。不要自动选择最新文件或换成未配置的公共 YAML。检查该文件的 `models`、`live.camera` 部分与第 1 节一致。

`POLICY_CFG` 应使用已通过手动状态烟测的基础 YAML，而不是旧的 ROS 临时配置。先检查 `configs/policy_push_cube_smoke.yaml` 是否保留实际模型路径、手动 Goal 与 `uncalibrated` 测试外参。若公共模板存在占位路径，应使用旧备份中已验收的手动配置，复制到 `configs/local/` 后修正相对 artifact 路径（推荐绝对路径）。

### 3.2 创建本机配置（仅无现有文件时）

```bash
cd /home/yxt/thesis/yikai/panda-deployment
(
  set -e -o noclobber
  umask 077
  cfg=configs/local/lab.env
  if [[ -L configs/local || -e $cfg || -L $cfg ]]; then
    printf '已有配置或路径异常，请核对 %s\n' "$cfg" >&2
    exit 1
  fi
  mkdir -p configs/local
  cat configs/lab.env.example > "$cfg"
)
nano configs/local/lab.env
```

公开模板已脱敏，必须填写真实值。以当前模板中存在的变量名为准，不要盲目替换整个文件。已知应填的值如下：

```bash
LAB_ROOT="/home/yxt/thesis/yikai"
CONDA_SH="/home/yxt/miniforge3/etc/profile.d/conda.sh"
CONDA_ENV="metaworld"
ROS_SETUP="/opt/ros/noetic/setup.bash"
ROS_MASTER_URI="http://192.168.178.28:11311/"
ROS_IP="192.168.178.3"
FOUNDATIONPOSE_REPO="$LAB_ROOT/third_party/FoundationPose.69zxbSc2"
# 下面是此前候选路径，按实际已验收文件修改：
LIVE_CFG="$LAB_ROOT/panda-deployment/configs/local/perception_d456.k35wukkj.yaml"
POLICY_CFG="$LAB_ROOT/panda-deployment/configs/policy_push_cube_smoke.yaml"
CAMERA_SERIAL="308222300682"
VIDEO_FPS=20
```

其他模板已有字段也要按第 1 节填好；默认 IPC 位置和结果目录可保留。`CAMERA_SERIAL`、`VIDEO_FPS` 如在实际模板中使用其他名称，以模板为准。不把占位路径当成实际路径。

保存后检查（只在现场本机查看，不上传配置）：

```bash
bash -n configs/local/lab.env
ls -l configs/local/lab.env
git check-ignore -v configs/local/lab.env artifacts/panda-push-cube-1000448/model.npz
git status --short --branch
```

如果 `lab.env` 或 artifact 被跟踪，停止同步，先修复忽略/跟踪问题。若 `lab.env` 是此前有效版本，直接复用，不覆盖。权限 `0600`/IPC `0700` 可以限制其他 Unix 用户，但无法隔离使用同一共享 Linux 账户的人。

### 3.3 启动脚本自动管理的环境变量

| 变量或状态 | 设置方式/生命周期 |
|---|---|
| `LAB_ROOT`、`CONDA_SH`、`CONDA_ENV`、`LIVE_CFG`、`POLICY_CFG`、`FOUNDATIONPOSE_REPO` | 持久化在本机 `lab.env` |
| `ROS_SETUP`、`ROS_MASTER_URI`、`ROS_IP` | 持久化本机配置，由 Reader 启动脚本加载 |
| `PYTHONPATH`、`PYTHONHOME` | 启动时隔离，避免 ROS Python 3.8 与 Conda Python 3.11 混用 |
| `PYTHONNOUSERSITE=1`、`PYTHONDONTWRITEBYTECODE=1` | 此前已验收的感知环境隔离设置；由新版启动实现处理，核对共用 helper |
| `TORCH_EXTENSIONS_DIR`、`WARP_CACHE_PATH`、`YOLO_CONFIG_DIR` | 使用个人缓存目录；历史 Quickstart 使用 `$LAB_ROOT/.cache/panda-deployment/` 下的 `torch-cu121-sm89`、`warp-sm89`、`ultralytics` |
| `CUDA_HOME` / `CUDACXX` / `TORCH_CUDA_ARCH_LIST` | 如现有启动脚本或验收环境需要则沿用正确工具链，勿无条件覆盖系统 CUDA；历史独立 Toolkit 为 12.1 |
| IPC 目录 | 固定私有目录，两端自动共享，不再手动复制 `/tmp` 路径 |
| Reader session ID / sequence | 每次 Reader 启动建立新会话；不能仅凭旧 JSON 存在视为有效 |
| `camera.yaml` / `policy_config.yaml` / 结果目录 | 每次实验自动创建，保留原始 YAML |

以前手动执行的 `export ROS_STATE_DIR=...`、`ROS_POLICY_CFG=...`、`LIVE_OUT=...` 已不再是日常启动所需步骤。不要把它们加入全局环境。

## 4. 运行模式

全部命令在项目根目录执行。默认 ROS 模式需要 A 正常运行；manual/perception 不需要 Reader 或 ROS Master。

| 目的 | 命令 |
|---|---|
| 完整 ROS + 感知 + 策略 | `bash scripts/start_live_policy.sh` |
| 200 帧烟测 | `bash scripts/start_live_policy.sh --max-frames 200` |
| 手动机器人状态策略推理 | `bash scripts/start_live_policy.sh --mode manual` |
| 仅感知 | `bash scripts/start_live_policy.sh --mode perception` |
| 无窗口，仍录制 | `bash scripts/start_live_policy.sh --no-show` |
| 显示但不录制 | `bash scripts/start_live_policy.sh --no-video` |
| 30 FPS 视频播放 | `bash scripts/start_live_policy.sh --video-fps 30` |
| 查看真实 CLI | `bash scripts/start_live_policy.sh --help` |

参数可组合，例如 `--mode perception --max-frames 200 --no-show`。视频 FPS 只是播放速率，与相机 30 Hz、实际处理 FPS、训练策略 20 Hz 相互独立。启动脚本的 `--help` 是实际参数的最终依据。

## 5. 验收与结果检查

### 5.1 打开本次结果

从 Terminal B 的 `Results:` 行复制**本次**绝对路径。Shell 脚本的内部环境变量不会自动传回父 Terminal，因此不要假设 `$ROS_OUT` 已经设置。

```bash
read -r -e -p '粘贴本次 Results 路径: ' RUN_DIR
ls -lh "$RUN_DIR"
cat "$RUN_DIR/live_metrics.json"
head -n 2 "$RUN_DIR/live_results.jsonl"
tail -n 25 "$RUN_DIR/run.log"
xdg-open "$RUN_DIR/live_tracking.mp4"
```

输出通常包含 `camera.yaml`、`config.yaml`（现有感知配置快照）、策略模式的 `policy_config.yaml`、`live_results.jsonl`、`live_metrics.json`、`run.log`，启用录像时还包含 `live_tracking.mp4`。若纯感知或关闭录像，对应输出缺失属预期。

### 5.2 首次 GitHub 迁移与自动启动验收

| 检查 | 预期 |
|---|---|
| 200 帧运行 | 无致命错误；录像启用时应有 200 个提交/可解码帧 |
| ROS 状态 | HUD 中 ROS1、正常接收状态；不是 manual |
| 机器人输入 | `policy.robot_state` 中含原始 7D 状态、会话及接收时间 |
| Observation / Action | 有效时分别 39D / 4D，有限数值，动作范围 `[-1,1]` |
| 诊断标记 | `inference_only`、`uncalibrated`、`ee_proxy` / `unverified` |
| 失效输入 | Action 为 `null`，不复用旧动作 |
| 视频 | 3D 包围盒、XYZ 轴、位姿、ROS 状态与 Action HUD 同步记录 |
| 控制 | 不发布运动或夹爪指令 |

上一轮真实 D456 + 手动状态的集成基线为 200 帧、200 有效位姿、199 有效 Action；首次注册约 1.55 s 导致一帧过期。ROS 集成此前已在现场截图中观察到有效 Observation/Action，但新启动脚本和 GitHub 迁移仍需实测。100% 有效位姿不代表100%几何精度，也不要求在背景干扰或遮挡时每帧都有 Action。

可使用系统 Python（不需要 NumPy 或重新激活 Conda）快速统计策略输出：

```bash
/usr/bin/python3 - "$RUN_DIR/live_results.jsonl" <<'PY'
import json, math, sys
from collections import Counter
with open(sys.argv[1]) as f:
    rows = [json.loads(line) for line in f if line.strip()]
policies = [r['policy'] for r in rows if isinstance(r.get('policy'), dict)]
valid = [p for p in policies if p.get('action_valid')]
print('Frames:', len(rows), 'Policy frames:', len(policies), 'Valid actions:', len(valid))
print('Failure codes:', Counter(p.get('failure_code') for p in policies if not p.get('action_valid')))
for p in policies:
    if not p.get('action_valid'):
        assert p.get('action') is None, 'Invalid frame carries action'
for p in valid:
    obs, action = p['observation'], p['action']
    assert len(obs) == 39 and all(map(math.isfinite, obs))
    assert len(action) == 4 and all(math.isfinite(a) and abs(a) <= 1.00001 for a in action)
if valid:
    print('First observation[:4]:', valid[0]['observation'][:4])
    print('First action:', valid[0]['action'])
    print('First robot state:', valid[0].get('robot_state'))
    print('Numeric checks: PASS')
else:
    print('No valid actions; inspect failure codes or perception-only mode.')
PY
```

如果机器人仍在历史静止位置，原始 ROS 读数 `[0.45117113, -0.0000271, 0.36020577, 0, 0, 1.56949687, 0.08]` 在当前未验证的变换假设下，Observation 前四维应接近 `[0.0000271, 0.61117113, 0.36020577, 0.94117647]`。实际数值随机器人位置变化；它们并非已标定的真实 TCP。

### 5.3 Reader 断开和重启验收（只需初次或相关代码更新后做）

1. B 持续运行默认 ROS 模式，确认产生有效 Action。
2. A 按 Ctrl+C，**仅停止自己的 Reader**。B 继续感知，应显示状态失效或过期，Action unavailable / `null`。
3. A 使用原启动命令重启：

```bash
bash scripts/start_ros_reader.sh
```

4. 两端使用同一个固定私有目录，新 Reader 会话建立后，B 应自动恢复推理，无需复制路径或重启感知。恢复的首个有效 Observation 应满足 `observation[:18] == observation[18:36]`。
5. B 正常结束，核对 JSONL 状态转换和 `history_reset_reason`，保留视频与日志。

## 6. 故障排查（不要先重装）

| 现象 | 优先处理 |
|---|---|
| `lab.env` 缺失 / 占位路径 | 第 3 节创建或修改本机配置，公共模板不是实际配置 |
| `git pull` 不快进 / 忽略文件冲突 | 停止自己的程序，检查 `git status` 和远端变化；不要 reset/clean/force |
| ROS Master 无法访问 | 确认控制电脑在线、网线和 `ROS_MASTER_URI`、本机 IP；不要自行启动 Master |
| Reader already running / lock busy | 检查是否已有自己的 Reader，正常退出旧实例，不删除锁 |
| ROS state stale / invalid | 检查 A 是否运行、消息是否持续到达；默认诊断年龄与接收时差限值为 200 ms，不随意放宽 |
| 缺少 `teng_arduino`、Robotiq 消息包 | 当前只读 Reader 订阅标准消息，无需安装这些包 |
| Conda/模型路径错误 | 核对 `lab.env`、私人 FoundationPose、YOLO、CAD、artifact；不回退到共享仓库 |
| `mycpp` / CUDA / Warp 错误 | 先核对已有私有 checkout、编译产物、PyTorch cu121 和已验收 CUDA 12.1、个人缓存，不清空或升级依赖 |
| D456 无法打开 | 检查 USB 和序列号，确认没有其他采集程序占用相机 |
| GUI 报错 | 在实验室桌面检查 `$DISPLAY`，可用 `--no-show` 保留录像 |
| `DETECTION_FAILED` | 移除背景干扰，目标保持可见；不能仅据此判定 YOLO 漏检，后续再分析 Mask 与几何筛选 |
| Action 接近 ±1 | 未标定坐标和 EE proxy、训练策略质量均可能导致饱和；不要执行动作 |

只读 ROS 网络诊断（新系统 Bash Terminal 中运行，勿混入感知 Conda 环境）：

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://192.168.178.28:11311/
export ROS_IP=192.168.178.3
unset ROS_HOSTNAME
ip -br addr
timeout 10s rosnode list
timeout 10s rostopic info /robot_cur_pose
timeout 10s rostopic echo -n 1 /robot_cur_pose
```

IPC 诊断（如果 `lab.env` 修改了 IPC 目录，替换为 Reader 实际打印的路径）：

```bash
cd /home/yxt/thesis/yikai/panda-deployment
/usr/bin/python3 scripts/ros_state_reader.py \
  --state-dir /home/yxt/thesis/yikai/.runtime/panda-ros-state --inspect
```

基础 GPU / 环境诊断（另开感知终端，只有需要时手动检查）：

```bash
source /home/yxt/miniforge3/etc/profile.d/conda.sh
conda activate metaworld
unset PYTHONPATH PYTHONHOME
nvidia-smi
python -c 'import sys, torch, cv2; print(sys.version); print(torch.__version__, torch.cuda.is_available()); print(cv2.__version__)'
command -v nvcc && nvcc --version
```

`nvidia-smi` 的 CUDA 支持版本不等于 PyTorch build 版本或 nvcc Toolkit 版本。编译工具链故障时应恢复此前验证的 CUDA 路径，而不是盲目更新或改共享 `LD_LIBRARY_PATH`。

## 7. 本地开发与之后的更新

个人电脑的开发目录已切换为 `/home/yikai/Documents/Code/Thesis/panda-deployment-github`。原 `panda-deployment` 为历史归档。Codex 开发、测试和审查后推送新版本；不要将本机配置、训练权重、实验数据或本手册加入公开仓库。

```bash
# 个人电脑（提交前审查实际文件）
cd ~/Documents/Code/Thesis/panda-deployment-github
git status --short
# git add -- <实际审查过的文件>
# git diff --cached --check
# git diff --cached
# git commit -m "Describe the deployment change"
# git push
```

实验室以后只做第 0 节的 `git pull --ff-only` 和双终端启动，不再需要 U 盘复制代码或逐个文件校验 SHA-256。Public HTTPS 拉取不需要个人 GitHub 凭据。

## 8. 当前状态及后续边界

首次公开发布：Codex 报告 76 个文件、528,283 字节，189 项测试通过、6 项跳过（GPU、RealSense SDK 和本地依赖/训练资产相关），已用匿名 HTTPS 克隆验证。新仓库自动启动仍需现场 200 帧测试与 Reader 重启测试。正式 EE/TCP、相机外参、夹爪宽度、源测量时间同步、20 Hz 控制周期、Action Adapter、Safety Supervisor 和真实机器人闭环执行均未完成。自动 Goal Detection 与背景/遮挡鲁棒性优化留待后续。

本手册依据当前对话中的 Codex 首次发布与启动自动化报告、已上传 `ROS_STATE_ACQUISITION.md`、`LAB_DEPLOYMENT_QUICKSTART.md` 和此前个人启动手册整理。新版公共仓库 raw 文件在本次查询中未能读取，因此模板的完整字段及启动脚本内部环境变量设置以实验室 clone 中的 `configs/lab.env.example`、`scripts/lab_startup_common.sh`、`docs/DAILY_STARTUP.md`、`docs/GITHUB_SYNC.md` 为准。本文新增的辅助检查命令并未在真实 4090 上执行。
