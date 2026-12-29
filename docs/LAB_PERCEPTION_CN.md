# Lab-v3 七任务 FoundationPose 只读诊断

从 panda-deployment 根目录执行。默认仅记录位姿和可选的 39 维观测。显式选择 Mock、SAC Expert 或 BC 时会额外记录动作预览。本脚本不会直接发送动作。正式评估由[统一推理入口](LAB_V3_TASKS_CN.md#七任务固定时域评估)启用 task_stream，会写入供独立授权发送端使用的 policy 记录。

## 模型与参考点

[模型配置](../configs/lab_perception.yaml)指定单类 YOLO 权重及类别名。任务沿用 configs/tasks 的 observation_targets 顺序。每个物体有独立的 YOLO。除钉盘外，各物体首次或丢失时用 FoundationPose 注册，正常帧跟踪。钉盘每帧分割并估计轴向位移。多个通过深度和掩码检查的同类候选会导致拒绝注册。每类一实例是本实验的场景假设。

| 任务 | CAD 参考点 | 训练观测 |
|---|---|---|
| reach / push_cube | 40 mm 方块中心 | XYZ、xyzw |
| push_cuboid | 40 × 80 × 40 mm 长方体中心，长轴 Y | XYZ、xyzw |
| button | 65 × 65 × 20 mm 按钮帽中心 | XYZ、xyzw |
| window_open / window_close | 把手红标中心，局部标记模型 | XYZ，方向四维全零 |
| hammer | 锤体原点，第二物体为盘中心 | 两组 XYZ、xyzw |

[CAD 库](../configs/lab_cad/manifest.json)来自仿真几何，单位米。需核对实物尺寸及局部坐标。锤体由多个仿真部件组成，必须准备完整 hammer_body 分割权重。hammer_grip 无法替代整锤。钉盘用直径 80 mm、厚 10 mm 的圆柱，正面着绿，省略仿真渲染薄层。绿色正面掩码与实体盘投影在斜视下可能不一致，应检查配准误差。窗口模型只对应标记。跟踪时注意长条遮挡、薄物体深度空洞以及多解方向。目标丢失不会用上一帧补齐。

## 本地模型注册与复核

2026-12-21 已注册六份 Ultralytics 8.4.138 单类权重。见[登记清单](../configs/lab_yolo_registry.json)。五份新权重来自 Panda_YOLO_Final_Weights.zip，Cuboid 和整锤采用 retry_full50，其他三份采用 v1。保留原 Cube。模型和报告由 Git 忽略，迁移到实验室电脑时需单独复制模型。使用相同代码版本和登记表，保留现场私有配置。更换权重时同步更新登记表。

```bash
python3 scripts/check_lab_yolo.py
python3 scripts/check_lab_yolo.py --csv /tmp/lab_yolo_check.csv
```

第一条检查七任务的标签、CAD 和权重摘要，不需要 FoundationPose。第二条还需训练时的 Ultralytics 和同级的 thesis-data-pipeline/data 数据目录。整锤验证集位于 hammer_body/hammer_body_v1/images/val，输出必须是新文件。默认 profile 读取登记表，校验通过才加载模型。旧的 configs/local 配置应从新版模板合并 registry 和 cuboid.nms_iou 两项。

本地 CPU 复测使用置信度 0.30。Cuboid 的 NMS IoU 从 0.70 调到 0.50 后，24 张图的单掩码数量由 21 提高至 24，最高置信度掩码对标签的平均 IoU 保持 0.9262。其他模型保留 0.70。五套 126 张验证图均返回单掩码，Cube 使用另 20 帧 RGB-D 录像通过深度筛选。此处复用验证数据，未做独立测试、负样本评估或实机位姿验收。

## 准备和检查

已有 OBJ 可以直接使用。需要重新导出时，用包含 NumPy、SciPy 的环境运行第一条命令。第二条还需要 PyTorch、Trimesh、PyYAML。两个脚本默认查找相邻的 maniskill-parallel-rl，也接受 --training 路径。验证脚本使用合成位姿和训练端 current_frame() 做数值对照。

```bash
python3 tools/export_lab_cad.py
python3 tools/verify_lab_perception.py
```

现场无需重新导出 CAD。按[现场初始化](LAB_SETUP_CN.md)运行 `python3 scripts/lab_setup.py init` 补齐缺失模板。核实 L515 序列号、SDK 和外参。

**L515 近距离深度**　Lab-v3 共用的相机后端在每次启动 L515 数据流后、预热前将传感器的 `min_distance` 设置为 250 mm 并回读，包括硬件重置后的新数据流。选项不支持或回读不符时中止启动。关闭数据流时尝试恢复原值，恢复失败时记录警告。此设置独立于软件深度过滤和 YOLO 掩码的 35% 有效深度要求。

在 4090 上单独运行 `python3 scripts/check_realsense_startup.py --config configs/local/camera.yaml --camera l515 --frames 60`，核对 `camera_startup.min_distance.actual_mm` 为 250。原值可能为 490 mm，会滤掉距离约 390 mm 的按钮帽。启动检查仅验证相机，Button 仍需核对本轮 `setup.png`、`setup.json` 中的初始位置及向下 15 mm 的目标。

默认读取 `configs/local/foundationpose.yaml`。[公共模板](../configs/foundationpose.example.yaml)的路径是占位符。在私有副本中分别核实 repository、cpp_build 和环境 metaworld。实际权重目录仍待在 4090 核实。weights 留空时检查仓库 weights/ 下两个模型的 config.yml 和 model_best.pth。指定独立目录时，仓库 weights/ 仍须指向同一批文件。相对路径从部署仓库根目录解析。使用现有 GPU 环境，实际推理还需 CUDA、Ultralytics、nvdiffrast 和 FoundationPose 依赖。检查模式核对 CAD 摘要及模型路径，缺文件返回非零。实际加载时再核对模型类型与类名。

```bash
conda activate metaworld
P=configs/lab_perception.yaml
python3 scripts/lab_perception.py --task hammer --config "$P" --check
```

## Hammer 钉盘标定

### 钉盘只读诊断

在 4090 的 metaworld 环境、仓库根目录执行。只使用相机、现场外参和钉盘 YOLO，不连接 ROS、控制器或策略。先退出占用相机的程序。保持底座固定，盘面完全弹出，完整露出绿色正面。记录独立测得的盘面方向以便比较。

```bash
python3 scripts/hammer_nail_diagnose.py --frames 120
```

结果在终端显示的 `outputs/hammer_nail_<时间>/nail_diagnostics/` 中。独立采集完成后写入 `summary.json`。正式 Hammer 自动采零也在实验目录下生成 `nail_diagnostics/`，冻结零位后不再记录拟合。可在实验结束后运行 `python3 scripts/hammer_nail_diagnose.py --report outputs/hammer_real_<本轮ID>` 汇总。旧版只有合并错误文本的记录无法还原角度。

- `fit.jsonl` 每个感知帧一行。拟合成功计算时保存朝向 Base +X 的单位法向量、夹角、两个面内主轴标准差（mm）、正交残差 RMS（mm）、掩码像素数、有效深度像素数和内点数。到达拟合步骤前失败的帧没有角度。终端显示每类首帧及每 30 帧的数值。
- 每类首帧保存一张 PNG。左侧黄线是分割轮廓，中间是内点到拟合平面的有符号残差（蓝 −2 mm、白 0、红 +2 mm，超出饱和）。右侧横轴是盘面倾斜方向上的位置，纵轴是相对中心的 Base X，蓝点是实测内点，黄线是拟合平面截线。未得到掩码时仅显示原图，拟合前失败时不画拟合结果。
- `insufficient_spread` 表示次主轴标准差小于 9 mm。`angle_exceeded` 表示法向偏离 Base +X 超过 5°。两者同时触发时保留两个原因。`other_rejection` 的具体原因见 error。`accepted` 仅代表单帧钉盘测量通过。
- `adequate_spread` 为点云宽度合格的拟合帧数。角度分位数和 `angle_only_counts_deg` 仅用这些帧，后者分别统计在 3、5、6、8、10° 内的帧数。它们不能预测完整初始化通过率，前置深度筛选和连续稳定采样也会影响结果。
- 若次主轴过窄，先排查遮挡和深度缺失。若角度集中偏离 0°，先独立复核底座方向及相机外参。用已知方向和重复摆放的实测记录区分估计误差与实际倾斜，再评估 5°。自动采零使用固定 Base −X 压入方向，放宽阈值不会校正实际压入轴。

### 默认实机流程

锤体和开窗、关窗的把手红标 YOLO 先以 640 推理。若没有达到 0.30 的分割候选，才对同一帧以 1280 重试一次。每个锤体候选单独保留最大八连通区域，去除与锤体分离的夹爪碎片，再做原有几何及深度检查。多个有效候选仍会被拒绝。钉盘和其他物体仍只用 640。日志中的 `hammer_body_yolo` 耗时包含重试。

实机锤体总长约 190 mm，红区长 48 mm，红区中心至锤头中心 75 mm。部署 CAD 原点设在实物红区中心，对应 Expert 的抓取原点，不再叠加训练红区的 12 mm 偏移。视觉定位仍使用现场 CAD。先用下方只读命令核对青色外轮廓、黄色握持区框和红区中心十字。更换模型后重新采集，旧位姿不能直接复用。

Hammer Real V2 Fix2 权重使用红区中心作为抓取原点，至锤头中心为 75 mm，与实物标称尺寸一致。训练初态红区中心为 Base XY (515, −38) mm，半范围 (80, 110) mm。钉盘零位与目标仍按实测计算。

锤体平放，锤头指向 Base +Y，击打面朝 −X。配准时比较原姿态与绕模型中心局部 Z 轴旋转 180° 后的 CAD 轮廓。归一化轮廓 IoU 至少 0.60，两个方向得分差至少 0.05，选中方向在原图的 IoU 至少 0.45。方向不明确时拒绝此次配准。选中的方向同步到 FoundationPose 跟踪状态。跟踪时相邻帧旋转跳变超过 90° 按丢失处理。

初始化至首次动作前，锤体相对训练初姿的三维旋转偏差需在 15° 内。检查 `setup.json` 的 `hammer_orientation`，并在 `setup.png` 和实时画面中核对 CAD 轮廓、锤头 HEAD 和柄端 HANDLE。以上是视觉筛选参数。锤头方向正确仍需核对抓取点。

`./scripts/lab hammer policy` 每次启动都会重新估计零位，无需填写 `nail_axis.yaml`。启动前将钉盘完全弹出，露出完整绿色面，使其朝 Base +X，压入方向为 Base −X。固定底座，整轮保持不动。静止的半压入钉盘也可能被当作零位，必须在采集前确认机构已复原。移动或转动底座后停止本轮并重新初始化。Real V2 训练时零位盘心的 Base XY 为 (357.5, 115) mm，半范围 (22.5, 20) mm。该分布描述训练场景，现场仍需核对工具、工装净空及击打可达性。

使用共享的彩色相机外参和对齐深度。按直径 80 mm、厚度 10 mm 的圆盘建模，正面沿 −X 偏移 5 mm 得到盘心。启动时检查轮廓、平面法向（与 +X 偏差不超过 5°）、深度质量和盘心高度（110 ± 15 mm）。这些是软件筛选值，需要结合现场数据复核。锤体与钉盘共同通过 10 帧稳定性检查后，保存本轮零位和沿 −X 压入 34 mm 的目标。核对 `setup.png` 与 `setup.json` 中的 `nail_initialization`、`goal_base_m`。恢复跟踪时沿用原零位。启动前盘心沿轴移动超过 3 mm 时需重新初始化。

在 4090 上可单独做只读采集。需要已有未授权、静止的控制器和运行中的状态 Reader，关闭其他占用相机的进程。正式 Policy 启动时会重新采集。

```bash
python3 scripts/lab_perception.py --task hammer --setup-only \
  --live configs/local/camera.yaml --output "outputs/hammer_setup_$(date +%s)"
```

### 历史回放与自定义回合

以下固定标定流程适用于显式自定义回合、旧回放与独立的固定轴诊断。

整锤使用 FoundationPose。钉盘使用 YOLO 绿色正面掩码和对齐深度。要求钉盘沿固定轴平移，机构无旋转或横向自由度。移动相机或底座后须重新测量。

1. 使钉盘处于未压入位置。在 configs/local/nail_axis.yaml 填入彩色光学坐标系名称和 T_camera_disk_zero。旋转矩阵三列依次为圆盘朝外法向 X、机构 Y 和机构上方 Z，按右手系确定。圆盘自身无法区分绕轴角度，需使用机构方向。已有基座测量时用 inverse(T_base_camera) @ T_base_disk_zero 换算。
2. 平移使用零位盘心，单位米。若测量的是绿色正面中心，沿局部 −X 移动 5 mm 得到盘心。核实直径 80 mm、厚度 10 mm 和行程 50 mm 后，将钉盘标定 status 设为 calibrated。独立复核相机外参。
3. 用已知位移检查零位、34 mm 和 50 mm 的估计，确认正负方向及误差。目标盘心固定为零位沿 −X 移动 34 mm 后的点，自动目标会将其转换至 Policy World。不要逐帧更新目标。

估计器在局部半径 36 mm 内计算正面深度沿轴的中位数，至少 30 个内点。默认深度一致性容差 4 mm，行程端点容差 3 mm，需用 L515 现场数据复核。掩码丢失、深度不足或明显越界时输出无效位姿并重置观测历史。仅凭位移无法确认有效锤击。

## 只读运行

回放目录应包含 camera.json、rgb/ 和 depth/。相机参数包含 K、depth_scale、frame_id 和可选 timestamps_ns，RGB 和已对齐的深度 PNG 用相同数字名。手机 MP4 只能用于分割训练。实时运行前填写 camera.yaml 的 SDK 和设备参数，沿用现有 RealSense 后端。每次使用新输出目录。

```bash
python3 scripts/lab_perception.py --task push_cuboid --config "$P" --replay data/episode01 --output outputs/cuboid01
python3 scripts/lab_perception.py --task hammer --config "$P" --live configs/local/camera.yaml --limit 120 --output outputs/hammer01
```

输出 frames.jsonl 包含 T_camera_cad、状态、失败原因、帧号、处理时间及可用的采集帧龄。Hammer 的整锤跟踪与钉盘深度估计使用同一 RGB-D 帧，需现场测量显存和延迟。

## 可选的 39 维组帧

设置 calibration.yaml 的 status 为 calibrated，填写标定来源、匹配的相机坐标名和实测 T_base_camera。默认使用仓库内置的任务参数。单独诊断时可以显式传入回合文件。Base 点转 Policy World 为 (-y, x+0.16, z)。推块按初始位置加任务位移，关窗按[80 mm 开度的初始把手中心沿 Base +X 加 80 mm](WINDOW_CLOSE_CN.md)，开窗按[全关把手中心沿 Base +X 加 130 mm](WINDOW_OPEN_CN.md)，锤击按本轮冻结的盘心零位和压入方向计算，勿每帧重算。导出的 CAD 原点已对齐仿真，默认变换为单位阵。若另有坐标修正，在回合 YAML 按物体名提供 T_cad_task_object 的 4×4 矩阵。

回放时将[回合模板](../configs/lab_episode.example.yaml)另存为 `configs/local/replay_cuboid.yaml`，将 decisions 指向相对于该 YAML 的实际文件。回放另需按决策帧对齐的 decisions.jsonl，每行如下。使用实测指垫中点的 Base 坐标和开度，单位米。frame_number 对应 PNG 文件的数字编号。只列真实决策，勿将 30 Hz 相机帧直接用作 8 Hz 决策。帧号对齐由数据提供方完成。

```json
{"frame_number": 12, "tcp_base_m": [0.435, -0.038, 0.075], "width_m": 0.0}
```

```bash
python3 scripts/lab_perception.py --task push_cuboid --config "$P" --replay data/episode01 --episode configs/local/replay_cuboid.yaml --output outputs/cuboid_obs01
```

首个有效决策复制当前帧到历史。断流、丢失、重注册或无效输入会清空历史。回放日志中的 observation_error 表示该决策缺乏有效输入。Reach、Push Cuboid、Button 自动处理各自的旋转对称性。按钮帽的短轴为局部 Z 轴。策略从 8 种等价旋转中选择短轴朝上、最接近参考方向的姿态，保留实测倾斜。首次及重置后参考 Base 轴，其余帧参考上一次决策。frames.jsonl 的 button_orientation 包含原始及策略使用的四元数与 Z 轴朝上分量。原始位姿、位置与下压判据不变。旧 push_cube 仍可用 stabilize_yaw 处理连续偏航。Hammer 任务中钉盘的旋转由零位标定提供，移除旧 episode 中的 nail_rotation_base 和钉盘 CAD 偏移。

### Reach 无标记红方块的方向

Lab-v3 Reach 默认在生成 39 维观测时处理立方体的 24 种旋转对称性。先选择局部 Z 轴最接近 Base 正 Z 的朝向，保留测得的倾斜。首次决策选择最接近 Base 轴的等价姿态，连续跟踪时参考上一决策。丢失跟踪或切换相机流后重新选择。这个约定无法恢复无标记方块的绝对偏航角。Reach 无需设置 `stabilize_yaw`。

实时和回放均保留原始 `poses.cube.T_camera_cad`。有效决策的 `reach_orientation` 同时记录 CAD 偏移转换后的 `raw_world_xyzw` 和进入策略的 `policy_world_xyzw`。位置和目标不随姿态选择改变。

4090 上可用现场 L515 候选外参做独立只读对照。保持控制器为 `state-only`、Reader 接收状态、夹爪空载闭合，退出其他占用相机的进程。在 metaworld 环境从仓库根目录运行以下命令。

```bash
python3 tools/reach_live_review.py
```

脚本读取 `configs/local/lab.env` 的 ROS_STATE_DIR，也可用 `--state-dir` 指定。使用 `configs/local/L515-table-review-01/color_plane_candidate.yaml`、估算闭爪 TCP、假定布面 Z 为 0，按首个方块 XY 和 150 mm 高度冻结诊断目标。用同一批观测分别维护两条历史，比较 `raw_delta_mm` 与 `upright_delta_mm` 的 Base 请求位移。结果保存在 `outputs/reach_diagnostic_*/review.json`。默认只在本机计算，不发布 ROS 请求。正式流程仍需独立核实外参、桌面高度及 TCP。

### Reach 双机只读联合预览

OptiPlex 按[控制器只读预览](LAB_V3_TASKS_CN.md#七任务控制器只读预览)启动 Reach，确认启动摘要为 `execution_mode=preview`，仅运行一个控制器。保持 4090 Reader 接收新鲜的 `disarmed` 状态、机械臂 Idle、夹爪空载闭合。4090 在 metaworld 环境运行以下命令。

```bash
python3 tools/reach_live_review.py --controller-preview
```

视觉进程使用当前 Python，子进程从 `configs/local/lab.env` 加载 Noetic 环境，使用系统 Python。仅向预览话题发送姿态修正后的 Reach 动作，不请求授权、执行或夹爪动作。最多读取 300 帧，收集 20 次预览。发送前检查图像和状态接收时间距当前均不超过 100 ms。过期数据、会话变化、超时或拒绝会导致跳帧或中止。不要使用旧日志重发请求。

每次运行创建新的 `outputs/reach_diagnostic_*/`。逐条回执写入 `receipts.jsonl`，正常结束时 `review.json` 汇总 `previews_accepted`、`clipped` 和 `max_round_trip_ms`。往返时间含本机进程通信，未包含视觉推理。预览接受仅说明候选目标通过控制器的预览检查。标定状态仍为未验证，日志只保存在本机。


固定闭爪任务实时使用 --episode 时还需运行已有 ROS Reader，填写 IPC 目录和测量的闭爪 TCP 偏移。按 8 Hz 目标频率调度，沿用 0.2 s 状态和图像帧龄上限。四个动态任务的实时观测使用下文的实测指垫偏移表。回放使用逐帧记录的动态 TCP。诊断输出尚未经过硬件验收。

## 异步实时诊断与延迟测试

`--live` 搭配 `--episode` 默认启用异步诊断。七任务共用此调度器。只获取位姿和离线回放按帧处理。先在没有相机、GPU 或 ROS 的开发机上注入一次 800 ms 模拟重注册延迟。每次使用新输出目录。

```bash
python3 tools/verify_lab_async.py --delay-ms 800 --output outputs/mock_delay_800
```

脚本使用模拟的 30 Hz 相机、15 ms 正常处理延迟和合成机器人状态，主动丢失目标一次。输出反映线程调度和恢复行为，不能代替实验室硬件测速。

现场完成相机、标定、episode 及 ROS Reader 配置后，可用以下命令测试只读 Mock。回合 YAML 的任务需与参数一致。

```bash
python3 scripts/lab_perception.py --task push_cuboid --live configs/local/camera.yaml \
  --episode configs/local/episodes/push_cuboid.yaml --mock-policy --limit 600 --output outputs/async_cuboid01
```

可增加 `--sync-live` 并更换输出目录，复测原来的逐帧同步流程。两种模式都不会向 ROS 发送动作。异步模式中：

- 相机只保留最新帧，感知线程串行处理该帧的所有目标。决策线程每 125 ms 检查最新结果，过期或重复帧不补发动作。目标调度频率不保证有效观测频率。
- 状态线程每次读取后等待 5 ms，最多保存 256 个不同接收时刻的状态。先根据各次测量的 EE 姿态与开度计算指垫中心，再按相机的本机单调时间在两侧 TCP 与开度样本间线性插值。没有两侧样本时只接受时间戳精确匹配。严禁跨会话、跨故障或使用间距超过 125 ms 的状态插值。采用本机接收时间，实际曝光、机械臂采样与传输延迟仍需测量。
- 初始化、重注册及陈旧位姿恢复后要求至少两帧连续有效跟踪。遇到丢失、过期、缺新帧或状态无法对齐时跳过决策，清空观测历史和连续达标计数，保留累计统计。恢复后沿用回合目标，首个决策复制当前观测作为历史。跳过的周期不消耗 200 步预算。--limit 限制处理的相机帧数。
- perception.jsonl 记录每个处理帧的位姿及阶段耗时。frames.jsonl 按调度周期记录 scheduler、可用位姿、机器人插值两端时间戳 robot_bracket_ns、观测和可选动作预览。episode.json 汇总 startup_ms、effective_hz、missed_ticks、各状态计数和延迟 P50/P95/P99。effective_hz 从首次有效决策算到末次调度，包含中途暂停。recovery_gap 为暂停前后有效决策的间隔。阶段耗时为取得 CPU 可读结果的墙钟耗时，含调用开销。fp_register 同时包含首次注册和重注册，按位姿状态区分。
- 仅在诊断层自动恢复。现场硬件控制器的超时、停止和授权流程不变。此入口没有执行、自动复位或自动重新授权功能。

## 在 Mock、SAC Expert 和 BC 间切换

无需相机和权重即可测试七任务。使用上文验证脚本相同的依赖和相邻训练仓库。

```bash
python3 tools/verify_lab_perception.py --mock-policy
```

这项检查从合成位姿开始，比较自动目标和训练目标。模拟执行器以 8 Hz 虚拟时钟把预览 TCP 和理想化线性夹爪开度反馈给下一帧。物体轨迹由测试提供，不模拟碰撞、力或真实抓取。要验证真实 RGB-D、分割和跟踪，准备好上文所述的标定与回放数据，对同一段录像分别运行以下命令。将示例路径替换为对应任务的文件。

```bash
python3 scripts/lab_perception.py --task push_cuboid --replay data/episode01 \
  --episode configs/local/replay_cuboid.yaml --mock-policy --output outputs/cuboid_mock01
python3 scripts/lab_perception.py --task push_cuboid --replay data/episode01 \
  --episode configs/local/replay_cuboid.yaml --checkpoint runs/push_cuboid/best.pt --output outputs/cuboid_sac01
```

也可以在支持实时观测的任务上改用 --live、相机配置文件及对应的现场 episodes/<任务>.yaml。--mock-policy 和 --checkpoint 互斥。检查点用 PyTorch 在 CPU 上以 weights_only=True 读取。任务、控制、目标或模型参数检查失败时停止，不自动回退到 Mock。

原生 Panda Lab-v3 SAC Expert 支持两种均值网络。旧版使用两个 256 维 ReLU 隐藏层。R2 使用四个 256 维隐藏层，首层使用 LayerNorm 和 Tanh，后三层使用 LeakyReLU（负斜率 0.01）。R2 配置中的 `network: sawyer` 表示网络结构，仍须提供 Panda Lab-v3 环境契约。两种网络均对均值执行 tanh，再应用任务动作掩码。Reach 的成功半径必须为 50 mm。

Mock 将目标与实测 TCP 的差值按 20 mm 归一化并逐轴限幅。四个动态任务第四维用 2 × 归一化开度 − 1 测试动态通道，其他任务固定为 +1。此信号只测试接口，不能用来评价任务表现。三种策略均仅在有效决策帧的 frames.jsonl 中写入 preview，包含来源、4D 动作、请求的 Base 位移和裁剪后的 TCP 目标。ROS 发送端不接受该字段。真实策略在异步实时模式还可生成独立的 controller_preview，供[七任务控制器只读预览](LAB_V3_TASKS_CN.md#七任务控制器只读预览)使用。预览不包含硬件授权、碰撞检查或机器人反馈。

### BC GeneralPolicy 的部署约定

使用与 SAC 相同的命令行参数，按检查点内容识别模型。以下命令使用多头 BC 的 push_cuboid 任务头。

```bash
python3 scripts/lab_perception.py --task push_cuboid --replay data/episode01 \
  --episode configs/local/replay_cuboid.yaml --checkpoint runs/bc/policy.pt --output outputs/cuboid_bc01
```

- 支持 fm-state-replay/cw/cw_fm/bc_policy.py 中的 general_policy_multi_head_mse_v1，四层共享 ReLU 网络，首层含 LayerNorm，隐藏宽度 256 或 512。task_order 保存训练实际使用的任务名顺序。部署端按 --task 查一次索引，记录在 preview.task_id 中。网络仍输入原始 39D 观测，任务编号单独选择输出头。
- 七任务采用 Lab-v3 短名称，例如 reach、push_cube 和 hammer。metadata.training_datasets 存在时选中的任务须有训练记录，避免误用尚未训练的输出头。单任务 BC 可以只含一个头。
- 在训练机的 fm-state-replay 内调用下列保存函数。contracts_by_task 只包含本阶段已训练头，值来自采集该任务示范时的原生 Lab-v3 contract。保留完整 task_order，避免持续学习阶段间头索引变化。保存时会附上每个已训练头的八组参考输入和掩码前输出，部署加载时核对所选头。

```python
from cw_deployment.panda_policy import save_panda_policy

save_panda_policy(policy, "policy.pt", contracts_by_task)
```

现有 G8 Sawyer 实验的 bc.pt、trained.pt 属于训练快照，不能用于 Panda。缺少对应 Lab-v3 契约的 BC、MetaWorld 和 MJX 权重会被拒绝。不能通过重命名或补写不匹配的契约来迁移权重。当前支持确定性 GeneralPolicy。

BC 和 SAC 共用动作掩码及目标转换。固定闭爪任务的第四维设为 +1，push_cuboid、window_open、window_close、hammer 保留网络输出。默认只做预览。实机推理请使用[统一权重入口](LAB_V3_TASKS_CN.md)，动态任务还需核实[动态夹爪标定和限位](LAB_V3_TASKS_CN.md#hammer-动态夹爪)。

## 回合管理与实测反馈

每次运行创建一个回合。目标在第一条有效决策前或当时确定，跟踪中断不会重新设定。移动夹具或开始新回合时重新运行。坐标和长度单位均为米。

| 任务 | goal_world_m 设为 auto 时的输入和算法 |
|---|---|
| Reach | 默认 auto，初始稳定方块 XY 加固定 Base Z 0.15 m。显式自定义 auto 使用 table_z_base_m 加 reach_height_m，后者默认 0.15，范围 0.08 至 0.25 |
| Push Cube / Cuboid | 初始物体中心沿 Base +Y 移动 0.11 或沿 Base +X 移动 0.20 |
| Button | 初始未按压按钮中心沿 −Z 移动 0.015 |
| Window | 两项均在起点采一组 10 帧。开窗从全关沿 Base +X 加 130 mm，关窗从 80 mm 开度沿 Base +X 加 80 mm |
| Hammer | 默认启动采集零位，沿 Base −X 压入 0.034 |

四个动态夹爪任务在自定义实时诊断回合中需将 tcp_offset_ee_m 留空，在 pad_offsets_by_width_m 中填入至少两行实测 [开度, dx, dy, dz]。后三列是控制器 EE 到双指垫中心的偏移，在 EE 系表达。开度从小到大排序，覆盖使用区间。每帧按开度线性插值，再用当前 EE 姿态转至 Base，超范围拒绝观测。回放不需要这张表。

### 基于观测的成功判定

七任务均用几何条件判定成功。实时和回放都可以省略 evidence。内置 Button 的 success_frames 为 1，其余默认值为 3，计数单位是有效决策。以 8 Hz 连续采样时，从首次达标到第三次确认约为 0.25 秒。脱离目标、无效观测、跟踪丢失、重注册或切换数据流后重新计数。正常跳过的非决策帧不累加。

| 任务 | 每次有效决策的几何条件 |
|---|---|
| Reach | 实测 TCP 与目标的三维距离 ≤ 50 mm |
| Push Cube | 方块中心与目标的三维距离 ≤ 35 mm，且高度误差 < 5 mm |
| Push Cuboid | 长方体中心与目标的三维距离 ≤ 60 mm，且高度误差 < 5 mm |
| Button | 按钮中心达到目标高度或更低。自动目标对应下压 15 mm |
| Window Open | 把手中心与目标的三维距离 ≤ 8 mm |
| Window Close | 把手中心与关闭目标的三维距离 ≤ 25 mm |
| Hammer | 钉盘中心沿标定压入轴达到或超过目标。自动目标对应压入 34 mm |

Hammer 的结果只描述压入深度。若需要核实是否由锤头有效击打，可另行查阅实验录像。旧回放的 axial_contact 和 valid_drive 不参与计分。明确报告 blocked、object_lost 或 invalid_contact 为真时，故障优先终止。视觉暂时丢失只重置连续计数，不等同于确认物体掉落。

固定时域包含初始观测、200 次动作和各动作后的观测，合计 201 次观测。初始观测可用于确定目标和生成首个动作，不计入第 1 至 200 步的成功统计。固定时域模式下达标不缩短轨迹。六个实机任务默认使用[成功确认后的步数上限](LAB_V3_TASKS_CN.md#实机步数上限与固定时域评估)，首次连续达标后最多再接纳 10 步，总步数不超过 200。

| 字段 | 含义 |
|---|---|
| geometry_reached | 当前观测的几何条件 |
| success_streak / success_confirmed | 连续有效达标次数及是否达到 success_frames，实机默认据此确定剩余步数 |
| episode_success | 已计分的动作后观测中是否曾经达标 |
| final_success | 有效末步停稳后的几何结果，缺失时为 null |
| success_confirmed_step / post_success_steps / step_limit | 实机首次触发缩短规则的确认步、确认后最多追加步数及计划上限。固定模式前两项为 null |
| first_success_step | 首次达标的动作编号，从 1 开始，从未达标时为 null |
| success_steps / observed_steps | 达标步数和有有效几何样本的不同动作步数 |
| success_ratio | success_steps 除以 observed_steps，无有效样本时为 null |
| evaluation_complete | 是否已采集有效的末步终态 |

实机根据控制器反馈计步，每步只取首次有效的对齐观测。缺失的步不插补，不沿用之前的成功状态。若 observed_steps 小于实际执行步数，应标记有缺样。回放和 Mock 使用虚拟动作步数。跟踪丢失会重置连续计数，保留已经记录的首次达标和累计次数。故障和提前停止独立记录，已达标也不能覆盖故障。跨任务比较统一读取 episode_success 与 final_success，避免用兼容字段 task_success 代替两项指标。

### 导出七任务完整模拟回合

在包含训练依赖的环境中运行以下命令，输出目录须为新目录。

```bash
python3 tools/verify_lab_perception.py --mock-policy --episode-output outputs/mock_episodes_v2
```

每个任务生成一个 JSONL 文件，包含 200 次动作预览和一次终态观测。终态不含动作。脚本按训练布局生成测试位姿并与训练端逐帧对照。物体沿预设轨迹移动，输出用于检查计分和回合逻辑，不能用作策略成功率。
