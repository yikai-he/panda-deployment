# 任务摆放与现场复核

[Reach](#reach) · [Button](#button) · [Window Open](#window-open) · [Window Close](#window-close)

## Reach

两台电脑同步同一提交后重启控制器和策略。每轮启动 Policy 前摆放 40 mm 方块。默认用 10 个稳定样本估计方块中心的 Base XY，目标 Base Z 固定为 150 mm，以基座安装面为零点。训练时方块中心范围为 Base X 485–615 mm、Y −88–12 mm，高度在 80–250 mm 之间采样。建议在此 XY 区域摆放，核对 setup.json 和 setup.png，目标超出 TCP 工作区会拒绝就绪。回合内目标保持不变。Lab 策略执行时，实测 EE 合速度超过 40 mm/s 计入摘要，超过 80 mm/s 输出 WARNING。独立 Cartesian Home 保留速度保护。旧的本地任务、回合和限位文件不参与默认启动。

按[日常启动与停止](DAILY_STARTUP.md)操作，两端任务名使用 `reach`。默认控制器只等待一次新策略。确认闭爪、Home 和本轮目标后再启动策略，REACH READY 通过即自动执行一轮。只预演时在 Opti 启动控制器时指定 `--preview-ready`，核对 `PREVIEW ONLY`。准备阶段软件 stop 不可用。

待命时缺少新鲜、对齐的观测就会撤销就绪。仅在未授权、相机流和机器人状态会话未变时，Reach 跟踪恢复后会重新检查 10 个稳定样本，保留原始起点和目标。一旦自动启动已取消，恢复跟踪不会重新授权。物体偏移超过 10 mm、Reader 或控制器会话变更时需重新初始化。

Reader 启动等待 15 秒，policy 进程启动和初始化总限时 300 秒。Reach 首次稳定采样限时 120 秒，每 5 秒打印进度和近期异常，跟踪恢复时复查仍限时 15 秒。控制器授权后首步仍限时 10 秒，旧版独立发送命令不变。启动超时、状态异常或连接中断时不自动重试。检查控制器停稳回执、disarmed 和 Idle。两端结束后查看本轮 outputs/reach_real_*/episode.json 和 execution.jsonl，核对 evaluation_complete。已在运行的外部 Reader 保留，由 policy 启动的 Reader 随本轮退出。再次实验时确认停稳并退出旧进程，按[正式评估](DAILY_STARTUP.md#5-已验收任务的正式评估)重新启动控制器和策略。

运行中若 FoundationPose 重新注册，控制器会刹停并等待，最长 15 秒。**暂停后可自动续跑，请勿进入工作区。** 无需重复 run。两端更新后须重启控制器、策略和旧版外部 Reader。详见[七任务暂停与恢复](LAB_TASKS_CN.md#运行中-foundationpose-重新注册)。

### 画面、录像与结果

Policy 窗口初始大小为 1280 × 720，可拖动缩放。按 F 切换全屏，B 切换物体框，G 切换目标，D 切换调试线和数据。关闭窗口会结束录像，策略仍继续运行。

当 camera.yaml 中 live.camera.startup_hardware_reset 为 true 时，Lab 实机 Policy 默认先按序列号和机型确认 L515，再重置一次、等待重连并检查稳定帧。请先退出其他占用相机的程序。如需恢复首次无帧超时后才重置的流程，在 live.camera 下加入 reset_before_stream: false。

在 4090 上任选一条命令启动本轮策略。

| 命令 | 录像 |
| --- | --- |
| `./scripts/lab reach policy` | 关闭 |
| `PANDA_VIDEO=raw ./scripts/lab reach policy` | raw.mp4，纯彩色画面 |
| `PANDA_VIDEO=overlay ./scripts/lab reach policy` | overlay.mp4，包含窗口当前显示的标注 |
| `PANDA_VIDEO=both ./scripts/lab reach policy` | 同时保存 raw.mp4 和 overlay.mp4，使用同一批显示帧 |

录像由可视化子进程完成，需有图形显示。从首个 tracking 决策开始，按 8 fps 编码显示帧，保留原始分辨率，不录音或深度。显示繁忙会丢帧，重注册等待中可能重复上一帧，视频时长可能与实际时长不同。分析时序请使用日志。

Policy 退出时查看终端和当前实验目录的 summary.txt。完整评估按 task_success 判定，曾有有效动作后观测达标即可成功。最终达标对应本轮有效步数上限处的结果，见[步数与终态](LAB_TASKS_CN.md#实机步数上限与固定时域评估)。未完成评估时保留已观测数据，不计为完整成功或失败。达标观测比例只统计本轮有效评分步。

英文摘要使用 SUCCESS、FAILURE 和 INCOMPLETE。Stop reason 显示控制器结束码，Controller detail 在有底层故障信息时显示具体原因。查看旧实验时，在 Opti 的 ROS 日志中按 controller_session_id 查找 Panda episode 记录，检查 primary_failure_reason。故障回执增加了可选的 detail 字段，先更新 4090 再更新 Opti，重启两端进程后使用。

## Button

先按[每日启动](DAILY_STARTUP.md)核对双机版本、退出 Reach 旧进程并确认现场已停稳。每轮均须确认按钮完全释放、固定牢靠，夹爪空载闭合且开合轴沿 Base X，MA Home 0°。控制器启动即可运动。人员进入摆放区域前须按现场流程确保设备不会启动。

**接触风险**　[项目记录](LAB_TASKS_CN.md#button-摆放与启动检查)中 R8 仿真 100 轮有 93 轮达到 25 mm 过压阈值。15 mm 为激活判据，软件没有按压深度上限保护，首次判定后还可能接纳 10 步。现场尚未验证行程、受力、停止和撤离路径时，仅做离线检查与独立相机摆放。

### 4090 · 首次检查及每轮摆放

在项目根目录执行。相机测试只需在首次检查时运行，确认 min_distance.actual_mm 为 250。分割模型 models/red_button_yoloseg_best.pt 由本机提供。

```bash
conda activate metaworld
./scripts/lab button check
./scripts/panda_policy --task button
python3 maintenance/check_realsense_startup.py --config configs/local/camera.yaml --camera l515 --frames 60
python3 maintenance/button_place.py --trial 1
```

[20 轮表](../configs/defaults/button_plan_20.csv)分为四组，每组包含中心和四个偏移位置各一次，目标偏航为 0°。每轮只改摆放编号 1 至 20。青框对齐完全释放的 65 mm 方形帽顶，右侧为顶面俯视，P/N 切换，Q 退出释放相机。桌面默认与基座安装面齐平，其他高度加 `--table-z-mm` 和实测毫米数。此图只辅助目测，不判定对齐或净空。

### Opti · 现场复核

保持 ROS Master 和唯一的 Robotiq 驱动正常，FCI 独占。独立检查后确认静止、Idle、无故障，按现场许可启动控制器。每个新终端进入项目根目录。

```bash
/usr/bin/python3 -B scripts/lab_setup.py check --role controller --task button
./scripts/panda_reset --cartesian-home --task button --check-sdk
./scripts/panda_reset --cartesian-home --task button --dry-run
./scripts/lab button gripper
./scripts/lab button controller --state-only
```

人员撤出，确认工具、负载、碰撞设置、整段路径、制动距离和物理急停后才能执行下条命令。准备阶段软件 stop 不生效。

```bash
./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings --preview-ready
```

首次预演须等 Opti 显示 `PREVIEW ONLY` 后在 4090 执行 `./scripts/lab button policy --trial preview`。确认 No authorization sent，检查 setup.png 和 setup.json，退出预演策略和控制器。组名 preview 不会阻止运动。预演不验证真实接触。

### 已验收后的正式回合

1. 先核对摆放、释放时帽中心高度、目标 Z 比初始低 15 mm、训练范围和 TCP 余量。训练范围外的 XY 或偏航仍可能自动启动。目标越出带余量的 TCP 工作空间或观测无效时仍禁止启动。
2. Opti 执行 `./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings`，等待 `Waiting for a new button policy`。
3. 4090 执行 `PANDA_VIDEO=both ./scripts/lab button policy --trial expert_01`。READY 有效后自动执行一轮，无需额外授权。运行中软件停止使用 `./scripts/lab button stop`。遇险按实验室物理急停流程处置。
4. 保留相机和 Reader 至终态写入。确认停稳并按现场流程解除接触、恢复初态。不得假设策略会自动抬起或控制器自动回位。故障或停车未确认时停止实验并保留日志。

4090 输出位于 `outputs/trials/button/expert_01/`。20 轮使用同一组名。记录 episode_success、final_success 和中断数。实际开关触发、是否回弹及过压另行记录。

## Window Open

开窗使用 `window_open` 和 Push V3 Jaw90 3.072M 权重。与[关窗](TASK_SETUP_CN.md#window-close)共用 +90° Home 和动态夹爪。两者的模型、摆放和初始开度不同。开窗尚未完成实机验证。

从机械臂基座看，窗框在左侧，相机画面右侧。轨道与桌边平行，沿 Base +X 向外推开。窗框平面距 Home TCP 横向约 200 mm，关闭时把手中心比 Home TCP 向前约 90 mm。单位为 mm。

| 位置 | Base X | Base Y | Base Z |
|---|---:|---:|---:|
| 全关把手中心 | 525 | 91 | 180 |
| 本轮名义目标 | 655 | 91 | 180 |

红标中心高 220，换算把手中心时扣除 40。模拟中把手伸出 75、窗扇宽 205 为估算值。每轮只采集全关点。单点无法验证是否已关到底、轨道方向或可用行程。现场确认轨道沿 Base +X、偏角不超过 5°、行程能覆盖目标并留有制动余量。

### 20 轮 Expert 摆放

[计划表](../configs/defaults/window_open_plan_20.csv)分 4 组，每组包含中心 (525, 91) 和四个偏移点 (525 ± 10, 91 ± 5) mm。每轮都从全关开始。确认机械臂停稳、旧控制器与策略已退出、现场允许进入后，在 4090 的 metaworld 环境运行

```bash
python3 maintenance/window_open_place.py --trial 1
```

编号为 1 到 20。青框对齐全关时红标顶面，右侧放大图中十字对齐顶面中心。金色箭头表示沿 Base +X 的 130 mm 名义行程。按 N、P 切换，Q 退出释放相机。仅使用相机，无 ROS 指令。默认桌面 Base Z 为 0 mm，红标顶面按 CAD 高出桌面 245 mm。若桌面不同，可用 `--table-z-mm` 指定实测值。核实实物高度和外参，投影仅辅助摆放。每轮重新固定窗框，实际目标按实测起点生成。

### 双机检查

1. 任务名使用 `window_open`，按[日常手册](DAILY_STARTUP.md)完成离线和只读检查。停稳且未授权时将窗户完全关闭并固定窗框。
2. 现场负责人确认全程净空和停止方案后，按[预演步骤](DAILY_STARTUP.md#4-新权重首次现场复核)启动带 `--preview-ready` 的控制器。此步可能实际开爪、回位或转腕。

3. 控制器保持 disarmed、Idle 且夹爪张开。4090 运行 `./scripts/lab window_open review`。预览和策略启动均自动采集 10 帧（8 Hz 下约 1.1 秒），至少 9 帧有效、最后两帧有效且有效样本跨度至少 1 秒，稳定后冻结全关把手中心。保持窗户关闭，无需按 Enter。
4. 核对 `outputs/window_review_*/` 下的 `setup.png`、`setup.json` 和 `review.json`。确认 `setup_valid` 为真，全关把手中心位于 X 525 ± 20、Y 91 ± 10、Z 180 ± 15 mm 范围内。目标的 X 比实测起点大 130 mm，Y、Z 保持不变。核对 TCP 余量。review 仅做首步推理，不发动作和 READY。首步投影不能验证整条轨迹。

### 验收后的单轮自动开始

完成[现场停车与自动启动验收](LAB_TASKS_CN.md)后，退出旧控制器与策略，保持 ROS Master 和唯一夹爪驱动运行。复核夹爪空载、回位与 +90° 转腕路径、线缆、窗框、行程、FCI 和碰撞设置，人员撤离并值守物理急停。Opti 执行以下命令会立即准备夹爪并可能转腕、回位。初始化期间软件 stop 不可用。

```bash
./scripts/lab window_open controller --reviewed-home --confirm-fci-and-collision-settings
```

等 Opti 显示 `Waiting for a new window_open policy`，4090 运行

```bash
PANDA_VIDEO=both ./scripts/lab window_open policy --trial expert_01
```

READY 后自动执行一轮。等待无总超时，撤销等待用 Ctrl+C 并确认退出。每轮结束确认停稳并退出两端进程后再进入摆放流程。20 轮沿用同一组名，数据在 `outputs/trials/window_open/expert_01/`。摆放编号独立，在计划表 directory 列手记对应目录。每轮 summary.txt 列出实测起点和目标，setup.json 保留检查结果。起点 XY 超出训练范围仅警告并记录，仍可自动启动。高度或端点工作区不合格会阻止启动。

### 单轮评估

完成现场验收后，保持全关，按[自动单轮评估](DAILY_STARTUP.md#5-已验收任务的正式评估)操作。策略每轮重新采集全关起点。启动策略前确认摆放和目标，READY 通过后自动开始。

开窗进度为当前把手 Base X 减去本轮全关时的 Base X。正向位移达到 100 mm 即几何达标，侧移、抬升和反向位移不计入开度，默认连续 3 次后再执行至多 10 步。视觉达标不能确认实体接触是否正确。保留原始日志用于现场复核。

## Window Close

使用 4.096M Jaw90 权重。CPU 留出集成功 99/100，尚未验证实机。旧版 +24° 摆放图和全开起步流程不适用。

### 初始姿态与夹具

- EE Home 为 Base (435, −38, 149) mm，绕 Base Z 转 +90°，XYZW 为 (0, 0, 0.707107, 0.707107)。夹爪张开，回合内由策略控制，标称初始 TCP 高度 88.75 mm。
- 窗框宽 500 mm、高 300 mm，轨道长 410 mm，全行程 205 mm。按机器人 Base 坐标摆放。标称关闭端把手中心为 (605, −167, 180) mm。向 −X 打开 80 mm 后，把手中心约为 (525, −167, 180) mm，关窗方向沿 +X。
- 红标中心高 220 mm，程序沿 Base Z 减 40 mm 得到把手中心。保持红标可见。程序只测起点，沿 Base +X 加 80 mm 推算关闭目标。现场需核对实际开度、轨道方向和净空，单点定位无法测出这些信息。
- 现场先用 `./scripts/panda_reset --cartesian-home --task window_close --dry-run` 核对姿态。启动前按[任务手册](LAB_TASKS_CN.md)检查腕部转动路径与夹具、台面、线缆的净空。

### 只读检查与采集

1. 任务名使用 `window_close`，按[日常手册](DAILY_STARTUP.md)完成离线和只读检查。停稳且未授权时固定窗框，从全关位置沿 Base −X 打开 80 mm，清空操作区。
2. 现场复核后按[预演步骤](DAILY_STARTUP.md#4-新权重首次现场复核)启动带 `--preview-ready` 的控制器。此步可能实际开爪、回位或转腕。确认 disarmed、Idle 和夹爪张开。

3. 4090 运行 `./scripts/lab window_close review`。它复用状态 Reader，独占相机，不发布动作或 READY。保持窗户静止，程序自动采一组 10 帧，至少 9 帧有效、最后两帧有效且有效样本跨度至少 1 秒。无需移动窗户或按 Enter。不要同时运行 policy。
4. 查看 outputs/window_review_*/ 下的 setup.png、setup.json 和 review.json。检查红标、把手中心、推算目标及 TCP 余量。first_delta_along_close_mm 是首步请求在关窗方向上的投影，正值指向关闭端。首步可能仅用于接近把手，不能验证整段轨迹或接触。几何不符时 review 仍可保存诊断，返回非零退出码。

### 正式实验

完成现场验收后，保持 80 mm 初始开度，按[自动单轮评估](DAILY_STARTUP.md#5-已验收任务的正式评估)操作。策略每轮重新采集起点。启动策略前确认场景和目标，READY 通过后自动开始。

初始把手 Base X 525 ±27、Y −167 ±14 mm 为训练范围，超出时只警告并记录，仍可自动启动。把手高度须为 180 ±15 mm、红标高度须为 220 ±15 mm，初态和目标均须保留 4 mm TCP 余量。把手中心距推算目标的三维距离 ≤25 mm 即几何达标。实际开度与 80 mm 的差值会直接影响目标精度，几何达标不能证明窗户已完全关闭。
