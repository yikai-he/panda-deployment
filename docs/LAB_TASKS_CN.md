# Lab 七任务部署

正常末步使用[连续制动扩展](../native/final_brake/README.md)。更新控制器时须同步安装 Opti 端的原生模块。制动期间仍会沿当前速度方向移动，需预留制动距离。

首次准备现场文件请先看[七任务离线标定和现场预检](LAB_SETUP_CN.md)。

全部 Lab 任务的策略流运行及末步制动期间，实测末端相对本轮起始实测姿态的三维总偏差上限为 3°。目标姿态仍固定。非策略流的运动包络仍限 1°。Home 到位与停稳检查保持不变。

## 任务代码位置

[任务注册表](../src/panda_deployment/tasks/__init__.py) 将七个任务名分别绑定到规则模块和 ROS 策略 ID，并声明实机准入、现场限位配置和夹爪模式。两种 Push 共用 `push.py`，开窗和关窗共用 `window.py`。Reach 和 Button 使用同名模块。Hammer 的评分规则位于 [hammer/__init__.py](../src/panda_deployment/tasks/hammer/__init__.py)。

新增沿用 XYZ 和夹爪动作的任务时，先添加规则、权重和配置，在注册表声明 `TaskSpec`。默认 `hardware=False`，启用实机还需同步核对 `scripts/lab` 的任务列表。动态夹爪自动使用受限 TCP 工作空间。固定闭爪任务可通过 `restrict_fixed_tcp=True` 采用相同边界，例如 Button。预览和控制器共用这项选择。

- [任务规则](../src/panda_deployment/tasks/) 中的 `training_goal` 从训练元数据提取目标，`SCORED_XYZ` 选择观测中参与评分的位置，`reached` 判断当前帧是否达标。Hammer 缺少钉轴时返回 `None`，本帧不计分。
- [公共契约](../src/panda_deployment/lab_tasks.py) 管理控制参数、硬件任务范围和配置加载，并调用任务专属几何校验。注册任务不会自动开放实机入口。
- [回合管理](../src/panda_deployment/lab_episode.py) 冻结目标、累计连续成功次数并生成回合结果。任务规则在两台主机上都会导入，模块顶层保持标准库依赖。

### 目标与摆位

每个任务模块通过 `configure_goal` 准备本轮参数，`auto_goal` 根据首个稳定位置计算自动目标，`setup_report` 生成摆位报告。位置参数在自动目标中使用 Policy World，在摆位报告中使用机器人 Base，单位均为米。固定目标和复用的目标跳过 `auto_goal`。Hammer 必须先确定空载钉盘零点，禁止使用锤体位置替代。

[初始化流程](../src/panda_deployment/lab_initialization.py) 共用稳定采样、参考位置复核、状态检查和报告保存。训练范围外的提示与阻止启动的几何错误分别处理。Window 只读预演允许保存无效摆位结果，Button 的目标超出可用工作空间时连预演也会报错。

独立脚本使用 `panda_deployment.tasks.push.push_placement` 和 `panda_deployment.tasks.button.button_placement` 查看摆位。

### 盒状物体的旋转对称性

[通用对称性模块](../src/panda_deployment/perception/symmetry.py) 按 CAD 局部 X、Y、Z 三条标称边长生成等价旋转，只允许等长轴互换，排除镜像。Reach 方块有 24 种旋转，Push 长方体和按钮帽各有 8 种。保持局部 +Z 的偏航候选数依次为 4、2、4。

新增无方向标记的盒状物体时，在 `BOX_ROTATIONS` 中用 `box_rotations((x, y, z))` 声明标称尺寸。仅在训练观测需要朝上校正时才在 [观测构造](../src/panda_deployment/perception/task_observation.py) 的 `_UPRIGHT` 中登记任务和目标。外部调用使用 `upright_rotation(rotation, reference, BOX_ROTATIONS[key])`。重注册连续性检查仍只对 `cube` 接受等价旋转。

### 任务专属视觉和诊断

| 功能 | Python 模块 |
|---|---|
| 开窗与关窗的摆位检查、首次动作预览 | [tasks.window](../src/panda_deployment/tasks/window.py) |
| 锤头朝向校正和轮廓绘制 | [tasks.hammer.pose](../src/panda_deployment/tasks/hammer/pose.py) |
| 固定轴和自动钉盘定位、跟踪 | [tasks.hammer.nail](../src/panda_deployment/tasks/hammer/nail.py) |
| 钉盘分割和拟合图、角度与点云统计 | [tasks.hammer.diagnostics](../src/panda_deployment/tasks/hammer/diagnostics.py) |

外部 Python 脚本请在表中模块名前加 `panda_deployment.`。原有命令行、`nail_axis.yaml` 和输出目录 `nail_diagnostics/` 保持不变。

## 每个任务 20 轮正式实验

每个任务的正式组计划执行 20 轮。预演和调试单独分组。4090 上使用相同的组名，例如在原有 policy 命令后加 `--trial expert_01`。各任务分别保存到 `outputs/trials/<任务>/expert_01/`。

Reach 摆放工具可使用 `python3 reach_eval/place.py --plan configs/defaults/reach_plan_20.csv --trial 1`。编号 1 至 20 沿用原计划前 20 个位置，各位置出现 3 或 4 次。摆放工具的编号与 policy 的组名相互独立。

## 六个 Expert 共用的启动入口

两端同步版本并重启控制器、旧 Reader 与策略。使用与 Reach 相同的 ROS、FCI 和场地准备流程。每次切换任务先结束上一轮、核对停稳并退出旧控制器。启动控制器会自动检查夹爪和任务 Home，默认逐项确认开合、回位或转腕，也可按下文选择自动初始化。重复运行策略不会自动触发复位。

| 任务名 | 开始时 | 回合内 | 额外准备 |
| --- | --- | --- | --- |
| `reach` | 闭合 | 固定闭合 | 40 mm 方块 |
| `push_cuboid` | 张开 | 策略控制 | 核对长方体朝向和 Base +X 方向默认 150 mm 的目标 |
| `button` | 闭合 | 固定闭合 | 按钮释放，开合轴沿 Base X，MA Home 0° |
| `window_open` | 张开 | 策略控制 | [全关单点采集，沿 Base +X 开窗](WINDOW_OPEN_CN.md)，EE +90° |
| `window_close` | 张开 | 策略控制 | [打开 80 mm 后采一组 10 帧](WINDOW_CLOSE_CN.md)，EE +90° |
| `hammer` | 张开 | 策略控制 | 钉盘自动采零、MA Home 0°，开合轴沿 Base X |

日常操作统一见[启动、预演、单轮评估及停止](DAILY_STARTUP.md)。控制器准备阶段可能开合夹爪、回位或转腕，尚不能使用 `lab TASK stop`。每次启动前核对[现场条件与停机措施](REAL_DEPLOYMENT_CN.md)。项目只接受通过指纹校验的 `.runtime/franky-091-review1`，不会回退到系统安装。

### 夹爪端点与准备条件

- Reach 和 Button 要求闭合，指令 rPR=255。Opti 的 `opti-2f85-228` 配置使用实测闭合反馈 gPO=228。Push Cuboid、Window Open、Window Close 和 Hammer 要求张开，指令 rPR=0，反馈 gPO≤3。两端都要求 gGTO=1、gOBJ=3 和无故障。
- 启动前确认夹爪空载、回位路径和 Home 全行程净空、独占控制及夹爪参数。回位期间保持当前稳定开度，监视反馈。Home 完成后连续三帧确认夹爪状态。已在任务端点时不发指令，已激活且需要调整时只发目标端点指令。仅在确认无故障且已复位时发送一次激活指令，确认张开后按需准备任务端点。激活可能引起全行程开合。启动流程不主动发送复位指令。
- 上轮策略停在中间位置时，夹爪准备允许从已到位的中间位置启动。例如 gPR=gPO=85，要求反馈新鲜、已激活、无故障、gGTO=1、gOBJ=3、gCU=0，且位置在端点容差区之外。准备前后各检查至少三帧，发令前再次核对。寄存器不能证明夹爪空载，启动前须现场核实。
- 中间位置只可作为准备起点。控制器须确认任务要求的全开或全闭端点后才能启动策略。独立的 `gripper` 命令只检查目标端点，不会自动调整夹爪。
- 反馈过期、接触、正在运动、未知中间位置、其他发布者占用或反馈变化都会中止启动。不要自动释放可能夹持的物体。策略首步前复核起始端点。若需重新准备，先确认停稳并退出旧控制器，再运行 controller 命令。

每次回合生成独立的 `outputs/<task>_real_<id>/`，终端和 summary.txt 显示英文摘要。

Reach 的 `episode.json` 保存 `minimum_tcp_distance_m` 和 `last_tcp_distance_m`，单位为米。沿用帧日志中已执行至少一步且有距离读数的记录，跳过第零步。中断时保留已记录的统计，无有效数据时为 `null`。摘要换算成毫米，只有旧回合缺少汇总字段时才回读 `frames.jsonl`。

录像、重注册暂停和停止行为沿用 Reach 的共用流程。暂停期间可能自动续跑，人员应保持在工作区外。

## 自动初始化与单轮预授权

六个实机任务都可以只用两个终端。以 Window Open 为例，切换任务时两机使用同一个任务名。先退出旧策略和旧控制器，核对空载夹爪、FCI、碰撞设置、整条回位及转腕路径、工装、线缆和物理急停，人员离开工作区。READY 无法核实这些现场条件。此前发生过受控停车失败，现场停车复核及自动启动验收前不要使用单轮预授权。

1. Opti 前台终端运行 `./scripts/lab window_open controller --reviewed-home --confirm-fci-and-collision-settings`。这条命令同时允许初始化运动和下一轮策略运动。SDK 检查通过后，在无活动运动且模式为 Idle 或 Reflex 时调用一次错误恢复。随后直接进入任务 Home，在运动前确认 Idle、无当前错误及停稳，最后按需准备夹爪端点。失败即中止，运行时故障不会触发这次启动恢复。此时 ROS 控制器尚未启动，`lab TASK stop` 无法停止准备动作，Ctrl+C 请求中止，遇险使用物理急停。
2. 等 Opti 显示 `Waiting for a new window_open policy` 后，在 4090 的 metaworld 环境启动 `PANDA_VIDEO=overlay ./scripts/lab window_open policy`。目标初始化完成且有效 READY 持续至少 100 ms 后自动开始一轮，最多 200 步。无需另开终端执行 run。等待期间不要启动其他策略或其他授权命令。

初始化完成后，4090 在等待授权期间随新位姿到达重新检查 READY。六个实机任务在 READY 待命时，若缺少相机采集时刻之后的机器人状态，最多等待 25 ms。Reach 和 Button 仅在未授权待命时等待，四个动态夹爪任务在运动时也等待。帧龄从相机采集时刻计算，上限仍为 200 ms。策略动作保持 8 Hz。若出现 `automatic start cancelled`，查看括号内的帧龄或调度状态。Opti 按 READY 到达间隔检查连续性（最多 150 ms），单条消息排队不得超过 100 ms。4090 通过唯一的 `/panda_hardware/<task>_ready_once` 话题发送 READY。一旦发出 READY，跟踪中断或超时会撤销本轮并退出策略。即使同批记录中随后恢复跟踪，也不会复用已撤销的授权。排除原因后先退出旧策略，再按[预演步骤](DAILY_STARTUP.md#4-新权重首次现场复核)重新启动带 `--preview-ready` 的控制器复查握手。

**等待新策略及首个有效 READY 不设总时限。** 预授权只对本次前台等待和同一控制器会话有效。等待期间须有人值守，离场前用 Ctrl+C 取消并确认已退出。控制器必须持续提供新鲜的 disarmed、Idle 状态和正确夹爪端点。Ctrl+C、ROS 关闭、旧策略、控制器会话变更、已观察到的策略断开、READY 丢失或过期均取消等待，合并模式会请求关闭本次启动的控制器，不自动重试。授权发出后，Opti 终端继续运行控制器，不再自动授权。此后软件停止使用 `./scripts/lab window_open stop`。再次使用两终端流程前，确认已停稳并退出旧控制器、旧策略。

控制器进程仍运行不代表已再次预授权。等待不计入 60 秒运动时限。详见[静态与动态阈值](LAB_THRESHOLDS_CN.md)。

所有实机任务默认自动初始化并等待一个新策略。`--auto-init` 和 `--when-ready` 仍兼容。预演时在 **Opti controller** 命令末尾添加 `--preview-ready`，确认显示 `PREVIEW ONLY` 后再启动策略。夹爪和 Home 初始化仍可能运动。窗口 `review` 不发布 READY。独立 `run` 和手动授权入口已退役。预演模式的控制器拒绝启动策略运动。正式模式每次启动控制器最多执行一轮，结束后先退出并重启控制器。

自动模式要求本轮自动生成有效目标、控制器和夹爪状态匹配、新鲜对齐的视觉观测。六个实机任务的初始 XY 训练范围，以及 Push Cuboid 和 Button 的训练偏航范围，仅作警告并写入 setup.json 和 summary.txt。默认自动启动时，范围外也可能直接启动。工作区、开关窗高度、Hammer 朝向和钉盘零位检查仍生效。独立腕部回零、手动复位和只读检查保留原有行为。控制器初始化全程使用英文反馈，无需输入 `close`、`open`、`home` 或 `wrist`。

## 控制器启动时的任务 Home

所有任务共用 Base EE XYZ (435, −38, 149) mm。相对 MA Home 绕 Base Z 的角度为 Window Open / Close +90°、Hammer / Reach / Push Cuboid / Button 0°。可用 `./scripts/panda_reset --cartesian-home --task hammer` 等命令离线预览。

- 实测及指令均在目标 3 mm 和 0.5° 内时跳过运动。普通直线 Home 以 SDK 完成和停稳为准，记录实际偏差。策略首步不再用这两个绝对误差拒绝启动，仍检查工作空间、指令跟踪、停稳和夹爪，姿态需要转腕时拒绝。
- 姿态偏差在 5° 内时显示直线回位预览。启动前核验整条路径，程序复核通过后自动执行。独立直线执行入口已移除。
- 超过 5° 时，允许从任意偏航角起转。实测与指令位置均须在 Home XYZ 的 3 mm 内，二者相对指令偏航对应的竖直姿态偏差均须在 0.005 rad 内。预览显示当前关节、目标关节、J7 转角和独立时限。启动前须核验全程净空、线缆、空载夹爪和关节轨迹。程序在发令前重新采样，保持前六个关节目标不变，仅改变 J7。只规划最短转角，超出关节范围时拒绝运动。读回 SDK 绝对目标与预览不一致时中止。J1–J6 的位置及速度、J7 跟踪和姿态继续受监督。异常时不提交替代关节轨迹。
- 规划超时为 15 秒加上转角弧度除以 0.006，连续 3 秒没有足够进展即中止。超时值不代表预计耗时。

### Button 固定转腕与独立回零

Button 控制器初始化要求闭爪，独立回零维持原有空载张开检查。两者的目标均为 0°，均相对于 MA Home 的 Base Z。回零不会把 J7 的关节角设为 0。全部实机任务初始化及独立回零共用 `src/panda_deployment/cartesian_home.py` 中的 `LAB_TASK_START`。各任务仍按自己的目标朝向、夹爪状态和工具标定启动。

| 转腕参数 | 全部 Lab 实机任务 |
|---|---:|
| 速度、加速度、加加速度因子 | 0.05 |
| 转腕轨迹末端姿态偏差上限 | 0.5° |
| J7 实测速度上限 (rad/s) | 2 |
| J7 期望速度及运动中末端角速度上限 (rad/s) | 2 |
| J1–J6 实测速度上限 (rad/s) | 0.5 |

所有任务转腕途中及中途异常停车时，实测与期望末端姿态各自相对对应 J7 轨迹的三维偏差上限为 0.5°（`wrist_path_tolerance_deg`）。Home 到位、转腕结束交接和任务接纳的姿态容差为 0.5°（`home_tolerance_rad` 约 0.008727 rad）。起转前的竖直姿态偏差和结束时各关节指令与预览终点的偏差仍分别限制在 0.005 rad 内。中途停车确认不代表 Home 到位。

J1–J6 目标位置固定，位置偏移限制 0.005 rad，期望速度上限 0.005 rad/s。常规 Home 和停稳复核的末端角速度检查仍为 0.016 rad/s。J7 规划峰值约 0.1305 rad/s，90° 离线轨迹约 12.47 秒。2 rad/s 是软件监督上限。版本 `ea4caec` 在该配置下完成一次往返，不能据此推断其他工具、策略或路径的安全性。

**回零前** 先确认停稳并退出控制器和发送端，独占 FCI，保留 ROS Master 与夹爪驱动。夹爪应空载张开，工具竖直且位于 Home XYZ。先运行 `./scripts/panda_wrist_zero --check-sdk` 离线预览。现场复核后，独立执行以下命令。

```bash
./scripts/panda_wrist_zero --reviewed-home --confirm-fci-and-collision-settings
```

核对 J7 方向、行程、线缆和工装净空。从 +90° 回零时 J7 预计约 +90°。无需复位时输出 `already_home`。运动完成后输出 `completed` 并退出。该脚本不发送夹爪指令，不做 XYZ 直线回位，不启动控制器或策略。回零后核对 0° 目标。只有位置、姿态和静止状态均符合要求，才能进入后续流程。Window Close 也使用上述共用转腕参数。

### 转腕日志

出现 `wrist_preview` 后，程序在准备流程退出时把已有采样写入 `outputs/wrist_<任务>_<时间戳>.jsonl`，终端输出 `wrist_trace` 和文件路径。取消预览也可能生成文件。`submission_attempt` 仅表示尝试提交。未进入转腕预览的启动不生成该文件。

- `precheck`、`motion`、`stop` 分别标记启动检查、运动监督与异常停车检查。每个有效样本记录设备毫秒时间、主机单调时间、机器人模式以及七轴 `q`、`q_d`、`dq`、`dq_d`，单位为 rad 和 rad/s。数据来自原有监督循环，约每 20 ms 读取一次。等待人工确认、SDK 阻塞及采样之间的变化无法重建。
- 转腕时分别核对实测末端姿态与实测 J7、期望末端姿态与期望 J7。轨迹越界提示中的 `measured` 和 `desired` 表示对应的检查侧。关节跟踪误差单独检查。
- 异常停车后，第一帧作为末端速度估计的起点，仍检查时间、关节、位姿及接触等状态。跨越制动过程的平均速度不参与停稳判定。后续需要连续两个有效采样区间，且各自结束时处于 Idle、关节和末端速度符合停稳条件，才会报告 `stop_confirmed`。仅有一帧 Idle 无法确认停车。
- 末行 `summary` 中的 `limit_rad_s` 和 `desired_limit_rad_s` 分别为 J7 实测和期望速度上限。`first_j7_exceedance` 给出运动监督期间首次观察到的 J7 超限时刻、带符号的实测和期望速度。`max_motion_interval_ms` 是相邻有效运动样本的最大设备时间差。`completed` 表示到位，`stop_confirmed` 专指异常停车确认。若出现 `STOP UNCONFIRMED`，立即按现场停止流程处理，勿等待日志。
- 缓冲区最多保留最近 30000 条记录。`dropped` 为丢弃计数，`unavailable` 为保留的不可用样本数。强制终止进程或写盘失败可能导致日志缺失。该日志不能用于证明完整运动路径安全，也无法补录之前的故障。

## Button 摆放与启动检查

Button R8 使用 160 mm 立方体底座、50 mm 间隙和 65 × 65 × 20 mm 按钮帽。释放时帽中心高 220 mm，顶面高 230 mm。按压目标由初始帽中心沿 Base Z 下移 15 mm 得到。旧版 R7 摆放图仅适用于旧模型。

本版采用 4,505,600 步权重。CPU 测试 100/100 局触发，其中 93 局在触发后达到 25 mm 过压阈值。平均峰值约 28.64 mm。成功判定不保证松开按钮，软件不提供按压深度保护。首次接触前须单独评估行程和受力。

**两机同步更新并重启。** Button 策略标识以 `-r8-closed-x` 结尾，关窗以 `-push-v3-jaw90` 结尾。旧控制器不能混用。Button 使用 MA Home，开合轴沿 Base +X。仿真 EE 的 −45° 用于补偿模型安装角，实机不额外旋转。先确认闭爪反馈，两个观测帧使用实测闭合端对应的零开度，第四维固定 +1。Home 指垫中心标称高度 74.868 mm。

在 Opti 用 `./scripts/panda_reset --cartesian-home --task button --dry-run` 离线核对目标，EE XYZ 为 (435, −38, 149) mm，XYZW 为 (0, 0, 0, 1)。

按钮释放后，将按钮帽中心放在 Base X 610 mm、Y −38 mm 附近，边缘与基座坐标轴对齐。训练范围为 X 590 至 630 mm、Y −158 至 82 mm、偏航 ±8°。稳定采样后，终端和 setup.json 的 placement 给出实际位置、校正后的偏航角、回到训练中心的有符号偏移量及目标在 TCP 范围内的各轴余量。

Button 超出训练范围会提示偏差并写入 setup.json 和 summary.txt。默认自动启动时，范围外也可能直接启动，不会停下来等待确认。若目标到任一 TCP 边界的余量小于 4 mm，策略保存 setup.png 及 setup_valid=false 的 setup.json，并在发出 BUTTON READY 之前中止。此项检查只比较目标点和坐标范围，不验证按压路径或净空。调整前确认已停稳且控制器未授权，调整后重新启动策略采集初态。

## 离线核对

两台电脑使用同一份任务名和训练契约。在仓库根目录运行以下命令即可离线检查，无需启动 ROS、机械臂、相机、夹爪。已有策略文件的任务会运行离线推理。

```bash
./scripts/panda_policy --list
./scripts/panda_policy --task push_cube
./scripts/panda_policy --task push_cuboid
./scripts/panda_controller --task button --action 0.5 0 -0.5 -1
./scripts/panda_controller --task hammer --action 0.5 0 -0.5 -1
```

预览显示 `execution_disabled: true`。最后两条命令的 Base 请求增量都是 [0, −10, −10] mm。Button 第四维强制为 +1，Hammer 保留 −1。预览只转换动作，未进行 IK、轨迹、接触、制动距离或净空验证。

<a id="七任务固定时域评估"></a>

## 实机步数上限与固定时域评估

七个 Lab 任务的频率为 8 Hz，最多接纳 200 步。Reach、Push Cuboid、Button、Window Open、Window Close 和 Hammer 实机默认在首次连续达标后最多再接纳 10 步。成功确认使用 success_frames，Button 使用 1 个有效帧，其他任务默认连续 3 个有效决策帧。初始观测和等待启动的帧不计入。以首次确认时的控制器步数为准，例如第 51 步确认，上限为 61，第 196 步确认则仍为 200。后续离开目标、重复达标或暂停恢复均不延长。人工停止、故障及其他保护可以更早结束回合。

需要固定 200 步对比时，在 4090 启动策略时设置 `PANDA_FIXED_HORIZON=1`，例如 `PANDA_FIXED_HORIZON=1 PANDA_VIDEO=overlay ./scripts/lab push_cuboid policy`。两种模式应分开统计。旧任务 push_cube、离线回放及 Mock 保持原有时域。

- 控制机按原流程授权最多 200 步。策略在动作中附带绝对步数上限 stop_step，控制器仅在接纳动作时收紧预算。短授权不被延长。控制器的 horizon 仅表示已用完有效预算。核对 episode.json 的 step_limit、executed_steps、evaluation_complete 及两端的停止记录。
- 两台机器同步更新部署代码。控制器在 RobotState 中回传 task_start_sequence 和 task_steps，分别标识本次授权和已接受动作数量。重复推理、跳帧、拒绝的动作不增加控制器步数。旧的提前结束请求不再受支持。
- 有效步数上限处的最终评分使用控制器确认停稳并回到 disarmed 后的有效新观测。保持相机和 Reader 工作，等待终态记录后再复位。七任务在发现停稳后最多等 2 秒，超时记为 missing_final_observation，final_success 保持 null。
- 七任务统一读取 frames.jsonl 的 episode 及 episode.json。仅将 evaluation_complete 为 true 的回合纳入完整评估，同时核对控制器停稳记录与 observed_steps。详见[指标说明](LAB_PERCEPTION_CN.md#基于观测的成功判定)。

## 单文件策略部署

Reach、Push Cuboid、Window Open、Window Close、Button 和 Hammer 的 SAC 已[随 Git 同步](../README.md)。使用默认 Expert 时可省略下文命令中的 `--checkpoint` 及其路径。先用 `./scripts/panda_policy --task reach` 核对实际文件和推理结果。旧的本地任务配置不会覆盖默认权重。

实验室推理机只需部署仓库、PyTorch 和原有感知与 ROS 运行环境。SAC 使用原生 Lab best.pt，BC 使用[训练机保存的确定性 GeneralPolicy](LAB_PERCEPTION_CN.md#bc-generalpolicy-的部署约定)。不需要安装 fm-state-replay、ManiSkill 或复制 FM 模型、教师、数据集、优化器。只使用可信来源的权重文件。

```bash
./scripts/panda_policy --task reach --checkpoint /models/best.pt
./scripts/panda_policy --task reach --checkpoint /models/policy.pt
```

以上命令在当前 Python 环境中检查契约、模型和一次合成推理，七个任务通用。独立检查其他权重时显式传入 `--checkpoint`。此选项不会切换 `scripts/lab` 正式会话使用的随仓 Expert。旧 NPZ 目录仍执行原有清单和数值校验。

完成下方 Reach 现场配置、外参验证并启动 ROS Reader 后，可运行以下命令。切换 SAC 和 BC 只需替换文件路径。

```bash
./scripts/panda_policy --task reach --checkpoint /models/policy.pt --inference-only
```

七任务均通过 lab_perception.py 使用同一个异步调度器、39D 观测构建器和 LabPolicy.act。推理进程不发布 ROS 指令。默认读取 configs/local/camera.yaml、configs/local/calibration.yaml 和 configs/tasks/<任务>.yaml。可指定 --live、--episode 和 --output。默认输出到新建的 outputs/<任务>-<时间戳>，启动时打印路径。

## 授权前初始化

独立 Reach 运动测试保留原有起点检查。Lab 的 J7 转腕保留起点、路径和交接检查。普通直线回位后应查看日志中的位置与姿态误差，持续偏移时核对实测位置、指令位置和提交目标。

单独运行 `panda_policy --inference-only` 会初始化目标，不发动作。正式 `./scripts/lab TASK policy` 由父进程管理发送端，默认控制器下无需再做确认。**SETUP READY** 不是等待人工检查的提示。若要在运动前复核 `setup.png` 和目标坐标，先按[预演步骤](DAILY_STARTUP.md#4-新权重首次现场复核)单独预演。采样期间不运行策略、不计成功、不占用 200 步。授权后，物体和机器人状态继续实时更新，39 维观测最后三维与成功判定共用同一个冻结目标。

以下是可选的独立诊断流程。只有显式传入 `--episode` 才使用指定回合文件。

| 方式 | 操作 |
|---|---|
| 自动 | 设置 `goal_mode: auto`，也兼容 `goal_world_m: auto`。按[各任务几何规则](LAB_PERCEPTION_CN.md#回合管理与实测反馈)从稳定初态或标定终点计算。Reach 自定义自动回合另填实测 `table_z_base_m`，按钮应处于释放状态。Hammer 同时采集锤和钉盘，钉盘须完全弹出并朝 Base +X，默认自动采零。 |
| 两次摆放 | 仅推块支持 `goal_mode: capture`。先把物体摆在期望终点并保持静止，启动采集。看到 `goal.png` 和恢复提示后，将场景恢复到初态，退出操作区域，在推理终端按 Enter。无交互终端时可在本次输出目录创建空文件 `initial.ready`。第二次稳定后才保存完整设置。 |
| 固定 | 在 `goal_world_m` 填写 Policy World 下实测的三维坐标，单位为米，删除显式的 auto 或 capture 模式。仍需采集稳定初态。 |
| 复用 | 设置 `setup_from` 指向上次的 `setup.json`，路径相对于本回合 YAML。此项优先，跳过终点采集，重新测量初态。要求任务、相机坐标系、外参、CAD 修正和钉盘零位相符，每个物体中心与参考初态相差不超过 5 mm。 |

只采集设置时，在推理机运行下列命令。无需 checkpoint，不启动发送端、不授权。使用新的输出目录。成功后退出，记录诊断日志和 `episode.json`，不加入正式实验的 `summary.csv`。

```bash
python3 scripts/lab_perception.py --task push_cube --live configs/local/camera.yaml \
  --episode configs/local/episodes/push_cube.yaml --setup-only --output outputs/setup_001
```

例如，比对 SAC 和 BC 时，在两次正式运行的 `configs/local/episodes/push_cube.yaml` 都加入以下一行，各自使用新的运行目录。

```yaml
setup_from: ../../../outputs/setup_001/setup.json
```

**稳定性判定**使用 8 Hz 决策时钟上的不同时间戳样本。所有任务每个定位阶段采集 10 帧（约 1.1 秒），至少保留 9 帧且有效样本跨度至少 1 秒。只使用新鲜、与机器人状态对齐且已跟踪的位姿。逐轴按中位数和 MAD 剔除离群点，阈值取 1 mm 与 3.5 × 1.4826 × MAD 的较大值。每个物体的最近两帧都必须有效。XY 各轴标准差不超过 2 mm，Z 不超过 3 mm，前后半段均值距离不超过 2 mm。用保留点的均值作为中心。旋转仅记录最后有效帧，复用检查只比较位置，朝向需人工核对。

丢失、重注册、状态未对齐或采样间隔超过 0.5 秒会清空采样窗口。Reach 首次采样限时 120 秒，其余采样阶段限时 15 秒，模型加载和两次摆放之间等待确认的时间除外。初始化时提前授权、就绪后机器人会话或相机流变化、首个动作前检测到物体偏移超过 10 mm 会中止。仅 Reach 支持在未授权且同一相机流的情况下恢复跟踪并复查 10 个稳定样本，详见[Reach 三步启动](REACH_QUICK_CN.md)。其他任务就绪后丢失跟踪仍会中止。检查画面、标定、状态反馈和摆放后，用新目录重新运行。稳定性不能排除系统性标定误差或持续误识别。`setup_valid` 只记录采集检查结果，运动仍须独立授权。

## 实时目标显示

在推理机的图形桌面上给实时命令加 `--visualize`。默认关闭。以下两条命令分别用于只采集和正式推理，按需选择。启动前按上节准备现场状态，每次使用新目录。

```bash
python3 scripts/lab_perception.py --task push_cube --live configs/local/camera.yaml \
  --episode configs/local/episodes/push_cube.yaml --setup-only --visualize \
  --output outputs/setup_view_001

./scripts/panda_policy --task push_cube --checkpoint /models/push_cube/best.pt \
  --inference-only --visualize --output outputs/push_cube_view_001
```

默认使用简洁视图。橙色三维包围框来自同一帧的相机位姿和 CAD 尺寸，绿色十字与轮廓表示目标，蓝色小点表示 TCP。锤体用 FoundationPose 位姿，钉盘用深度和标定轴估计的位姿。使用这个窗口时无需再启动 `live_perception.py --show`，避免两个进程争用 L515。

| 窗口按键 | 功能 |
|---|---|
| `D` | 切换简洁和调试视图。调试时增加 CAD 坐标轴、黄色误差线、目标坐标、感知和策略输出频率、详细计分信息。 |
| `B` | 单独开关物体包围框。调试坐标轴由 `D` 控制。 |
| `G` | 单独开关目标图形、坐标和误差线。距离和回合计分继续更新。 |
| `Q` 或 `Esc` | 只关闭显示。 |

- Reach 和开关窗显示容差球的三个截面。推块显示目标高度处的圆，调试时显示高度误差。按钮和钉盘显示压入方向与剩余轴向距离。视线与运动轴重合时箭头可能缩成一点。二维重合不代表三维达标。
- 初始化自动显示采样进度和原始样本各轴标准差，多物体时各轴取最大值。过滤后的结果见 `setup.json`。就绪后显示冻结目标的 Base 坐标。执行时自动隐藏初始化统计。只采集模式完成时窗口自动退出，可打开 `setup.png` 复查。
- 执行期间显示任务、步数、距离或剩余深度和累计 `Episode success`。调试视图中的 `In goal` 表示当前几何条件成立，`Confirmed` 表示达到连续帧要求。跟踪丢失、过期或未对齐时显示红色状态，隐藏无效测量。目标标记仍可见。
- 窗口使用同一次决策的 RGB 和状态，最多 8 Hz。独立 OpenCV 进程只保留一帧待显示数据，处理不及时会跳帧。需要带 GUI 的 OpenCV，无桌面时可直接省略该选项。窗口也可用于异步 `--live --episode` 诊断。
- **在窗口按 Q、Esc 或关闭窗口只结束显示，机器人仍可能继续运动。** 授权、停机和急停均沿用[控制器流程](PANDA_HARDWARE_ROS.md#启动与授权)。

## 实验日志

正式运行自动记录。相同父目录下的回合共用一份 `summary.csv`。默认保存在 `outputs/`。要按实验分组，可指定 `--output`，每回合使用新目录。例如在完成上述准备后，启动第 7 阶段的 Reach 推理。

```bash
./scripts/panda_policy --task reach --checkpoint /models/policy.pt --inference-only \
  --experiment fm-state-replay --stage 07 --seed 42 \
  --output outputs/bc_stage_07/reach_001
```

三个标签均可省略，仅写入日志。`--seed` 记录训练种子，不会改变推理。独立发送端仍按[启动与授权流程](DAILY_STARTUP.md#5-已验收任务的正式评估)读取本回合的 `outputs/bc_stage_07/reach_001/frames.jsonl`。控制器授权和硬件监督保持独立。

| 文件 | 记录内容 |
|---|---|
| `setup.json`、`setup.png` | 目标来源、Base 与 Policy World 目标、物体初态、稳定性统计、TCP 与夹爪开度、带标记的现场图。两次摆放另存 `goal.png` |
| `experiment.json` | run_id、UTC 开始时间、任务、策略来源、实验标签、权重文件名和 SHA-256、配置文件摘要，以及可用的推理机 Git 版本与工作区改动标志 |
| `perception.jsonl` | 每个已处理相机帧的物体位姿、状态、失败原因和各感知阶段耗时 |
| `frames.jsonl` | 8 Hz 调度、有效的 39D 观测、策略动作和计分。`policy_ms` 测量策略调用和动作转换，`decision_ms` 还包括观测构建和判定 |
| `execution.jsonl` | 发送端记录 sent、receipt、result 或 error。按 request_id 和 state_sequence 对照已发送动作和匹配的回执。一个目录只接受一次发送会话 |
| `episode.json` | 推理端统计、执行步数、成功指标、状态和耗时分位数。可捕获的中断和运行异常会保留已有计分，标记评估不完整 |
| 上一级 `summary.csv` | 推理端和发送端分别在结束时按 run_id 更新同一行，含策略耗时 P50/P95、成功指标、sent、accepted、rejected 和停止原因 |

等两个进程退出后再分析。空列表示缺少记录。accepted 和 rejected 统计发送端收到的匹配回执。接纳请求不保证机械臂已到位，丢失回执也可能使计数与控制器不同。对照 executed_steps、execution_outcome、stop_reason 和控制端停稳记录。短授权也可能产生 horizon，应检查 executed_steps 是否达到 step_limit 并核对 evaluation_complete。

配置摘要用于比对版本，复现实验需另存对应的现场配置和权重。日志不复制完整配置、模型、原始 RGB-D 序列或视频。初始化会保存部分标定值和带标记的现场照片，分享前检查内容。进程被强制杀死、断电或磁盘故障时可能只有部分文件。启动失败或中断后使用新目录。已有不同表头的 summary.csv 会保留并提示冲突。

需要无运动策略预览时使用 [lab_perception.py 诊断模式](LAB_PERCEPTION_CN.md)，不要传 --task-stream。Mock、回放和普通预览沿用原有诊断文件，均不写正式实验汇总。

## 任务与模型

Push Cube 使用 `push_cube`，默认模型目录为 `artifacts/panda-push-cube-lab`。

| 任务 | 观测对象 | 仿真目标参数 | 夹爪 |
|---|---|---|---|
| [reach](../configs/tasks/reach.yaml) | Cube | 初始方块上方，半径 50 mm | 固定闭合 |
| [push_cube](../configs/tasks/push_cube.yaml) | Push Cube | Base +Y 110 mm，半径 35 mm | 固定闭合 |
| [push_cuboid](../configs/tasks/push_cuboid.yaml) | 长方体 | Base +X 默认 150 mm，可选 200 mm，半径 60 mm | 策略控制 |
| [button](../configs/tasks/button.yaml) | 按钮帽 | 激活深度 15 mm | 固定闭合 |
| [window_open](../configs/tasks/window_open.yaml) | 把手中心 | 从全关开始，目标开度 130 mm，Base +X 有向位移 ≥100 mm 达标 | 策略控制 |
| [window_close](../configs/tasks/window_close.yaml) | 把手中心 | 初始开度 80 mm，距推算关闭目标 ≤25 mm（总行程 205 mm） | 策略控制 |
| [hammer](../configs/tasks/hammer.yaml) | 锤体、钉盘 | 钉子目标行程 34 mm | 策略控制 |

表中参数来自训练环境，不能直接用作机械臂位移指令。各 YAML 的 `success` 记录训练判据类别。七任务的可观测状态判定见[回合管理](LAB_PERCEPTION_CN.md#回合管理与实测反馈)。

- [公共契约](../src/panda_deployment/lab_tasks.py)校验 39 维观测、4 维动作、实测 TCP 参考、20 mm/轴、8 Hz、200 步，以及任务、夹爪、掩码、Home 和指垫中心。闭合 Home TCP 标称高度 74.86837 mm，实机偏移是估算值。动态任务采用仿真模型估算 TCP，张开时 Home TCP 标称高度为 88.75 mm。
- 正式任务读取仓库内的 `configs/tasks/<task>.yaml`。旧的 `configs/local/tasks` 覆盖文件不生效。替换推理权重时显式传入 `--checkpoint`。
- 默认检查模型目录中的 manifest.json。也可在任一预览命令后加 `--contract 路径` 检查原生契约 JSON、含 contract 的配置或含 source_contract 的导出清单。该检查不读取 .pt 权重。缺少清单时 checked_contract 为 null，使用公共参数预览。missing_files 只表示文件缺失情况，不验证权重或数值一致性。
- 旧版 Push 烟雾测试和旧版 Reach 权重不属于 Lab。禁止通过重命名文件或修改模型元数据替代任务适配。

## Reach 迁移与配置

Reach 内置 `goal_world_m: auto`。每轮开始前手动摆放方块，目标采用初始稳定中心的 XY 和 Base Z 150 mm。就绪后目标冻结，重新注册不会更新目标。训练时方块中心在 Base X 485–615 mm、Y −88–12 mm 内采样，目标高度在 80–250 mm 内采样。实机固定高度只覆盖其中一个切面。

正式运行前检查 `setup.png` 中的本轮目标和实际场景。用 `python3 scripts/lab_setup.py check --role gpu --task reach` 检查推理环境。

Reach 实机使用[六任务启动入口](#六个-expert-共用的启动入口)。

## Push Cube 离线检查

`push_cube` 保留模型和动作检查，未列入 `HOME_TASKS`，没有实机启动入口。以下命令不连接硬件。

```bash
./scripts/panda_controller --task push_cube
./scripts/panda_policy --task push_cube --checkpoint /models/push_cube/best.pt
```

第一条预览内置参数，第二条检查指定模型和推理契约。七任务的实测 EE 合速度告警和停止阈值分别为 40 和 80 mm/s。实机启动使用内置限位，仍需现场核对净空与停车距离。

## Hammer 动态夹爪

本节的动态夹爪要求适用于 **push_cuboid、window_open、window_close、hammer**。每个任务均从已张开且静止的夹爪开始，用当前开度计算 TCP。Push Cuboid 保持 MA Home 的 EE 姿态。Window Open 和 Window Close 使用 +90° Home。Hammer 启动时自动采集钉盘零位，使用下述实机姿态。

**Hammer 起始姿态** 实机使用 MA Home 0°，EE 姿态 XYZW 为 [0, 0, 0, 1]。夹爪张开，两指垫中心连线沿 Base X。仿真在首步前旋转 −45° 补偿安装角，实机无需重复补偿。新策略标识为 `panda-hammer-lab-real-v2-fix2-open-x`，两端须同步更新并重启。若当前仍在旧 −45° 姿态，初始化可能转腕回到 0°。先核验现场安装方向、夹爪及往返路线净空。

**旧配置迁移** 两台机器同步更新。四项动态任务的协议标识包含 `-sim`，禁止混用旧发送端或旧控制器。原有固定 TCP 文件无法用于动态任务。`lab_setup.py init` 仅创建缺失文件。工具几何来源和运行参数见下文。使用仿真默认权重，不使用 `--deployment-home` 对照权重。

四项任务与其他物体任务共用 8 Hz 决策、单回合授权、任务发送端、超时保护和受控停机。第四维由策略控制，映射到 Robotiq 目标字节 0 至 255。统一控制器入口会按需自动准备夹爪。策略结束时不会自动释放。机械臂单独接触只告警，碰撞仍停止。

### 动态夹爪指令确认

启用 Opti 的 `opti-2f85-228` 配置后，四个动态任务按位置反馈估算指垫间距。有效、新鲜的 gPO 为 228 或 229 时动态 TCP 估算采用 0 m。229 是线性开度模型的零点，未单独标定为闭合端点。控制器事件 robotiq_opening 和摘要 last_opening_event 记录 229、230 及不可用开度的寄存器、采样时间和开度估计。Button 必须确认闭合端点，动态开度估算不适用。零开度不会代替回显、接触、暂停恢复或末步到位确认。Reach 仍按固定闭爪条件检查。

每个新 rPR 只发送一次。控制器逐次轮询，要求发送后的新反馈满足 gGTO=1 且 gPR 等于请求值。gPO 是实际位置，夹爪收到目标时可能仍在运动。末步到位及接触判定单独执行。

- 四个动态任务按 8 Hz 请求动作。非末步在等待夹爪回显时仍可接纳新鲜 XYZ，使用最新实测位姿和开度计算目标。控制器要求动作引用的机器人样本年龄不超过 200 ms。夹爪每次只允许一条未确认指令。回显等待期间或延迟回显后引用旧状态时，跳过本次夹爪分量，不缓存补发。机械臂可能在夹爪尚未到位时运动。
- 末步须等待上一条回显，延迟回显后还要等引用新状态的决策。最后一个动作被接纳后，机械臂在一个动作周期结束时按原计划受控停车。即使夹爪尚未回显，也不延迟机械臂制动。确认停稳后保持机械臂静止监督，单独等待夹爪到位或有效闭合接触。动态任务的到位反馈须在末步接纳后 500 ms 内取得，制动时间计入该预算。原指令回显时限单独从发送时刻计算。故障、人工停止、张开接触、断连、反馈失效和超时仍按保护流程结束。
- 控制器事件 robotiq_final 记录末步指令、寄存器反馈、发送与采样时刻、经过时间及异常。控制器摘要 final_gripper 保留最后一次检查。仅 gPO 等于目标且 gOBJ 仍为 0 时不能判定到位。
- 4090 遇到跟踪帧时间晚于最近机器人状态时，最多等 25 ms 补齐右端样本。仍要求同一段有效历史、原有的采样间隔和新鲜度，无法插值则跳过。可查看 `episode.json` 中的 `timing_ms.alignment_wait` 与 `scheduler.unaligned`。
- 每个目标的指令回显上限为 500 ms。反馈失效、断连、故障、人工停止和原运动监督继续生效。机器人采样间隔上限仍为 100 ms，夹爪反馈最大年龄为 300 ms。发送端 500 ms 动作看门狗独立运行，等待回显不会重置它。迟到的回显不解除已锁定的故障。
- Opti 日志记录 `robotiq_sent`、`robotiq_waiting_for_echo`、`robotiq_ack`、`robotiq_ack_timeout` 和 `robotiq_echo_lost`。用 `sent_ns` 对应同一条指令，`ack_ms` 是发送到本机观察到匹配反馈的时间差。反馈事件含 gPR、gPO、gGTO 和 gOBJ。超时或已确认的回显丢失会触发 `robotiq_target_not_acknowledged`。

### Push Cuboid 摆放和姿态

[查看摆放俯视图](push_cuboid_placement.png) · [下载 A4 实际尺寸模板](push_cuboid_placement.pdf)

从 Home 夹爪中心在桌面的投影沿 Base +X 量 95 mm，保持 Y 不变，即为建议摆放中心。

将 40 × 80 × 40 mm 长方体的长边沿 Base Y 摆放，中心靠近 Base X 530 mm、Y −38 mm。训练初态范围为 X 525–535 mm、Y −58 至 −18 mm，偏航 ±5°。Policy 启动后在终端及 `setup.json` 的 `placement` 中给出偏差。超出范围只提示，按建议移动道具后需重启 Policy，重新采样初态。实机自动目标默认从实测初态沿 Base +X 平移 150 mm，Y 和 Z 保持初值。起点 X 530 mm、Y −38 mm 时，目标 X 为 680 mm、Y 为 −38 mm。

4090 上默认运行 150 mm 实验并录制叠加视频。

```bash
PANDA_VIDEO=overlay ./scripts/lab push_cuboid policy
```

如需复现训练距离，改用以下命令。

```bash
PANDA_PUSH_DISTANCE_MM=200 PANDA_VIDEO=overlay ./scripts/lab push_cuboid policy
```

仅 push_cuboid 的自动目标支持此变量，允许 150 或 200。若之前导出了环境变量，可用 `unset PANDA_PUSH_DISTANCE_MM` 恢复默认值。固定目标、采集目标和复用设置保留原目标。摆放图和仿真参数表仍标出训练距离 200 mm。启动时核对终端输出及 setup.json 中的 push_distance_mm 和 training_push_distance_mm。成功半径仍为 60 mm，两种距离的实验结果应分别统计。

策略在保持长轴的八种等价姿态中优先选局部 Z 朝上的方向，首帧参考 Base，后续参考上一帧。实测倾斜和位置保留。决策记录的 `cuboid_orientation` 包含原始和策略使用的 World 四元数。

### 动态任务的目标余量与复盘

四项任务共用 `DYNAMIC_TCP_TARGET_MARGIN_M`。以竖直姿态为例，EE 的 Z 硬下界约为 97.37 mm，常规目标下界约为 101.37 mm。硬件 TCP 下限仍为 23 mm，所有开度节点均须通过实测、指令和目标检查。

动态目标按 Base 各轴独立裁剪。若上一条已接纳的目标在 4 mm 余量区内侧，实测位置进入余量区后，目标仍限在内侧。例如竖直姿态下，上一目标高度 101.37 mm、实测高度 99 mm 时，向前且向下的请求保留前进分量，目标高度仍为 101.37 mm。若回合第一条指令的实测位置已经处于余量区，该轴先保持实测位置，之后只允许保持或增加目标净余量，直至回到内侧。丢弃的预览不改变限制，重置时清空上一目标。实测或保持姿态下的当前点越过硬边界时，控制器仍拒绝请求。

离线回归使用回合 `f3ef7e57` 的 52 条接纳回执。按竖直姿态估算实测 EE，使用反馈开度模型重建各步输入。最后 12 步的目标高度保持在 101.37 mm。回放使用原始观测，无法预测新指令下的实际跟踪误差或停车距离。

4 mm 是本次故障回放的临时工程估计。Push 回合 `b032534a` 中，触发时 EE 跟踪误差 0.853 mm，速度 21.48 mm/s。以中断至首次停车检查失败的约 118 ms 做匀速外推，得到 2.53 mm，和跟踪误差相加后向上取整。该回合未确认停车，外推值无法证明最大停车距离，尤其在更高速度或不同负载下。仓库 `offline_experiments/phase6c/p1.csv` 的 MMM 停车峰值 0.737 mm 仅为理想反馈仿真。应按现场同步记录的最大外移量和跟踪误差复核余量。

Opti 的 `Panda episode` 摘要新增以下字段。

- `dynamic_tcp.feedback_width` 按新鲜夹爪反馈和指垫模型估算 TCP，反馈缺失或过期时为 null。`worst_opening` 给出最近边界的开度节点。两者都含位置、最近轴和边界面、带符号净余量以及越界轴和越界毫米数。
- `peak_tracking_error_m` 记录采样期间的最大 EE 跟踪误差。`stop_feedback.net_m` 只记录已确认停车前后两次采样的净位移。停车未确认时不填，SDK 阻塞期间的峰值未知。
- `dynamic_timing` 汇总策略频率、夹爪回显次数、超周期次数、平均及最长延迟、回显到下次夹爪发送的平均间隔和因状态早于延迟回显而跳过的末步请求数。夹爪回显计时从实际发送开始，后续 XYZ 接纳不会重置它。
- `action_flow` 以授权到结束快照的同一时间窗统计接收、丢弃、接纳数量和频率。接收只统计进入控制器回调且匹配本次会话和任务的有效执行请求，不含暂停和预览。丢弃为接收数减接纳数，含被覆盖、未通过检查和结束时未处理的请求。控制器收不到的网络丢包无法计入。原 `observed_action_acceptance_hz` 按首末接纳间隔计算，`observed_arm_submission_hz` 仅计实际提交的机械臂目标。
- `execution.jsonl` 回执中的 `target_robotiq_rpr` 为策略请求，`active_robotiq_rpr` 为当前已发送目标。`gripper_dispatch` 记录发送、保持或失败原因。`awaiting_echo` 和 `pre_echo_state` 表示本步仅接纳 XYZ，次数见 `action_event_counts`。

### 现场参数与离线核对

1. Hammer 按[钉盘初始化说明](LAB_PERCEPTION_CN.md#hammer-钉盘标定)摆好道具。默认 Policy 自动估计本轮盘心零位，目标沿 Base −X 压入 34 mm，无需填写固定钉盘配置。
2. 四项共用 `src/panda_deployment/lab_tasks.py` 的 `DYNAMIC_TOOL`。Lab 训练配置 `configs/tasks.json` 给出 Base 下的 TCP 范围，单位为 mm，最小值 [300, −185, 23]，最大值 [700, 140, 340]。原 EE 限制和碰撞、速度、跟踪保护同时生效。Robotiq 默认运行字节和软件上限均为 rSP=255、rFR=5。运行字节可[按任务配置](../configs/README.md#按任务设置夹爪)。开关窗每轮只在起点采一组 10 帧。开窗从全关开始，关窗从 80 mm 开度开始。
3. 实机开度 0 至 80 mm 对应训练 URDF 在关节角 0.81 至 0 rad 间的内侧间距，按间距线性映射，每 5 mm 取一个点。EE 系 X、Y 偏移按对称模型取零。用张开 TCP 高度 88.75 mm 减实机 Home EE 高度 149 mm 得到张开偏移 −60.25 mm，再按连杆运动学计算其余偏移。闭合、40 mm、张开时的 Z 偏移分别约为 −74.13、−72.03、−60.25 mm。训练观测仍按开度除以 0.085 m。实机三点手量用于对照，未用来拟合曲线。模型估计不保证指尖对桌布和工装的实际净空。运行 `./scripts/panda_controller --task push_cuboid` 可离线查看内置参数。
4. 估计 TCP 和动作目标使用当前反馈开度进行插值。控制器按指令姿态计算所有开度节点共同允许的 EE 目标区间，在六个面各预留 4 mm 的临时目标余量。裁剪会记录 `dynamic_tcp_workspace` 并同步更新 TCP 目标。控制器仍独立检查全部开度和 EE 工作空间。两台机器用标定表摘要核对几何配置。下列命令仅检查本机控制配置，不连接硬件，也不跨主机比较文件。

```bash
python3 scripts/lab_setup.py check --role controller --task hammer
```

### 运行条件

现场验收后，沿用[物体任务启动与授权流程](DAILY_STARTUP.md#5-已验收任务的正式评估)。两机使用同一版本，执行请求逐条验证标定摘要。

- 授权前要求对应任务的起始姿态、静止、夹爪已完全张开并有新鲜反馈。速度或力字节超过现场上限的授权会被拒绝。
- 机械臂动作通过检查并获接纳后才提交同一决策的夹爪目标。相同目标不重复发送。下个决策周期前需收到目标回读，实际开合可跨越多个周期。张开受阻、失联、目标未确认或夹爪故障会中断执行。
- 正常闭合接触可作为夹爪状态。Hammer 达标仍由钉盘压入深度判定。机械臂停稳后复核到位或闭合接触反馈，无法确认时不报告成功。抓持反馈无法单独证明锤子仍被可靠握住。
- 任务结束时不会主动松开锤子。处理工具和复位前核实控制器、夹爪与工具状态。

## 七任务控制器只读预览

用 `./scripts/panda_controller --task button --action 0.5 0 -0.5 -1` 离线检查动作映射，按需替换任务名。实机六任务用 `./scripts/lab button controller --state-only` 做一次只读采样。该命令会保存 JSONL 后退出，不发布 ROS 状态。旧 ROS `--preview-only` 和常驻 `--state-only` 启动方式不满足当前 FCI 连接条件。

## 运行中 FoundationPose 重新注册

七个 Lab 任务共用这套流程。两端更新后重启控制器、Reader 和策略进程。首次注册与摆放检查沿用原流程。

- 运行中触发注册后，策略侧发送暂停心跳。控制器开始减速，确认机械臂停稳且夹爪满足暂停条件后发布本次暂停编号。减速中收到人工停止请求会等待已提交的停车指令完成，超时仍触发后备停车并记录失败。暂停期间任务状态仍可显示为 moving。**条件满足时会自动续跑，人员请保持在工作区外。** 需要中止时使用原有停止流程。
- 固定闭爪任务继续检查闭合端点。如果动态夹爪目标尚未回显，机械臂先减速，夹爪原指令可能继续执行。控制器从原发送时刻起最多等待 500 ms，不下发新目标，超时终止。确认回显后若夹爪仍在运动则发送一次停止请求，核对停止回读。闭合接触或已到位时保持原指令。恢复前需要三次独立反馈，位置变化不超过 3 个计数。张开受阻时等待，不自动续跑。夹爪反馈失效、接触状态改变或位置异常会终止。反馈稳定不能证明物体没有滑落。Panda 单独接触只告警，碰撞及故障联锁保持有效。
- 每次暂停最多 15 秒，重复注册不续期。500 ms 通信看门狗与 60 秒总运动时限继续计时。仅实际接受的动作耗用步数。停稳后连续三个决策周期须取得新鲜、对齐的跟踪帧，所有目标相对暂停前及相邻观测的位置和角度变化须在 10 mm 和 10° 以内，方块考虑旋转对称性。恢复时保留目标和步数，清空观测历史，用实测状态重新推理。超时、通信中断、位姿跳变或人工停止后不自动重启。
- 查看 episode.json 的 pause_count、recovery_count、recovery_failures 和 pause_duration_s。execution_wall_s 从策略首次产生动作起算，active_execution_s 扣除暂停等待，两者均为策略侧统计。控制器恢复回执包含 pause_duration_ms。
