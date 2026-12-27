# Lab-v3 七任务部署

首次准备现场文件请先看[七任务离线标定和现场预检](LAB_SETUP_CN.md)。

## 五个 Expert 共用的启动入口

两端同步版本并重启控制器、旧 Reader 与策略。使用与 Reach 相同的 ROS、FCI 和场地准备流程。每次切换任务先结束上一轮、核对停稳并退出旧控制器。启动控制器会自动检查夹爪和任务 Home，实际开合、回位或转腕需要分别在本机确认。重复运行策略不会自动触发复位。

| 任务名 | 开始时 | 回合内 | 额外准备 |
| --- | --- | --- | --- |
| `reach` | 闭合 | 固定闭合 | 40 mm 方块 |
| `push_cuboid` | 张开 | 策略控制 | 核对长方体朝向和 Base +X 方向默认 150 mm 的目标 |
| `button` | 张开 | 策略控制 | 按钮释放，开合轴沿 Base Y，EE 相对 MA Home 绕 Base Z 转 +90° |
| `window_close` | 张开 | 策略控制 | [先关后开采集两端](WINDOW_CLOSE_CN.md) |
| `hammer` | 张开 | 策略控制 | 钉盘自动采零、专用 −45° Home 和往返路线 |

**首次先在 4090 的 metaworld 环境运行 `./scripts/lab button check`**。这是本机离线检查，不能代替 Opti 的实机检查。四个动态任务共用下文的指垫表、TCP 范围和夹爪参数。缺少现场数据时不能执行。Reach 原有 `./scripts/reach` 命令仍可用。

**启动前**　此前发生过非预期多关节运动。确认使用经实验室复核的修补版 Franky 及相同的工具、负载、碰撞设置和现场停止方案。项目只接受通过指纹校验的 `.runtime/franky-091-review1`。不回退到系统安装。以下以 Button 为例，先在 Opti 检查环境和状态。

- `/usr/bin/python3 -B scripts/panda_cartesian_home.py --task button --check-sdk` 离线验证版本、构造器及合成绝对关节目标，设备保持断开。
- `./scripts/lab button gripper` 只读检查夹爪。确认独占 FCI、已导出 PANDA_ROBOT_ADDRESS 并准备好[只读采集程序](../offline_experiments/franky_091/state_review/README.md)后，使用 `./scripts/lab button controller --state-only` 查看末端姿态。`home_action` 为 none、home 或 wrist，只表示当前采样对应的动作，不检查路径或夹爪。
- `--reviewed-home` 表示现场已复核本次配置与停止措施。旧命令不会启动运动。准备阶段 ROS 控制器尚未运行，`lab TASK stop` 无法停止准备动作。启动终端 Ctrl+C 请求软件中止，遇险按实验室物理急停流程处置。发生异常或无法确认停车时，保留日志并停止测试。

现场条件和参数均核实后，用同一任务名完成三步。以下以 Button 为例。

1. Opti 运行 `./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings`。
2. 4090 运行 `./scripts/lab button policy`，核对本轮 setup.png，等待 BUTTON READY。录像可前置 `PANDA_VIDEO=overlay` 或 `PANDA_VIDEO=raw`。
3. Opti 另一终端运行 `./scripts/lab button run --reviewed-home`，启动一个最多 200 步的回合。软件停止用 `./scripts/lab button stop`，该命令作用于本机当前控制器。紧急情况按实验室急停流程处理。

统一入口 `./scripts/lab TASK controller --reviewed-home --confirm-fci-and-collision-settings` 依次检查内置参数、修补版 SDK、夹爪端点和任务 Home。只有准备成功才启动 ROS 控制器。单独只读查看用 `./scripts/lab TASK gripper`。

- Reach 要求闭合，指令 rPR=255。Opti 的 `opti-2f85-228` 配置使用实测闭合反馈 gPO=228。Push Cuboid、Button、Window 和 Hammer 要求张开，指令 rPR=0，反馈 gPO≤3。两端都要求 gGTO=1、gOBJ=3 和无故障。
- 连续三帧已到位时直接继续，不发指令。处于另一端点或刚激活张开但缺少指令回显时，核对空载、净空、独占控制和所示参数，按提示输入 `open` 或 `close`。若从复位状态开始，同一次确认还包含激活的全行程开合。确认后重新读取反馈，到位后才启动控制器。
- 反馈过期、接触、正在运动、未知中间位置、其他发布者占用或取消确认都会中止启动。不要自动释放可能夹持的物体。每轮 run 再检查起始端点。若需重新准备，先确认停稳并退出旧控制器，再运行 controller 命令。

每次回合生成独立的 `outputs/<task>_real_<id>/`，终端和 summary.txt 显示英文摘要。录像、重注册暂停和停止行为沿用 Reach 的共用流程。暂停期间可能自动续跑，人员应保持在工作区外。

## 控制器启动时的任务 Home

所有任务共用 Base EE XYZ (435, −38, 149) mm。相对 MA Home 绕 Base Z 的角度为 Button +90°、Hammer −45°、Reach / Push Cuboid / Window 0°，以当前部署任务定义为准。Window 沿用默认姿态，尚未根据新训练模型重新标定。可用 `./scripts/panda_reset --cartesian-home --task hammer` 等命令离线预览。

- 实测及指令均在目标 3 mm 和 0.005 rad 内时跳过运动。任务接纳时仍会复查。
- 姿态偏差在 5° 内时显示直线回位预览。现场确认整个路径后输入 `home`。独立的 `--execute-direct` 保持禁用。
- 超过 5° 时，允许从任意偏航角起转。实测与指令位置均须在 Home XYZ 的 3 mm 内，二者相对指令偏航对应的竖直姿态偏差均须在 0.005 rad 内。预览显示当前关节、目标关节、J7 转角和独立时限。确认现场已经核验全程净空、线缆、空载夹爪和关节轨迹后输入 `wrist`。程序保持前六个关节目标不变，仅改变 J7，确认后重新采样。只规划最短转角，超出关节范围时拒绝运动。读回 SDK 绝对目标与预览不一致时中止。J1–J6 的位置及速度、J7 跟踪和姿态继续受监督。异常时不提交替代关节轨迹。
- 转腕使用单独的低速关节规划。运动监督时 J7 实测速度上限默认为 0.0165 rad/s，J7 期望速度和末端角速度上限仍为 0.016 rad/s。静止及停车确认条件不变。90° 转腕可能持续数分钟。阶段超时为 15 秒加上转角弧度除以 0.006，连续 3 秒没有足够进展即中止。策略运动时限不变。
- 准备阶段 ROS 控制器尚未运行，`lab TASK stop` 尚不可用。可在启动终端按 Ctrl+C 请求受控停止，紧急情况遵循现场急停流程。启动脚本无法验证外部障碍物或线缆，首次实机验证前不要确认运动。

本次 Button 单次试验经现场负责人批准的 J7 实测速度上限为 0.5 rad/s。仅在该次命令前加 `PANDA_BUTTON_J7_TRIAL=1`，不要 export 或写入配置文件。先用 `PANDA_BUTTON_J7_TRIAL=1 /usr/bin/python3 -B scripts/panda_cartesian_home.py --task button --check-sdk` 离线核对。此值仅用于 J7 实测速度保护，不改变规划速度。原先触发停车的 0.01765 rad/s 将不再触发这一项保护。末端角速度、J7 期望速度、静止与停车检查保持原值。

本次 Button 全关节试验单独使用 `PANDA_BUTTON_ALL_JOINTS_TRIAL=1`，无需同时设置 J7 开关。只在单次命令前指定，勿导出。用 `PANDA_BUTTON_ALL_JOINTS_TRIAL=1 /usr/bin/python3 -B scripts/panda_cartesian_home.py --task button --check-sdk` 核对两个实测上限均为 0.5 rad/s。转腕期间 J1–J6 的实测速度保护阈值为默认值的 100 倍，原 J3 速度事件将不再触发该项保护。J1–J6 目标位置固定，位置偏移限制 0.005 rad，期望速度限制 0.005 rad/s。启动、停车、其他任务及策略执行不变。此配置已完成一次 Button 转腕。

新版 Button 试验使用 `PANDA_BUTTON_ALL_JOINTS_TRIAL=j7-2`。相对上述全关节试验，仅把运动中 J7 实测保护阈值从 0.5 提高到 2.0 rad/s，J1–J6 仍为 0.5 rad/s，J7 期望速度上限仍为 0.016 rad/s。旧值 `1` 保持原行为。新版尚未实机验证。

### Button 转腕提速与独立回零

本次试验仅在命令前指定 `PANDA_BUTTON_ALL_JOINTS_TRIAL=lab`，不要 export。旧开关继续使用 0.003。新模式的速度、加速度和加加速度因子均取 Lab-v3 的 0.05。J7 规划速度上限约 0.1305 rad/s，90° 离线轨迹约 12.47 秒，未计入确认及启动时间。运动中 J7 实测、期望和末端角速度检查上限均为 2 rad/s，J1–J6 实测仍为 0.5 rad/s。预览中的 `wrist_angular_limit_rad_s` 用于转腕，`max_angular_speed_rad_s` 仍为 0.016，用于常规 Home 和静止复核。2 rad/s 是软件监督阈值，不能作为实际速度目标。新模式与回零均待现场验收。

离线预览不连接设备，核对两个方向的目标四元数、因子和上限。

```bash
PANDA_BUTTON_ALL_JOINTS_TRIAL=lab ./scripts/panda_wrist_zero --check-sdk
PANDA_BUTTON_ALL_JOINTS_TRIAL=lab /usr/bin/python3 -B scripts/panda_cartesian_home.py --task button --check-sdk
```

独立回零仅适用于 Button 空载张开夹爪、末端竖直且已在 Home XYZ 的情况。先按现场流程停稳并退出原控制器，确认独占 FCI、工具配置、碰撞设置、整条路径及急停条件。回零目标为相对 MA Home 绕 Base Z 的 0°，不把 J7 关节值置零。回零不发送夹爪指令，不做 XYZ 移动，不启动策略或控制器。已到位时直接退出。下列两条是独立的实机验收阶段，勿连续执行。

1. 现场确认后使用 `PANDA_BUTTON_ALL_JOINTS_TRIAL=lab ./scripts/panda_wrist_zero --reviewed-home --confirm-fci-and-collision-settings`。核对转腕预览。从 Button +90° 回零时 J7 预计约 +90°。若与现场不符，取消确认。检查 `completed` 或 `already_home`。有转腕时记录在 `outputs/wrist_button_zero_*.jsonl`。
2. 回零验收后，独立复核再用 `PANDA_BUTTON_ALL_JOINTS_TRIAL=lab ./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings`。J7 预计约 −90°。回到 Button 姿态后启动 ROS 控制器。异常中止后保留日志，先检查原因。

### 转腕日志

出现 `wrist_preview` 后，程序在准备流程退出时把已有采样写入 `outputs/wrist_<任务>_<时间戳>.jsonl`，终端输出 `wrist_trace` 和文件路径。取消预览也可能生成文件。`submission_attempt` 仅表示尝试提交。未进入转腕预览的启动不生成该文件。

- `precheck`、`motion`、`stop` 分别标记启动检查、运动监督与异常停车检查。每个有效样本记录设备毫秒时间、主机单调时间、机器人模式以及七轴 `q`、`q_d`、`dq`、`dq_d`，单位为 rad 和 rad/s。数据来自原有监督循环，约每 20 ms 读取一次。等待人工确认、SDK 阻塞及采样之间的变化无法重建。
- 末行 `summary` 中的 `limit_rad_s` 和 `desired_limit_rad_s` 分别为 J7 实测和期望速度上限。`first_j7_exceedance` 给出运动监督期间首次观察到的 J7 超限时刻、带符号的实测和期望速度。`max_motion_interval_ms` 是相邻有效运动样本的最大设备时间差。`completed` 表示到位，`stop_confirmed` 专指异常停车确认。若出现 `STOP UNCONFIRMED`，立即按现场停止流程处理，勿等待日志。
- 缓冲区最多保留最近 30000 条记录。`dropped` 为丢弃计数，`unavailable` 为保留的不可用样本数。强制终止进程或写盘失败可能导致日志缺失。该日志不能用于证明完整运动路径安全，也无法补录之前的故障。

## Button 摆放与启动检查

Button Jaw90 使用 160 mm 立方体底座、50 mm 间隙和 65 × 65 × 20 mm 按钮帽。释放时帽中心高 220 mm，顶面高 230 mm。按压目标由初始帽中心沿 Base Z 下移 15 mm 得到。旧版 R7 摆放图仅适用于旧模型。

本版采用 4,096,000 步最终权重，未做多权重选优。CPU 仿真开发集触发 50/50，独立测试集触发 98/100。独立测试中 50 回合过压，2 回合满足轻柔成功指标，最大压深约 30 mm。以上为 200 步仿真统计，实机接触表现尚未验证。

**两台主机必须同时更新并重启相应进程。** Button 的策略标识增加 `-jaw90`，旧版与新版不能混用。部署采用实机 MA Home 时两指连线沿 Base X 的现场描述，选取绕 Base Z 正转 90° 的解。仿真初始安装有 45° 偏角，权重内 EE 的 +45° 仅用于校验仿真模型。两者的开合轴均沿 Base Y。TCP 偏移仍由开度决定，沿 EE 的 Z 轴，动作坐标转换不变。

在 Opti 用 `./scripts/panda_reset --cartesian-home --task button` 离线核对目标，EE XYZ 为 (435, −38, 149) mm，XYZW 为 (0, 0, 0.707107, 0.707107)。该复位只允许从目标姿态附近 5° 内返回。启动时的专用转腕流程见上文。不得从仿真成绩推断实机接触安全性。

按钮释放后，将按钮帽中心放在 Base X 610 mm、Y −38 mm 附近，边缘与基座坐标轴对齐。训练范围为 X 590 至 630 mm、Y −158 至 82 mm、偏航 ±8°。稳定采样后，终端和 setup.json 的 placement 给出实际位置、校正后的偏航角、回到训练中心的有符号偏移量及目标在 TCP 范围内的各轴余量。

超出训练范围会提示调整。若目标到任一 TCP 边界的余量小于 4 mm，策略保存 setup.png 及 setup_valid=false 的 setup.json，并在发出 BUTTON READY 之前中止。此项检查只比较目标点和坐标范围，不验证按压路径或净空。调整前确认已停稳且控制器未授权，调整后重新启动策略采集初态。

## 离线核对

两台电脑使用同一份任务名和训练契约。在仓库根目录运行以下命令即可离线检查，无需启动 ROS、机械臂、相机、夹爪。已有策略文件的任务会运行离线推理。

```bash
./scripts/panda_policy --list
./scripts/panda_policy --task push_cube
./scripts/panda_policy --task push_cuboid
./scripts/panda_controller --task button --action 0.5 0 -0.5 -1
./scripts/panda_controller --task hammer --action 0.5 0 -0.5 -1
```

预览显示 `execution_disabled: true`。最后两条命令的 Base 请求增量都是 [0, −10, −10] mm。Button 和 Hammer 均保留第四维 −1。预览只转换动作，未进行 IK、轨迹、接触、制动距离或净空验证。

<a id="七任务固定时域评估"></a>

## 实机步数上限与固定时域评估

七个 Lab-v3 任务的频率为 8 Hz，最多接纳 200 步。Reach、Push Cuboid、Button、Window Close 和 Hammer 实机默认在首次连续达标后最多再接纳 10 步。成功确认使用 success_frames，默认连续 3 个有效决策帧。初始观测和等待启动的帧不计入。以首次确认时的控制器步数为准，例如第 51 步确认，上限为 61，第 196 步确认则仍为 200。后续离开目标、重复达标或暂停恢复均不延长。人工停止、故障及其他保护可以更早结束回合。

需要固定 200 步对比时，在 4090 启动策略时设置 `PANDA_FIXED_HORIZON=1`，例如 `PANDA_FIXED_HORIZON=1 PANDA_VIDEO=overlay ./scripts/lab push_cuboid policy`。两种模式应分开统计。旧任务 push_cube 和 window_open、离线回放及 Mock 保持原有时域。

- 控制机按原流程授权最多 200 步。策略在动作中附带绝对步数上限 stop_step，控制器仅在接纳动作时收紧预算。短授权不被延长。控制器的 horizon 仅表示已用完有效预算。核对 episode.json 的 step_limit、executed_steps、evaluation_complete 及两端的停止记录。
- 两台机器同步更新部署代码。控制器在 RobotState 中回传 task_start_sequence 和 task_steps，分别标识本次授权和已接受动作数量。重复推理、跳帧、拒绝的动作不增加控制器步数。旧的提前结束请求不再受支持。
- 有效步数上限处的最终评分使用控制器确认停稳并回到 disarmed 后的有效新观测。保持相机和 Reader 工作，等待终态记录后再复位。七任务在发现停稳后最多等 2 秒，超时记为 missing_final_observation，final_success 保持 null。
- 七任务统一读取 frames.jsonl 的 episode 及 episode.json。仅将 evaluation_complete 为 true 的回合纳入完整评估，同时核对控制器停稳记录与 observed_steps。详见[指标说明](LAB_PERCEPTION_CN.md#基于观测的成功判定)。

## 单文件策略部署

Reach、Push Cuboid、Window Close、Button 和 Hammer 的 SAC 已[随 Git 同步](../README.md)。使用默认 Expert 时可省略下文命令中的 `--checkpoint` 及其路径。先用 `./scripts/panda_policy --task reach` 核对实际文件和推理结果。旧的本地任务配置可能覆盖默认权重。

实验室推理机只需部署仓库、PyTorch 和原有感知与 ROS 运行环境。SAC 使用原生 Lab-v3 best.pt，BC 使用[训练机保存的确定性 GeneralPolicy](LAB_PERCEPTION_CN.md#bc-generalpolicy-的部署约定)。不需要安装 fm-state-replay、ManiSkill 或复制 FM 模型、教师、数据集、优化器。只使用可信来源的权重文件。

```bash
./scripts/panda_policy --task reach --checkpoint /models/best.pt
./scripts/panda_policy --task reach --checkpoint /models/policy.pt
```

以上命令在当前 Python 环境中检查契约、模型和一次合成推理，七个任务通用。也可在本地任务文件的 artifact 中填写单文件路径。命令行优先。旧 NPZ 目录仍执行原有清单和数值校验。

完成下方 Reach 现场配置、外参验证并启动 ROS Reader 后，可运行以下命令。切换 SAC 和 BC 只需替换文件路径。

```bash
./scripts/panda_policy --task reach --checkpoint /models/policy.pt --inference-only
```

七任务均通过 lab_perception.py 使用同一个异步调度器、39D 观测构建器和 LabPolicy.act。推理进程不发布 ROS 指令。默认读取 configs/local/camera.yaml、configs/local/calibration.yaml 和 configs/tasks/<任务>.yaml。可指定 --live、--episode 和 --output。默认输出到新建的 outputs/<任务>-<时间戳>，启动时打印路径。

## 授权前初始化

七个 Lab-v3 任务及 Reach 独立运动测试共用 3 mm 的 Home 起点位置容差。实测 EE 和指令 EE 到 Home 的三维距离均须满足该限制，姿态误差上限为 0.005 rad。Hammer 沿用专用起始姿态。独立 Cartesian Home 也使用 3 mm 到位容差。起点容差不补偿动作漂移，连续出现同向偏移时应先检查实测位置、指令位置和提交目标。

正式 `panda_policy --inference-only` 对七任务自动执行初始化。先启动现场控制器和 ROS Reader，保持控制器为 `disarmed`。启动推理后等到终端显示 **SETUP READY**，核对本回合的 `setup.png` 和目标坐标，再启动独立发送端并按现场流程授权。采样期间不运行策略、不计成功、不占用 200 步。授权后，物体和机器人状态继续实时更新，39 维观测最后三维与成功判定共用同一个冻结目标。

以下是可选的独立诊断流程。只有显式传入 `--episode` 才使用指定回合文件。

| 方式 | 操作 |
|---|---|
| 自动 | 设置 `goal_mode: auto`，也兼容 `goal_world_m: auto`。按[各任务几何规则](LAB_PERCEPTION_CN.md#回合管理与实测反馈)从稳定初态或标定终点计算。Reach 自定义自动回合另填实测 `table_z_base_m`，按钮应处于释放状态。Hammer 同时采集锤和钉盘，钉盘须完全弹出并朝 Base +X，默认自动采零。 |
| 两次摆放 | 仅推块和开关窗支持 `goal_mode: capture`。先把物体或窗标记摆在期望终点并保持静止，启动采集。看到 `goal.png` 和恢复提示后，将场景恢复到初态，退出操作区域，在推理终端按 Enter。无交互终端时可在本次输出目录创建空文件 `initial.ready`。第二次稳定后才保存完整设置。 |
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

**稳定性判定**使用 8 Hz 决策时钟上的 30 个不同时间戳样本，通常约 3.6 秒。只使用新鲜、与机器人状态对齐且已跟踪的位姿。逐轴按中位数和 MAD 剔除离群点，阈值取 1 mm 与 3.5 × 1.4826 × MAD 的较大值。每个物体至少保留 27 帧，最近两帧有效，跨度至少 2 秒。XY 各轴标准差不超过 2 mm，Z 不超过 3 mm，前后半段均值距离不超过 2 mm。用保留点的均值作为中心。旋转仅记录最后有效帧，复用检查只比较位置，朝向需人工核对。

丢失、重注册、状态未对齐或采样间隔超过 0.5 秒会清空采样窗口。Reach 首次采样限时 120 秒，其余采样阶段限时 15 秒，模型加载和两次摆放之间等待确认的时间除外。初始化时提前授权、就绪后机器人会话或相机流变化、首个动作前检测到物体偏移超过 10 mm 会中止。仅 Reach 支持在未授权且同一相机流的情况下恢复跟踪并复查 30 个稳定样本，详见[Reach 三步启动](REACH_QUICK_CN.md)。其他任务就绪后丢失跟踪仍会中止。检查画面、标定、状态反馈和摆放后，用新目录重新运行。稳定性不能排除系统性标定误差或持续误识别。`setup_valid` 只记录采集检查结果，运动仍须独立授权。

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

三个标签均可省略，仅写入日志。`--seed` 记录训练种子，不会改变推理。独立发送端仍按[启动与授权流程](#已完成现场验收后的入口)读取本回合的 `outputs/bc_stage_07/reach_001/frames.jsonl`。控制器授权和硬件监督保持独立。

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

Push Cube 使用 `push_cube`，默认模型目录为 `artifacts/panda-push-cube-lab-v3`。

| 任务 | 观测对象 | 仿真目标参数 | 夹爪 |
|---|---|---|---|
| [reach](../configs/tasks/reach.yaml) | Cube | 初始方块上方，半径 50 mm | 固定闭合 |
| [push_cube](../configs/tasks/push_cube.yaml) | Push Cube | Base +Y 110 mm，半径 35 mm | 固定闭合 |
| [push_cuboid](../configs/tasks/push_cuboid.yaml) | 长方体 | Base +X 200 mm，半径 60 mm | 策略控制 |
| [button](../configs/tasks/button.yaml) | 按钮帽 | 激活深度 15 mm | 策略控制 |
| [window_open](../configs/tasks/window_open.yaml) | 把手标记 | 滑轨坐标从 0 到 220 mm | 固定闭合 |
| [window_close](../configs/tasks/window_close.yaml) | 把手中心 | 实测开端到关闭端（训练行程 220 mm） | 策略控制 |
| [hammer](../configs/tasks/hammer.yaml) | 锤体、钉盘 | 钉子目标行程 34 mm | 策略控制 |

表中参数来自训练环境，不能直接用作机械臂位移指令。各 YAML 的 `success` 记录训练判据类别。七任务的可观测状态判定见[回合管理](LAB_PERCEPTION_CN.md#回合管理与实测反馈)。

- [公共契约](../src/panda_deployment/lab_tasks.py)校验 39 维观测、4 维动作、实测 TCP 参考、20 mm/轴、8 Hz、200 步，以及任务、夹爪、掩码、Home 和指垫中心。闭合 Home TCP 标称高度 74.86837 mm，实机偏移是估算值。动态任务采用仿真模型估算 TCP，张开时 Home TCP 标称高度为 88.75 mm。
- 正式任务读取仓库内的 `configs/tasks/<task>.yaml`。旧的 `configs/local/tasks` 覆盖文件不生效。替换推理权重时显式传入 `--checkpoint`。
- 默认检查模型目录中的 manifest.json。也可在任一预览命令后加 `--contract 路径` 检查原生契约 JSON、含 contract 的配置或含 source_contract 的导出清单。该检查不读取 .pt 权重。缺少清单时 checked_contract 为 null，使用公共参数预览。missing_files 只表示文件缺失情况，不验证权重或数值一致性。
- 旧版 Push 烟雾测试和旧版 Reach 权重不属于 lab-v3。禁止通过重命名文件或修改模型元数据替代任务适配。

## Reach 迁移与配置

Reach 内置 `goal_world_m: auto`。每轮开始前手动摆放方块，目标采用初始稳定中心的 XY 和 Base Z 150 mm。就绪后目标冻结，重新注册不会更新目标。训练时方块中心在 Base X 485–615 mm、Y −88–12 mm 内采样，目标高度在 80–250 mm 内采样。实机固定高度只覆盖其中一个切面。

正式运行前检查 `setup.png` 中的本轮目标和实际场景。用 `python3 scripts/lab_setup.py check --role gpu --task reach` 检查推理环境。

控制机继续使用 `./scripts/panda_controller --task reach --start --confirm-fci-and-collision-settings`。该命令连接硬件，按[实机部署流程](REAL_DEPLOYMENT_CN.md)完成现场检查后才可启动。发送端使用下方统一的 --execute-task-log 命令，路径替换为本次 Reach 的 frames.jsonl。一次授权对应一次评估，下一回合重新启动推理进程。

## 两个固定闭爪物体任务

适用于 push_cube、window_open。它们和 Reach 共用 action-task 控制器，保持 MA Home、静止检查、固定闭爪反馈、8 Hz 实测 TCP 更新、授权步数上限和停稳确认。控制器不向夹爪发送挤压命令。物体目标和达标由推理机按[可观测状态](LAB_PERCEPTION_CN.md#回合管理与实测反馈)判定，控制器不使用 Reach 的 TCP 目标半径判定这些任务。

### 离线检查

七个任务统一使用 `Limits.lab_task(task)` 的内置 EE 工作区、动力学、跟踪容差、超时与速度监督。实测合速度超过 40 mm/s 告警，超过 80 mm/s 停止。规划因子仍为 0.05。实机启动拒绝外部限位覆盖。每种工具和场景仍需核对净空与停车距离。

```bash
./scripts/panda_controller --task push_cube
./scripts/panda_policy --task push_cube --checkpoint /models/push_cube/best.pt
```

两条命令分别在控制机和推理机运行，均不连接硬件。测试通过表示文件可读且契约匹配，仍需按下方只读预览检查目标及现场净空。回合文件配置有效的 ipc_directory、固定闭爪 TCP 和目标。Window 使用自动目标时还需关闭位置和开启轴。此流程不执行复位。

### 已完成现场验收后的入口

先按[控制器部署流程](PANDA_HARDWARE_ROS.md#启动与授权)完成现场检查并退出只读节点。以下示例中，第一条命令会连接硬件，启动本身不授权。第二条在装有感知依赖的推理机运行，需要已验证外参、处于工作状态的 ROS Reader 和相机配置。输出目录须为新目录。

```bash
./scripts/panda_controller --task push_cube \
  --start --confirm-fci-and-collision-settings

./scripts/panda_policy --task push_cube --checkpoint /models/push_cube/best.pt \
  --inference-only \
  --output outputs/push_cube_run01
```

SAC 与确定性 BC 只需替换 checkpoint。推理端在[授权前初始化](#授权前初始化)时冻结目标。等到 SETUP READY 并核对 setup.png 后，推理机在已加载 ROS 环境的单独终端启动唯一发送端。只使用该回合实时生成的 frames.jsonl。

```bash
/usr/bin/python3 -B scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" \
  --execute-task-log outputs/push_cube_run01/frames.jsonl
```

等待发送端提示后，在控制机按现有 xyz-access 流程独立授权，步数范围为 1 至 200。一次授权对应一次回合。切换任务时重启对应控制器和推理会话。启动推理和授权分离，Mock、回放、同步诊断以及普通预览均不产生可执行记录。

- 发送端检查会话、序号和观测时间。超过 200 ms 的观测不能发送。跟踪丢失不会重复发布旧动作，持续缺少新动作会触发原有控制器看门狗。
- 达标后继续推理，直到授权步数耗尽或独立停止条件触发。成功统计与控制器停止原因分别保存。
- 关节与笛卡尔接触、碰撞、超速、跟踪误差和夹爪反馈异常仍按现有联锁处理。感知达标不会覆盖控制器故障。接触类任务若触发硬件接触标志会中断，需现场验证。

## Hammer 动态夹爪

本节的动态夹爪要求适用于 **push_cuboid、button、window_close、hammer**。每个任务均从已张开且静止的夹爪开始，用当前开度计算 TCP。Push Cuboid 和 Window Close 保持 MA Home 的 EE 姿态。Button 使用上文的专用 Home。Hammer 启动时自动采集钉盘零位，仍需下述手腕对齐。

**Hammer 起始姿态** 以默认仿真首步前的姿态为准。相对 MA Home 绕 Base Z 轴 −45°，EE 姿态 XYZW 约为 [0, 0, −0.38268343, 0.92387953]。控制器检查测量和指令姿态，保留原来的 Home 位置和容差。此换算假定现场工具安装方向与 MA 坐标定义一致，需现场核验 EE、指垫中心和工装净空。控制器启动时按上文流程准备转腕。未指定任务时 Cartesian Home 仍使用单位姿态。未验收起始姿态及到达和返回路径时只做离线检查。

**旧配置迁移** 两台机器同步更新。四项任务的协议标识增加 `-sim` 后缀，禁止混用旧发送端或旧控制器。原有固定 TCP 文件无法用于动态任务。`lab_setup.py init` 仅创建缺失文件。工具几何来源和运行参数见下文。使用仿真默认权重，不使用 `--deployment-home` 对照权重。

四项任务与其他物体任务共用 8 Hz 决策、单回合授权、任务发送端、超时保护和受控停机。第四维由策略控制，映射到 Robotiq 目标字节 0 至 255。统一控制器入口会按需提示准备夹爪。策略结束时不会自动释放。硬件接触和碰撞联锁仍然有效。

### 动态夹爪指令确认

启用 Opti 的 `opti-2f85-228` 配置后，四个动态任务按位置反馈估算指垫间距。有效、新鲜的 gPO 为 228 或 229 时动态 TCP 估算采用 0 m。229 是线性开度模型的零点，未单独标定为闭合端点。控制器事件 robotiq_opening 和摘要 last_opening_event 记录 229 及不可用开度的寄存器、采样时间和开度估计。gPO ≥ 230、反馈过期或驱动报错时开度仍不可用。零开度不会代替回显、接触、暂停恢复或末步到位确认。Reach 仍按固定闭爪条件检查。

每个新 rPR 只发送一次。控制器逐次轮询，要求发送后的新反馈满足 gGTO=1 且 gPR 等于请求值。gPO 是实际位置，夹爪收到目标时可能仍在运动。末步到位及接触判定单独执行。

- 四个动态任务按 8 Hz 请求动作。非末步在等待夹爪回显时仍可接纳新鲜 XYZ，使用最新实测位姿和开度计算目标。控制器要求动作引用的机器人样本年龄不超过 200 ms。夹爪每次只允许一条未确认指令。回显等待期间或延迟回显后引用旧状态时，跳过本次夹爪分量，不缓存补发。机械臂可能在夹爪尚未到位时运动。
- 末步须等待上一条回显，延迟回显后还要等引用新状态的决策。最后一个动作被接纳后，机械臂在一个动作周期结束时按原计划受控停车。即使夹爪尚未回显，也不延迟机械臂制动。确认停稳后保持机械臂静止监督，单独等待夹爪到位或有效闭合接触。到位反馈须在末步接纳后 500 ms 内取得，制动时间计入该预算。原指令回显时限单独从发送时刻计算。故障、人工停止、张开接触、断连、反馈失效和超时仍按保护流程结束。
- 控制器事件 robotiq_final 记录末步指令、寄存器反馈、发送与采样时刻、经过时间及异常。控制器摘要 final_gripper 保留最后一次检查。仅 gPO 等于目标且 gOBJ 仍为 0 时不能判定到位。
- 4090 遇到跟踪帧时间晚于最近机器人状态时，最多等 25 ms 补齐右端样本。仍要求同一段有效历史、原有的采样间隔和新鲜度，无法插值则跳过。可查看 `episode.json` 中的 `timing_ms.alignment_wait` 与 `scheduler.unaligned`。
- 每个目标的确认上限为 500 ms。反馈失效、断连、故障、人工停止和原运动监督继续生效。机器人采样间隔上限仍为 100 ms，夹爪反馈最大年龄为 300 ms。发送端 500 ms 动作看门狗独立运行，等待回显不会重置它。迟到的回显不解除已锁定的故障。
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
2. 四项共用 `src/panda_deployment/lab_tasks.py` 的 `DYNAMIC_TOOL`。Lab-v3 训练配置 `configs/tasks.json` 给出 Base 下的 TCP 范围，单位为 mm，最小值 [300, −185, 23]，最大值 [700, 140, 340]。原 EE 限制和碰撞、速度、跟踪保护同时生效。现场确认的 Robotiq 运行字节和软件上限均为 rSP=255、rFR=5。关窗每轮采集两端，开窗仍需配置 `WINDOW_FIXTURE`。
3. 实机开度 0 至 80 mm 对应训练 URDF 在关节角 0.81 至 0 rad 间的内侧间距，按间距线性映射，每 5 mm 取一个点。EE 系 X、Y 偏移按对称模型取零。用张开 TCP 高度 88.75 mm 减实机 Home EE 高度 149 mm 得到张开偏移 −60.25 mm，再按连杆运动学计算其余偏移。闭合、40 mm、张开时的 Z 偏移分别约为 −74.13、−72.03、−60.25 mm。训练观测仍按开度除以 0.085 m。实机三点手量用于对照，未用来拟合曲线。模型估计不保证指尖对桌布和工装的实际净空。运行 `./scripts/panda_controller --task push_cuboid` 可离线查看内置参数。
4. 估计 TCP 和动作目标使用当前反馈开度进行插值。控制器按指令姿态计算所有开度节点共同允许的 EE 目标区间，在六个面各预留 4 mm 的临时目标余量。裁剪会记录 `dynamic_tcp_workspace` 并同步更新 TCP 目标。控制器仍独立检查全部开度和 EE 工作空间。两台机器用标定表摘要核对几何配置。下列命令可在不连接硬件的情况下提前比较两份文件。

```bash
python3 scripts/lab_setup.py check --role controller --task hammer
```

### 运行条件

现场验收后，沿用[物体任务启动与授权流程](#已完成现场验收后的入口)。两机使用同一版本，执行请求逐条验证标定摘要。

- 授权前要求对应任务的起始姿态、静止、夹爪已完全张开并有新鲜反馈。速度或力字节超过现场上限的授权会被拒绝。
- 机械臂动作通过检查并获接纳后才提交同一决策的夹爪目标。相同目标不重复发送。下个决策周期前需收到目标回读，实际开合可跨越多个周期。张开受阻、失联、目标未确认或夹爪故障会中断执行。
- 正常闭合接触可作为夹爪状态。Hammer 达标仍由钉盘压入深度判定。机械臂停稳后复核到位或闭合接触反馈，无法确认时不报告成功。抓持反馈无法单独证明锤子仍被可靠握住。
- 任务结束时不会主动松开锤子。处理工具和复位前核实控制器、夹爪与工具状态。

## 七任务控制器只读预览

用于核对部署策略产生的 4D 动作在当前实测姿态下对应的 TCP、EE 和 Robotiq 目标。此模式连接硬件读取状态，不创建运动授权接口，也不发布夹爪命令。七个任务各有独立的协议标识。两台电脑需使用同一份回合几何参数。

1. 现场确认 FCI、碰撞设置和工作空间，退出旧控制器后再启动预览。Reach 在 OptiPlex 使用以下命令。

```bash
./scripts/panda_controller --task reach --preview-only \
  --confirm-fci-and-collision-settings
```

核对启动摘要中的 `execution_mode=preview` 和 `configuration_path=builtin://lab-v3/reach`。默认采用与执行一致的闭爪 TCP 模型偏移。可选的 `--episode` 用于核对偏移，不会为 4090 补全目标或完成标定。此模式与 `--state-only` 互斥，均不提供运动授权通道。若仅需对照历史现场配置，Reach 也保留同时显式指定 `--episode` 与 `--limits` 的文件预览路径，该路径不代表正式执行限位。

其余任务也默认使用内置参数。下例需要先补齐动态工具实测信息。

```bash
./scripts/panda_controller --task hammer --preview-only \
  --confirm-fci-and-collision-settings
```

2. 推理机运行 ROS Reader，订阅 /panda_hardware/state。按[七任务感知说明](LAB_PERCEPTION_CN.md)完成相机和任务标定后，在感知环境中运行异步实时推理。替换任务和权重即可使用 SAC 或 BC。

```bash
python3 scripts/lab_perception.py --task hammer --live configs/local/camera.yaml \
  --episode configs/local/episodes/hammer.yaml --checkpoint /models/policy.pt \
  --output outputs/hammer_preview01
```

3. 在推理机已加载 ROS 环境的独立终端中，使用与 Reader 相同的 ROS_STATE_DIR。命令等候下一条新鲜记录，发送一次预览请求后退出。

```bash
python3 scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" \
  --preview-log outputs/hammer_preview01/frames.jsonl
```

核对 preview_accepted、execution_disabled、actual_tcp_base_m、candidate_ee_target_base_m、candidate_robotiq_rpr。反馈来自控制器当前测量，可能与相机采集时刻有差异。动态任务根据当前实测开度插值计算同一决策的 TCP 和 EE 偏移，缺失或超出标定范围会拒绝预览。固定闭爪任务要求反馈开度为零，动作第四维为 +1。

只有两侧对齐状态均为 disarmed、跟踪有效且观测未过期的真实策略决策会写入 controller_preview。Mock、同步诊断、回放、终止帧和跟踪失败帧均不提供此字段。该字段只供 --preview-log 使用。预览通过不能证明接触任务可安全执行。预览配置不能用于运动授权。

## 运行中 FoundationPose 重新注册

七个 Lab-v3 任务共用这套流程。两端更新后重启控制器、Reader 和策略进程。首次注册与摆放检查沿用原流程。

- 运行中触发注册后，策略侧发送暂停心跳。控制器开始减速，确认机械臂停稳且夹爪满足暂停条件后发布本次暂停编号。减速中收到人工停止请求会等待已提交的停车指令完成，超时仍触发后备停车并记录失败。暂停期间任务状态仍可显示为 moving。**条件满足时会自动续跑，人员请保持在工作区外。** 需要中止时使用原有停止流程。
- 固定闭爪任务继续检查闭合端点。如果动态夹爪目标尚未回显，机械臂先减速，夹爪原指令可能继续执行。控制器从原发送时刻起最多等待 500 ms，不下发新目标，超时终止。确认回显后若夹爪仍在运动则发送一次停止请求，核对停止回读。闭合接触或已到位时保持原指令。恢复前需要三次独立反馈，位置变化不超过 3 个计数。张开受阻时等待，不自动续跑。夹爪反馈失效、接触状态改变或位置异常会终止。反馈稳定不能证明物体没有滑落。Panda 接触、碰撞及故障联锁保持有效。
- 每次暂停最多 15 秒，重复注册不续期。500 ms 通信看门狗与 60 秒总运动时限继续计时。仅实际接受的动作耗用步数。停稳后连续三个决策周期须取得新鲜、对齐的跟踪帧，所有目标相对暂停前及相邻观测的位置和角度变化须在 10 mm 和 10° 以内，方块考虑旋转对称性。恢复时保留目标和步数，清空观测历史，用实测状态重新推理。超时、通信中断、位姿跳变或人工停止后不自动重启。
- 查看 episode.json 的 pause_count、recovery_count、recovery_failures 和 pause_duration_s。execution_wall_s 从策略首次产生动作起算，active_execution_s 扣除暂停等待，两者均为策略侧统计。控制器恢复回执包含 pause_duration_ms。
