# 实验室日常启动

六个实机任务默认[单轮自动启动](LAB_TASKS_CN.md#自动初始化与单轮预授权)。**与 P15 候选版不同，启动新 Policy 即表示允许执行一轮。仅预演须在 Opti 的 controller 命令加 `--preview-ready`。** 下文说明预演及正式评估。以下命令以 `button` 为例，整轮在两台机器上使用同一任务名。先看[任务表与摆放条件](LAB_TASKS_CN.md#六个-expert-共用的启动入口)。`push_cube` 仅供离线检查。

> **先确认如何停止。** 遇险按实验室物理急停流程处置。准备夹爪、回位或转腕时，ROS 控制器尚未运行，`lab TASK stop` 无法停止这些动作，启动终端 Ctrl+C 只能请求中止。控制器运行后的软件停止和回执见[停止与交接](#6-停止与交接)。关闭画面不会停止机械臂。

首次部署依次核对[双机同步](GITHUB_SYNC.md)、[环境与标定](LAB_SETUP_CN.md)、[现场准备](REAL_DEPLOYMENT_CN.md)和 [Opti 原生制动模块](../native/final_brake/README.md)。此前发生过非预期多关节运动和[末步停车失败](FINAL_STOP_AUDIT_CN.md)。请按现场复核结果决定能否进入运动阶段。

## 1. 离线核对

确认上一轮已停稳，退出旧控制器、策略、Reader 和预授权进程。在两台机器的仓库根目录核对 `git status -sb` 和 `git rev-parse HEAD`。确认代码一致、现场改动已核实。以下命令均不连接设备。

**4090 · metaworld 环境**　检查本机现场配置、模型和策略。核对权重路径与任务名。

```bash
./scripts/lab button check
./scripts/panda_policy --task button
```

**Opti · 系统 Python**　核对控制参数、修补版 Franky 及该任务的绝对目标。

```bash
/usr/bin/python3 -B scripts/lab_setup.py check --role controller --task button
./scripts/panda_reset --cartesian-home --task button --check-sdk
```

## 2. 验证状态流

**Opti**　保持 ROS Master 和夹爪驱动在线，确认 FCI 独占。核对 `configs/local/opti.env` 中的 `ROS_MASTER_URI`、`ROS_IP`、`PANDA_ROBOT_ADDRESS`。下面两条命令读取硬件状态，不发送运动指令。

```bash
./scripts/lab button gripper
./scripts/lab button controller --state-only
```

第二条命令是可选的只读诊断，采集 10 帧并保存 JSONL 后退出。常规启动不再执行这一步，也不会自动生成这份记录。核对 Idle、错误、接触、位置与姿态。采样缺口记入 `gaps_after_index_ms`，不单独阻止启动。只读检查允许各关节速度达到 0.1 rad/s，现场仍需确认机械臂已静止。它不持续发布 ROS 状态。`home_action` 仅描述采样对应的动作，不验证路径或夹爪。需要复查时将下列路径换成终端显示的实际文件。

```bash
/usr/bin/python3 -B scripts/controller_state_test.py button --diagnose outputs/controller_state_记录号.jsonl
```

## 3. 准备控制器

**从此步开始可能实际运动。** 先核实空载夹爪、工具、负载、碰撞设置、工装、线缆、全程净空、制动距离和物理急停，人员离开工作区。检查异常时停止测试。Button 使用闭爪和 0°，两项窗口任务使用张开和 +90°。单独执行[腕部回零](LAB_TASKS_CN.md#button-固定转腕与独立回零)另有空载张开要求，不能与控制器同时运行。

Opti 启动控制器即确认已核验[夹爪端点和任务 Home](LAB_TASKS_CN.md#控制器启动时的任务-home)及整条路径。保持前台。两种模式均会尝试启动错误恢复，回位或转腕后按需准备夹爪。若已复位，自动激活时可能全行程开合。故障原因未排除时不要重新启动。下列第 4、5 节选择其一，每次从已退出旧控制器和旧策略开始。

## 4. 新权重首次现场复核

**Opti 预演**　只验证 READY，不发送策略运动授权。必须等到显示 `PREVIEW ONLY` 再启动 4090。若显示 `LIVE: one automatic start on READY`，不要启动策略，先取消等待。预演通过后先退出两端进程，再启动正式实验。实验组名 `--trial preview` 本身没有禁止运动的作用。

```bash
./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings --preview-ready
```

- **4090 预演**　运行 `PANDA_VIDEO=overlay ./scripts/lab button policy`，核对 Opti 显示 `No authorization sent`，检查 `setup.png` 和 `setup.json`。Button R8 仿真留出集有 93/100 局达到 25 mm 过压阈值。15 mm 激活判据不提供按压深度保护，接触前须单独评估行程和受力。
- **窗口首步复核**　Opti 预演命令换成相应窗口任务。4090 只运行 `./scripts/lab window_open review` 或 `./scripts/lab window_close review`，分别从全关或 80 mm 开度开始。检查 10 帧、起点、目标和 `review.json`。此时不发 READY，Opti 会继续等待。

记录两端提交、控制器会话和输出目录。此前有 576 ms 决策间隔触发 500 ms 看门狗，READY 通过不能验证运动中持续出帧或停车表现。复核完退出策略和控制器，确认停稳。

## 5. 已验收任务的正式评估

仅用于已完成现场停车与自动启动验收的任务。在启动 Policy 前完成摆放、目标、净空与急停核验。超出训练摆放范围仍可能启动。

1. **Opti** 运行 `./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings`。等到显示 `Waiting for a new button policy. LIVE: one automatic start on READY`。等待没有总时限，保持现场值守，Ctrl+C 可取消等待。
2. **4090** 运行 `PANDA_VIDEO=overlay ./scripts/lab button policy`。新策略完成初始化并持续满足 READY 条件后自动运行一轮，独立 `run` 已退役。等待取消、策略退出或一轮结束后不会自动重新授权。下一轮先确认停稳并退出旧进程，再启动控制器。

默认最多接纳 200 步，首次确认成功后最多再接纳 10 步。固定 200 步实验在启动策略时设置 `PANDA_FIXED_HORIZON=1`。两种模式分开统计，详见[步数和终态](LAB_TASKS_CN.md#实机步数上限与固定时域评估)。

## 6. 停止与交接

- **控制器已运行**　同一用户在 Opti 另一终端执行 `./scripts/lab button stop`，向本机当前控制器请求软件停止。发送成功不等于已停稳。准备阶段和独立回零不受此命令控制。
- **正常结束**　核对停稳回执、Idle 和现场静止状态，保持相机与 Reader 工作直至终态记录完成。检查 `outputs/<任务>_real_<id>/` 下的 `summary.txt`、`episode.json` 和 `execution.jsonl`，核对 `step_limit`、`executed_steps` 和 `evaluation_complete`。
- **异常**　出现超时、反射、故障或 `STOP UNCONFIRMED` 时按[现场停机与交接流程](REAL_DEPLOYMENT_CN.md#7-停止与交接)处理，保留两端日志，不自动重试。

## 7. Opti 接触记录

Lab 实机任务在一轮结束后自动保存 `outputs/contact_<session>_<start_ns>.json`。在 Opti 仓库根目录查看最新文件，和 4090 上同一轮的实验目录一起归档。

Opti 终端默认显示结束原因、接纳步数、诊断告警次数和停车确认状态。完整回合摘要在同一文件的 `episode` 字段中。写入失败时回退到 ROS 日志。历史文件可能没有该字段。

- `episode.warning_events` 统计诊断模块产生的 WARNING 事件，包含持续延迟升级，不包含 INFO、仅记录项或模块外直接打印的日志。
- `episode.warning_summary` 保留各项命中样本数、最大值和恢复状态。一次持续告警可能对应多个样本。`episode.dropped_events` 记录队列丢弃数。
- `episode.termination_events` 保存最近 16 条停车诊断快照。夹爪指令和回显仍在顶层 `gripper_events`，开度反馈见 `gripper_feedback`。详见[日志分级](LAB_THRESHOLDS_CN.md#lab-终端与回合记录)。


```bash
ls -t outputs/contact_*.json | head -1
```

记录复用控制器已读取的状态，保留最近 512 帧，包含停车过程读到的状态。故障后后台写入线程最多再等 250 ms 收集 10 帧。断连或控制器退出时可能没有后续帧。记录不发起额外采样，不参与停止判定。

- `relative_ms` 以进入停止流程的时刻为零，负值表示此前。未走停止流程时以本轮总结时刻为零。`summary_index` 是总结前保留的帧数。`robot_ms` 是设备时间，`max_host_gap_ms` 是主机读取的最大间隔。
- `O_F_ext_hat_K` 和 `K_F_ext_hat_K` 分别用基座系和刚度系表示外力估计，前三项为 XYZ 力（N），后三项为 XYZ 力矩（N·m）。`tau_ext_hat_filtered` 按 J1 至 J7 排列（N·m）。`peak_abs` 是各通道采到的绝对值峰值，短时冲击可能落在两帧之间。判断触发原因还要看同一时段的接触、碰撞标志和错误名。
- `tilt_deg` 是实测末端 Z 轴与基座 +Z 的夹角。结合 `ee_z_axis_base` 判断倾斜方向。它只能反映机械臂末端姿态，无法直接测量锤子相对夹爪的滑动。
- `tcp_z_error_mm` 为实测 TCP 高度减去最近提交给机械臂的目标 TCP 高度。正值表示实测位置偏高，运动滞后也可能导致正值。动态夹爪任务缺少新鲜开度反馈时，TCP 相关测量记为 `null`。结合 `accepted_steps` 和 `command_sequence` 对照策略记录。

### 夹爪与 XYZ 时序

4090 的任务发送端在空读后约 2 ms 再查最新完整记录。成功发布后至少间隔 50 ms 才再次读取。Lab 策略周期仍为 125 ms。实际等待还取决于日志写入和进程调度。

- 在 4090 的 `execution.jsonl` 中，`sent.data.ready_to_publish_ms` 从策略就绪算到本地 ROS 发布调用返回。用 `request_id` 匹配 `receipt`。收到回执的时间包含通信与排队。
- 对动态夹爪任务，回执中 `xyz_submit_return_ns` 是 Opti 提交函数返回后的时间。先看 `arm_submitted` 确认是否提交了新运动，再看 `gripper_dispatch`。仅当值为 `sent` 时，`active_gripper_sent_ns` 才属于这条新夹爪指令。两者之差反映软件调用的间隔，无法给出两台电机实际起动的时间差。
- 在 Opti 的 `contact_*.json` 中，用 `session` 和 `command_sequence` 对齐回执。最近 1024 条 `gripper_events` 记录发令、等待、回显及超时等事件。按 `sent_ns` 关联 `robotiq_sent` 和 `robotiq_ack`。`ack_ms` 反映目标寄存器 gPR 回显耗时，不能用于判断夹爪是否到位。
- `gripper_feedback` 保存本轮总结前最近 4096 次可解码的反馈。按 `feedback_ns` 查看 gPO、相邻反馈的 `gPO_delta`、gOBJ 和估算的 `width_estimated_m`。有 `problem` 时不要用该帧估算开度。首次变化只能定位到反馈采样间隔内，可能延续上一条指令的运动。
- 4090 和 Opti 各自使用本机单调时钟。只在同一主机内计算时间差。

每个已接受动作按最新实测开度计算 TCP。动态夹爪目标变化时直接发送，不等上一条 gPR 回显，相同目标不重发。旧日志的 `awaiting_echo`、`pre_echo_state` 已退役。只跟踪最新目标的回显，指令被替换时可能观察不到其回显。末步必须用新鲜反馈确认到位或允许的闭合接触。设备异常、过期反馈和停车未确认仍会中断。

### Hammer 下降受阻预警（只读）

Opti 在每轮 Hammer 任务中最多发出一次 `hammer_descent_shadow` 英文警告。它只记录一次候选事件，不会触发制动、改变策略指令或替代原有碰撞保护。

当 TCP 比已提交的目标高至少 5 mm、实测 EE 垂直速度绝对值不超过 5 mm/s、基座系 Fz ≤ −8 N，且三个条件同时保持至少 20 ms 时记录。速度采用至少 40 ms 的设备时间窗口。开度缺失、时间戳重复、倒退或间隔超过 50 ms 会重置检测窗口。碰撞或错误样本不能产生预警。

在本轮 `outputs/contact_*.json` 中查找 `hammer_shadow`。首次匹配的指令、步数、设备时间、主机时间、Fz、高度差与垂直速度保存在 `first_warning`。无匹配时为 `null`。`reflex_observed` 表示保留的样本中是否记录到当前错误 `cartesian_reflex`。如果预警之后记录到该错误，`device_lead_ms` 和 `host_lead_ms` 分别给出两种时钟上的样本间隔。该间隔不代表实际停车时间或可用制动余量。

[离线回放说明](../offline_experiments/hammer_contact/README.md)包含不同外力条件和缺帧情况下的比较方法。

## 8. 离线核对动作裁剪与终止原因

此步骤需要完整仓库，轻量部署包不含 `tools/audit_lab_motion.py`。在完整仓库根目录运行以下命令。输入可以是单轮输出目录，或只含一个 `execution.jsonl` 的 ZIP。把示例路径换成实际文件。没有 Opti 记录时省略 `--contacts` 及其后面的路径。

```bash
python3 tools/audit_lab_motion.py outputs/hammer_real_*/ --contacts outputs/contact_*.json
```

[分析工具](../tools/audit_lab_motion.py)只读取日志，不连接 ROS、机械臂或 GPU。按会话匹配接触记录，有指令序号时核对末条指令。一个会话有多份接触记录时请分开输入。报告里的 `termination` 表示回合终止原因，`task_success` 仅在正常结束且 `episode.json` 评价完整时报告，否则为 `null`。缺少执行日志的感知初始化失败不在本工具统计范围内。

- `hardware_reflex` 表示终态回执明确记录反射。若只在接触记录的当前错误中发现反射，且回执只报监督失败，则标为 `reflex_observed`，无法仅据此确定先后顺序。
- `clipped` 统计带目标裁剪标记的已接受回执，同一步多种原因只计一次。`missing_limit_info` 表示未记录裁剪字段的已接受回执数。未提交新机械臂运动的动作可通过 `submitted` 区分。
- `edits` 对比策略请求和提交时目标相对实测 TCP 的 Z 增量，单位 mm。该差值不能代替实测位移。`receipt_peaks` 为回执采样峰值，沿用字段标注的 SI 单位，无法覆盖两个回执之间的瞬时峰值。

每轮的 `receipt_bands` 按当前 Lab 参考阈值对已接受回执分别计数。每项的 `normal`、`warning_only`、`over_limit` 和 `missing` 互斥。速度单位为 m/s，距离单位为 m。工具使用固定参考值，回归测试会核对六个任务的配置。

| 回执量 | 仅统计区间 | 上一级区间 | 实机检查位置 |
|---|---|---|---|
| 实测末端合速度 | (40, 80] mm/s | > 80 mm/s | Lab 实测速度告警，原生制动规划独立限速 |
| 实测末端到当前指令的距离 | [36, 45] mm | > 45 mm | 运行时与末步记录，预演和提交保留工作空间约束 |
| 实测末端到本次目标的距离 | [36, 45] mm | > 45 mm | 运行时监督检查当时的活动目标，可能与回执时的目标不同 |

这些计数仅描述策略回执时刻的样本。连续多步可能对应一次告警，回执之间也可能发生超限。判断中断原因应查看终态的 `reason`、`detail` 和对应的接触记录。旧版日志中授权后首步前的原点漂移也可能报告 `tracking_error_limit`，应通过详情区分。
