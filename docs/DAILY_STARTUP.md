# 实验室日常启动

六个实机任务均采用**启动即自动初始化**。已通过停车和自动启动验收的任务可用[两终端 READY 自动启动](LAB_V3_TASKS_CN.md#自动初始化与单轮预授权)。下文说明预演及手动授权模式。以下命令以 `button` 为例，整轮在两台机器上使用同一任务名。先看[任务表与摆放条件](LAB_V3_TASKS_CN.md#六个-expert-共用的启动入口)。`push_cube` 仅供离线检查。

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

第二条命令采集 10 帧，保存 JSONL 后退出。核对 Idle、错误、接触、位置与姿态。采样缺口记入 `gaps_after_index_ms`，不单独阻止启动。启动判定允许各关节速度达到 0.1 rad/s，现场仍需确认机械臂已静止。它不持续发布 ROS 状态。`home_action` 仅描述采样对应的动作，不验证路径或夹爪。需要复查时将下列路径换成终端显示的实际文件。

```bash
/usr/bin/python3 -B scripts/controller_state_test.py button --diagnose outputs/controller_state_记录号.jsonl
```

## 3. 准备控制器

**从此步开始可能实际运动。** 先核实空载夹爪、工具、负载、碰撞设置、工装、线缆、全程净空、制动距离和物理急停，人员离开工作区。检查异常时停止测试。Button 使用闭爪和 0°，两项窗口任务使用张开和 +90°。单独执行[腕部回零](LAB_V3_TASKS_CN.md#button-固定转腕与独立回零)另有空载张开要求，不能与控制器同时运行。

**Opti 终端 A**　运行命令即确认已核验[夹爪端点和任务 Home](LAB_V3_TASKS_CN.md#控制器启动时的任务-home)及整条路径。保持前台。通过状态及 SDK 检查后，可能立即激活并全行程开合夹爪、回位或转腕，期间不会再提示输入。以下命令不含 `--when-ready`，确认控制器已启动、保持 disarmed 和 Idle 后，再选择下方流程。

```bash
./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings
```

## 4. 新权重首次现场复核

仅在没有其他发送端、授权或自动等待进程时进行。**本节不授权策略运动。** 复核结束后退出策略，不接着执行第 5 节的授权命令。

- **Button 或其他任务的 READY 预演**　Opti 终端 B 运行 `./scripts/lab button run --preview-ready`，看到等待提示后，在 4090 启动 `PANDA_VIDEO=overlay ./scripts/lab button policy`。核对 `No authorization sent`、`setup.png` 和 `setup.json`。Button R8 仿真留出集有 93/100 局达到 25 mm 过压阈值。15 mm 激活判据不提供按压深度保护，接触前须单独评估行程和受力。
- **窗口首步复核**　[开窗](WINDOW_OPEN_CN.md)保持全关，在 4090 运行 `./scripts/lab window_open review`。[关窗](WINDOW_CLOSE_CN.md)从全关沿 Base −X 打开 80 mm，运行 `./scripts/lab window_close review`。每次只检查一项，取 10 帧核对起点、目标和 `review.json`。此时不要启动 policy 或 run。

记录两端提交、控制器会话和输出目录。此前有 576 ms 决策间隔触发 500 ms 看门狗，READY 通过不能验证运动中持续出帧或停车表现。

## 5. 已验收任务的正式评估

仅用于现场已验收的任务。确认第 3 节控制器处于 disarmed、Idle，没有等待中的预授权。

1. **4090** 运行 `./scripts/lab button policy`。核对本轮 `setup.png`、摆放、目标、跟踪状态和任务 READY。就绪撤销或提示异常时不要授权。
2. **Opti 终端 B** 现场确认后运行 `./scripts/lab button run --reviewed-home`，授权一轮。运行中重新注册可能暂停后自动续跑，人员保持在工作区外。

默认最多接纳 200 步，首次确认成功后最多再接纳 10 步。固定 200 步实验在启动策略时设置 `PANDA_FIXED_HORIZON=1`。两种模式分开统计，详见[步数和终态](LAB_V3_TASKS_CN.md#实机步数上限与固定时域评估)。

[自动初始化与单轮预授权](LAB_V3_TASKS_CN.md#自动初始化与单轮预授权)是另一路径。仅在停车和自动启动均完成现场验收后使用，不与本页的手动授权或预演混用。

## 6. 停止与交接

- **控制器已运行**　同一用户在 Opti 另一终端执行 `./scripts/lab button stop`，向本机当前控制器请求软件停止。发送成功不等于已停稳。准备阶段和独立回零不受此命令控制。
- **正常结束**　核对停稳回执、Idle 和现场静止状态，保持相机与 Reader 工作直至终态记录完成。检查 `outputs/<任务>_real_<id>/` 下的 `summary.txt`、`episode.json` 和 `execution.jsonl`，核对 `step_limit`、`executed_steps` 和 `evaluation_complete`。
- **异常**　出现超时、反射、故障或 `STOP UNCONFIRMED` 时按[现场停机与交接流程](REAL_DEPLOYMENT_CN.md#7-停止与交接)处理，保留两端日志，不自动重试。

## 7. Opti 接触记录

Lab 实机任务在一轮结束后自动保存 `outputs/contact_<session>_<start_ns>.json`。在 Opti 仓库根目录查看最新文件，和 4090 上同一轮的实验目录一起归档。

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

等待 gPR 回显时，控制器仍可接纳新鲜 XYZ，跳过新夹爪分量（`awaiting_echo`）。若延迟回显后收到的决策引用了回显前的状态，仍跳过该夹爪分量（`pre_echo_state`）。跳过的分量不排队补发。末步、暂停及 500 ms 回显超时保护维持原规则。

### Hammer 下降受阻预警（只读）

Opti 在每轮 Hammer 任务中最多发出一次 `hammer_descent_shadow` 英文警告。它只记录一次候选事件，不会触发制动、改变策略指令或替代原有碰撞保护。

当 TCP 比已提交的目标高至少 5 mm、实测 EE 垂直速度绝对值不超过 5 mm/s、基座系 Fz ≤ −8 N，且三个条件同时保持至少 20 ms 时记录。速度采用至少 40 ms 的设备时间窗口。开度缺失、时间戳重复、倒退或间隔超过 50 ms 会重置检测窗口。碰撞或错误样本不能产生预警。

在本轮 `outputs/contact_*.json` 中查找 `hammer_shadow`。首次匹配的指令、步数、设备时间、主机时间、Fz、高度差与垂直速度保存在 `first_warning`。无匹配时为 `null`。`reflex_observed` 表示保留的样本中是否记录到当前错误 `cartesian_reflex`。如果预警之后记录到该错误，`device_lead_ms` 和 `host_lead_ms` 分别给出两种时钟上的样本间隔。该间隔不代表实际停车时间或可用制动余量。

[离线回放说明](../offline_experiments/hammer_contact/README.md)包含不同外力条件和缺帧情况下的比较方法。
