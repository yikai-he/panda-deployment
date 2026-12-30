# Panda Hardware Controller 诊断与等价重构

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

## 1. 目的和范围

在 `panda-deployment-github/` 的 main 分支、干净基线 `1d31638d22eef2ba2e3f1db775fd78a7c9b8f0e4` 上，先记录原始控制行为，再实施 Phase 1 诊断和 Phase 2 结构整理。只用离线数据及替身。本文不授权实机运行，不涉及 Phase 3 的参数或策略调整。

## 2. 重构前的主要问题

- `run_controller` 同时负责 ROS 资源、授权、动作选择、节拍、复位、夹爪及监督。流式判断依赖夹爪停止回调是否存在，还受 resetting 影响。
- `submit` 混合协议消费、安全准入与 SDK 提交。校验过程中已有状态变化，不能把整段校验视为无副作用的纯函数。
- 同一条回执中的 tracking error 与 Reach 在线监督可能指不同距离。通用的拒绝或停止结果也可能掩盖原先的接触、跟踪或 SDK 错误。
- 授权步数、接纳数、实际下发数可能不同。原日志难以将某次拒绝的候选位置与仍在执行的目标对应起来。

## 3. 项目结构与规模

入口仍在 scripts，纯计算、诊断和进度放在 src/panda_deployment。测试使用 tests/test_controller_replay.py 和 tests/controller_1d31638.json。未改启动脚本、模型、配置或旧工作树。

| 指标 | 基线 | Phase 2 |
|---|---:|---:|
| panda_hardware_controller.py | 1742 | 1855 |
| run_controller（包含内部回调） | 468 | 421 |
| submit / supervise / stop | 102 / 70 / 65 | 94 / 73 / 69 |
| submit_xyz_action / execute_episode_reset | 96 / 103 | 109 / 103 |
| 相关生产代码行 | 3339 | 3679 |
| 相关测试代码行 | 3000 | 3363 |
| 控制器 / 相关生产函数数 | 71 / 153 | 79 / 179 |
| 最大函数长度 | 468 | 421 |
| 本次新增生产模块 | 0 | 2 |

口径为文件物理行数和 Python AST 的 FunctionDef（含方法、内部函数，从 def 到最后一条语句）。生产范围为下表九个文件；测试为 test_franky_backend_ros、test_franky_readonly、test_episode_reset、test_action_adapter、test_panda_first_move、test_ros_robot_state 和新增回放，不计 JSON。诊断增加了总代码量。主循环减少 47 行，动作分派改为独立的 handle_action，提前返回取代多层嵌套。没有测量圈复杂度或实时性能。

## 4. 模块职责

| 文件 | 职责与变动 |
|---|---|
| scripts/panda_hardware_controller.py | 修改。保留唯一控制循环、SDK 所有权、状态机、订阅与停止。显式 ExecutionMode、协议门控、动作分派、流式中断、复位预览和夹爪反馈判定分开 |
| scripts/ros_state_reader.py | 不变。远端状态接收、策略结果新鲜度和发送 |
| franky_readonly.py | 不变。读取原始状态，校验和估计速度 |
| control_protocol.py | 不变。ROS 消息类型、校验、序列化与反序列化 |
| action_adapter.py | 不变。策略世界坐标、TCP 和基座 EE 转换、限幅及接纳 |
| franky_motion.py | 修改。共用距离、位移和运动范围检查，保留姿态、动力学、运动构造与停止原语。Limits 保存仅供诊断的有效动力学配置 |
| episode_reset.py | 修改。向外部路径校验器发送前排除新增元数据，保留原始请求结构 |
| task_progress.py | 新增。保存剩余步数、下次可提交时刻、最近动作与手臂提交时间，按调用方提供的单调时钟计算间隔 |
| diagnostics.py | 新增。沿用 Franky termination 事件格式，维护每次授权的有限摘要，无控制器、机器人或 ROS 操作句柄 |

## 5. 控制数据流

1. ROS1 命名空间为 `/panda_hardware`。本地单步使用 command、receipt、state、result 和 arm、stop 服务。网络预览/策略使用 state、action_preview、action_preview_result，执行时还有 result。夹爪沿用 `/Robotiq2FGripperRobotInput` 和 `/Robotiq2FGripperRobotOutput`。本地 Unix 数据报负责 XYZ/任务授权、停止和复位。保持原 session、sequence、消息结构和 CLI。
2. 主循环先处理本地请求和停止/复位，再读状态。检查设备时间、主机间隔和速度可用性，得到 M、C、姿态及夹爪测量。检查发送端、反馈、当前运动，再处理授权、单步或任务完成及夹爪。构造待发布状态，随后处理策略消息并发布回执和该状态。回执与同一轮状态可能反映不同阶段。
3. 待处理队列只保留最新一条，最近状态缓存最多 64 条。预览、XYZ 重复心跳、已过序号、任务耗尽、模式不匹配各有原分支。丢弃和显式拒绝分别处理。授权前的样本不能代替授权后的状态。
4. Push 从种子或上次接纳目标累积，限制增量再裁剪到训练范围。Reach 以提交时最新实测 TCP 为基准，观测样本用于关联，不要求上一点到达。候选转换为基座 EE，保持命令姿态。任务接纳后才调用 adapter.accept，单步 XYZ 在 completed 后提交候选。
5. Controller.submit 依次处理解码、状态、会话、序号、有效期、时间戳、夹爪字段、准入、授权原点、规划器姿态、共享预算及工作空间。序号和时间戳仍在各自检查点消费。公开回执可能将底层异常映射成 target_outside_workspace 或 target_step_limit。
6. 有更新时先构造 Absolute CartesianMotion，复查中断、授权、命令及状态有效期，按原条件调用 move(asynchronous=True)。普通流式 hold，最后一次为有限运动，必要时相同目标也会重新提交。无更新可消耗一步。提交异常仍考虑 SDK 已启动的可能，先按原流程停机再返回拒绝。
7. 运动监督先查期限，再查模式、错误、接触、碰撞、工作空间、速度、Reach 的 M-C、运动范围及姿态，然后按 joined 状态 poll 或检查结束。非末步意外结束仍失败。异常停止时先处理任务夹爪，再按条件 poll、平滑停止或 StopMove、join、检查后续状态，最后发布原结果并写摘要。没有新线程、等待或 SDK 查询。

## 6. 状态和生命周期

- LOCAL、STATE_ONLY、PREVIEW、XYZ、TASK 区分接口。Push/Reach 是策略维度，resetting 是临时覆盖。旧的直接构造调用仍可通过 stop_gripper 选择任务模式。
- disarmed → armed 需要通过准入，任务还检查 SDK 空闲。授权超时回 disarmed。接纳后进入 moving，流式更新维持 moving。安全拒绝可消耗单步授权。协议层拒绝按各自阶段处理。
- 普通单步确认 Idle、落点和进度后 completed → disarmed。流式末步等待 SDK 完成、后续 Idle 和调度条件，task_step_limit 以 stopped 结果结束，控制器回 disarmed。没有逐点到达或逐点静止要求。
- 外部正常停止进入 stopped。故障进入 fault。任务拒绝通常触发 task_action_rejected，expired_or_unknown_xyz_state 例外，仍受看门狗约束。首步未接纳时可以没有 MotionResult。旧 fault_reason 的优先级不变。
- 固定和动态 Reset 保留原会话收尾、新会话、验证、静止检查、分段运动和夹爪恢复。分段仍走单步监督。准备、确认、SDK 生命周期和发布回调仍由原控制循环协调，以保留异常与清理顺序。

## 7. Position Error

所有距离以米表示。M 为基座实测 EE，C 为同一快照规划器命令 EE，T 为候选或已接纳的 EE 目标。TCP 含工具偏移，不能直接与 EE 相减。

| 新字段 | 含义 |
|---|---|
| measured_to_commanded_ee_m | ‖M−C‖ |
| commanded_to_target_ee_m | ‖C−T‖ |
| measured_to_target_ee_m | ‖M−T‖ |
| combined_translation_budget_m | hypot(T−C) + dist(M,C) |
| remaining_translation_budget_m | max_step_m 减去上述预算，负值表示超出 |

摘要顶层用最后请求，active_geometry 用最后接纳目标。监督结束时的重算值可能不同于准入瞬间。共享预算严格大于阈值才拒绝，另查 M、C、T 和 M+(T−C) 的空间约束。保留原 hypot/dist 和浮点比较。旧 tracking_error_m 在提交回执中为实测到候选的距离，运动结果取原路径传入的误差或空值。Reach 的 tracking_error_limit 可来自 M-C，授权期还检查相对授权原点的偏移。

## 8. Deadline 和 Watchdog

| 环节 | 保持的时钟与边界 |
|---|---|
| arm | 单调时钟 10 秒，达到期限失效。命令还要通过 Unix 时间的授权起点检查 |
| 命令和状态锚点 | 命令 Unix 时间、授权包及观测锚点单调时间分别检查。within_ttl 只处理 0 ≤ age < TTL。命令上限 1 秒，单步 XYZ 锚点 1 秒，任务锚点 500 ms。远端 valid_policy 保留含等号上界 |
| 状态 | 主机单调年龄和相邻采样间隔超过配置上限时失败，上限最多 100 ms。设备毫秒时间另查严格推进和最大间隔 |
| 任务心跳 | 非收尾阶段距最近有效更新 ≥500 ms 触发停止。收尾仍检查连接数。夹爪反馈另有 300 ms 新鲜度条件 |
| 运动 | 第一次提交路径设置 now + timeout，后续替换不续期。最后动作取原期限与 now + 2 秒之早者。到期优先于本轮 poll |
| 调度 | 默认 8 Hz，可选 4–20 Hz。末步后等待 max(策略周期, 125 ms) + 20 ms，仍需 final_idle_confirmed。join 与流式停止后的静止确认各保留原 2 秒等待逻辑 |

## 9. 诊断字段

日志器 `rosout.panda_hardware` 保留原 `Franky termination` 及回执字段。新增 `Panda episode ` 后接一条 JSON，首因存在时用 WARNING，否则用 INFO。每次成功授权对应一份摘要，Reset 按分段授权记录。授权前错误、纯预览、整条 Reset 路线准备及进程异常退出不保证有摘要。只在结束时序列化，记录最多八条次生异常，写摘要失败不参与控制决策。

| 字段组 | 用法 |
|---|---|
| episode_id、controller_session_id、execution_mode、policy_task、timestamp | 会话和授权起始单调时间组成内部 ID。timestamp 是结束事件的 Unix 纳秒，停止流程用进入 stop 的快照 |
| action_sequence、authorized_step_count、accepted_action_count、rejected_action_count、arm_submission_count | 最后请求序号、授权步数、接纳、显式拒绝与成功返回的动作提交数。队列覆盖和静默丢弃不计拒绝，停止动作和抛异常的 move 不计成功提交 |
| measured_ee_position、commanded_ee_position、initial_authorized_ee_position、submission_tcp_base_m | 终止时实测、命令、授权起点和最后候选计算时使用的实测 TCP。时间点不同，单位均为基座米 |
| requested_target_ee_position、previous_target_ee_position、active_target_ee_position、last_submitted_target_ee_position | 最后候选、该请求前的接纳目标、最后接纳目标、最近成功下发的手臂目标。无更新时后两者可能不同 |
| actual_ee_speed_m_s、configured_max_speed_m_s、configured_max_acceleration_m_s2、configured_max_jerk_m_s3 | 速度估计的线速度范数与生效配置分列。后三项是应用旧上限后的配置值 |
| dynamics_configuration_source、approved_dynamics、relative_dynamics_factor | legacy、first_move 或 approved_dynamics，是否启用批准配置，及按速度、加速度、jerk 排列的 SDK 比例。比例不是实测速度 |
| action_age_ms、action_state_age_ms、robot_state_age_ms、time_since_last_accepted_action_ms | 本地消息没有推理生成时刻，第一项为 null。其余分别从关联状态、当前样本和最近接纳路径时间计算，不能据此推算跨机推理时延 |
| elapsed_time_s、episode_elapsed_s、motion_elapsed_s、remaining_motion_deadline_s、remaining_finalization_deadline_s | 前两者从授权开始，运动从首次提交路径开始。原始运动期限与收尾有效期限各自减去事件时刻，允许负值 |
| observed_action_acceptance_hz、observed_arm_submission_hz | 分别使用通过提交路径的原有 now 采样，按 (次数−1)/首末间隔估算。未满两次或间隔非正为 null，不代替回执频率 |
| robot_mode、current_errors、last_motion_errors、joint_contact、cartesian_contact、joint_collision、cartesian_collision、gripper_status、gripper_fault | 状态样本、已有原始快照与夹爪 gOBJ/gFLT。读状态失败时原始快照可能是上次读数，不推断本次有效 |
| termination_stage、termination_reason、primary_failure_code、primary_failure_reason、failed_check、rejection_reason | 阶段、结束原因、首个诊断故障与细节、映射前几何检查异常、对外拒绝原因 |
| secondary_failure_reason、secondary_failures、sdk_exception、stop_requested、stop_confirmed、final_controller_state | 首个后续错误码、有限错误列表、捕获的 SDK 路径异常、是否进入非正常完成的停止处理、静止确认及最终状态。stop_requested 不等于调用 robot.stop，未执行确认时可能为 null |

## 10. 分析一次中止

1. 用 session 和 sequence 对齐 action_preview_result、原有 Franky 事件和摘要。先看 accepted / rejected / submission 计数。没有回执时排查队列覆盖、重复包和连接。
2. 先读 primary_failure_reason、failed_check、rejection_reason，再读 termination_reason、secondary_failures 和 final_controller_state。例如模拟接触后 join 失败时，首因细节是 robot reported cartesian_contact，后续为 controlled_stop_failed，最终 fault。
3. 拒绝时比较 requested 与 active。Reach 正向 5 mm 偏差示例中，‖C−T‖ 约 17 mm，‖M−C‖ 约 5 mm，剩余 −2 mm。首步未接纳，无活动目标，也没有 MotionResult。
4. 超时时分别读运动和收尾剩余时间。若收尾已到期而原运动期限尚有余量，检查 final_target、poll 和后续 Idle。若为 xyz_action_sender_disconnected，用首因细节区分连接数异常和心跳超时。不可仅根据最终 fault 判断根因。

## 11. 离线复现

在项目根目录运行。此处环境为 Python 3.12.3、pytest 7.4.4。使用 Fake Robot、Fake ROS、Mock SDK、临时配置与离线样本，GPU 回归关闭。无设备地址，未启动硬件入口。

```bash
unset PANDA_ROBOT_ADDRESS
export PANDA_GPU_REGRESSION=0 PYTHONDONTWRITEBYTECODE=1
python3 -m pytest -q -ra --tb=short
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests/test_controller_replay.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -ra --tb=short
sha256sum tests/controller_1d31638.json
git diff --check
```

Golden 文件每行依次是接纳数、拒绝数、FakeRobot 目标 move 调用数（含抛异常的调用）、首次拒绝步、拒绝原因、末状态、MotionResult 原因和轨迹摘要。故障未必有动作拒绝。摘要按排序键 JSON 对状态/序号、读数、运动构造参数、调用顺序、完整策略回执、夹爪输出和结果计算 SHA-256。它不包括全部状态报文字节、真实调度抖动或新诊断。冻结文件校验值为 `a25096362aa40f3d211c706ffd5c941dd68fb9c836e956614d4d665b619fd1ee`。失败时检查差异，不要用当前实现刷新基线。

## 12. 验证结果

| 禁用插件自动加载 | 通过 | 失败 | 跳过 |
|---|---:|---:|---:|
| 原始套件 | 489 | 0 | 7 |
| 原实现单独运行新增特征测试 | 84 | 0 | 0 |
| Phase 1 | 583 | 0 | 7 |
| Phase 2 | 591 | 0 | 7 |

新增 102 项为 65 条确定性轨迹、18 个几何边界、1 个状态与策略时间边界、9 组终止诊断、1 个日志故障、Push 覆盖、TTL 端点、5 个模式和首步拒绝摘要。分步筛选测试分别通过 32、58、62、116、81、31、10 项，彼此有重叠。跳过项涉及 GPU、缺失模型、PyTorch 和原生 RealSense 投影对照。L515 预热超时本次未复现。没有放宽旧断言或等待时间。

默认加载插件时，基线 469 通过、20 失败、7 跳过，Phase 2 为 571 通过、20 失败、7 跳过。两次失败节点逐项相同，5 项 caplog 为空、15 项等待 Fake ROS 回馈超时。隔离插件后消失，未证明具体插件根因。Phase 1 未另跑默认插件组合。

### 合成稳态实验

合成 workspace 为基座 [0,1]³ m，初始 M=(0.25,0.125,0.5) m，C=M−(bias,0,0)，偏差沿基座 X。使用两份 policy_*_cube_ros_smoke.yaml，max_step_m=0.020，批准动力学 (0.010 m/s, 0.025 m/s², 0.25 m/s³)，运动期限 60 s，8 Hz，最多 200 步。正向输入为 [0,a,0,(−1)^k]，k 从 0 开始。Push a=0.04（0.2 mm），Reach a=0.12（12 mm），世界 Y 映射到基座 X。每次接纳后 Fake Robot 朝目标最多推进 0.2 mm，保留非零关节速度和规划器速度。有限末目标由替身模拟结束，没有验证实际落点或物理可达性。

| 正向任务 | Bias mm | 接纳 | 拒绝 | 目标 move | 首次拒绝步 | 原因 | 末状态 |
|---|---:|---:|---:|---:|---:|---|---|
| Push | 0 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Push | 1 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Push | 3 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Push | 5 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Push | 10 | 0 | 1 | 0 | 1 | 共享预算超限 | fault |
| Reach | 0 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Reach | 1 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Reach | 3 | 200 | 0 | 200 | — | 步数用尽 | disarmed |
| Reach | 5 | 0 | 1 | 0 | 1 | 共享预算超限 | fault |
| Reach | 10 | 0 | 1 | 0 | 1 | 共享预算超限 | fault |

步数用尽的结果为 task_step_limit。预算拒绝原文为 `initial EE gap plus requested translation exceeds the step limit`。首步失败无 MotionResult。下列场景可按 JSON 中的 task/bias/case 检索。

- reverse 两任务五档均接纳 200 步。alternate 零偏差交替方向也都接纳 200 步。
- zero 固定 M，两任务 0/1/3/5 mm 均接纳 200 步，10 mm 首步拒绝。该样本 2×abs(0.25−0.24)=0.020000000000000018 m，严格大于 0.020。没有引入 epsilon。
- correct 固定 M，a=max(−1,−bias_mm/scale_mm)，Push/Reach 的 scale_mm 分别为 5/100。Reach 全部完成，Push 零偏差完成，非零偏差均接纳 27 步、第 28 步 target_step_limit。持续同向纠偏仍在累积 Push 目标。
- Push 输入 a=1，blocked 固定 M 时第 28 步拒绝，lag 每步最多推进 0.05 mm 时第 30 步拒绝。两者各拒绝一次并进入 fault。覆盖测试比较同一时刻先反向后正向与仅正向的完整输出。

### 等价证据与局限

| 项目 | 验证方式 |
|---|---|
| 接纳、拒绝及原因，目标和夹爪输出 | 65 条基线记录及摘要逐项一致。包括 Push 累积、Reach 最新实测参考、未到点替换、零动作、反向和覆盖 |
| 运动参数、下发次数、SDK 顺序、停止、故障、状态转换、终止 | Fake SDK 轨迹及原测试覆盖 move、poll、stop、join、提前结束、提交异常、二次异常和无结果路径 |
| 预算、跟踪及安全检查 | 临界浮点、非共线、独立 M-C、M-T、接触、碰撞、Reflex、错误、时间倒退、反馈断开等测试。另按源码核对检查顺序、短路和运算符 |
| Watchdog、TTL、运动与末步期限 | Fake Clock、远端有效期和边界测试，覆盖 500 ms、整体期限、末步完成与超时 |
| ROS、配置、模式、静态和动态复位 | 原有协议、配置和 Fake ROS 用例通过。静态核对 CLI、主题、外部验证请求、旧日志字段、模型接口，未穷举所有配置或验证真实 ROS 网络 |
| 工程检查 | git diff --check、pyflakes3、九个控制路径文件的 Python 3.8 语法解析、入口导入检查通过。无新增依赖、循环导入迹象、全局可变状态、硬件查询、等待或无界缓存。摘要使用已有日志器，其实际延迟未测 |

项目 pyproject.toml 要求 Python ≥3.10，open_robot 单独要求 CPython 3.8、franky-panda 0.9.1 和 libfranka 0.9.2。未改变这一既有差异。无本机 Python 3.8 运行验证；测试中的 math.nextafter 需要较新 Python。仍须在实验室验证控制机导入、ROS1 Noetic、SDK 原生调用/异常、网络抖动、日志延迟、实测跟踪、末步和停机确认、夹爪反馈、复位与感知链路。

## 13. 有意保留的历史限制

- max_step_m 同时限制授权原点、共享位移、目标偏离及部分在线跟踪。方向和浮点舍入会影响结果。Reach 有独立 M-C 监督，Push 累积会使目标领先实测。
- 硬拒绝通常终止任务，过期锚点有例外。最新消息覆盖、连接数、心跳、状态新鲜度和夹爪反馈仍可中断任务。授权步数耗尽不表示任务成功。
- 首次运动期限不随动作替换延长，末步受原剩余时间和两秒上限共同限制。流式末步的 Idle 确认与单步落点、停止后静止检查不同。
- Push 每步增量受 max_speed/√3 与周期限制，训练范围裁剪和硬件工作空间拒绝仍分开。Reach 不套用该增量限制。批准与旧配置使用不同换算基准。
- 接触、碰撞、Reflex 和错误的处理不变。推物接触也可能触发停机。旧通用错误码和不同路径的 tracking_error_m 含义保留。
- inference.py 在推理成功后更新 previous，未与硬件实际接纳逐一绑定。丢包、覆盖或跳帧时的观测历史对齐尚未实测。

## 14. Phase 3 研究建议（未实施）

| 优先级 | 研究问题 | 本次证据及建议 |
|---|---|---|
| P0 | max_step_m 与 Tracking Error | Reach +5 mm 时 22 mm 预算首步失败，反向通过。分别统计跟踪、请求和实测目标距离，研究是否需要独立语义 |
| P0 | Action Rejection | 第二步拒绝可令整个任务 fault。先区分协议、数据过期、几何和 SDK 失败，并记录首个异常 |
| P0 | Contact / Collision | 三类硬件事件可得到相同外部监督失败。先用获批记录区分预期接触和碰撞，保持现有保护 |
| P1 | 末步与整体 Timeout | final_timeout 接纳六步后超时，0.3 秒 deadline 场景接纳三步后超时。分别测量执行、Idle 和停止耗时 |
| P1 | Push 限幅、动力学换算 | blocked/lag 在第 28/30 步被拒。对比累计增量、实测响应和 SDK 比例。批准基准 (0.68,1.6,416)，旧基准 (1.7,13,6500)，均按各轴基准乘 √3 作分母 |
| P2 | Observation History | 以关联状态序号对照推理、覆盖、接纳和执行序列，再评估历史偏移对策略的影响 |
