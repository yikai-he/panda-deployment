# Phase 5B — Reach 分级运动监督与控制器生命周期

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../DAILY_STARTUP.md)。

适用于 Reach SAC 的 `action-task`。基线为已删除候选最大步长限制的工作树。本阶段保留所有原有强制处理和 ROS 协议。**告警等级描述事件原因，控制器状态描述下一步允许的操作。** 一个请求错误可以是 ERROR，同时控制器仍按既有规则锁定在 fault。

## 1. 修改文件

| 文件 | 修改内容 | 修改原因 |
|---|---|---|
| [panda_hardware_controller.py](../../scripts/panda_hardware_controller.py) | 在现有检查后送出快照，记录跳过动作，统一首动作拒绝的摘要时机，管理日志线程 | 让诊断反映最终状态，避免重复实现状态机 |
| [diagnostics.py](../../src/panda_deployment/diagnostics.py) | 分级、事件计数、首因与二次失败、趋势及预警摘要 | 让异常原因与锁定状态独立可查 |
| [motion_warnings.py](../../src/panda_deployment/motion_warnings.py) | 有界趋势窗口、预警统计和异步日志队列 | 不增加硬件读取或在监督循环中等待日志写出 |
| [supervision_5b.py](../../offline_experiments/reach_ruckig/supervision_5b.py) | 读取 Phase 4C 的 NPZ 和 CSV | 比较两种监督语义，避免重跑仿真 |
| [test_reach_supervision.py](../../tests/test_reach_supervision.py) | 预警限频、故障隔离、真实归档振荡及队列清理测试 | 检查预警对控制路径的影响 |
| [test_controller_replay.py](../../tests/test_controller_replay.py) | 同进程两轮授权、旧动作、故障重试和首次拒绝，兼容 Python 3.8 的浮点邻值 | 验证生命周期和原有回放结果 |
| [test_franky_backend_ros.py](../../tests/test_franky_backend_ros.py) | 测试中的 math.nextafter 改为等值的 NumPy 调用 | 支持 Python 3.8 收集用例 |
| 本文档 | 记录审查、阈值、统计口径和验证结果 | 说明适用边界 |

只读核对了 [franky_motion.py](../../src/panda_deployment/franky_motion.py)、[task_progress.py](../../src/panda_deployment/task_progress.py) 与 [control_protocol.py](../../src/panda_deployment/control_protocol.py)。前者负责保护判断，TaskProgress 保持原调度及计步规则，协议层继续校验消息格式、状态与时序。

## 2. 异常传播对照

下表适用于控制循环仍能运行并发布消息的情况。停止列表示进入停止或收尾流程，是否实际发出 SDK 停止命令还取决于是否有活动运动、是否已 join、是否已执行有限末目标。所有终止都需要下一轮显式授权，fault 和 stopped 不直接接受授权。

| 异常或事件 | 原有行为及最终状态 | 新诊断等级 | 是否停止 Motion | 是否终止 Episode | 是否退出进程 |
|---|---|---|---|---|---|
| 开始服务、授权、接纳 | disarmed → armed → moving，成功接纳才计步 | INFO | 否 | 否 | 否 |
| 接近边界、增长、停滞、振荡、间隔异常 | 原无独立预警，当前仅记录 | WARNING | 否 | 否 | 否 |
| 重复或乱序的任务动作 | 跳过，不消耗任务步数 | WARNING | 否 | 否 | 否 |
| 无法解码的预览消息 | 记录并丢弃 | ERROR | 否 | 否 | 否 |
| expired_or_unknown_xyz_state | 拒绝本次请求，保留原状态，心跳继续计时 | ERROR | 否 | 否 | 否 |
| arm_window_expired | 未起动即到期，disarmed | ERROR | 无运动 | 是 | 否 |
| task_action_rejected | 无效动作、候选工作区或姿态不合格、其他执行拒绝，fault | ERROR，保护类首因另计 | 有运动则停 | 是 | 否 |
| tracking_error_limit | 授权期间起点漂移或运动中跟踪超限，fault。准入超限也拒绝动作 | FAULT | 有运动则停 | 是 | 否 |
| motion_supervision_failed | 接触、碰撞、Reflex、实测工作区、速度、姿态或其他监督失败，fault | FAULT | 是 | 是 | 否 |
| active_target_error | 作为上一行的细分原因，保留原对外码，fault | FAULT | 是 | 是 | 否 |
| motion_completion_timeout | 运动或有限末目标超时，fault | ERROR，运动超时 | 是 | 是 | 否 |
| xyz_action_sender_disconnected | 发送端断连或已接纳动作超时，fault | FAULT | 是 | 是 | 否 |
| backend_state_failed、invalid_or_stale_robot_state | 已授权或运动时停止并锁定，未授权时读失败发布无效状态 | FAULT（活动任务） | 有运动则停 | 活动时是 | 否 |
| SDK 提交、轮询或夹爪故障 | 停止、保留底层异常，fault | FAULT | 有运动则停 | 是 | 否 |
| controlled_stop_failed | 中断或 join 失败，保留首因，fault | FAULT | 已尝试，不能据此认定成功 | 是 | 否 |
| controlled_stop_not_stationary、controlled_stop_state_failed | 等待 Idle 或停止确认失败，fault | FAULT | 已进入收尾 | 是 | 否 |
| task_step_limit | 末目标完成且满足原 Idle 和调度条件，disarmed | INFO | 正常收尾 | 是 | 否 |
| stop_requested | 无故障时受控停止，stopped | INFO | 是 | 是 | 否 |
| ROS shutdown、KeyboardInterrupt、未捕获底层异常 | run_controller 的 finally 停止并反向释放资源 | 正常关闭或异常退出 | 尝试 | 是 | 是 |

过期关联状态与提交阶段的 `expired_or_future_command` 有区别。后者仍适用任务拒绝处理。未收到新合法动作时，丢弃和拒绝都不会替代心跳监督。实际机器人越出工作区属于 FAULT，候选几何被拒属于请求层 ERROR。

### 异常传播与摘要

- 原有 `ActiveTargetError` 由 `supervise` 捕获，细分类别为 `active_target_error`，对外仍为 `motion_supervision_failed`。SDK 轮询抛出的异常可先记为 `sdk_motion_error`。外层包装没有形成第二个独立故障。
- 首条符合提交条件的动作被拒时，原代码在消耗授权后先以 disarmed 发摘要，再由外层执行 `stop("task_action_rejected")`。现在保留 `command_rejected` 首因，推迟到原停止路径结束后输出一次，最终状态为 fault。若 SDK 提交异常已在内层停止，外层仍按原逻辑处理，不重新生成摘要。
- `severity` 对应首因，`secondary_failures` 保留不同后续错误码（最多 8 项），`episode_severity` 反映后续 FAULT。原始错误码、异常文本、停止请求、确认结果和最终状态分别记录。停止确认字段为 null 时不能据此声称通过了主动停止确认。正常末步使用原有限运动和 Idle 检查。
- `RobotState` 与 `MotionResult` 格式不变。状态快照在本轮处理待执行动作前构造，因此动作导致的状态变化可能下一轮才可见。已有活动命令按原序列发一次结果，正常步数结束为 stopped/task_step_limit，异常为 failed/原故障码。首条动作未接纳时没有已接纳命令可发结果。回执中的历史 `tracking_error_m` 仍表示提交时 M 到候选目标的距离。

## 3. 误差与预警

实测 EE 为 M，Franky 指令 EE 为 C，活动 EE 目标为 T，任务目标为 G。前三者共用基座坐标系。任务误差使用策略世界坐标中的 TCP 与 G。

1. Reach 准入仍检查 `‖M−C‖ > tracking_error_limit_m` 和工作区。授权后等待首动作时的 `tracking_error_limit` 还可能指起点漂移，类别 `authorization_drift`。没有恢复候选步长或组合预算。
2. 运动中先执行原有时限、联锁、实际速度等检查，再检查 `‖M−C‖ > tracking_error_limit_m`，再检查 `‖M−T‖ > target_error_limit_m` 和姿态。任何强制条件命中立即走原路径，无需等待预警窗口。两者同时越限时先处理跟踪。C 到 T 为规划剩余距离，仅用来解释运动。摘要中的 `active_geometry` 使用已接纳目标，顶层几何字段可能对应被拒的候选。
3. 已通过上述检查和本轮必要 SDK 轮询才计算运动预警。以下数值是本次选择的诊断参数，无权改写控制阈值或授权。

| 诊断 | 触发及解释 |
|---|---|
| tracking_near_limit_m、target_near_limit_m | 分别达到各自硬阈值的 80% 且未被强制检查拦截。等于硬阈值仍按原严格大于判断 |
| tracking_growing_m | 趋势采样间隔至少 50 ms，最近 5 点严格上升且净增超过 0.5 mm。窗口极差不超过 0.5 mm 记为稳定 |
| target_stalled_m | 同一个 T 最多 12 点，跨度至少 0.5 s，余量大于 0.5 mm 且极差不超过 0.5 mm。下降超过 0.5 mm 标记 decreasing，换目标重置窗口 |
| acceptance_gap_s、observation_gap_s | 相邻已接纳动作或关联观测的间隔超过 1.5 个策略周期。只能观察到达与接纳，无法直接测量远端网络推理耗时 |
| duplicate_or_out_of_order | 有剩余步数时跳过旧序号。最新值队列已覆盖的消息没有完整历史，不据此推断覆盖总数 |
| moving_near_goal_m、goal_reversals | 参考 50 mm 目标区，最近 5 至 7 个接纳快照每段 TCP 移动超过 0.5 mm。相邻位移向量点积为负至少 2 次记为振荡。区外任务距离较上次下降超过 0.5 mm 记为 approaching |

数据不足时保留 unknown。G 缺失时不推断成功。控制器没有独立任务成功信号，接纳计数、进入目标区和任务成功分别处理。启动、授权、首动作接纳为 INFO，后续接纳见原回执与摘要计数。

同类预警首次出现和恢复时记录，持续期间每 5 秒最多提醒一次。摘要 `warning_summary` 按代码保存首次、末次、命中次数、峰值、分段累计持续时间和恢复状态，时间基于本机单调时钟。持续时间仅累计同一段连续命中之间的间隔。预警只使用现有快照，独立日志线程最多排队 32 项，满时丢弃并计数。日志事件可能晚于同步摘要送达，按 session 和授权单调时间关联。关闭时先执行原停止流程，日志线程最多等待 0.25 秒。日志输出端长期阻塞时可能丢失事件。

## 4. 生命周期结论

- 正常结束无需重启。服务从 disarmed 经本地授权到 armed，接纳后进入 moving。有限末目标满足原完成条件后回到 disarmed，进程继续运行。新的授权清空 pending、重置适配器和计步，保留 session 和递增序号。关联状态必须晚于本次授权，旧动作不能跨轮执行。
- 任务级失败后，只要 ROS 主循环和发布端可用，状态仍会发布。一次关联过期可继续等待新动作。触发 task_action_rejected、运动超时、硬件异常或停止失败时仍锁定 fault。读状态失败时可发布 valid=false，恢复读数不会自动解除故障。
- 普通人工停止进入 stopped，不自动回到 disarmed。已有可用的显式复位流程仅适用于满足原条件的无故障状态。fault 不接受新任务授权或复位，当前进程没有解除锁定的入口。需人工处理故障、重新启动控制器并重新授权。重启本身不能证明故障已消除。
- 进程退出仍由 ROS 关闭、键盘中断或逃逸至主入口的异常决定。主入口正常返回 0，键盘中断返回 130，其他捕获异常返回 1。没有新增自动恢复或重新开始运动的路径。

## 5. Phase 4C 离线对照

在部署仓库根目录执行 `python3 offline_experiments/reach_ruckig/supervision_5b.py`。输入为原 `metrics_B.npz`、`episodes.csv`、4 个指定场景的 NPZ 以及原合成位置配置。共 100 × 200 步，8 Hz。两项参考限值均为 20 mm，仅代表归档中的合成配置，真实批准值未知。检查了首次成功步、训练箱裁剪情况及相邻边界连续性。直接使用步末 post_track、post_target，避免对同一物理状态在下一步首重复计数。旧 issue 和 stops 列包含已删除的步长拒绝，未沿用。

| 口径 | A 当前强制监督 | B 仅离线记录两项误差 |
|---|---|---|
| 同时保留归档合成工作区 | 100 场景起始 M 均在区外，已被工作区拦截 | 同样全部拦截 |
| 只考察两项误差，按原优先级取首次越限 | 初始跟踪均合格。100 场景第 1 步末均先由活动目标超限拦截，跟踪首因 0 | 对两项误差不截断，读取全部 20,000 个归档步末快照 |
| 能回答的问题 | 在已采样边界上第一次会触发什么 | 后续越限如何分布，是否仍能收敛 |

B 的原始仿真为 100 场景至少成功一次，97 场景末步成功。A 在首个步末就已截断，无法据此估计停机后的任务表现。以上没有重建高频硬件采样、速度、SDK、看门狗或停止动力学，不能外推真实停机时刻。

| 阶段 | 样本 | Tracking 越限 | Target 越限 | 同时越限 |
|---|---:|---:|---:|---:|
| 首次成功前，严格不含命中步 | 640 | 534 | 638 | 534 |
| 其中任务距离下降的接近步 | 639 | 534 | 637 | 534 |
| 首次成功当步 | 100 | 70 | 85 | 70 |
| 首次成功后，含再次离开成功区 | 19,260 | 17 | 68 | 17 |
| 合计 | 20,000 | 621 | 791 | 621 |

接近阶段的命中率分别为 83.6% 和 99.7%。621 个跟踪越限点均与活动目标越限重叠。按现有顺序在每个独立快照只计首因，对应 621 次跟踪、170 次活动目标。**这是影子样本数，不是实际发出的停止命令数。**

| 指标 | Tracking | Target |
|---|---:|---:|
| 峰值 mm | 42.64 | 137.11 |
| 连续越限段数，按场景分段 | 105 | 116 |
| 累计采样时长 s | 77.625 | 98.875 |
| 最长连续段 s | 1.125 | 1.375 |
| 成功后仍有越限的场景数 | 17 | 44 |
| 越限但较上一采样点下降 | 348 | 581 |
| 5 个步末连续增长且净增超过 0.5 mm 的窗口 | 2 | 0 |

时长按命中样本数除以 8 估算，无法知道两个样本之间的精确越限时长。两个增长窗口都在首次成功之前。Target 跨步可能已换目标，跨步增长仅描述残差序列，生产诊断中的停滞只比较同一 T。大残差常见于正常接近。若完全移除强制处理，将失去对实际位置偏离指令、长期落后于目标等现象的直接中断能力。归档没有足够的真实故障样本来评估漏检率。

### 指定场景

末 40 步为 5 秒。TCP 反转要求相邻两段均大于 0.5 mm 且点积为负。

| Scene | 最终任务距离 mm | 末段 TCP 路程 mm | 末段动作 / TCP 反转 | 末段 Tracking / Target 峰值 mm |
|---|---:|---:|---:|---:|
| 51 | 35.654 | 231.512 | 20 / 20 | 9.543 / 13.619 |
| 16 | 55.202 | 0.00038 | 0 / 0 | 0.098 / 0.098 |
| 27 | 56.093 | 0.00226 | 0 / 0 | 0.100 / 0.100 |
| 99 | 52.706 | 0 | 0 / 0 | 0.099 / 0.099 |

Scene 51 在成功区内持续振荡，两项硬阈值在末段都没有触发。将原始观测逐步送入目标区诊断，反转预警命中 188 次，限频后仅 5 条事件。16、27、99 曾进入成功区，最终几乎静止在 50 mm 之外。此时 M、C、T 接近，TCP 与 G 仍有偏差。只看跟踪或活动目标无法判断任务成功，也无法据此定位静差根因。

## 6. 测试与变更确认

| 环境 | 实际范围 | 结果 |
|---|---|---|
| Python 3.12.3 | test_reach_supervision、test_controller_configuration、test_controller_replay、test_franky_backend_ros 四个文件，Fake Robot、Fake ROS、Fake Clock | 252 通过，0 失败 |
| Python 3.8 | test_reach_supervision 和 test_controller_replay 中的 test_reach_lifecycle | 26 通过，0 失败，与上一行部分重叠 |
| 归档分析 | 100 场景已有 NPZ 和 CSV | 一致性断言通过 |

首次 Python 3.8 收集测试时原有 math.nextafter 不可用。两处测试改用 float(np.nextafter(...)) 后通过。未在 3.8 重跑全部四个文件。

冻结文件 controller_1d31638.json 未改动。61 条沿用历史期望，4 条沿用本阶段开始前已批准的差异。5 mm forward、10 mm forward、10 mm zero 接纳满 200 步，0 mm reject 接纳远目标后由活动目标监督停止。Phase 5B 相对当前基线没有新增轨迹差异。还验证了预警处理异常时控制轨迹一致、首因与二次停止失败、同一进程重新授权、拒绝旧动作、故障后拒绝重启运动、结果消息与状态、停止确认及关闭清理。

没有修改硬件保护条件、阈值、工作区、速度、看门狗、状态有效期、停止确认、真实配置、Franky 动力学、SAC 动作或 ROS 接口。没有连接真实设备、启动真实 ROS 硬件节点、重跑仿真或训练，没有提交 Git。仍需在经批准的现场测试中验证实际日志负载、传感器噪声、时序抖动、标定误差及预警误报率。
