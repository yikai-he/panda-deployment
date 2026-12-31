# Phase 5A｜Reach 目标管理与运动监督解耦

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

> **后续变更**　下文记录 Phase 5A 当时的行为。当前 Reach 独立预览和连续控制已移除首目标距离及组合平移预算检查，详见[当前准入与监督规则](../../docs/TASK_SETUP_CN.md#reach)。65 条冻结轨迹中 61 条结果不变，3 条原先被拒的轨迹接纳满 200 步，另 1 条接纳远目标后因活动目标误差触发停止。回放步数不代表任务成功。

本次在 Phase 4A–4E 的工作树上调整内部职责。保留所有实际运动保护、阈值、授权、ROS 回执、停止行为及检查顺序。没有将 Phase 4C 的默认动力学或无固定距离拒绝的实验路径接入部署。

## 1. 数据流与职责

1. 4090 上的 SAC 输出 4D 动作。7040 使用原始状态序号查找观测锚点，检查时效后用执行时实测 TCP 重新计算目标。[ActionAdapter.preview](../../src/panda_deployment/action_adapter.py#L87) 保留训练盒裁剪、姿态及 EE 转换。新增的可选本地 Goal 只供诊断使用。
2. [Controller.submit](../../scripts/panda_hardware_controller.py#L342) 仍然负责协议、授权及提交顺序。几何与姿态检查集中在 [validate_cartesian_target](../../src/panda_deployment/franky_motion.py#L331)。底层检查失败与回执映射分开，拒绝不能取代上次已接纳目标。
3. [cartesian_motion](../../src/panda_deployment/franky_motion.py#L351) 只接收 SDK、绝对目标、姿态、ResolvedDynamics 和保持标志。Franky 负责生成轨迹。原 make_motion 保留兼容入口。只有 SDK 提交成功才更新最后已提交目标。接纳没有位移变化的动作仍会消耗任务步数。
4. [Controller.supervise](../../scripts/panda_hardware_controller.py#L475) 保留超时、授权漂移及收尾处理。[_supervise_active](../../scripts/panda_hardware_controller.py#L445) 先查运动安全，再查 Reach 跟踪、活动目标和姿态，最后轮询 SDK。正常 Streaming 不等待每个目标完成。
5. [TaskProgress](../../src/panda_deployment/task_progress.py#L18) 继续按接纳次数计步。末次有限运动、Idle 确认和停止流程不变。任务目标距离不参与授权、故障或正常完成判断。

## 2. 六项 P0 的归属

| 项目 | 所属模块 | 仍然生效的行为 |
|---|---|---|
| 初始位移限制 | Controller.supervise、validate_cartesian_target、check_translation | 授权后的实测起点漂移及首个目标相对授权原点的范围。同一起点且平移预算足够严格时复用平移检查 |
| 共享平移预算 | franky_motion.check_translation | ‖T−C‖ + ‖M−C‖ ≤ L，保留原浮点运算和工作空间检查 |
| 跟踪误差 | Controller._supervise_active | Reach 实测与指令 EE 偏差超限时仍以 tracking_error_limit 停止 |
| 活动目标距离 | franky_motion.check_motion_envelope | 实测到活动目标超限时抛出 ValueError 的子类 ActiveTargetError，原异常文本和 motion_supervision_failed 保持不变 |
| 拒绝后的故障 | handle_action、Controller.stop、EpisodeDiagnostics | 仍按原条件执行 task_action_rejected，原 expired_or_unknown_xyz_state 例外保留。首因与二次停止失败分别保留 |
| 经批准动力学 | Limits.load、ResolvedDynamics、cartesian_motion | Reach 仍要求 approved_dynamics，运动监督继续使用实测速度上限。规划因子不参与 Reach 目标增量计算 |

后续已删除旧共享配置键。L 现指 position_limits.translation_budget_m，其他检查读取各自字段，详见[位置配置迁移](../../docs/CONTROLLER_CONFIGURATION_CN.md)。起点漂移、命令与实测偏离、工作空间、机器人联锁、状态时效和停止确认各自针对不同的故障情形。共享预算及活动目标距离约束了远目标请求，不能由它们推断一个周期的实际位移。故障锁存是拒绝后的处理策略。这些职责分开后没有新增可单独调大的阈值。

## 3. 如何读取诊断

[diagnostics.py](../../src/panda_deployment/diagnostics.py#L20) 每次授权仍只写一个有界摘要。reach_request 是最近一次请求在准入前的快照。无候选时该快照可能为空。last_accepted_sequence 和 last_accepted_target_world_m 独立保留最后接纳结果。active_target_ee_position 是已接纳的 EE 目标。last_submitted_target_ee_position 是交给 SDK 的目标。没有逐周期日志写入或新增硬件读取。

M、C、T 是同一 Robot Base 下的实测 EE、命令 EE 和适配后候选 EE。G 是策略世界坐标中的任务目标。所有长度用 m，时间用 s。

| 字段 | 计算与含义 |
|---|---|
| raw_target_world_m | 由锚点 TCP 和 0.1 × XYZ 重建的观测时请求，使用 7040 本地标定 |
| rebased_target_world_m | 执行时测量 TCP 加原增量，尚未裁剪 |
| adapted_target_world_m | 训练盒裁剪后的 TCP 目标 |
| raw_requested_distance_m / requested_target_distance_m | 原增量模长 / 适配后 ‖T−M‖ |
| planning_gap_m | ‖T−C‖，当前指令到候选的剩余间距 |
| planned_trajectory_displacement_m | ‖Cₖ−Cₖ₋₁‖，相邻两次 Controller.read 采样的指令净位移。时间见 commanded_sample_interval_s。无法由此恢复 SDK 内部弧长或固定 125 ms 位移 |
| measured_tracking_error_m | ‖M−C‖ |
| active_target_distance_m | ‖M−T_active‖，请求快照内使用本次准入前的活动目标 |
| task_goal_distance_m | 执行时测量 TCP 到本地 YAML 中 policy_world Goal 的距离。没有有效 Goal 则为 null |
| authorized_envelope | 授权原点、工作空间、共享阈值及初始、跟踪、活动目标限值 |

顶层 measured_tracking_error_m 和 active_target_distance_m 使用结束摘要时的测量。历史 ROS 字段 tracking_error_m 在接纳时仍表示实测到候选目标的距离，不能解释为 ‖M−C‖。动作消息未携带远端 G 或标定摘要，7040 无法证明本地 G 与 4090 一致。

configured_max_* 和 dynamics_configuration_source 表示解析后的配置。relative_dynamics_factor 表示计算得到的 SDK 因子，submitted_dynamics_factors 仅在本次授权有成功提交记录时填入。theoretical_planner_axis_limits_si 假定全局因子为 1，实际 SDK 有效限制有待现场核对。

termination_category 表示首要终止原因，另有 last_rejection_category、action_event_counts、secondary_failures。分类包括 invalid_action、expired_action、target_validation_failure、tracking_error、active_target_error、hardware_fault、motion_timeout、task_failure、normal_completion、controlled_stop 和 authorization_drift。未接纳的过期动作可产生计数而不结束任务。正常授权步数耗尽并不证明 Reach 成功。

## 4. 离线验证及复杂度

运行 154 项针对性测试，全部通过。包含原 65 条冻结轨迹的状态、运动调用、回执、终止结果及摘要哈希对照，Phase 4 参数兼容性，以及 [15 项新增测试](../../tests/test_reach_supervision.py)。读取 Phase 4C 的 016、051、096 共 600 步，对照存档的请求、规划间距、指令位移、跟踪误差、活动目标残差和任务距离。这里把当步请求当作仿真活动目标，仅验证几何。没有运行新仿真或完整测试套件。

按本阶段开始和结束时四个生产文件的物理行数与 AST 统计。分支列统计 if、条件表达式和 except 节点，含内部函数。该代理指标不等同于圈复杂度。

| 范围 | 之前 | 之后 |
|---|---:|---:|
| 四文件总行数 | 2622 | 2796 |
| 四文件函数数 | 138 | 147 |
| Controller.submit 行数 / 分支 | 95 / 27 | 88 / 22 |
| Controller.supervise 行数 / 分支 | 73 / 18 | 53 / 12 |
| 新 validate_cartesian_target 行数 / 分支 | — | 14 / 5 |
| 新 _supervise_active 行数 / 分支 | — | 29 / 7 |
| run_controller 行数 / 分支 | 419 / 90 | 421 / 91 |

控制入口缩短，原判断移入独立函数。诊断模块从 167 行增加到 297 行。总行数及部分分支增加，未验证实时性能改善。

从仓库根目录复核，使用 Python 3.12 和本地现存 Phase 4C 存档。

```bash
export PYTHONPATH=$PWD/src:$PWD PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m pytest -p no:cacheprovider -q --tb=short tests/test_controller_replay.py tests/test_controller_configuration.py tests/test_reach_supervision.py tests/test_action_adapter.py::test_reach_rebases_on_measured_pad_midpoint_and_only_clips_to_training_box tests/test_franky_backend_ros.py::{test_reach_submission_uses_latest_tcp_and_preserves_observation_checks,test_reach_zero_xyz_targets_measured_tcp_even_with_pending_motion,test_reach_first_target_checks_workspace_without_distance_budget,test_reach_execution_requires_explicit_dynamics_before_opening_robot,test_backend_error_is_logged_with_original_cause_and_fault_survives_recovery,test_sdk_submit_error_stops_potential_motion_without_reporting_acceptance,test_fake_ros_stop_fault_and_shutdown_cancel_one_motion}
```

## 5. 与 Phase 4C 的差异及待验证项

Phase 4C 采用同步 8 Hz、同刻观测和执行参考、默认动力学、影子检查及固定 200 步。实机保留异步最新状态、执行时重算、独立接纳节奏、批准动力学、实际保护、授权步数与有限尾动作。Previous 的更新仍发生在推理成功时。

仍需现场核验两机 TCP 标定和 Goal 一致性、指令采样频率、实际跟踪与剩余目标间距、SDK 有效因子、通信时延、停止确认及成功区内持续运动。离线通过不构成放宽保护的依据。
