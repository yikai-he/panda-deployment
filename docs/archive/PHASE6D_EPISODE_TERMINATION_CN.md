# Phase 6D · Reach 回合结束与运动停止

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../DAILY_STARTUP.md)。

**建议保留 20 mm/轴和 8 Hz，后续优先验证末步执行一个周期后受控停止。** 当前代码继续使用原有有限末目标。此次只增加诊断和离线对照，未切换实机收尾方式。历史配置下，连续同向满幅动作的末目标规划耗时 3.714 s，超过最多 2 s 的收尾窗口。即使前 199 步都正常，最后一步仍可能超时。

## 回合实际怎样结束

1. [控制器](../../scripts/panda_hardware_controller.py) 的 submit_xyz_action 从测量 TCP 生成目标。相同目标可不重发，正在执行的流到最后一步会强制提交有限运动。若一路都是零动作且没有活动运动，收尾可能无需提交新运动。[TaskProgress](../../src/panda_deployment/task_progress.py) 按接纳次数计步。
2. Controller.submit 在最后一次提交前取时钟，截止时间取首步运动总期限与此刻加 2 s 的较早值。SDK 提交耗时占用该窗口。最后阶段仍检查连接、夹爪反馈、运动保护和超时，停止检查新动作心跳。
3. 正常收尾要求 SDK 已结束或无待执行运动、随后读到 Idle，并且从末步接纳后已过 max(125, 125) + 20 = 145 ms。主循环轮询会引入额外等待。随后调用 stop(task_finished=True)，处理夹爪停止并报告末目标误差。此路径没有额外要求末目标误差收敛到零，也没有复用中断分支的关节静止检查。
4. [ROS 客户端](../../scripts/ros_state_reader.py) 对 stopped + task_step_limit 返回 0，表示正常结束授权步数。当前控制器不根据成功信号提前结束。主动中断活动流可走 SDK 平滑停止。有限末目标被中断或故障时走原 StopMove 分支。中断后的停止确认单独检查更新的设备时间、Idle 和关节速度，不能用 SDK 返回值代替。详见 [stop_motion](../../src/panda_deployment/franky_motion.py)。
5. [推理端](../../src/panda_deployment/legacy/inference.py) 的旧 Reach 使用 50 mm 距离判据，lab-v3 记录 35 mm 入圈。lab-v3 仿真 real_world.py 的 airborne Reach 还要求未 blocked。硬件端只有本地可选目标，不能核实远端目标一致性或完整接触条件。退圈、遮挡或中断时，仅凭一次入圈无法判定最终成功。

## 新增日志

[EpisodeDiagnostics](../../src/panda_deployment/diagnostics.py) 在 Reach 任务汇总中添加 reach_lifecycle。未改变 ROS 消息、控制器状态、退出码、动作、时钟调用和保护阈值。

|字段|解释|
|---|---|
|steps_exhausted / normal_step_limit_end|接纳步数用尽 / 正常结束。超时可前者真、后者假|
|finite_finalization_started / final_motion_submitted|进入末步收尾 / 实际提交末步运动|
|final_budget_s|末步初始可用时间。与已有 remaining_finalization_deadline_s 区分|
|final_sdk_joined_before_stop / final_idle_before_stop|中断处理前的 SDK 结束标志和后续 Idle 标志。未提交时前者为空。SDK 抛错也可能已结束线程，需同时看故障码|
|final_timeout_phase|等 SDK、等后续 Idle、或截止前已观察到 Idle。仅在末步超时时填写|
|first_inside_at_accepted_input|接纳动作时实测 TCP 首次进入本地半径的步号，从 1 起算。两次采样间的短暂入圈可能漏记|
|idle_geometry|正常收尾或已确认中断后的 Idle 样本。按实测姿态旋转 TCP 偏移后转到策略世界系，记录设备时间、TCP、参考目标、距离和入圈结果。无可靠端点或本地目标时为空|
|task_success|保留为空。现场任务结果仍需独立验证|

原 stop_requested / stop_confirmed 继续描述中断处理。正常收尾时 stop_confirmed 为空。超时后即使成功停车，原超时仍然保留。

[离线回放](../../tests/test_reach_lifecycle.py) 将模拟末步预算缩至 120 ms，复现了已读到 Idle 但还没有满足 145 ms 延迟时，原代码报告 controlled_stop_not_stationary 的情况。新增 idle_observed_before_deadline 说明观测顺序，无法据此证明实物已静止。正式配置未变。

## 同一起点的五种收尾

复用 [Ruckig 0.6.5 探针](../../offline_experiments/phase6c/probe.cpp) 和 [P1 参数来源](PHASE6C_P1_CN.md)。先以 125 ms 周期连续提交七次三轴正满幅目标，再从相同位置、速度和加速度分支。下表为历史现场参数的理想规划结果。净位移沿原对角方向带符号，最大前冲按 1 ms 采样。

|收尾分支|规划时间 ms|净位移 mm|最大前冲 mm|
|---|---:|---:|---:|
|继续满幅并持有到结束|3714.10|34.641|34.641|
|反向满幅并持有到结束|4614.10|−34.641|2.490|
|零动作，目标为当前点|1140.31|0|2.490|
|当即切换 SDK 停止模型|15.58|0|0.035|
|继续满幅 125 ms 再切换 SDK 停止模型|140.58|1.250|1.285|

[全部 15 条结果](../../offline_experiments/phase6d/termination.csv) 包括旧 MA 和 SDK 参考。第五行保留完整动作请求，但只执行一个周期，放弃剩余 33.391 mm。立即停止分支省略最后一个动作，仅供比较。零动作和 SDK 停止都可能先向前再返回。SDK 参考下第五行最大前冲达 34.639 mm，不能假设切换停止总能避免越过目标。

模型假设测量等于指令、姿态固定，停止分支使用 SDK 参考动力学。未模拟网络、真实负载、感知、保护触发、夹爪、join、Idle 或静止确认。规划时间不代表实机停车时间，表中位移不能用于确定净空。此次未运行 SAC，无法据此预测任务成功率。

## 下一阶段判据

- 固定步数回放应单独记录末次策略采样、一个周期后的任务状态和停车后的状态。若需验证提前成功停止，应先对齐策略和控制器的目标、坐标系、TCP、时间戳和接触证据。先做影子判定，避免单帧入圈直接触发停止。
- 成功、步数截断、人工停止和故障需独立计数。任何停止失败都需保留，不能让成功记录覆盖故障。
- 现场仍需验证 Franky 版本和实际切换延迟、带载前冲、停车后退圈、夹爪收尾与静止确认。当前没有支持自动放宽速度或延长超时的证据。

在仓库根目录离线复现，R 指向 Phase 3C 的 Ruckig 目录。

```bash
T=$(mktemp -d)
g++ -std=c++17 -O2 -I"$R/include" offline_experiments/phase6c/probe.cpp "$R/libruckig.a" -o "$T/probe"
python3 -B offline_experiments/phase6d/termination.py "$T/probe" > "$T/termination.csv"
diff -u offline_experiments/phase6d/termination.csv "$T/termination.csv"
PYTHONPATH=src:. python -B -m pytest -q -p no:cacheprovider tests/test_reach_lifecycle.py tests/test_controller_replay.py
```

## 验证结果

离线回归 829 项通过，含 8 项新增测试及现有 65 条控制器轨迹。缺少模型或原生 SDK 的 5 项跳过，排除 1 项 GPU 集成测试。已有回放参数生成器触发 1 条 pytest 弃用警告。15 条 Ruckig 结果复跑一致。
