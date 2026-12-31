# Panda SAC 离线控制层

> 旧版工具资料，保留用于回放与兼容性检查。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

> 本页记录早期测试协议。当前实机使用[六任务入口](../../docs/LAB_TASKS_CN.md#六个-expert-共用的启动入口)。旧启动和授权命令不适用于当前版本。

离线回放读取日志并生成候选数据。日常感知和 Policy 入口继续输出
`inference_only`。真机的本机 ROS 单次验收使用
[独立 Franky Controller](../../docs/REAL_DEPLOYMENT_CN.md#3-状态发布与启动检查)。

## 动作来源与坐标

导出 artifact 的 manifest 包含训练源码版本、`panda-sac-npz-v1`、`tanh_mean`、
`cartesian-dls-pd-v1` 和 `policy_hz: 20`。训练端每步在上一 **TCP 位置目标**上
累加 `0.005 × action[:3]` 米，再用训练场景的 Policy World 边界裁剪。训练端 TCP 是
两指垫中点。第四维是连续输入 `[-1, 1]`，仿真 driver 得到 `0.41 × (1 + action[3])`。
Robotiq 候选目标使用 `round(255 × (clip(action[3], -1, 1) + 1) / 2)`，即张开 0、
中间 128、闭合 255。离线回放将该字节记为 `candidate_robotiq_rpr` 并保持
`execution_disabled: true`。候选映射仍待实机验证。 [人工夹爪验收](../../docs/REAL_DEPLOYMENT_CN.md#2-optiplex-环境与夹爪)
[已有 Policy 契约](POLICY_INFERENCE.md)

4090 可从运行中的推理日志选取下一条有效 4D Action，发给控制电脑的 `state-only` 节点
预览。OptiPlex 使用同一 Action Adapter 和现场已有的变换配置，返回候选 TCP、EE 及 `rPR`。
[双机预览命令](../../docs/LAB_TASKS_CN.md#七任务控制器只读预览)

显式启用 `action-xyz` 后，控制电脑用本地授权接纳一条新 Action。执行累计目标在
首次授权执行时从实测 TCP 起算，并在确认运动完成后更新。第四维仍仅作为候选值。
[单步 XYZ 执行](../../docs/DAILY_STARTUP.md#3-准备控制器)

`action-task` 接纳一次本地授权的有限 4D 序列。控制端默认以 8 Hz 为上限选取最新有效
Action，按 Franky 规划速度约束 XYZ 增量，异步更新累计绝对 TCP 目标。夹爪独立以最高
8 Hz 更新。步数耗尽后执行受控停止，回执分别记录目标提交和实际跟踪误差。
[4D SAC 任务](../../docs/DAILY_STARTUP.md#3-准备控制器)

Adapter 先预览目标，接纳该步后才更新累计值。回放用该连续段的首个观测 TCP 或
明确标记的 EE proxy 初始化目标，后续动作积到上一目标。记录的 `T_policy_world_base`
将累计目标反变换到 Robot Base。`candidate_target_base_m` 是 **TCP 目标**。传入有效的
EE 测量和 `T_ee_tcp` 时，Adapter 可按首次测量的保持姿态算出独立的 EE 候选。
历史 ROS 日志缺少完整且已验证的 EE 姿态及 EE-to-TCP，回放把 EE 候选留空，跟踪误差
按日志的 TCP 或 EE proxy 标记。实体机器人的工作区、速度、位移和跟踪误差阈值需单独验收。

## 状态和命令协议

硬件 Controller 通过 `std_msgs/String` 使用版本化 JSON。会话、指令序号、源时间和有效
时长用于匹配、去重和拒绝过期指令。硬件接口接受 Robot Base 下的绝对 EE 位置目标，
同时提供独立的接纳回执和运动结果。协议和现场流程见[硬件指南](../../docs/REAL_DEPLOYMENT_CN.md#3-状态发布与启动检查)。

## 离线调度

离线调度在固定 50 ms 网格上取最新一个已有动作。每个源帧身份最多用一次，积压只保留
最新候选。跳过空周期、过期动作和过近的实际调度。输出包含被替换或拒绝的原因、漏过的
周期数、状态关联和跟踪误差。无效策略结果会清除尚未调度的候选。20 Hz 是调度设计目标，
实机控制频率仍待验收。

## 使用已有日志

```bash
python legacy/dry_run_sac_control.py \
  --input /path/to/run/live_results.jsonl \
  --output /path/to/run/sac_control_dry_run.jsonl
```

默认读取同目录的 `live_metrics.json`。可用 `--metrics` 指定对应文件，缺少校准元数据时用
`--policy-config` 提供该次运行的 YAML。配套 manifest 存在时会验证契约。旧 ROS 日志可用
相机接收时间、策略帧龄和推理耗时估算动作可用时刻，输出明确标记估计来源。带
`action_ready_monotonic_ns` 的新日志直接用该字段。缺少动作时刻或新鲜且相关联的机器人
状态时拒绝该条记录。`state_age` 的单位为秒。`execution_disabled` 恒为 `true`。
输出默认走 stdout，指定文件时要求新路径。回放只使用本地日志和配置。

## 后续实机闭环

正式 Policy 闭环仍需验证相机外参、EE-to-TCP、Robot-to-Policy-World、真实夹爪反馈和连续
动作的时序。4090 系统 ROS 和 Conda 推理进程继续通过本机快照隔离。
[只读硬件诊断](../../docs/FRANKY_READONLY.md) · [历史双机 Mock 验收](../../offline_experiments/reports/SAC_MOCK_ROS.md)
