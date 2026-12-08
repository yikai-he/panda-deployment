# Panda SAC 离线控制层

当前发布范围是 Action Adapter、20 Hz 离线回放、版本化协议和 Mock Controller。
日常感知和 Policy 入口继续输出 `inference_only`。离线回放读取日志并生成候选数据。
Controller 只接受 Mock，`FrankyRobotBackend` 构造时拒绝启用。

## 动作来源与坐标

导出 artifact 的 manifest 包含训练源码版本、`panda-sac-npz-v1`、`tanh_mean`、
`cartesian-dls-pd-v1` 和 `policy_hz: 20`。训练端每步在上一 **TCP 位置目标**上
累加 `0.005 × action[:3]` 米，再用训练场景的 Policy World 边界裁剪。训练端 TCP 是
两指垫中点。第四维是连续输入 `[-1, 1]`，仿真 driver 得到 `0.41 × (1 + action[3])`。
这两个连续量可供诊断。物理夹爪命令需要独立的映射和验证。
[已有 Policy 契约](POLICY_INFERENCE.md)

Adapter 先预览目标，接纳该步后才更新累计值。回放用该连续段的首个观测 TCP 或
明确标记的 EE proxy 初始化目标，后续动作积到上一目标。记录的 `T_policy_world_base`
将累计目标反变换到 Robot Base。`candidate_target_base_m` 是 **TCP 目标**。传入有效的
EE 测量和 `T_ee_tcp` 时，Adapter 可按首次测量的保持姿态算出独立的 EE 候选。
历史 ROS 日志缺少完整且已验证的 EE 姿态及 EE-to-TCP，回放把 EE 候选留空，跟踪误差
按日志的 TCP 或 EE proxy 标记。训练场景边界与 Mock 测试阈值各有独立用途。现场
工作区及机器人速度、位移和跟踪误差阈值需单独验收。

## 状态和命令协议

选择 `std_msgs/String` 承载版本化 JSON。现有 Noetic 自带该消息类型，两个进程也能用
同一份标准库 codec 做离线验证。单独组合 `PoseStamped`、`JointState` 与 `TwistStamped`
便于给 ROS 工具展示，但需要额外协议把会话、时效及同一状态样本关联起来。小型
catkin 消息包能提供强类型、固定数组和 ROS 端反序列化检查，后续可在接口稳定后评估，
代价是在两台机器生成并维护消息包。本阶段实现 JSON codec、Mock 发布回调和命令接纳
接口。独立命名空间的 ROS1 传输可用于 Mock 验收。
[Mock ROS1 部署](SAC_MOCK_ROS.md)
[ROS1 JointState 定义](https://github.com/ros/common_msgs/blob/noetic-devel/sensor_msgs/msg/JointState.msg)

| Payload | 内容 |
|---|---|
| `robot_state` | `robot_base`、控制器会话、发布序号、测量时间、状态有效性及控制状态。测量包括 EE XYZ 米、完整单位四元数 XYZW、7 个关节位置与速度、基座下 3 个线速度和 3 个角速度、米制夹爪开度。缺失时测量为 `null`。故障带原因。 |
| `robot_command` | `robot_base`、目标控制器会话、命令序号、源时间与有效时长、绝对 EE XYZ 米与单位姿态 XYZW。可选米制夹爪目标为连续 setpoint。当前 Mock 拒绝带夹爪目标的命令。 |

信封为 `schema_version: 1`、`kind`、`payload`。会话由控制端生成，命令必须针对该会话，
序号严格递增。接收时检查命令源时间和有效时长，源时刻超前的命令也拒绝。将来跨主机
需要验证共同的系统时间基准及允许偏差。Watchdog 使用接收端本地 monotonic 时间，
只有接纳的命令能续期。既有回放使用同一份日志里的本地主机 monotonic 时间。

## 调度和 Mock 安全检查

离线调度在固定 50 ms 网格上取最新一个已有动作。每个源帧身份最多用一次，积压只保留
最新候选。跳过空周期、过期动作和过近的实际调度。输出包含被替换或拒绝的原因、漏过的
周期数、状态关联和跟踪误差。无效策略结果会清除尚未调度的候选。20 Hz 是调度设计目标，
实机控制频率仍待验收。

Mock 控制器单所有者串行调用 `tick`、`submit`、`stop` 和 `close`。`tick` 必须能在
没有新命令时运行。初始 `disarmed`，显式 `arm_mock` 才能变为 `mock_active`。
位置、速度和跟踪误差使用调用者显式传入的 `SafetyLimits`，包括工作区、单步位移、
50 ms 内的目标位移速度、实际线速度、目标与实际 EE 偏差、状态新鲜度和通信时限。
违反运动约束、状态失效或通信超时会锁存故障并清除 Mock 目标。正常停止和关闭也清除
目标，关闭释放 backend。停止或故障后，原会话内无法重新启用。Mock 的停止完成仅表示
软件状态和目标已处理，物理停车确认留给真实 backend 的验收。

## 使用已有日志

```bash
python scripts/dry_run_sac_control.py \
  --input /path/to/run/live_results.jsonl \
  --output /path/to/run/sac_control_dry_run.jsonl
```

默认读取同目录的 `live_metrics.json`。可用 `--metrics` 指定对应文件，缺少校准元数据时用
`--policy-config` 提供该次运行的 YAML。配套 manifest 存在时会验证契约。旧 ROS 日志可用
相机接收时间、策略帧龄和推理耗时估算动作可用时刻，输出明确标记估计来源。带
`action_ready_monotonic_ns` 的新日志直接用该字段。缺少动作时刻或新鲜且相关联的机器人
状态时拒绝该条记录。`state_age` 的单位为秒。`execution_disabled` 恒为 `true`。
输出默认走 stdout，指定文件时要求新路径。回放只使用本地日志和配置。

## 硬件边界和后续部署

- **Franky**。参考接口包括 `current_cartesian_state` 和
  `current_cartesian_velocity.end_effector_twist`。后续只读验收先确认目标 Noetic 环境中
  Franky Python 包、Python ABI、实际链接的 libfranka 和机器人系统的组合。确认 EE pose
  的基座参考系、四元数顺序、测量 `q/dq` 来源、线速度和角速度的来源及时间一致性。
  停稳确认须使用经验证的实际速度。
  再核对绝对 `CartesianMotion` 的参考帧、异步替换及异常语义，以及
  `CartesianPoseStopMotion` 与 `join_motion` 在该版本中的行为。停稳验收应分别检查
  实际线速度和角速度，覆盖超时及 SDK 阻塞。 [Franky API](https://timschneider42.github.io/franky/api/generated/franky.Robot.html) · [libfranka 0.9.2 状态字段](https://rpc.lirmm.net/rpc-framework/packages/libfranka/api_doc/structfranka_1_1RobotState.html)
- **Robotiq**。后续通过独立的输入消息读取 `gPO`、`gACT`、`gOBJ`、`gFLT`，并为
  每个样本保留新鲜度。输出消息的 `rPR`、`rSP` 和 `rFR` 分别涉及位置、速度和力。
  先核对消息版本、实际夹爪行程、位置寄存器与开度方向、接触及故障语义。
  连续 SAC 输入到物理开度、速度和力的映射以及停止时夹爪策略需要独立验收。
  [Robotiq ROS 驱动](https://github.com/ros-industrial-attic/robotiq)
- **部署**。4090 上的 Python 3.11 进程保留感知和推理，通过有界、最新值的本机 IPC
  与系统 Noetic 通信进程隔离。机器人控制电脑以 Python 3.8 运行独立控制进程和其 ROS
  桥接，设备操作归单一所有者。ROS 回调只提交最新输入或停止事件。所有者优先处理停止，
  原子关闭接纳并清空待发目标，再以有界等待退出。独立监督机制需验证 SDK 调用阻塞时
  也能触发安全停止。控制协议和 Mock 模块只用标准库，可作为 Noetic 包的源码依赖。
  感知项目继续使用 4090 上的推理环境。
  Mock ROS 节点和薄启动入口可用于隔离验收。真实设备连接属后续阶段。

首次允许实机运动前完成并记录以下验收。

1. 在只读模式下核对设备版本、关节顺序、基座和 EE 姿态、真实速度来源、夹爪反馈及状态采样时间。
2. 物理验证相机外参、EE-to-TCP、Robot-to-Policy-World、Policy 目标姿态及初始目标来源。
3. 经实验室审定工作区、碰撞和关节约束、线速度与角速度限值、跟踪误差和停止阈值。
4. 在 Mock 到隔离通信的验收中注入丢包、旧会话、乱序、延迟、异常、时钟故障和进程退出。
   验证停止优先级、线程终止时限以及旧命令无法在重启后恢复。
5. 确认独立的人工停止措施和负责人员。正式 Franky 路径通过低速受控停车验收后，再验证
   20 Hz 更新延迟、抖动、停稳确认、故障锁存与人工重新启用。
6. 单独验证夹爪行程、力、接触和通信故障行为，再评估允许连续指令。
