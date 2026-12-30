# ROS1 只读机器人状态与在线策略

## ROS 状态接口

Reader 订阅 `/robot_cur_pose`，类型为 `std_msgs/Float32MultiArray`。
数组为 `[x, y, z, 0, 0, yaw, width_m]`。前三维是报告的末端位置，
第六维是 yaw（rad），两个零是占位，第七维是报告的夹爪宽度（米）。
消息没有 Header、源测量时间、frame ID 或独立夹爪时间戳。训练 TCP 取两内侧
指垫中心的中点，现场 EE frame、完整末端旋转、偏移和指垫间距需要独立验证。

Reader 使用 anonymous 节点名并关闭 rospy 的默认 rosout 发布与 ROS 时间订阅。
应用模式为 `inference_only`。可在现场用 `rostopic info /robot_cur_pose`
核对发布者。 [Noetic rospy 实现](https://github.com/ros/ros_comm/blob/noetic-devel/clients/rospy/src/rospy/client.py)

## 数据流

```mermaid
flowchart LR
    subgraph RobotPC["机器人控制主机"]
        Ctrl["现场控制器"]
    end
    subgraph Lab["实验室 GPU 主机"]
        Reader["ROS1 Noetic / 系统 Python 3.8<br/>只读订阅"]
        IPC["私有目录 / latest.json<br/>原子发布，latest-only"]
        subgraph Conda["Conda metaworld / Python 3.11"]
            Pose["D456 → YOLO-Seg / FoundationPose"]
            State["ROS 状态新鲜度 / 接收时差<br/>未验证 EE 代理"]
            Obs["39D observation"]
            Policy["训练策略 / CPU"]
            Output["4D action 或 null<br/>JSONL / HUD / MP4"]
        end
    end
    Ctrl -->|ROS1 TCPROS / robot_cur_pose| Reader
    Reader --> IPC --> State --> Obs
    Pose --> Obs
    Goal["手动目标 / 未标定相机变换"] --> Obs
    Obs --> Policy --> Output
```

Reader 用标准库在当前用户的私有本机目录内原子替换 `latest.json`。
这一目录两端共享。Reader 独占锁阻止重复写入，读取端用非阻塞锁检查进程
存活。正常退出写入 `stopped`，异常退出后可识别 `exited`。
每次 Reader 启动都会换 session ID，并先发布 `waiting`。
Linux 快照包含发布进程的 PID 和启动时刻，用于在异常退出后区分旧快照与
刚取得锁、正在发布 `waiting` 的新进程。旧版快照仍按原有锁检查读取。
[Linux 进程状态字段](https://man7.org/linux/man-pages/man5/proc_pid_stat.5.html)
Reader 有消息后，TCPROS 连接数为零时发布 `disconnected`；有连接但消息
暂停时由接收年龄识别 `stale`。状态读取只采样一个小型本机文件，无状态
队列或等待消息的操作。这里的连接状态表示观察到的发布者传输及本机接收状态。

ROS 模式声明 `frame: robot_base`、`frame_validation_status: unverified` 和显式的
`tcp_reference: ee_proxy`。旧 `/robot_cur_pose` 源沿用 EE 代理。
`/panda_hardware/state` 源可通过 `robot_state.tcp_offset_ee_m` 启用 TCP 估计，日志中的
`tcp_reference` 随之为 `ee_offset`。默认 `[0.0, 0.0, -0.099] m` 是沿 Franky EE 负 Z
轴的历史经验偏移，现场物理测量尚未验证。推理端用同一测量的 EE 四元数 XYZW 计算
`p_base_tcp = p_base_ee + R_base_ee @ tcp_offset_ee_m`，再应用现有 `T_policy_world_base`。
训练 TCP 对应两个指垫参考点的中点。`tcp_offset_source: historical_estimate` 和
`tcp_validation_status: unverified` 随日志记录。 [训练观测契约](architecture/panda_mjx_contract.md)

例如 0.08 m 报告宽度对应开度约 0.941。宽度接收范围为 0 到 0.085 m，容纳上界的 float32
舍入。超范围和非有限值导致该帧无动作。长度错误或含非有限值的七维消息
记为 `raw_pose7: null`，同时保留失效原因。缺少显式 EE 代理选项时可记录原始
状态，但会拒绝诊断动作。物体位姿链、手动 Goal 和 `uncalibrated` 相机外参
保持原定义。离线回放使用手动机器人状态。

三个独立的诊断限值默认均为 200 ms。策略检查相机到本机的接收年龄、
ROS 状态到本机的接收年龄，以及两者接收时间差的绝对值。日志的
`state_perception_receive_skew_ms` 有符号，等于 ROS 本机接收时刻减相机本机
接收时刻。这些数值使用同一主机的 monotonic clock。应用接收率、推理率、播放帧率和
训练频率分别记录。200 ms 是烟测配置。

无效、过期、断开和重启会清除策略历史。恢复后的第一步用当前块同时填充
当前和上一观测。仅动作验证通过后提交历史。HUD 和录像分别显示 Robot Base 中的
EE 和 TCP。无效或过期时 `action` 为 `null`。JSONL 的 `policy.robot_state` 记录原始状态、
两个接收时间、序号和会话，以及 `ee_position_base_m`、`tcp_position_base_m`、
`tcp_world_m` 和验证标记。Metrics 的 `policy.ros_state`
包含各已观察会话的累计接收计数、接收间隔统计、按处理帧的状态年龄、
有效状态帧及过期拒绝数。断开与重连数按推理观察到的状态转换计数；
相隔两个处理帧之间的短暂变化可能只反映在 reader 会话或连续性变化中。

## 实验室部署

双机只读模式下，设置 `ROS_STATE_TOPIC="/panda_hardware/state"` 让同一个 Reader 消费
`std_msgs/String` 中的版本化 `RobotState`。快照保留完整 `controller_state`、控制器会话和序号，
旧协议的 `raw_pose7` 留空。Reader 用 4090 的本机单调时钟判断接收新鲜度，控制端时间随样本保留。
缺少夹爪宽度时，Policy 记录 `robot_gripper_unavailable`，感知与遥测仍可运行。
启用 Robotiq 反馈时，Reader 接收控制端估计的米制开度，Observation 仍沿用训练的开度归一化。
[双机启动与验收](PANDA_HARDWARE_ROS.md#双机只读状态验收) · [Robotiq 反馈](PANDA_HARDWARE_ROS.md#同一-master-上读取-robotiq-反馈)

两个启动入口共用 `configs/local/lab.env` 中的固定私有目录。Reader 以前台
进程运行，正常停止和重启均沿用同一 IPC 地址。首次设置、日常命令、输出目录
和故障排查见 [日常启动](DAILY_STARTUP.md)。

现场首次使用启动脚本时运行 200 帧，核对 Topic 发布者、JSONL 中的
`policy.robot_state`、有效观测和动作，确认视频帧号与 JSONL 对齐。持续运行
期间停止并重启 Reader，检查无效状态期间 `action` 为 `null`，以及新会话恢复后
的 `history_reset_reason`。可用 `rostopic info /robot_cur_pose` 核对发布者，
用 `rostopic echo -n 1 /robot_cur_pose` 核对原始数值。

## 验证范围与后续工作

本地测试通过 mock ROS、相机和模型覆盖原子 IPC、Reader 重启、接收新鲜度、三种运行模式和资源清理。
现场验证覆盖真实 Topic、相机、GPU 及录像。

后续需确认实际 EE 和 base 定义、标定 EE-to-TCP 偏移、验证 Robotiq 指垫宽度、
采集 camera-to-robot 外参、获得源时间戳并验证状态同步、确定实际部署时钟。
当前 Policy 闭环执行见[Lab 任务手册](LAB_TASKS_CN.md)。早期回放实现见[旧版离线控制层](../legacy/docs/SAC_CONTROLLER.md)。
