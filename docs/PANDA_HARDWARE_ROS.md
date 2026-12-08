# Panda ROS1 单次实机运动

硬件节点在机器人控制电脑上运行。它使用已验收的 Franky 笛卡尔轨迹、低速因子、状态解析和
`StopMove`，一进程持有一个 `Robot` 连接。启动状态为 `disarmed`，一次显式使能最多接纳
一条绝对 EE 平移指令。一次完成后回到 `disarmed`，原连接保留。停止或故障后需要现场
检查并重新启动节点。现有 SAC Mock 节点和 `inference_only` 入口可以继续使用。
[Franky 版本与构造行为](FRANKY_READONLY.md)
· [libfranka 0.9.2 Stop API](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot.h#L651-L659)

## 启动

由现场负责人交接独占 FCI，核对工作区、整臂扫掠净空和物理停止装置，并确认当前各轴、
各工况的碰撞阈值可以用本机配置里的两个标量原样重设。连接会构造 `franky.Robot`，
因此只有完成这项核对后才启动硬件节点。沿用经过批准的手动运动私有 JSON，包含工作区、
`max_step_m`、扭矩和力阈值。ROS1 端点位于独立的本机 Master，全部命令在控制电脑执行。
这个隔离用于避免实验室其他 ROS 流量，仍须控制本机进程的访问。
[私有配置说明](PANDA_FIRST_MOVE.md#手动笛卡尔平移)

在所有用于本次验收的控制电脑终端加载同一套 Noetic 环境，并设置相同的本机变量。

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11331
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME ROS_IPV6
```

第一个终端启动专用 Master。

```bash
roscore -p 11331
```

第二个终端从已审查的项目根目录运行。使用现场已有的 Python 3.8、Franky 0.9.1 和
libfranka 0.9.2。将 `PANDA_ROBOT_ADDRESS` 设置为本机私有变量。

```bash
/usr/bin/python3 -B scripts/check_franky_readonly.py --check-sdk
/usr/bin/python3 -B scripts/panda_hardware_controller.py serve \
  --limits configs/local/panda_cartesian_move.json --confirm-fci-and-collision-settings
```

## 验收一条指令

观察终端可分别运行 `rostopic echo /panda_hardware/state`、
`rostopic echo /panda_hardware/receipt` 和 `rostopic echo /panda_hardware/result`。
先确认 `disarmed`、有效状态和 SDK 模式 `Idle`。机器人状态发布 EE 位姿、
关节位置与速度、基座速度估计、当前模式及命令姿态。夹爪开度留空。

由现场人员核对一个**绝对 Robot Base EE 目标**。输入 X Y Z，单位米。客户端使用命令
姿态保持末端方向。每次显式使能后有 10 秒接纳窗口，指令有效期为 1 秒。

```bash
read -r -p 'Approved absolute EE target in Robot Base, XYZ (m): ' GOAL_X GOAL_Y GOAL_Z
rosservice call /panda_hardware/arm '{}' &&
  /usr/bin/python3 -B scripts/panda_hardware_controller.py send \
    --target-base-m "$GOAL_X" "$GOAL_Y" "$GOAL_Z"
```

`receipt` 的 `accepted: true` 表示指令已接纳并交给 SDK。成功还须看到同一
`session_id` 和 `command_sequence` 的 `result` 为 `completed`，并检查
`final_error_m`、实测落点和 `Idle`。SDK 结束与实测达标分别检查。
运动期间拒绝新的目标。指令有效期用于接纳，已接纳的单次动作由状态新鲜度、工作区、
速度、姿态、接触、最大步长和运动超时持续监督。未使用连续指令续期。

现场停止请求。

```bash
rosservice call /panda_hardware/stop '{}'
```

也可以用节点终端的 Ctrl+C 请求关闭。软件停止结果依赖 SDK 和通信，由现场人员确认实际
停止；通信或原生 SDK 阻塞时使用现场物理停止装置。退出后交回 FCI 控制权。
