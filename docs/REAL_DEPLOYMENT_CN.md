# Panda 实机部署与回合操作

OptiPlex 7040 负责 Panda 和 Robotiq 2F-85，4090 负责 L515 感知和推理。日常操作见[日常启动](DAILY_STARTUP.md)，实机任务和独立回零见[任务手册](LAB_TASKS_CN.md)。现场地址、标定、模型和原始日志保留在本地。

## 1. 分工与现场配置

停止运动和发送端后再更新仓库。两台电脑分别运行 `git status -sb` 和 `git rev-parse --short HEAD`，核对版本。需要同步时使用 `git pull --ff-only`，保留现场改动。不要把 configs/local、私有模型或实验日志加入 Git。

| 主机 | 现场文件 | 用途 |
|---|---|---|
| OptiPlex | `configs/local/opti.env` | ROS_MASTER_URI、ROS_IP、PANDA_ROBOT_ADDRESS。六个实机任务统一使用内置参数 |
| 4090 | [lab.env 模板](../configs/lab.env.example) → `configs/local/lab.env` | Reader 的 ROS 网络、状态话题和私有 IPC 目录 |
| 4090 | `configs/local/` 下的 camera.yaml、calibration.yaml 和 foundationpose.yaml。独立诊断可另指定 episodes/ 文件 | [L515、外参、模型路径、TCP 与目标](LAB_SETUP_CN.md) |

## Lab 固定工作区

Reach 与任务 Home 共用代码内置范围，不读取现场工作区文件。Robot Base 坐标，单位 mm。前方为 +X，上方为 +Z，左右沿 Y 轴各 200 mm。

| 轴 | 相对 Home | EE 绝对范围 | 指垫中心 TCP 绝对范围 |
|---|---:|---:|---:|
| X | −200 至 +300 | 235 至 735 | 235 至 735 |
| Y | −200 至 +200 | −238 至 +162 | −238 至 +162 |
| Z | −60 至 +300 | 89 至 449 | 14.86837 至 374.86837 |

Lab Reach 使用 `lab-v3-tip70-pad-5`、`pad-midpoint` 和 `fixed_closed`。仿真闭合 Home 的中心高 74.86837 mm，实机 MA Home EE 高 149 mm，按单位姿态和零水平偏移推算 Z 偏移为 −74.13163 mm。这个估算只对齐标称坐标，未测量实机闭合几何。两台电脑同步更新，已有 Lab YAML 也须同步 `tcp_offset_ee_m`。旧权重不能靠修改元数据迁移。

**闭合时的净空尚未验收。** 假定指垫竖直、高 37.5 mm、桌面 Z 为 0，Home 下缘约高 56.12 mm。训练目标下限 19 mm 对应下缘仅高 0.25 mm，工作区下限甚至允许下缘低于桌面。未确认实际闭合中心、工具最低点和制动余量前，不执行低位运动。历史张开实验不能验证闭合净空。

控制器根据实测、指令及目标姿态分别旋转 EE 局部偏移 [0, 0, −74.13163] mm，检查 EE 和指垫中心 TCP 两个范围。任一越界即拒绝目标或触发运动监督。SAC 仍按训练目标范围裁剪，最低目标 Z 为 19 mm。

指垫中心 TCP 高度无法证明指尖、夹具或整臂净空。扩大后的范围未实测，不能据此判断任意起点都能直接复位。使用前核实全路径、制动余量与实际工具几何。

开机前核对实际夹爪、转接件、质量、质心、惯量、工具坐标和 Desk 参数。现场曾用 Panda Hand 配置搭配 2F-85，历史运行记录无法证明两者等效。确认人员与障碍物远离整臂和工具扫掠区，检查线缆、停止余量和物理急停。遇险立即按现场急停流程处置，不等待 ROS 或终端响应。参见 [Franka 停止装置](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf#page=84)和[末端配置](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf#page=123)。

## 2. OptiPlex 环境与夹爪

每个 ROS 终端都需加载环境。下例使用现场的 11311 端口，4090 连接同一 Master。使用获准的实验室网络。新终端不会继承另一个终端的 export。

```bash
cd ~/yikai/panda-deployment
source /opt/ros/noetic/setup.bash
source ~/yxt/catkin_ws/devel/setup.bash
read -r -p 'OptiPlex 实验网 IPv4 ' ROS_IP
export ROS_IP ROS_MASTER_URI="http://${ROS_IP}:11311"
unset ROS_HOSTNAME ROS_IPV6
export ROS_PACKAGE_PATH="$PWD:${ROS_PACKAGE_PATH}"
rospack find panda_deployment
rosnode list
```

仅在没有 Master 时，另开同环境终端运行 `roscore`。确认夹爪串口、权限和占用情况，现场曾用 /dev/ttyUSB1，重插后序号可能变化。仅在没有驱动且串口确认无占用时启动一个驱动，保持该终端运行。

```bash
ls -l /dev/serial/by-path/
read -r -p '已核实的 Robotiq 串口路径 ' GRIPPER_PORT
rosrun robotiq_2f_gripper_control Robotiq2FGripperRtuNode.py "$GRIPPER_PORT"
```

在另一个终端检查。此时夹爪驱动应订阅 Output，未启动任务控制器时不应有其他命令发布者。

```bash
rostopic info /Robotiq2FGripperRobotOutput
rostopic echo -n 1 /Robotiq2FGripperRobotInput
/usr/bin/python3 -B scripts/panda_gripper_init.py
```

- `ready_open` 仅表示已激活并张开，不能授权 Lab Reach。仅在无故障的 `reset` 状态且无负载、手指和物体已清场时，才可单独运行 `/usr/bin/python3 -B scripts/panda_gripper_init.py --activate`。输入 activate 后夹爪会全行程开合。
- 若激活后短暂出现 `active_not_open`，待完全停止后用无参数命令复查。未就绪、非零 gFLT 或反馈异常时停止排查，不循环重置。消息类型无法加载时检查当前终端是否 source 了 catkin 工作空间。

- Reach 授权前须按现场独立夹爪流程确认空载闭合。无参数检查应显示 `ready_closed`。要求反馈新鲜、已激活、无故障、gGTO=1、gPR=255、gOBJ=3，默认接受 gPO 252–255。gOBJ=2 为闭合遇阻，不能据此判定空载闭合。若返回 `closed_endpoint_unconfirmed`，先核实末端读数和指垫接触情况，不要反复发送闭合命令。
- Reach 回位后检查闭爪端点，已闭合时不发指令。若夹爪处于复位状态，则先激活并确认张开，再闭合。第四维固定 +1，回执中的目标 255 表示所需状态。授权、执行和末步确认均检查反馈，闭合丢失会停止。独立 Cartesian Home 不发送夹爪指令。

### OptiPlex 夹爪的可选闭合端点

仅适用于现场已复核的这台 2F-85。一次闭合后的多帧反馈只算一次观察。按实验室流程独立复核多次空载闭合，确认指垫接触无缝隙且每次停止后 gPO 均稳定为 228，再在 OptiPlex 仓库根目录启用。激活过程中的瞬时 229 不计入。更换夹爪或指垫后应停用并重新核实。

先退出旧控制器，保留夹爪驱动。以下命令只写入本地配置并读取反馈，不覆盖已有文件。

```bash
mkdir -p configs/local
(set -C; printf '%s\n' opti-2f85-228 > configs/local/robotiq.profile) &&
    /usr/bin/python3 -B scripts/panda_gripper_init.py
```

启动时读取配置，未知配置会报错。启用后全闭请求仍发送 255，只接受 gPO 精确等于 228 且满足上述状态条件的反馈。固定夹爪模式仅在确认全闭后报告 0 m。动态夹爪模式按实测位置估算开度，反馈有效且 gPO 为 228 或 229 时估算为 0 m。零开度不代表指令到位或空载闭合。固定闭爪模式仍只接受 228，动态模式下 gPO ≥ 230 不提供开度，中间开度保留原换算。按第 3 节重新做一次性状态检查。任务控制器启动后再核对 4090 接收的状态。要恢复默认判据，停掉控制器，将配置移出原路径再重启。4090 无需配置端点。

## 3. 状态发布与启动检查

同一时间只有一个客户端可以占用 FCI。4090 的 `configs/local/lab.env` 必须使用相同的 Master、本机 `ROS_IP`、`ROS_STATE_TOPIC=/panda_hardware/state` 和当前用户私有的 `ROS_STATE_DIR`。确认同一 Master 上的 Robotiq 反馈持续更新。

确保旧 MA 节点、echo、独立 Home 及其他 FCI 客户端已退出。按[只读检查](DAILY_STARTUP.md#2-验证状态流)获取一次性状态。核对采样、机器人状态、工具配置和现场条件。仅在任务控制器启动后检查持续发布的 ROS 状态。

```bash
rostopic echo -n 1 /panda_hardware/state
rostopic hz /panda_hardware/state
```

## 4. 独立运动测试与复位

本分支从[任务 Home](LAB_TASKS_CN.md#控制器启动时的任务-home)准备初态。独立回零只支持空载张开的 Button 夹爪在 Home XYZ 原位转腕。旧直线运动、七关节复位和历史诊断命令不用于现场启动。

## 5. 4090 感知与推理

先做[感知与模型检查](LAB_PERCEPTION_CN.md)。正式会话按[日常启动](DAILY_STARTUP.md)操作。策略管理本轮 Reader 和动作发送。只使用一个相机进程，勿同时启动旧 Reader 或第二个策略实例。**正式模式下启动 Policy 即授权，READY 通过后自动执行一轮。** 需先核对 setup.png 时按[预演步骤](DAILY_STARTUP.md#4-新权重首次现场复核)启动控制器。预演期间初始化仍可运动。

## 6. Reach 实机闭环待验收

- 区分旧 `panda-reach-v3` 的每轴 0.100 m 和 `panda-reach-lab` 的每轴 0.020 m。两者均为 8 Hz。Lab 使用 39 维观测、4 维动作、实测 TCP 和固定闭合夹爪。[Reach 现场配置](LAB_TASKS_CN.md#reach-迁移与配置)要求核实 L515 外参，核对由初始方块位置和 Base Z 150 mm 生成的目标。
- 核对两端任务标识、坐标变换与模型契约。Lab 使用 EE 局部偏移 [0, 0, −0.07413163] m，指垫中心 TCP 不等于 EE。Base 到 Policy World 的位置映射为 (−Y, X + 0.16, Z)，单位 m。标称 Home 的指垫中心 TCP 为 [0.038, 0.595, 0.07486837] m。物体、目标或桌面高度不符时先复核标定。
- 正常耗尽步数只代表回合结束。记录物理任务是否达标，另存控制器 episode 摘要、推理结果和配置版本。

## 7. 停止与交接

正常结束先检查停止回执、Idle 和现场静止状态，退出动作发送端、推理、Reader 和控制器，再按实验室流程关闭夹爪驱动与 Master。异常时优先执行现场停机流程。

| 现象 | 处理 |
|---|---|
| action-task 需要软件停止 | 同一 OptiPlex 用户运行 `./scripts/lab button stop`，核对控制端回执。它不能停止控制器启动前的准备动作或独立回零 |
| stop 报文件不存在 | 检查控制模式、用户与 XDG_RUNTIME_DIR。state-only 不创建该套接字。发送失败不能视为停稳 |
| stopped、fault、反射或 STOP UNCONFIRMED | 核实实际停稳和故障原因，保留日志。禁止自动重试或仅靠重启清除故障 |
| lab_reach_not_at_home | 核对实测与指令位姿、工具变换。满足任务 Home 条件后再复位，不扩大容差绕过检查 |
