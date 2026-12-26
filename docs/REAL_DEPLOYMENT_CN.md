# Panda 实机部署与回合操作

适用于 Lab-v3 七任务。现场组合为 Panda、Robotiq 2F-85、OptiPlex 7040 和 4090。下文使用 Bash。网络地址、标定、模型、现场限值和原始日志保留在本地。

| 今天要做什么 | 入口 | 需要的进程 |
|---|---|---|
| 检查 lab-v3 任务与训练契约 | [多任务配置](LAB_V3_TASKS_CN.md) | 默认离线，无需硬件 |
| 只回到旧 MA 初始位姿 | [独立 Cartesian Home](CARTESIAN_HOME_CN.md) | 仅 OptiPlex 独占 FCI，退出控制器。无需 ROS、相机、模型 |
| 验证机械臂和夹爪反馈 | 第 1 至 3 节 | OptiPlex 上的 Master、夹爪驱动、state-only 控制器 |
| 不用 Policy 测试运动 | 第 4 节和[运动测试](MOTION_TEST_CN.md) | OptiPlex 上的 action-task 控制器和单个测试发送端 |
| 双机感知、推理与动作预览 | 第 5 节 | OptiPlex 发布状态，4090 运行 Reader 和 L515 |
| 验证真实 Reach SAC 闭环 | 第 6 节 | 两机使用匹配的任务配置，单独授权 |

**现场进度**　状态发布、两步零平移、八步 Base X 往返和统一动力学下的近距离 Cartesian Home 已在原工作区实测。完整 lab-v3 SAC 闭环、远距离复位和运动中紧急制动仍未验收。旧 MA Home 使用绝对 EE 位姿，不保证重复到相同的七关节构型。

## 1. 分工与现场配置

停止运动和发送端后再更新仓库。两台电脑分别运行 `git status -sb` 和 `git rev-parse --short HEAD`，核对版本。需要同步时使用 `git pull --ff-only origin main`，保留现场改动。不要把 configs/local、私有模型或实验日志加入 Git。

| 主机 | 现场文件 | 用途 |
|---|---|---|
| OptiPlex | `builtin://lab-v3/reach` | Reach 状态发布、默认只读预览和正式控制共用内置限位，不需要本地限位文件。其余六任务预览仍需现场限位 |
| OptiPlex | [运动参数模板](../configs/panda_cartesian_move.example.json) | 新机器按现场核定值另建私有文件。参见 [Franky 因子与独立速度监督](CONTROLLER_CONFIGURATION_CN.md#franky-规划因子)。完整任务单独核对工作区、动力学、速度监督、碰撞设置和超时 |
| 4090 | [lab.env 模板](../configs/lab.env.example) → `configs/local/lab.env` | Reader 的 ROS 网络、状态话题和私有 IPC 目录 |
| 4090 | `configs/local/` 下的 camera.yaml、calibration.yaml、foundationpose.yaml、episodes/ 和 tasks/ | [L515、外参、模型路径、TCP 与目标](LAB_SETUP_CN.md) |

## lab-v3 固定工作区

正式 Reach、独立运动测试及 Cartesian Home 共用代码内置范围，不读取现场工作区文件。Robot Base 坐标，单位 mm。前方为 +X，上方为 +Z，左右沿 Y 轴各 200 mm。

| 轴 | 相对 Home | EE 绝对范围 | 指垫中心 TCP 绝对范围 |
|---|---:|---:|---:|
| X | −200 至 +300 | 235 至 735 | 235 至 735 |
| Y | −200 至 +200 | −238 至 +162 | −238 至 +162 |
| Z | −60 至 +300 | 89 至 449 | 14.86837 至 374.86837 |

lab-v3 Reach 使用 `lab-v3-tip70-pad-5`、`pad-midpoint` 和 `fixed_closed`。仿真闭合 Home 的中心高 74.86837 mm，实机 MA Home EE 高 149 mm，按单位姿态和零水平偏移推算 Z 偏移为 −74.13163 mm。这个估算只对齐标称坐标，未测量实机闭合几何。两台电脑同步更新，已有 lab-v3 YAML 也须同步 `tcp_offset_ee_m`。旧权重不能靠修改元数据迁移。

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

- `ready_open` 仅表示已激活并张开，不能授权 lab-v3 Reach。仅在无故障的 `reset` 状态且无负载、手指和物体已清场时，才可单独运行 `/usr/bin/python3 -B scripts/panda_gripper_init.py --activate`。输入 activate 后夹爪会全行程开合。
- 若激活后短暂出现 `active_not_open`，待完全停止后用无参数命令复查。未就绪、非零 gFLT 或反馈异常时停止排查，不循环重置。消息类型无法加载时检查当前终端是否 source 了 catkin 工作空间。

- Reach 授权前须按现场独立夹爪流程确认空载闭合。无参数检查应显示 `ready_closed`。要求反馈新鲜、已激活、无故障、gGTO=1、gPR=255、gOBJ=3，默认接受 gPO 252–255。gOBJ=2 为闭合遇阻，不能据此判定空载闭合。若返回 `closed_endpoint_unconfirmed`，先核实末端读数和指垫接触情况，不要反复发送闭合命令。
- Reach 控制器不自动闭爪。第四维固定 +1，回执中的目标 255 表示所需状态。授权、执行和末步确认均检查反馈，闭合丢失会停止。独立 Cartesian Home 不发送夹爪指令。

### OptiPlex 夹爪的可选闭合端点

仅适用于现场已复核的这台 2F-85。一次闭合后的多帧反馈只算一次观察。按实验室流程独立复核多次空载闭合，确认指垫接触无缝隙且每次停止后 gPO 均稳定为 228，再在 OptiPlex 仓库根目录启用。激活过程中的瞬时 229 不计入。更换夹爪或指垫后应停用并重新核实。

先退出旧控制器，保留夹爪驱动。以下命令只写入本地配置并读取反馈，不覆盖已有文件。

```bash
mkdir -p configs/local
(set -C; printf '%s\n' opti-2f85-228 > configs/local/robotiq.profile) &&
    /usr/bin/python3 -B scripts/panda_gripper_init.py
```

启动时读取配置，未知配置会报错。启用后全闭请求仍发送 255，只接受 gPO 精确等于 228 且满足上述状态条件的反馈。固定夹爪模式仅在确认全闭后报告 0 m。动态夹爪模式按实测位置估算开度，反馈有效且 gPO 为 228 或 229 时估算为 0 m。零开度不代表指令到位或空载闭合。固定闭爪模式仍只接受 228，动态模式下 gPO ≥ 230 不提供开度，中间开度保留原换算。按第 3 节重新启动 state-only，核对 4090 的新状态。要恢复默认判据，停掉控制器，将配置移出原路径再重启。4090 无需配置端点。

## 3. 状态发布与启动检查

控制器终端沿用第 2 节环境。FCI 只能由一个客户端占用。先退出旧 MA 节点、echo、独立 Home 及其他控制器。下方命令使用 Reach 内置限位。

```bash
read -r -p 'Panda FCI 地址 ' PANDA_ROBOT_ADDRESS
export PANDA_ROBOT_ADDRESS
/usr/bin/python3 -B scripts/check_reach_motion.py --steps 8
```

检查返回 2 表示阻塞，1 表示有提示需复核，0 表示未发现静态冲突。lab-v3 运动预检使用固定参数，静止首周期单轴位移上界约 0.606 mm，不能假设 125 ms 能走完 20 mm。

可在离线检查命令后同时加 `--clearance-mm` 和 `--ee-z-mm`，分别填写闭合指尖下缘到工作表面的实测净空和测量时的 Base EE 高度，单位均为毫米。估算假设姿态不变、工作表面水平，以 EE 下界计算剩余净空。输入精度、表面起伏及停车距离都会影响结果。非正估算值会使离线检查返回 2。测量值不会写入配置，也不会自动修改限位或阻止控制器启动。

确认 FCI 独占、工具和碰撞设置后再运行。state-only 不接收运动指令，但会连接实机并向 Franky 传入碰撞阈值。

```bash
./scripts/panda_controller --task reach --state-only \
  --confirm-fci-and-collision-settings
```

启动摘要应包含 `configuration_path=builtin://lab-v3/reach` 和 `execution_mode=state-only`。直接使用 roslaunch 时指定 `ros_mode:=state-only lab_task:=reach robotiq_feedback:=true`，保留现场确认参数，省略 `limits`。不要与预览控制器同时运行。

另一个 OptiPlex 终端检查状态，频率统计用 Ctrl+C 退出。

```bash
rostopic echo -n 1 /panda_hardware/state
rostopic hz /panda_hardware/state
```

核对 JSON 的 payload 中 `controller_status=disarmed`、`valid=true`、`fault_reason=null` 及 measurement 中 `robot_mode=Idle`、EE 位姿、`joint_velocities_rad_s` 和夹爪反馈。现场 60 秒监测为 2728 帧、45.41 Hz、无无效帧。另一次曾出现 247 ms 采样间隔，超过 100 ms 上限。出现 `invalid_or_stale_robot_state` 时先排查采样和主机调度，平均频率不能代替时效检查。

## 4. 独立运动测试与复位

1. 在 state-only 终端 Ctrl+C，等待退出。确认所有其他动作发送端已停止，再按[独立运动测试](MOTION_TEST_CN.md)切换到 action-task。无需 4090。
2. 先两步零平移，再单独授权八步 Base X。每次授权前确认步数、当前起点、夹爪和现场净空。正常末步检查 `stopped / task_step_limit`、`stop_confirmed=true`、`disarmed` 和 Idle。零平移也可能产生修正和夹爪命令。
   需要观察持续运动和换向时，按[长序列速度测试](MOTION_TEST_CN.md#长序列速度测试)先检查 64 步，再评估 200 步。64 步已完成一次实机往返，200 步尚未验收。
3. 若要复位，退出测试与控制器，保留 Master 和夹爪驱动即可。执行[独立 Cartesian Home](CARTESIAN_HOME_CN.md)。复位程序退出后重新启动所需控制器，检查新会话和起点。控制器不会在回合间自动复位。

| 现场实验 | 动作接纳 | 采样峰速 | 接纳时最大跟踪误差 | 停止至 Idle 反馈 |
|---|---:|---:|---:|---:|
| 零平移 | 2/2 | 3.516 mm/s | 0.649 mm | 43.16 ms |
| Base X 往返 | 8/8 | 4.360 mm/s | 0.808 mm | 21.53 ms |

X 往返后 EE 净位移约 [+0.962, +0.083, −0.979] mm。该次 Idle 反馈距 Home 1.743 mm，超出当时的 1 mm 起点容差。正反向请求不会抵消跟踪误差。记录每轮 Z 偏移、速度峰值和停止结果，出现意外累积时先排查。表中时延仅对应这两次正常收尾。

## 5. 4090 感知与推理

OptiPlex 启动第 3 节的 state-only。4090 在 `~/thesis/yikai/panda-deployment` 配置 lab.env，ROS_IP 为 4090 自己的地址，ROS_MASTER_URI 与 OptiPlex 相同，ROS_STATE_TOPIC 为 /panda_hardware/state。确认相机序列号、外参方向和时间同步。详见[日常启动](DAILY_STARTUP.md)与[感知验收](LAB_PERCEPTION_CN.md)。

在两个终端分别运行 Reader 和推理。先完成纯感知，再运行 ROS 推理，两个相机进程不可同时占用 L515。

```bash
cd ~/thesis/yikai/panda-deployment
bash scripts/start_ros_reader.sh
```

```bash
cd ~/thesis/yikai/panda-deployment
conda activate metaworld
python3 scripts/lab_perception.py --task reach --live configs/local/camera.yaml \
  --limit 200 --output outputs/reach_perception01
```

准备好匹配的模型、真实目标和标定后再运行以下只读预览。替换模型路径并使用新的输出目录。

```bash
python3 scripts/lab_perception.py --task reach --live configs/local/camera.yaml \
  --episode configs/local/episodes/reach.yaml --checkpoint /models/best.pt \
  --limit 200 --output outputs/reach_preview01
```

这里的 200 限制感知帧数。检查 frames.jsonl 和 episode.json 中的有效观测、跳过决策、失效帧和决策间隔。预览日志只用于诊断。正式评估请使用[七任务固定时域流程](LAB_V3_TASKS_CN.md#七任务固定时域评估)，由硬件控制器计步。

## 6. Reach 实机闭环待验收

- 区分旧 `panda-reach-v3` 的每轴 0.100 m 和 `panda-reach-lab-v3` 的每轴 0.020 m。两者均为 8 Hz。lab-v3 使用 39 维观测、4 维动作、实测 TCP 和固定闭合夹爪。[Reach 现场配置](LAB_V3_TASKS_CN.md#reach-迁移与配置)要求核实 L515 外参并填入实测目标。
- 核对两端任务标识、坐标变换与模型契约。lab-v3 使用 EE 局部偏移 [0, 0, −0.07413163] m，指垫中心 TCP 不等于 EE。Base 到 Policy World 的位置映射为 (−Y, X + 0.16, Z)，单位 m。标称 Home 的指垫中心 TCP 为 [0.038, 0.595, 0.07486837] m。物体、目标或桌面高度不符时先复核标定。
- Lab-v3 Reach 的 action-task 使用固定参数，其他任务使用对应文件。核对工作区、速度、停止余量和目标可达性。先做[七任务控制器只读预览](LAB_V3_TASKS_CN.md#七任务控制器只读预览)，再按[有界任务流程](PANDA_HARDWARE_ROS.md#启动与授权)切换控制器。新会话使用新鲜状态和当前推理日志，确认只有一个动作发送端。正式 Policy 使用独立的 `--authorize-task`，不能与测试授权混用。
- 正常耗尽步数只代表回合结束。记录物理任务是否达标，另存控制器 episode 摘要、推理结果和配置版本。

## 7. 停止与交接

正常结束先检查停止回执、Idle 和现场静止状态，退出动作发送端、推理、Reader 和控制器，再按实验室流程关闭夹爪驱动与 Master。异常时优先执行现场停机流程。

| 现象 | 处理 |
|---|---|
| action-task 需要软件停止 | 同一 OptiPlex 用户运行 `/usr/bin/python3 -B scripts/panda_motion_test.py --stop`，核对控制端回执。它不能停止独立 Home |
| stop 报文件不存在 | 检查控制模式、用户与 XDG_RUNTIME_DIR。state-only 不创建该套接字。发送失败不能视为停稳 |
| stopped、fault、反射或 STOP UNCONFIRMED | 核实实际停稳和故障原因，保留日志。禁止自动重试或仅靠重启清除故障 |
| lab_reach_not_at_home | 核对实测与指令位姿、工具变换。满足独立 Home 条件后再复位，不扩大容差绕过检查 |
