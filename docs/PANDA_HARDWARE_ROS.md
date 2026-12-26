# Lab-v3 双机 ROS 与动作授权

现场接线、上电、碰撞设置、工具和工作区检查见[实机操作](REAL_DEPLOYMENT_CN.md)。每次只允许一个节点独占 FCI。只读节点、动作控制器和独立 Home 不能同时运行。

## 双机只读状态验收

1. OptiPlex 运行 ROS Master、夹爪驱动和 state-only 节点。按[状态发布与启动检查](REAL_DEPLOYMENT_CN.md#3-状态发布与启动检查)核对位姿、开度、时间戳和故障字段。
2. 4090 的 `configs/local/lab.env` 使用同一 `ROS_MASTER_URI`，`ROS_IP` 填本机地址，`ROS_STATE_TOPIC` 显式设为 `/panda_hardware/state`。`ROS_STATE_DIR` 使用本用户私有的绝对目录，权限 0700。回合显式指定的 `ipc_directory` 必须与它一致。
3. 在 4090 启动 `bash scripts/start_ros_reader.sh`。Reader 将反馈写入本地目录。其他终端不会继承启动脚本的变量。预览和发送终端使用系统 Python，分别加载 `/opt/ros/noetic/setup.bash`，设置相同的 Master、4090 地址和状态目录。
4. 先做[无运动诊断](DAILY_STARTUP.md#3-无运动诊断)，再切换到[控制器只读预览](LAB_V3_TASKS_CN.md#七任务控制器只读预览)。Reach 默认只读预览与正式控制共用内置限位。其余任务预览需显式提供 `--episode` 和 `--limits`。

### 同一 Master 上读取 Robotiq 反馈

按[夹爪检查](REAL_DEPLOYMENT_CN.md#2-optiplex-环境与夹爪)确认开度和状态持续更新。固定闭爪任务检查闭合反馈，四个动态任务还须核实动态 TCP 表和夹爪控制权。反馈过期或与实物不符时停止排查。

### 启动与授权

仅适用于已完成现场验收的任务。按[七任务手册](LAB_V3_TASKS_CN.md#已完成现场验收后的入口)依次操作。

1. 退出只读节点。OptiPlex 启动对应任务的 action-task 控制器，核对未授权状态。保持 4090 上的 Reader 运行，确认状态来自新会话。
2. 4090 启动 `panda_policy --inference-only`，使用本回合的新输出目录。等[授权前初始化](LAB_V3_TASKS_CN.md#授权前初始化)显示 SETUP READY 并核对 setup.png 后，另开 ROS 终端运行唯一的 `--execute-task-log` 发送端，指向本次实时生成的 `frames.jsonl`。禁止复用历史日志。
3. 跟踪稳定、发送端就绪且现场确认允许运动后，在 OptiPlex 控制器同一用户下单独授权。命令格式为 `/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-task STEPS SPEED FORCE`。速度和力使用现场核准值。正式评估授权 200 步，短授权只用于检查。
4. 保持相机、Reader 和推理在线，直到收到停稳确认并记录终态。检查[评估完整性](LAB_V3_TASKS_CN.md#七任务固定时域评估)。下一回合重新建立会话并独立授权。

## 停止与异常

遇险立即按现场急停流程处置。action-task 的本地软件停止命令是 `/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --stop`，不适用于独立 Home。按[停止与交接](REAL_DEPLOYMENT_CN.md#7-停止与交接)核实回执、Idle 和实际静止。禁止自动重试或以日志中的成功标志推断停稳。
