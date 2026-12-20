# Panda ROS1 实机控制与接口

当前实验室流程见[实机部署总流程](REAL_DEPLOYMENT_CN.md)。近 Home 测试使用[独立运动测试](MOTION_TEST_CN.md)，回位使用[独立 Cartesian Home](CARTESIAN_HOME_CN.md)。

控制电脑通过一个 Launch 运行一个 Python 控制进程，持有一个
`franky.Robot`，由同一个循环读取状态、接纳指令、监督运动和处理停止。
ROS 回调只提交事件或最新指令。节点启动为 `disarmed`。本机单次运动模式每次显式使能最多接纳一条
Robot Base 下的绝对 EE 平移。完成后保留连接并回到 `disarmed`。停止和故障需要现场
检查后重启节点。
[Franky 版本与构造行为](FRANKY_READONLY.md)
· [libfranka 0.9.2 Stop API](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot.h#L651-L659)

## 本机模式

由现场负责人交接独占 FCI，核对工作区、整臂扫掠净空和物理停止装置，并确认当前各轴、
各工况的碰撞阈值可以用本机配置里的两个标量原样重设。连接会构造 `franky.Robot`，
因此只有完成这项核对后才启动硬件节点。沿用经过批准的手动运动私有 JSON，包含工作区、
[分项位置限制](PANDA_FIRST_MOVE.md#位置配置迁移)、扭矩和力阈值。本机模式使用独立的回环 Master，全部运动命令在控制电脑执行。
这个隔离用于避免实验室其他 ROS 流量，仍须控制本机进程的访问。
[私有配置说明](PANDA_FIRST_MOVE.md#手动笛卡尔平移)

在所有用于本次验收的控制电脑终端加载同一套 Noetic 环境，并设置相同的本机变量。

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11331
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME ROS_IPV6
```

在项目根目录运行以下命令。设置本机私有环境变量 `PANDA_ROBOT_ADDRESS`。
使用现场已有的 Python 3.8、Franky 0.9.1 和 libfranka 0.9.2。
Launch 使用这个 checkout 自带的 ROS 包描述，并可启动配置指定的本机 Master。

```bash
export ROS_PACKAGE_PATH="$PWD${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
roslaunch panda_deployment panda_hardware_controller.launch \
  limits:="$PWD/configs/local/panda_cartesian_move.json" \
  confirm_fci_and_collision_settings:=true ros_mode:=local
```

`confirm_fci_and_collision_settings` 默认关闭。启动前可用
`/usr/bin/python3 -B scripts/check_franky_readonly.py --check-sdk` 检查本机 SDK。
私有 JSON 同时供硬件节点和独立手动运动工具使用。

## 验收一条指令

观察终端可分别运行 `rostopic echo /panda_hardware/state`、
`rostopic echo /panda_hardware/receipt` 和 `rostopic echo /panda_hardware/result`。
先确认 `disarmed`、有效状态和 SDK 模式 `Idle`。机器人状态发布 EE 位姿、
关节位置与速度、基座速度估计、当前模式及命令姿态。首个有效样本可以还没有差分速度，
此时速度为 `null`。夹爪开度为 `null`。

由现场人员核对一个**绝对 Robot Base EE 目标**。输入 X Y Z，单位米。客户端使用命令
姿态保持末端方向。`send --arm` 先建立命令连接和状态订阅，再显式请求一次使能。它收到
同一控制器会话的更新 `armed` 状态后才发送一次指令。

```bash
read -r -p 'Approved absolute EE target in Robot Base, XYZ (m): ' GOAL_X GOAL_Y GOAL_Z
/usr/bin/python3 -B scripts/panda_hardware_controller.py send --arm \
  --target-base-m "$GOAL_X" "$GOAL_Y" "$GOAL_Z"
```

10 秒接纳窗口从控制器处理使能时开始，指令有效期仍为 1 秒。已有使能时可直接使用
`send`，省略 `--arm`，并在窗口内完成发送。使能服务返回成功表示请求已排队。

`receipt` 的 `accepted: true` 表示指令已接纳并交给 SDK。成功还须看到同一
`session_id` 和 `command_sequence` 的 `result` 为 `completed`，并检查
`final_error_m`、实测落点和 `Idle`。SDK 结束与实测达标分别检查。
运动期间拒绝新的目标。指令有效期用于接纳，已接纳的单次动作由状态新鲜度、工作区、
速度、姿态、接触、最大步长和运动超时持续监督。未使用连续指令续期。

状态读取与运动许可分别判断。单步模式的使能和提交使用静止门槛
`max(|dq|) ≤ 0.005 rad/s`。若不满足，`not_stationary` 会报告对应的关节及实测值，
状态可继续为 `valid: true`。收到已使能状态后仍未停稳的指令会被拒绝，并回到
`disarmed`。SDK 成功结束后需再取得一个新鲜有效的 `Idle` 样本，才检查实际落点和位移；
这段等待仍计入原运动超时。

状态话题可在 `fault` 后继续发布。故障保持锁存。`send` 收到故障状态会报告故障原因
并退出。节点终端或本机 ROS 日志中的 `Franky state read failed` 和
`Franky motion supervision failed` 带有原始异常栈。故障时先由现场负责人检查，再按
现场流程决定是否重启节点。

现场停止请求。

```bash
rosservice call /panda_hardware/stop '{}'
```

也可以用节点终端的 Ctrl+C 请求关闭。软件停止结果依赖 SDK 和通信，由现场人员确认实际
停止；通信或原生 SDK 阻塞时使用现场物理停止装置。退出后交回 FCI 控制权。

## 双机只读状态验收

这里的只读指 ROS 不接收动作。控制器仍连接 FCI 并传入碰撞参数。下例用独立 Master 的 11331 端口。复用现场 Robotiq Master 时两端统一用现场端口，见[现场示例](REAL_DEPLOYMENT_CN.md)。

使用只允许 OptiPlex 和 4090 互通的实验室授权网段或受控 VPN，并限制两台机器的 ROS
访问。标准 ROS1 不提供节点身份鉴别，Master 发现端口和节点间直连的 TCP 端口都要在
授权链路上可达。先正常退出本机模式，确认 FCI 已交接，再启动同一个 Launch 的
`state-only` 模式。该模式只发布 `/panda_hardware/state`，退出使用控制电脑上的 Ctrl+C。
若实验室允许两台电脑加入现有 Robotiq Master，可按下方流程同时接收夹爪反馈。
[ROS1 访问控制说明](https://roscon.ros.org/2017/presentations/ROSCon%202017%20SecureROS.pdf#page=2)

**OptiPlex** 在项目根目录执行。继续使用本机已有的 `PANDA_ROBOT_ADDRESS` 和现场批准的
私有 JSON，填入 OptiPlex 在授权链路上的 IPv4。

```bash
source /opt/ros/noetic/setup.bash
read -r -p 'OptiPlex 的授权 IPv4: ' ROS_IP
export ROS_IP ROS_MASTER_URI="http://${ROS_IP}:11331"
unset ROS_HOSTNAME ROS_IPV6
export ROS_PACKAGE_PATH="$PWD${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
roslaunch panda_deployment panda_hardware_controller.launch \
  limits:="$PWD/configs/local/panda_cartesian_move.json" \
  confirm_fci_and_collision_settings:=true ros_mode:=state-only
```

**4090** 在现有 `configs/local/lab.env` 中更新以下三项，保留 `ROS_SETUP`、`ROS_STATE_DIR`
及感知配置。使用双方在同一授权链路上的 IPv4。

```bash
ROS_MASTER_URI="http://<OptiPlex_IP>:11331"
ROS_IP="<4090_IP>"
ROS_STATE_TOPIC="/panda_hardware/state"
```

在一个终端启动 Reader，在另一个终端检查快照。

```bash
bash scripts/start_ros_reader.sh
```

```bash
(
  source configs/local/lab.env
  /usr/bin/python3 -B scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" --inspect
)
```

先后检查两次，确认 `reader_status` 为 `receiving`、`controller_state.valid` 为 `true`、
`controller_status` 为 `disarmed`、`robot_mode` 为 `Idle`，且同一控制器会话的 `sequence`
在递增。可在加载同一 ROS 设置的终端用 `rosnode info /panda_hardware_controller` 核对
该节点的通信接口，再用 `rostopic hz /panda_hardware/state` 观察接收频率。

```bash
bash scripts/start_live_policy.sh --mode ros --max-frames 200
```

此时感知可运行，Policy 保持 `inference_only`。夹爪反馈默认关闭，`gripper_width_m` 为 `null`，
相关诊断会给出 `robot_gripper_unavailable` 和 `action: null`。恢复本机运动验收时，
先退出双机 Launch，再使用上面的回环环境并显式指定 `ros_mode:=local`。Launch 默认使用
`state-only`。

## 同一 Master 上读取 Robotiq 反馈

仅在实验室允许两台电脑加入现有 Driver 的 `11311` Master 时启用。Controller 在
`state-only` 下订阅 `/Robotiq2FGripperRobotInput`，仍只发布 `/panda_hardware/state`。
反馈由已经运行的 Driver 提供。沿用 FCI 交接和碰撞设置核对流程。

**OptiPlex** 在项目根目录执行。选择已有 Robotiq 工作区的 `devel/setup.bash`，按授权
链路分别填入 Master 和 OptiPlex 的 IPv4。Master 位于 OptiPlex 时填入同一个地址。

```bash
source /opt/ros/noetic/setup.bash
read -r -e -p '现有 Robotiq Catkin setup.bash: ' ROBOTIQ_SETUP
source "$ROBOTIQ_SETUP"
read -r -p 'Robotiq Master 的授权 IPv4: ' MASTER_IP
read -r -p 'OptiPlex 的授权 IPv4: ' ROS_IP
export ROS_IP ROS_MASTER_URI="http://${MASTER_IP}:11311"
unset ROS_HOSTNAME ROS_IPV6
export ROS_PACKAGE_PATH="$PWD${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
rostopic type /Robotiq2FGripperRobotInput
roslaunch panda_deployment panda_hardware_controller.launch \
  limits:="$PWD/configs/local/panda_cartesian_move.json" \
  confirm_fci_and_collision_settings:=true ros_mode:=state-only robotiq_feedback:=true
```

预期消息类型为 `robotiq_2f_gripper_control/Robotiq2FGripper_robot_input`。
Controller 接受 `gACT=1`、`gSTA=3`、`gFLT=0` 的有效输入，沿用现场经验公式
`(229 - gPO) / 226 * 0.08`，将结果裁剪至 `0–0.08 m`。`gPO` 是实际编码器位置码，
`gripper_width_m` 是由此估计的开度。正常接收时可跨多个机器人状态样本使用同一份反馈。
故障、未激活、无效反馈会立即使开度失效。超过本机接收时间 300 ms 的反馈也失效。
开度失效时发布 `null`，机械臂状态继续独立更新。
[Robotiq 输入寄存器手册](https://s3.amazonaws.com/com-robotiq-website-prod-assets/website-assets/support_documents/document/Robotiq_2F-85_and_2F-140_Instruction_Manual_Universal_Robots_20240226.pdf#page=54)

**4090** 沿用上述 Reader 和启动命令。在 `configs/local/lab.env` 中将 `ROS_MASTER_URI`
改为 `http://<Robotiq_Master_IP>:11311`，保留 `ROS_IP` 为 4090 自身地址，
`ROS_STATE_TOPIC` 为 `/panda_hardware/state`。4090 只需现有 Reader 的标准 ROS 消息环境。
用 Reader 的 `--inspect` 检查 `controller_state.measurement.gripper_width_m`。
现场示例的 `gPO=3` 对应 `0.08 m`，Observation 保留已有的开度归一化基准 `0.085 m`，
对应约 `0.9412`。有新鲜的机械臂状态和有效物体位姿后，核对日志 `observation_valid` 和
`action_valid` 为 `true`、观测长度为 39，同时 `execution_mode` 仍为 `inference_only`。

如果现场要求保留独立 `11331`，可保持上述双机隔离配置，在经批准的双网段主机上仅从
`11311` 转发活动的 `/Robotiq2FGripperRobotInput` 消息到 `11331`。转发路径只涉及反馈，
并应在输入中断时停止转发，使现有开度时效检查继续生效。

## 双机单步 SAC Action 预览

**OptiPlex** 沿用已验收的 `state-only` 及 Robotiq 只读反馈环境。通过授权方式在本机保存
4090 所用的同一份私有 Policy YAML，保持其中的 `T_policy_world_base` 和 `tcp_offset_ee_m`。
正常退出原 Launch 后，用下面的命令开启预览。使用之前用于双机遥测的授权链路和 ROS Master。

```bash
read -r -e -p '本机私有 Policy YAML: ' PREVIEW_YAML
roslaunch panda_deployment panda_hardware_controller.launch \
  limits:="$PWD/configs/local/panda_cartesian_move.json" \
  confirm_fci_and_collision_settings:=true ros_mode:=state-only \
  robotiq_feedback:=true action_preview_config:="$(realpath -- "$PREVIEW_YAML")"
```

**4090** 下面以 L515 和 lab-v3 私有 YAML 为例，其他任务需同步替换两端配置。分别在两个终端启动 Reader 和推理，再记下推理打印的
`Results:` 目录。

```bash
bash scripts/start_ros_reader.sh
bash scripts/start_live_policy.sh --camera l515 --mode ros --policy-config "$PWD/configs/local/policy_reach_lab_v3.yaml"
```

推理仍在运行时，在另一个系统 Noetic 终端运行下面的命令，输入该目录下的完整日志路径。
客户端等待下一条新产生的有效 SAC Action，只发送一次。已有日志行不会被回放。

```bash
source configs/local/lab.env
source "$ROS_SETUP"
export ROS_MASTER_URI ROS_IP
unset ROS_HOSTNAME ROS_IPV6
read -r -e -p '当前运行的 live_results.jsonl: ' ACTION_LOG
/usr/bin/python3 -B scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" --preview-log "$ACTION_LOG"
```

仅在旧 Push 配置下，如需先隔离验收传输，可将 `--preview-log "$ACTION_LOG"` 换为 `--preview-action 0.4 0 0 0`。
预期 `delta_policy_world_m` 为 `[0.002, 0, 0]`，`candidate_robotiq_rpr` 为 `128`。核对
`candidate_target_base_m`（TCP）、`candidate_ee_target_base_m`（EE）和 `execution_disabled: true`。
`preview_accepted` 只表示候选结果通过本次预览的工作区及对应模式的准入检查。重复状态序号、过期状态、
控制器会话变更和超限都有拒绝原因。有效期使用各端本机单调时钟，控制端最多接受 1 秒内
采到的关联状态。Reach 每步使用最新实测 TCP。累积目标模式用关联状态初始化，再以此前通过预览的 TCP 目标为基准。
候选目标依赖未验证的坐标变换和 TCP 偏移，重启 Launch 可从当前实测 TCP 重新开始预览。

在 `state-only` 下显式开启的预览只发布诊断结果，`/arm`、机械臂运动命令和 Robotiq
输出均未接入。现场完成方向和标定确认后，实机验收沿用上文独立回环 Master **本机模式**的
显式运动授权和停止流程，或按对应任务选择下方流程。lab-v3 仅允许使用 action-task，不能使用 action-xyz。预览结果没有运动授权。

## Episode reset

本节仅适用于旧版交互式复位，依赖运行中的控制器和 reset_config。lab-v3 的[独立复位](CARTESIAN_HOME_CN.md)要求先退出控制器，不加载 reset_config。两套流程不能同时使用。

Run the command on the control computer under the same local account as the hardware controller.
Load the lab's reset JSON once at startup with the existing `reset_config` launch argument. The
same configuration is reused across episodes.

```bash
mkdir -p "$HOME/.local/bin"
ln -s "$PWD/scripts/panda_reset" "$HOME/.local/bin/panda_reset"
export PATH="$HOME/.local/bin:$PATH"
panda_reset
```

The command stops the active policy, waits for stationary arm and gripper feedback, and displays
the proposed Robot Base route and gripper settings. Type `reset` to confirm that route, or press
Enter to leave the policy stopped. Dynamic mode displays a route certified by the configured
validator. Fixed mode displays a locally reviewed route with Cartesian checks. After confirmation,
the controller checks the current start against the certified windows or fixed entry tolerance
and executes the displayed waypoints. A successful reset restores the configured gripper opening,
clears the policy session and target history, and reports `disarmed`. Start the next policy with a
new local authorization. Ctrl+C after confirmation requests the existing supervised stop.

After Franky completes each waypoint, the controller waits for two fresh `Idle` samples with
joint velocities within 0.005 rad/s and the commanded planner at rest. The previous waypoint's
motion deadline also bounds settling. A fault or missed deadline prevents the next waypoint.
The final waypoint and the gripper restore use the same measured home tolerance. Each waypoint
uses the optional `landing_tolerance_m` or the greater of 1 mm and 5% of its starting distance
to the target. During gripper restore, fresh feedback must stay within the accepted home
tolerance and satisfy the workspace, approved orientation, and stationary checks. Dynamic mode
also checks the certified home window for measured and commanded EE position and measured
joint position. The fixed home and gripper clearance must be reviewed on site.

### Separate Cartesian reset workspace

Both fixed and dynamic episode reset configs accept an optional top-level
`reset_workspace_base_m` object. Omit the entire field to inherit the task workspace.
The following fragment deliberately has no approved values.

```json
{
  "reset_workspace_base_m": {
    "min": [null, null, null],
    "max": [null, null, null],
    "review": null
  }
}
```

Supply finite Robot Base XYZ bounds in metres with strict min < max on each axis.
Use the reference of the site review covering the complete reset workspace, approach,
tool, payload, obstacles and stopping clearance. The loader requires a nonempty reference
but cannot authenticate it or check the physical environment. A workspace box constrains
the EE point only. Do not derive the box from one observed pose or reuse a joint route review.

The configured box replaces the task box for reset preview, route validation, waypoint
execution and gripper restore. Its reference and bounds appear in the preview and are
covered by the reset config digest. All other limits come from the original controller
configuration. Dynamic mode still requires its start and clearance regions and a site
validator. Both modes hold orientation and reject an inconsistent planner start.
The controller restores the task box on exit, including failure or interruption.
If Home is outside that box, the next task cannot arm there.

### Fixed-route setup and manual fallback

Copy `configs/episode_reset.example.json` to `configs/local/episode_reset.json` and fill in the
site-validated route. Keep historical EE measurements with the local experiment records as
diagnostic references. The template leaves all motion targets unset.

`entry_ee_position_base_m` and `entry_tolerance_m` define the approved start region for the
return. Validate the approach to the first waypoint from that region. The controller traverses
`return_waypoints_base_m` in order, then `initial_ee_position_base_m`, using the held
`ee_quaternion_base_xyzw` throughout. The gripper configuration gives the approved Robotiq
`position`, `speed`, and `force` register bytes. The gripper is restored after the last waypoint settles.

Preview the complete path offline using the measured start and the same limits JSON used by the
controller. Supply `--commanded-ee-base-m` and `--ee-quaternion-base-xyzw` when you have those
measurements. The preview defaults to the measured XYZ for the commanded XYZ and to the
configured orientation. It checks the Cartesian limits. Validation of the full physical path and
clearance belongs in the site-approved route.

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py reset --dry-run \
  --config configs/local/episode_reset.json \
  --limits configs/local/panda_cartesian_move.json \
  --start-ee-base-m "$START_X" "$START_Y" "$START_Z"
```

In the existing `action-xyz` or `action-task` launch, add
`reset_config:="$PWD/configs/local/episode_reset.json"`. The controller loads the file at startup.
On the control computer, authorize one reset with the exact same file.

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py reset --authorize \
  --config configs/local/episode_reset.json
```

The command submits a request over the existing local authorization socket. The controller stops
the current policy, invalidates the old action session and history, and publishes stopped state
throughout the reset. Check the controller log for completion and wait for `disarmed`. A new
policy run requires its own local authorization. The existing `xyz-access --stop` command cancels
an active reset. A failed reset leaves the controller stopped or faulted.

### Dynamic return from a start region

Copy `configs/episode_reset_dynamic.example.json` into `configs/local/` and fill in the
site-validated home EE position and orientation, start region, clearance region and Robotiq
settings. All positions are in metres in `robot_base`. Both measured and commanded EE must be
inside the start region. The controller holds the configured orientation, lifts from the
current commanded XY to `clearance_z_base_m`, traverses to the home XY inside the clearance
region, then lowers to home. The clearance plane must cover the entire start region's XY
footprint and the home XY from above. The controller subdivides the route using the existing
Cartesian step budget, including the measured-to-commanded gap.

Pass the dynamic JSON to the existing `reset_config` launch argument to use it with `panda_reset`.
For a separate preview while the controller is idle, run the legacy command below. The legacy
`reset --authorize --config …` command replans and validates from fresh state when authorizing
without an interactive preview.

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py reset --dry-run \
  --config configs/local/episode_reset_dynamic.json
```

#### Site route validator

Set `validator_executable` to a trusted local executable, using an absolute path or a path
relative to the reset JSON. The controller starts it directly and it must be read-only with
respect to the robot and gripper. Dynamic mode requires the laboratory's calibrated robot
model and planning scene, including the tool, gripper, fixtures, and any payload or obstacles.

The executable receives one UTF-8 JSON request on stdin. The request has `version: 1`,
`frame: "robot_base"`, the reset configuration digest, the measured and commanded Cartesian
start poses, the measured seven-joint positions, the Robotiq position register, and the
snapshot timestamp. It also includes all ordered segments, the held XYZW quaternion,
approved regions and hardware limits, the home position, and the final gripper registers.
The request represents each region with `low` and `high` XYZ arrays.

Use the measured joint state to check a continuous feasible joint branch from the actual
configuration. Validate self-collision, scene collision and tool clearance over the swept
motion of every Franky Cartesian segment and over the gripper restore at home. The
certification must cover the execution and stopping envelopes under the approved dynamics,
including tracking deviations, pose differences and the actual tool configuration. Use swept-volume
checks or conservative bounds that cover the full motion between samples.

Return one JSON object on stdout within 10 seconds. A successful response contains
`request_sha256` for the exact stdin bytes and the booleans `valid`, `joint_feasible`,
`tool_clear`, and `collision_free`, all set to `true`. Return `state_windows` in order with
one entry for each segment start plus a final entry where the gripper can be restored.
Return `motion_windows` with one entry for the swept motion of every segment. Each entry
contains `ee_base_m` and `joint_rad` objects, each with finite `min` and `max` arrays of
length three and seven, respectively. These bounds cover both EE poses and the measured
joint positions. The traverse motion window must fit inside the approved clearance region.
Certify the full path from each accepted start window and check that
the motion is feasible from the measured branch. The controller checks the windows before
submission, during motion and at home. Missing, rejected, incomplete or timed-out validation
blocks the reset. Keep the executable, scene and lab-specific config local.

## 单步 Policy XYZ 执行

在实验室批准的隔离网络使用 `action-xyz`，确保只有授权节点能发布到现有 Action Topic。
上电启动后保持 `disarmed`。OptiPlex 端本地授权一次后，10 秒内可接纳一条关联新状态的
Action，状态有效期为 1 秒。第一步从最新实测 TCP 起算，`completed` 后才更新执行累计目标。
第四维仍仅用于记录，夹爪保持原状态。

先用上节预览核对方向，并由现场负责人确认允许的工作区、步长、碰撞设置和物理停止装置。
现有变换仍标记为未验证。**OptiPlex** 退出原有 Launch，在同一授权 ROS 环境启动：

```bash
roslaunch panda_deployment panda_hardware_controller.launch \
  limits:="$PWD/configs/local/panda_cartesian_move.json" \
  confirm_fci_and_collision_settings:=true ros_mode:=action-xyz \
  robotiq_feedback:=true action_preview_config:="$(realpath -- "$PREVIEW_YAML")"
```

**4090** 保持 ROS Reader 和实时推理运行。沿用预览终端的 ROS 环境、`ROS_STATE_DIR` 及当前
`ACTION_LOG`，启动发送端并保持运行。

```bash
/usr/bin/python3 -B scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" \
  --execute-xyz-log "$ACTION_LOG"
```

看到 4090 等待授权的提示后，由 **OptiPlex** 上运行 Launch 的同一用户授权一次：

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-xyz
```

4090 输出 `accepted` 和独立的 `motion_result`，核对结果为 `completed`，再确认机械臂回到
`disarmed` 和 `Idle`。发送端在运动完成前维持同一请求的保活。ROS 断连或控制端连续
500 ms 收不到保活时，控制器请求受控停止并锁定故障。需要手动停止时，在 OptiPlex 上把
授权命令的 `--authorize-xyz` 换为 `--stop`，或在节点终端按 Ctrl+C。

## 有步数上限的 4D SAC 任务

沿用已验收的两机隔离 ROS 环境和现有 Policy YAML。确认 Franky 工作区、方向、动态限制、
物理停止装置和 Robotiq 指令权。夹爪保持已激活状态，任务授权时填写现场批准的速度和力字节。
现有标定继续标记为未验证。

### 私有动力学配置

在现有的 `configs/local/panda_cartesian_move.json` 中填写 `approved_dynamics`。如果文件
使用了 `safety` 对象，将这一项放进 `safety`，否则放在根对象。只合并这个字段，保留原工作区、
位置监督和碰撞设置。下例是计算示例，三个数都须现场批准后才可使用。

```json
{
  "approved_dynamics": {
    "max_speed_m_s": 0.010,
    "max_acceleration_m_s2": 0.025,
    "max_jerk_m_s3": 0.25
  }
}
```

三项均为笛卡尔平移的合量上限。显式配置时用 Franky 0.9.1 Cartesian 规划器的单轴基准
`(0.68 m/s, 1.6 m/s², 416 m/s³)` 换算，每个因子等于合量上限除以 `√3 × 单轴基准`。
Reach Policy 实机执行须提供完整三项，并由现场负责人确认具体数值。读取
`approved_dynamics` 时只校验数值和 Franky 动力学因子范围。只读预览不要求该对象。
其他入口仍按各自原有规则读取已有配置，首次单轴诊断继续使用首动限制。
[Franky 0.9.1 Cartesian 规划器](https://raw.githubusercontent.com/timschneider42/franky/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/motion/cartesian_waypoint_motion.cpp)

### Reach 目标提交

Reach 在每个 8 Hz 周期用最新实测 TCP 加上按轴缩放的策略动作，按训练目标箱裁剪后换算为固定姿态的绝对 EE 目标。旧版 `panda-reach-v3` 每轴 100 mm，`panda-reach-lab-v3` 每轴 20 mm。Franky 使用批准的动力学参数异步规划。

Reach 的独立预览和 `action-task` 首步、更新及末步均无固定目标步长限制。控制器不再限制授权起点到候选目标的距离，也不再将指令到目标的距离与跟踪误差相加后按平移预算拒绝。诊断中的 `translation_budget_m` 和 `remaining_translation_budget_m` 为 null，`combined_translation_budget_m` 仅保留几何统计。

- 授权后等待首条动作时，`initial_displacement_limit_m` 仍限制实测位置相对授权起点的漂移。
- 准入时，实测位置 M、指令位置 C、目标 T 和从实测位置投影的终点 M + (T − C) 均须在批准的工作区内。M 与 C 的距离受 `tracking_error_limit_m` 约束。
- 运行中继续监督跟踪误差和实测位置到活动目标的距离。后者超过 `target_error_limit_m` 仍会触发停止，即使目标刚被接纳。速度、姿态、状态时效、联锁和超时检查保留。任务步数上限 `task_step_limit` 按接纳次数计数。
- 单次 `action-xyz`、手动运动和复位仍使用各自原有的距离保护。EE 工作区检查只覆盖笛卡尔几何，整臂和工具的扫掠净空由现场验收。

### 启动与授权

使用对应任务的私有 limits 和 PREVIEW_YAML。lab-v3 须显式填写 measured_ee_speed_limit_m_s 并满足 MA Home 起点要求。4090 使用 L515 时显式传 `--camera l515` 及匹配的 `--policy-config`，连续推理不设帧数上限。

**OptiPlex** 退出原有 Launch，在同一个项目和 ROS 环境运行：

```bash
read -r -e -p '完整任务专用 limits JSON ' TASK_LIMITS
read -r -e -p '与推理端匹配的 Policy YAML ' PREVIEW_YAML
roslaunch panda_deployment panda_hardware_controller.launch \
  limits:="$(realpath -e -- "${TASK_LIMITS:?缺少任务配置}")" \
  confirm_fci_and_collision_settings:=true ros_mode:=action-task policy_hz:=8 \
  action_preview_config:="$(realpath -e -- "${PREVIEW_YAML:?缺少任务 YAML}")"
```

**4090** 确认 Reader 和实时推理已收到新控制器会话的有效状态。沿用同一 ROS 环境，在独立终端选择当前运行的日志并启动唯一任务发送端。

```bash
source configs/local/lab.env
source "$ROS_SETUP"
export ROS_MASTER_URI ROS_IP
unset ROS_HOSTNAME ROS_IPV6
read -r -e -p '当前运行的 live_results.jsonl ' ACTION_LOG
/usr/bin/python3 -B scripts/ros_state_reader.py --state-dir "$ROS_STATE_DIR" \
  --execute-task-log "$ACTION_LOG"
```

看到等待授权提示后，在 **OptiPlex** 授权短序列。下面以三步为例。单步落点诊断使用上面的
`action-xyz` 或人工运动入口。

```bash
read -r -p '现场批准的 Robotiq rSP rFR: ' GRIPPER_SPEED GRIPPER_FORCE
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access \
  --authorize-task 3 "$GRIPPER_SPEED" "$GRIPPER_FORCE"
```

连续任务使能要求有效的 `Idle` 状态，并用 Franky 的非阻塞 `poll_motion()` 确认上个运动
已经结束。提交首条指令前再次核对当前状态及运动限制。关节速度静止门槛用于受控停止后的
确认。若上一任务未确认停止，故障保持锁存。

Push 首步从实测 TCP 起算，后续动作以最近接纳的绝对 TCP 目标为基准。应用训练的 5 mm 尺度后，
用 `合速度上限 ÷ √3 × 决策周期` 限制 XYZ 增量。默认 5 mm/s、8 Hz 时，上限约为 0.361 mm。

Franky 0.9.1 在同一 Cartesian Pose 控制流中接纳最新绝对目标。每条新指令使用原生异步
`CartesianMotion`，抵达目标后保持，允许途中更新。Robotiq 独立以不超过 8 Hz 提交最新目标，
使用现有反馈监控故障与断线。控制端选取最新有效动作，重复消息和过期历史动作不能维持任务。
Reach 固定使用 8 Hz。Push 可先以 8 Hz 验收，再通过 `policy_hz:=20` 尝试提高决策频率。
[Franky 0.9.1 运动更新源码](https://github.com/TimSchneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/motion/motion_generator.cpp)

4090 的逐条回执包含 `action_update_hz`、`arm_submission_hz` 和 `actual_ee_speed_m_s`。
`requested_xyz_m` 是 policy world 中未限幅的请求位移，`submitted_target_delta_base_m`
是本次实际提交相对上次提交的基座坐标位移。首次提交以当前指令 EE 为参考，未提交时为空。
`commanded_to_target_ee_m` 是规划剩余行程，`measured_to_commanded_ee_m` 是实测跟踪误差，
`measured_to_target_ee_m` 是实测位置距目标的误差。旧 `tracking_error_m` 字段沿用实测到目标
的含义。`target_limit_reasons` 记录适配阶段的目标限制，拒绝继续使用 `rejection_reason`。
回执中的 `arm_submitted` 只表示目标已提交。Reach 的零 XYZ 动作以当前实测 TCP 为目标，仍可替换正在执行的目标。

- `panda-reach-lab-v3` 的 `action-task` 末步保留流式目标，接纳后一个控制周期（125 ms）请求受控停止。通过停止确认和固定张开夹爪反馈检查后才回到 `disarmed`。详见 [Phase 6F](PHASE6F_HARDWARE_TERMINATION_CN.md)。
- 旧版 Reach 和 Push 继续使用有限末目标，等待 Franky 正常结束和后续 Idle 样本，并留出最后一次夹爪更新周期。

正常达到授权步数并完成收尾时报告 `status: stopped` 和 `reason: task_step_limit`。客户端输出 `episode_outcome=horizon`，退出码 0 仅表示回合正常结束。任务达标需另行验证。

夹爪 `closing_contact` 表示 Driver 报告闭合接触，仍需现场判断抓持。

需要中止时在 OptiPlex 运行 `xyz-access --stop`。断线或硬件故障在收尾阶段仍可中止。最后一个
动作接纳前，连续 500 ms 没有新接纳动作也会触发停止。有未确认的夹爪目标时，通过仍可达且最近
确认已激活的 Driver 请求 `rGTO=0`。
[Robotiq 输入寄存器](https://s3.amazonaws.com/com-robotiq-website-prod-assets/website-assets/support_documents/document/Robotiq_2F-85_and_2F-140_Instruction_Manual_Universal_Robots_20240226.pdf#page=54) · [Go To 停止语义](https://blog.robotiq.com/bid/56591/how-to-verify-gripper-contact)

## 人工夹爪单次验收

在 OptiPlex 复用已授权的 `11311` ROS 环境和现有 Robotiq Catkin setup。确认 Driver
已运行且夹爪已激活、静止，手指活动范围内已清场，旧控制器已交出夹爪指令权。
输入现场批准的 `rPR`、`rSP`、`rFR` 十进制字节值，范围均为 0 至 255。速度和力需要
显式填写。先预览参数，核对后再运行带 `--execute` 的命令。

```bash
read -r -p '输入现场批准的 rPR rSP rFR: ' RPR RSP RFR
/usr/bin/python3 -B scripts/panda_hardware_controller.py gripper \
  --position "$RPR" --speed "$RSP" --force "$RFR"
```

核对预览及现场条件后提交一次请求。

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py gripper \
  --position "$RPR" --speed "$RSP" --force "$RFR" --execute
```

人工 CLI 直接订阅 `/Robotiq2FGripperRobotInput`，从 `/Robotiq2FGripperRobotOutput` 发送
一次位置请求，沿用已激活状态。它使用新鲜、无故障的反馈和唯一的 Driver 连接，检查命令
Topic 的其他发布者。`gPR` 回显该请求、`gOBJ` 报告到位且编码器 `gPO` 距目标不超过 3 个
计数时报告 `completed`。已满足同一目标时报告 `already_at_target`。接触、故障或超时会报告
目标未确认。CLI 结束只停止等待，已被 Driver 接纳的请求仍由 Driver 处理，现场使用既有停止措施。
`state-only` 节点持续提供遥测，GPU Policy 继续 `inference_only`。
[Robotiq 输出及状态寄存器](https://assets.robotiq.com/website-assets/support_documents/document/2F-85_2F-140_UR_PDF_20210623.pdf#page=50)

### Recorded Cartesian Home preview

Use raw high-precision libfranka JSON lines from an existing recording, without
shell prompts. The tool has no motion mode and creates no ROS, FCI or gripper client.

```bash
python3 -B scripts/preview_cartesian_home.py \
    --echo /path/to/recording.jsonl --config configs/local/episode_reset.json \
    --limits configs/local/panda_cartesian_move.json
```

For dynamic validation provide the matching last sample's actual Robotiq register
with `--recorded-gpo` and host Unix timestamp with `--recorded-unix-ns`. Only use
trusted configuration files. Dynamic mode can invoke the configured local read-only
validator with these inputs. The robot's millisecond uptime cannot substitute for Unix time.
A configuration error leaves the task bounds displayed for diagnostics and blocks planning.
Exit code 1 indicates blockers. A fixed route preview is never marked certified.
Recorded state cannot establish current robot readiness or authorize a motion.
