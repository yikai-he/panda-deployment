# 独立 Cartesian Home

从部署仓库根目录运行。目标取自旧 MA 控制器第 86–96 行。Robot Base 下的 EE 绝对坐标为 [0.435, -0.038, 0.149] m，四元数 XYZW 为 [0, 0, 0, 1]。该目标对应旧 MA 的配置 EE。程序核对 F_T_EE，拒绝使用不匹配的工具坐标系。它不设置负载，不自动恢复错误，也不发送夹爪命令。

## 共用运动配置

正式 lab-v3 Reach、独立运动测试及本入口共用 `Limits.lab_reach()` 的工作区和规划参数。三者的实测 EE 合速度超过 80 mm/s 时触发停止。Franky 速度、加速度和 Jerk 因子均为 0.05。实测 EE 平移合速度超过 40 mm/s 告警。[共用工作区](REAL_DEPLOYMENT_CN.md#lab-v3-固定工作区)以 Home 为基准，前 300、后 200、左右各 200、上 300、下 60 mm。起点越界时不能用此入口返回。

起步和提交前各最多等待 125 ms。最近 3 帧最多 1 帧的关节速度绝对值可超过 0.005 rad/s，末帧所有关节必须回到该值以内。任一关节超过 0.007 rad/s 立即中止。运动结束仍要求连续两帧严格静止。

复位只提交一次绝对位姿，由 Franky 同时规划位置和姿态。保留角速度上限 0.016 rad/s、位置容差 3 mm 和姿态容差 0.005 rad。任务的 8 Hz 动作更新和每轴 20 mm 缩放仅用于动作控制。

**复位参数已改变。** 下方历史记录使用 10 mm/s 的实测停止阈值。版本 `df1b416` 在原工作区使用统一动力学从 1.385 mm 偏差复位，最终位置误差 0.705 mm、姿态误差 0.001345 rad。扩大工作区后的远距离返回和制动表现尚未验证。

## OptiPlex 单次复位

[返回实机部署总流程](REAL_DEPLOYMENT_CN.md) · [独立运动测试](MOTION_TEST_CN.md)

只用于接近旧 MA Home 的直接返回。使用 `--cartesian-home`，不带参数的 `panda_reset` 进入旧式交互复位，`--joint-home` 则使用另一套七关节目标。独立复位无需 SAC、相机、4090 或 ROS Master，不改变夹爪开度。

### 1. 交接控制权

确认上一回合已停稳，退出所有动作发送端。在运行 Hardware Controller 的终端按 Ctrl+C，等待退出。若使用 ROS，可用 `rosnode list` 检查旧 MA 的 /robot_controller 和 /panda_hardware_controller 都已退出。夹爪驱动和 rosout 可以保留。另行确认 echo、旧脚本和其他 FCI 客户端均已退出。节点列表无法证明 FCI 独占。

### 2. 离线预览

在 OptiPlex 同一个 Bash 终端运行。确认预览显示 `builtin://lab-v3/reach`，核对工作区、速度、力矩和力阈值。旧命令中的 `--limits` 和 `--config` 已停用。

```bash
cd ~/yikai/panda-deployment
./scripts/panda_reset --cartesian-home --dry-run
./scripts/panda_reset --cartesian-home --check-sdk
```

预览应显示 `reference=Absolute`、`execution_disabled=true` 和 `gripper_commands=false`。SDK 检查额外验证 Franky 版本、状态字段、运动和停止对象构造，成功输出 `sdk_constructors_checked=true`。两者不连接硬件，不验证实时起点或路径。

### 3. 单次实机执行

**下方命令会直接运动，没有第二次确认。** 先确认现场工具、碰撞设置、整臂和线缆净空、制动余量与急停装置。仅在当前起点适合直接返回时使用。Franky 在线生成轨迹，程序不预先验证整臂避障，输出中的 `route_checked` 始终为 false。若 XDG_RUNTIME_DIR 下仍有 panda-action-xyz.sock，脚本会拒绝连接，先核实控制器归属，不要手动删文件绕过检查。

使用本地交互终端。连接时会应用碰撞设置。旧 `--execute` 会被拒绝。复查起点时，实测与指令姿态各自相对 Home 的偏差必须在 5° 以内。此限制仅用于直接复位起点。实测与指令姿态之间的偏差仍不得超过 1°，到达 Home 时的姿态容差为 0.005 rad（约 0.286°）。提交前两次起点检查之间的姿态和关节角变化上限仍为 0.002 rad。

独立 Home 不监听 `panda_motion_test.py --stop`。运动中 Ctrl+C 会触发软件中断处理，不能保证即时制动。有危险时立即按现场物理急停流程处置，参见 [Franka 产品手册](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf#page=84)。

```bash
read -r -p 'Panda FCI 地址 ' PANDA_ROBOT_ADDRESS
export PANDA_ROBOT_ADDRESS
./scripts/panda_reset --cartesian-home \
  --execute-direct \
  --confirm-fci-and-collision-settings
```

### 4. 判定结果与下一回合

| 事件或错误 | 解释与操作 |
|---|---|
| `start_state` | 记录起点和误差。后续检查通过即提交，程序不等待输入 |
| `already_home` | 位置与姿态已满足容差，跳过运动 |
| `completed` | Franky 已结束，连续两次新鲜 Idle 反馈、关节静止、规划器静止、实测与指令均到位。保存位置和姿态误差 |
| `stop_confirmed` | 异常后已确认停止。复位未成功，保留原始错误 |
| `STOP UNCONFIRMED` | 未确认停稳，立即执行现场停机流程，不得自动重试 |

仅在正常结束、进程退出且现场静止后再启动控制器。检查新会话、disarmed、有效 Idle 状态和夹爪反馈，重新授权下一回合。起点越界、工具坐标不符或姿态超限时先查明原因。

## 首次实机验证记录

版本 `7699ca3`，前序实验为 8 步 Base X 往返。下表来自独立脚本的 `start_state` 和 `completed`，坐标为 Robot Base 下的 EE。上一回合停止反馈与复位启动时的测量时刻不同。

| 项目 | 复位启动 | 完成 | 目标或容差 |
|---|---:|---:|---:|
| X（mm） | 435.355 | 434.696 | 435.000 |
| Y（mm） | −37.756 | −37.864 | −38.000 |
| Z（mm） | 147.348 | 148.557 | 149.000 |
| 到 Home 的距离（mm） | 1.707 | 0.554 | ≤ 1.000 |
| 姿态误差（°） | 0.0938 | 0.0656 | ≤ 0.1146 |

该次实测角度终值为 0.001145 rad。现场使用 10 mm/s 规划与实测速度上限、25 mm/s² 规划加速度、250 mm/s³ 规划 Jerk、45 mm 跟踪阈值、60 s 超时，碰撞参数为 20 N·m 和 30 N。数值用于复现实验记录，不能直接套用到其他安装。一次短程成功无法证明长距离返回、绕障、重复精度或紧急制动性能。
