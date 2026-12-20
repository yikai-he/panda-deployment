# 独立 Cartesian Home

从部署仓库根目录运行。目标取自旧 MA 控制器第 86–96 行。Robot Base 下的 EE 绝对坐标为 [0.435, -0.038, 0.149] m，四元数 XYZW 为 [0, 0, 0, 1]。该目标对应旧 MA 的配置 EE。程序核对 F_T_EE，拒绝使用不匹配的工具坐标系。它不设置负载，不自动恢复错误，也不发送夹爪命令。

## OptiPlex 单次复位

[返回实机部署总流程](REAL_DEPLOYMENT_CN.md) · [独立运动测试](MOTION_TEST_CN.md)

只用于接近旧 MA Home 的直接返回。使用 `--cartesian-home`，不带参数的 `panda_reset` 进入旧式交互复位，`--joint-home` 则使用另一套七关节目标。独立复位无需 SAC、相机、4090 或 ROS Master，不改变夹爪开度。

### 1. 交接控制权

确认上一回合已停稳，退出所有动作发送端。在运行 Hardware Controller 的终端按 Ctrl+C，等待退出。若使用 ROS，可用 `rosnode list` 检查旧 MA 的 /robot_controller 和 /panda_hardware_controller 都已退出。夹爪驱动和 rosout 可以保留。另行确认 echo、旧脚本和其他 FCI 客户端均已退出。节点列表无法证明 FCI 独占。

### 2. 离线预览

在 OptiPlex 同一个 Bash 终端运行。以下路径对应本次现场私有文件，仓库不分发该文件。确认加载的路径、边界、速度、力矩和力阈值符合现场设置。

```bash
cd ~/yikai/panda-deployment
export LIMITS="$PWD/configs/local/ma20_review/limits.review.json"
./scripts/panda_reset --cartesian-home --limits "$LIMITS" --dry-run
./scripts/panda_reset --cartesian-home --limits "$LIMITS" --check-sdk
```

预览应显示 `reference=Absolute`、`execution_disabled=true` 和 `gripper_commands=false`。SDK 检查额外验证 Franky 版本、状态字段、运动和停止对象构造，成功输出 `sdk_constructors_checked=true`。两者不连接硬件，不验证实时起点或路径。

### 3. 单次实机执行

**下方命令会直接运动，没有第二次确认。** 先确认现场工具、碰撞设置、整臂和线缆净空、制动余量与急停装置。仅在当前起点适合直接返回时使用。Franky 在线生成轨迹，程序不预先验证整臂避障，输出中的 `route_checked` 始终为 false。若 XDG_RUNTIME_DIR 下仍有 panda-action-xyz.sock，脚本会拒绝连接，先核实控制器归属，不要手动删文件绕过检查。

使用本地交互终端。连接时会应用碰撞设置。旧 `--execute` 会被拒绝。复查起点时，实测与指令姿态各自相对 Home 的偏差必须在 1° 以内。

独立 Home 不监听 `panda_motion_test.py --stop`。运动中 Ctrl+C 会触发软件中断处理，不能保证即时制动。有危险时立即按现场物理急停流程处置，参见 [Franka 产品手册](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf#page=84)。

```bash
read -r -p 'Panda FCI 地址 ' PANDA_ROBOT_ADDRESS
export PANDA_ROBOT_ADDRESS
./scripts/panda_reset --cartesian-home \
  --limits "${LIMITS:?请先完成离线预览}" \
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

## 内置 MA20

独立复位默认使用 MA20。内置复位要求现场 limits 包含整个 MA20 范围。lab-v3 运动测试和任务只共用起点位姿及监督阈值，按任务工作区检查，不加载复位路线。

默认范围为 Home 各轴 ±20 mm，Base 下从 [415, −58, 129] 到 [455, −18, 169] mm。候选位置容差 1 mm 和姿态容差 0.002 rad 覆盖本次静止样本的最大误差 0.6543 mm 和 0.0015718 rad。候选实测角速度上限 0.016 rad/s 取自姿态容差除以 125 ms，仅为工程假设，未验证动态噪声、制动或旋转复位可行性。角速度检查用于启动和独立复位，不改变 Franky 规划参数。

独立复位已移除 `--home-review` 和二次输入。旧 JSON 中的 `route_review` 字段仅为兼容而忽略。内置 MA20 无需额外 JSON。

## 兼容已有独立配置

将 `configs/cartesian_home.example.json` 另存为 `configs/local/cartesian_home.json`。模板有意留空。须由现场审核后填写。

| 字段 | 含义 |
|---|---|
| workspace_min_base_m / workspace_max_base_m | 复位专用 Robot Base 坐标边界，按 XYZ 填写，单位 m。Home 必须严格位于内部 |
| max_angular_speed_rad_s | 实测 EE 角速度模长上限，单位 rad/s |
| home_tolerance_m | 实测和指令位置到位容差，不大于现场跟踪误差上限 |
| home_tolerance_rad | 实测和指令姿态到位容差，最大 1°。也用于检查起点采样期间姿态及各关节角的变化 |

```bash
ARGS=(--cartesian-home --config configs/local/cartesian_home.json --limits configs/local/panda_cartesian_move.json)
./scripts/panda_reset "${ARGS[@]}" --dry-run
```

独立入口使用复位专用边界，不修改 SAC 任务配置。共用现场文件的碰撞设置、状态时效、跟踪误差、超时和批准动力学。各项规划因子取原 MA 的 0.05 和项目换算值中的较小值。请核对预览中的 dynamics_factors。单次 Home 由 Franky 同时规划位置和姿态，不使用 SAC 的单步平移预算或旧 Episode Reset 的分段路径。Home 如果在任务区外，后续 SAC 仍会拒绝在该位置启动。
