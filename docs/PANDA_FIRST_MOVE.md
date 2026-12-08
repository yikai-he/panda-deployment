# Panda 首次单步运动验收

本入口从 Robot Base 读取 Franky 的当前 EE 位姿，沿指定基座轴平移一次，保持当前 EE
姿态。默认仅预览，实机授权入口为 `scripts/panda_first_move.py --execute`。它使用项目的
`RobotCommand`、`SafetyLimits` 和 Franky 只读状态解析。ROS Controller 仍使用 Mock
backend，4090 继续运行原有 `inference_only`。单步入口直接在控制电脑运行。

## 开始前

- 由现场负责人核对机器人和人员安全区域、手臂和已安装夹爪的扫掠空间、起始关节构型、
  Desk 上实际工具／载荷设置以及物理停止装置。核对拟移动轴的 Robot Base 正方向、无障碍
  净空和机器人边界。估计的位置盒只约束 EE，整臂和夹爪净空由现场确认。
- 由现有控制器的所有者释放 FCI，并按现场规程确认独占。Robot 必须处于静止、无活动错误
  的 `Idle` 状态。硬件上的实时调度要求由 `RealtimeConfig.Enforce` 验证。
- **确认现有碰撞阈值能原样保留。** Franky 0.9.1 构造 `Robot` 时会把一个扭矩和一个力
  标量写入碰撞行为，各轴及加速／正常运动的上下阈值复用这两个标量。只有根据现行设备配置
  确认所有对应值与本地 JSON 的两个标量完全一致，才允许用这个入口建立连接。SDK 没有可供
  本入口回读这些阈值的接口。若配置按轴或工况区分，或无法核对原值，此入口仅用于预览。
  [Franky 构造函数](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/robot.cpp#L11-L16)
  · [libfranka 0.9.2 碰撞行为](https://github.com/frankarobotics/libfranka/blob/0.9.2/src/robot.cpp#L207-L228)

基座原点和方向来自 Franka 自身，保留其 SDK 定义的 EE 姿态。相机外参、EE-to-TCP
标定及 Policy World 无需参与。Robotiq 硬件保持现场原状态。

## 本地配置

在 Git 忽略的 `configs/local/` 或本机私有目录创建 JSON，再把路径设为
`PANDA_FIRST_MOVE_LIMITS`。下面的数值是 **dry-run 候选**。`null` 须用现场核对的
边界或候选值替换后才能解析。工作区需要现场确认。Franky 0.9.1 构造函数公开默认值
20 N·m 和 30 N 可用作离线碰撞阈值候选，实际执行前仍须核对当前配置并取得现场批准。

```json
{
  "safety": {
    "workspace_min_base_m": [null, null, null],
    "workspace_max_base_m": [null, null, null],
    "max_step_m": 0.002,
    "max_speed_m_s": 0.005,
    "max_tracking_error_m": 0.0015,
    "max_state_age_ns": 100000000,
    "max_command_validity_ns": 100000000,
    "watchdog_timeout_ns": 100000000
  },
  "max_acceleration_m_s2": 0.025,
  "max_jerk_m_s3": 0.25,
  "motion_timeout_s": 5.0,
  "position_tolerance_m": 0.00025,
  "existing_uniform_torque_threshold_nm": null,
  "existing_uniform_force_threshold_n": null
}
```

程序额外将单次位移限制在 2 mm 以内，限制 SDK 的名义平移速度、加速度和 jerk，软件
上限分别为 0.010 m/s、0.050 m/s² 和 0.50 m/s³。候选取软件上限的一半。脚本
将三项分别除以 Franky 的平移参考上界 `(1.7, 13.0, 6500.0)`，再除以 `√3`，
保守考虑三轴向量范数。预览输出的 velocity、acceleration、jerk factor 依次约为
`0.00169809`、`0.00111029`、`0.0000222058`。Franky 0.9.1 的 `CartesianMotion`
把传入的 factor 放到唯一航点上。SDK 逐分量相乘 `waypoint × motion × robot`，
当前调用的后两项均为 1.0。候选结果是规划器的比例值，现场安全批准与物理测量另行确认。
[单航点构造](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/motion/cartesian_motion.cpp#L8-L26)
· [SDK 限位组合](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/include/franky/motion/waypoint_motion.hpp#L161-L171)

`position_tolerance_m` 小于目标位移的一半，也用于限制预览起点漂移与实际位姿偏离
直线路段的距离。期望起点用现场独立核对的 SDK EE 基座位置填写，可取经过验证的只读
记录。实机入口从原生 `Robot.state` 读取当前状态，echo 文本解析与这条路径独立。
Franky 0.9.1 首次生成轨迹以最近命令位姿、速度和加速度为初值。以 0.60 mm 的合成偏差为例，
候选容差 0.25 mm 会在提交前拒绝。保持容差，先用同一静止样本的
`O_T_EE` 和 `O_T_EE_c` 复核。默认 dry-run 不读取设备，两条位姿的比较在实机预检发生。
[Franky 轨迹初值实现](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/motion/cartesian_waypoint_motion.cpp#L19-L35)

## 同步已发布版本

在控制电脑使用自己的项目副本。如果已应用过预览补丁，先保留该工作区并在干净的项目
副本中更新。现场的 `configs/local/` 和验收日志仍由本地管理。

```bash
(
  set -e
  cd "${PANDA_DEPLOYMENT_REPO:?Set the reviewed checkout path}"
  git status --short --branch
  git pull --ff-only origin main
  test -f scripts/panda_first_move.py
)
```

## 验收命令

在已审查的项目副本中使用现场同一套 CPython 3.8 环境。先检查版本，再填入核对过的
起点和拟验证的单轴有符号毫米数。候选配置可先用 1 mm 做离线预览。

```bash
cd "${PANDA_DEPLOYMENT_REPO:?Set the reviewed checkout path}"
/usr/bin/python3 -B scripts/check_franky_readonly.py --check-sdk
read -r -p 'Robot Base EE start in metres (X Y Z): ' START_X START_Y START_Z
read -r -p 'Robot Base delta in millimetres (X Y Z): ' DELTA_X_MM DELTA_Y_MM DELTA_Z_MM
move_args=(
  --limits "${PANDA_FIRST_MOVE_LIMITS:?Set the private JSON path}"
  --start-base-m "$START_X" "$START_Y" "$START_Z"
  --delta-mm "$DELTA_X_MM" "$DELTA_Y_MM" "$DELTA_Z_MM"
)
/usr/bin/python3 -B scripts/panda_first_move.py "${move_args[@]}"
```

预览显示 `execution_disabled: true`、Robot Base 起点和终点。负责人确认这些值及上述
条件后，在同一 shell 中设置本机私有的 `PANDA_ROBOT_ADDRESS` 和尚未使用的
`PANDA_FIRST_MOVE_LOG`，方可现场执行一次。若现场 Franky 使用其他已核对的 Python
3.8 解释器，两次 SDK 检查和运行都使用该解释器。

```bash
/usr/bin/python3 -B scripts/panda_first_move.py "${move_args[@]}" \
  --execute --confirm-fci-and-collision-settings \
  --log "${PANDA_FIRST_MOVE_LOG:?Set a new private JSONL path}"
```

核对 JSONL 中的 `before`、`after` 和 `completed`。提交通过异步 SDK 调用完成一次，
主循环监督状态、关节和笛卡尔接触／碰撞标志，并用 `poll_motion()` 获取 SDK 终止。
最后检查 `Idle`、活动错误、关节速度、EE 姿态和落点。确认实际平移符合方向和位移，
再交回控制权。失败时保留日志交给
现场负责人处理。脚本的超时、状态中断及 Ctrl+C 会在动作可能仍活动时发出
libfranka `StopMove`，并按有限时长尝试等待线程退出。通信完全断开或原生 SDK 阻塞时，
软件停止无法保证到达机器人。现场物理停止装置及负责人监护仍是前置条件。
[Franka Emika Robot 产品手册](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf)
· [libfranka 0.9.2 Stop API](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot.h#L651-L659)
