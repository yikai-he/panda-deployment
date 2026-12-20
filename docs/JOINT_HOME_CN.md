# OptiPlex 单次七关节 Home

在部署仓库根目录执行。七关节目标固定为 lab-v2 的 button-open-360，单位 rad，顺序 J1 到 J7。关节复位独立占用 FCI，不订阅 ROS、不发送夹爪命令，也不会停止其他策略或检查夹爪反馈。它只能确认机械臂关节到位，无法确认工具或夹爪的状态。原有不带参数的 `./scripts/panda_reset` 仍是旧控制器的交互式笛卡尔复位。

## 离线预览

```bash
./scripts/panda_reset --joint-home
```

这一步只显示固定目标，不需要 Franky、ROS、pytest 或现场配置。`execution_disabled: true` 表示不会连接机械臂。`route_checked: false` 表示工具没有验证整臂扫掠净空。即使检查通过也不等于获得现场许可。

```bash
mkdir -p configs/local
cp -n configs/joint_home.example.json configs/local/joint_home.json
```

保留原现场文件。仅在取得现场批准值后填写下表。不要使用旧的 episode_reset.json 或仿真默认配置。

| 字段 | 含义 |
|---|---|
| route_review | 现场路线验收记录编号。记录应覆盖批准起点到固定 Home、整臂、工具、夹爪实际状态、可能负载、障碍物及制动余量 |
| min_q_rad / max_q_rad | 现场审定全程可用的七关节范围，每项严格位于 Panda 本体限制内，Home 在范围内部。仅检查一个矩形范围，无法识别其中的碰撞姿态 |
| max_tracking_error_rad | 单轴实测 q 与期望 q_d 最大误差 |
| home_tolerance_rad | 各轴到位和确认后起点复核容差，不大于跟踪容差 |

与 Reach 共用现场批准的新版 panda_cartesian_move.json，沿用 approved_dynamics、motion_timeout_s、工作区、实测 EE 平移速度上限、状态时效、起点复核及碰撞设置。单目标 JointWaypointMotion 和 CartesianMotion 共用同一组三项相对因子。Franky 分别按关节和笛卡尔基准规划，实际速度、加速度和 jerk 不保证相同。关节路线文件只保存现场验收和关节几何容差。迁移时删除旧的 relative_dynamics_factor、max_abs_dq_rad_s、timeout_s 三项，重新核对路线和制动余量。旧 max_step_m 文件会被拒绝。关节路径不适用笛卡尔固定姿态和直线段预算。

```bash
ARGS=(--joint-home --config configs/local/joint_home.json --limits configs/local/panda_cartesian_move.json)
./scripts/panda_reset "${ARGS[@]}" --dry-run
./scripts/panda_reset "${ARGS[@]}" --check-sdk
```

可给 dry-run 追加 `--start-q` 和七个实测角度，查看各轴差值。check-sdk 只验证 SDK 版本和运动对象构造，不创建 Robot。两项都不模拟轨迹。

## 现场执行条件

仅在现场负责人已核准上述路线与参数、工具和负载配置、碰撞设置、物理停止装置、夹爪稳定且无人处于运动范围后使用。夹爪状态未知或存在夹持风险时禁止执行。旧 MA 控制器、部署控制器及其他 FCI 客户端必须先退出。程序不能检测所有外部控制进程。使用现场已有的 PANDA_ROBOT_ADDRESS。构造 Robot 会应用碰撞设置，执行模式在交互确认前已连接硬件。

```bash
./scripts/panda_reset "${ARGS[@]}" --execute --confirm-fci-and-collision-settings
```

核对现场实测起点和批准路线。回车取消，输入 `joint-home` 才请求一次运动。已在容差内时跳过。完成要求 SDK 线程结束后连续两次新的 Idle 静止状态，q 和 q_d 均满足逐轴容差。Ctrl+C 请求软件停止，无法替代物理停止装置。若出现 STOP UNCONFIRMED、通信中断或异常运动，执行现场停止流程，不要自动重试。Python 轮询不能为阻塞的 SDK 调用提供硬实时保障。

参考 [Panda 关节范围](https://frankarobotics.github.io/docs/robot_specifications.html) 和 [Franky 0.9.1](https://github.com/TimSchneider42/franky/blob/v0.9.1/include/franky/robot.hpp)。
