# Panda 首次单步运动验收

判定目标是机械臂按指定方向完成一次可辨认的低速平移。单步入口独立运行，使用 Franky
0.9.1 和 libfranka 0.9.2。输入是 **Robot Base** 下的单轴毫米位移。参考官方单次
`CartesianMotion` 的用法，以 SDK 的上一命令位姿为起点，保留其姿态，并构造基座下的
绝对目标。官方示例中的 `Relative` 使用 EE 轴。
[Franky 0.9.1 Python 示例](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/README.md#L186-L199)
· [Franky 单步轨迹起点](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/motion/cartesian_waypoint_motion.cpp#L19-L35)

## 现场前置条件

- 现场负责人确认 Robot Base 方向、已安装工具和载荷、整臂扫掠净空及物理停止装置，
  并由现有控制器所有者交接 FCI。程序要求机器人静止、无活动错误和无接触／碰撞。
- Franky 0.9.1 的 `Robot` 构造函数会写入碰撞行为。须核实当前各轴、各工况的扭矩和力
  阈值可用配置中的两个标量原样重设。历史 SDK 默认 `20 N·m`、`30 N` 仅作核对参考。
  若现场配置按轴或工况区分，或原值无法确认，仅执行 dry-run。
  [Franky 构造行为](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/robot.cpp#L11-L16)

保留现场私有配置。已有的嵌套 `safety` JSON 可以继续使用，相关更严格的位移、速度、
加速度、jerk、状态时效、预览起点和超时限制仍生效。新配置放入 Git 忽略的
`configs/local/panda_first_move.json`，只需填入获批工作区和已确认的现有碰撞阈值。

```json
{
  "workspace_min_base_m": [null, null, null],
  "workspace_max_base_m": [null, null, null],
  "existing_uniform_torque_threshold_nm": null,
  "existing_uniform_force_threshold_n": null
}
```

## 验收

从项目根目录执行，`START_X/Y/Z` 为已核对的实测 EE 基座位置（米），
`DX_MM/DY_MM/DZ_MM` 为已核对的单轴位移（毫米）。可用 1 mm 做首次预览。使用已经
通过 SDK 版本检查的 Python 3.8 解释器。

```bash
move_args=(--limits configs/local/panda_first_move.json
  --start-base-m "$START_X" "$START_Y" "$START_Z"
  --delta-mm "$DX_MM" "$DY_MM" "$DZ_MM")
/usr/bin/python3 -B scripts/panda_first_move.py "${move_args[@]}"
```

预览显示 `execution_disabled: true`，位置用输入的参考起点估算。实机时脚本会读取当前
命令和实测位姿，重新检查两条基座平移线段的工作区。**初始平移差与请求位移之和**
必须在 **2 mm** 上限内，运行中也限制采样到的实测 EE 相对起点的位移。独立的
`0.25 mm` 预览起点检查用于确认现场还是同一个实测起点。名义速度预算上限为
`5 mm/s`，并保留加速度、jerk 和实测速度检查。

负责人确认后，在同一 shell 中设置私有的 `PANDA_ROBOT_ADDRESS` 和新的
`PANDA_FIRST_MOVE_LOG`，由操作者现场显式执行一次。

```bash
/usr/bin/python3 -B scripts/panda_first_move.py "${move_args[@]}" \
  --execute --confirm-fci-and-collision-settings --log "${PANDA_FIRST_MOVE_LOG:?}"
```

日志记录初始命令差、实际位移和绝对终点误差。成功要求 SDK 正常结束，实测沿请求方向
的位移至少为请求步长的四分之一且不少于 0.1 mm，并且轴向进展不小于横向偏移。绝对
终点误差作为诊断字段。停止或异常时保留日志。Ctrl+C、超时或运行中安全检查失败会在
动作可能仍活动时发出 `StopMove`；软件停止依赖 SDK 和通信，现场须具备物理停止手段。
[libfranka 0.9.2 Stop API](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot.h#L651-L659)

## 手动笛卡尔平移

`scripts/panda_cartesian_move.py` 用于首次运动验收后的单次手动平移。三个 `--delta-mm`
分量均沿 Robot Base 轴，也可指定斜向位移。`0 0 40` 表示沿基座 +Z 平移 40 mm。
指令从当前命令位姿构造基座下的绝对目标，并保持命令姿态。两个入口共用 Franky 状态检查、
运动执行和停止路径。首次诊断入口仍只允许单轴且最多 2 mm。

在 `configs/local/panda_cartesian_move.json` 填写以下现场批准值。位置及欧氏距离均用米。
请求距离加实测与命令起点的差值必须在 `position_limits.translation_budget_m` 内。运行中检查实测 EE、姿态、
速度、接触和故障。工作区约束 EE，整臂扫掠净空由现场确认。默认的合速度预算为 5 mm/s。
同一文件中的 `approved_dynamics` 也适用于此手动入口。手动入口默认超时 60 秒，可用
`motion_timeout_s` 指定获批的其他时限。
[私有动力学配置](PANDA_HARDWARE_ROS.md#私有动力学配置)

```json
{
  "workspace_min_base_m": [null, null, null],
  "workspace_max_base_m": [null, null, null],
  "position_limits": {
    "initial_displacement_limit_m": null,
    "motion_displacement_limit_m": null,
    "translation_budget_m": null,
    "tracking_error_limit_m": null,
    "target_error_limit_m": null,
    "reset_entry_limit_m": null
  },
  "existing_uniform_torque_threshold_nm": null,
  "existing_uniform_force_threshold_n": null
}
```

### 位置配置迁移

旧的 `max_step_m` 配置键已移除。普通模式必须在工作空间字段的同一层提供 `position_limits`，使用嵌套配置时放在 `safety` 内。表中字段均为以米计的有限正数，示例的 null 是占位符。等值迁移时将原已批准的数值分别填入适用字段，再移除旧键。仅运行 Reach 独立预览或未启用复位的 Reach `action-task` 时，可省略 `translation_budget_m`。提供该字段也不会限制 Reach 连续目标的步长。旧键残留、缺少必填项、未知字段或无效数值都会使位置配置校验失败。不要使用离线合成数值替代现场配置。

| 字段 | 适用判断 |
|---|---|
| initial_displacement_limit_m | 授权后的起点漂移，Reach 连续控制以外的初始目标范围 |
| motion_displacement_limit_m | 非流式运动相对起点的实测位移 |
| translation_budget_m | 单步等受限模式下，指令至候选的距离加实测与指令间距，复位分段按此值的一半计算 |
| tracking_error_limit_m | Reach 流式实测 EE 到当前指令 EE 的距离 |
| target_error_limit_m | 实测 EE 到活动目标的距离 |
| reset_entry_limit_m | 复位入口容差上限 |

首次单轴诊断可省略整个位置对象，沿用原有 2 mm 上限。显式提供对象时每项仍受该上限约束。动态复位验证器 v1 消息的 `max_step` 仅传递平移预算，保持原通信格式。

从项目根目录执行。以下以已获批的基座 +Z 和 40 mm 请求为例。在提示符输入已核对的
实测 EE 基座位置，单位为米。

```bash
read -r -p 'Robot Base EE start XYZ (m): ' START_X START_Y START_Z
manual_args=(--limits configs/local/panda_cartesian_move.json
  --start-base-m "$START_X" "$START_Y" "$START_Z" --delta-mm 0 0 40)
/usr/bin/python3 -B scripts/panda_cartesian_move.py "${manual_args[@]}"
```

完成 FCI 交接、碰撞阈值及路径确认后，设置本机私有的 `PANDA_ROBOT_ADDRESS` 和新的
`PANDA_CARTESIAN_MOVE_LOG`，由操作者现场运行一次。

```bash
/usr/bin/python3 -B scripts/panda_cartesian_move.py "${manual_args[@]}" \
  --execute --confirm-fci-and-collision-settings --log "${PANDA_CARTESIAN_MOVE_LOG:?}"
```

日志中的 `displacement_base_mm` 是相对实测起点的位移。手动入口还要求它与请求向量的
差值不超过 1 mm 与请求距离 5% 中的较大者。SDK 或网络阻塞时仍使用现场物理停止装置。
