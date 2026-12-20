# 独立 Cartesian Home

从部署仓库根目录运行。目标取自旧 MA 控制器第 86–96 行。Robot Base 下的 EE 绝对坐标为 [0.435, -0.038, 0.149] m，四元数 XYZW 为 [0, 0, 0, 1]。该目标对应旧 MA 的配置 EE。程序核对 F_T_EE，拒绝使用不匹配的工具坐标系。它不设置负载，不自动恢复错误，也不发送夹爪命令。

## 不连接机械臂的检查

```bash
./scripts/panda_reset --cartesian-home
./scripts/panda_reset --cartesian-home --check-sdk --limits configs/local/panda_cartesian_move.json
```

第一条仅显示目标。第二条核对 SDK、状态字段、实际规划因子和运动对象构造。两者都不会读取实时起点或验证整臂路径。请勿同时运行旧 MA 节点。

## 内置 MA20

独立复位默认使用 MA20。用 `./scripts/panda_reset --cartesian-home --limits configs/local/ma20_review/limits.review.json --dry-run` 离线预览。内置复位要求现场 limits 包含整个 MA20 范围。lab-v3 运动测试和任务只共用起点位姿及监督阈值，按任务工作区检查，不加载复位路线。

默认范围为 Home 各轴 ±20 mm。候选位置容差 1 mm 和姿态容差 0.002 rad 覆盖本次静止样本的最大误差 0.6543 mm 和 0.0015718 rad。候选实测角速度上限 0.016 rad/s 取自姿态容差除以 125 ms，仅为工程假设，未验证动态噪声、制动或旋转复位可行性。角速度检查用于启动和独立复位，不改变 Franky 规划参数。

执行内置复位前需现场核验上述数值、工具及路线，使用 `--home-review` 提供该审核记录标识。离线预览无需审核记录。程序只检查非空，不能核实审核内容。不要沿用关节复位记录。

## 兼容已有独立配置

将 `configs/cartesian_home.example.json` 另存为 `configs/local/cartesian_home.json`。模板有意留空。须由现场审核后填写。

| 字段 | 含义 |
|---|---|
| route_review | 该直接运动的现场审核记录标识。审核需覆盖允许的起点和关节构型、旋转时整臂与工具扫掠、实际负载、线缆、桌面、障碍物及停止余量 |
| workspace_min_base_m / workspace_max_base_m | 复位专用 Robot Base 坐标边界，按 XYZ 填写，单位 m。Home 必须严格位于内部 |
| max_angular_speed_rad_s | 实测 EE 角速度模长上限，单位 rad/s |
| home_tolerance_m | 实测和指令位置到位容差，不大于现场跟踪误差上限 |
| home_tolerance_rad | 实测和指令姿态到位容差，最大 1°。也用于确认前后姿态及各关节角变化复核 |

```bash
ARGS=(--cartesian-home --config configs/local/cartesian_home.json --limits configs/local/panda_cartesian_move.json)
./scripts/panda_reset "${ARGS[@]}" --dry-run
```

独立入口使用复位专用边界，不修改 SAC 任务配置。共用现场文件的碰撞设置、状态时效、跟踪误差、超时和批准动力学。各项规划因子取原 MA 的 0.05 和项目换算值中的较小值。请核对预览中的 dynamics_factors。单次 Home 由 Franky 同时规划位置和姿态，不使用 SAC 的单步平移预算或旧 Episode Reset 的分段路径。Home 如果在任务区外，后续 SAC 仍会拒绝在该位置启动。

## 现场执行条件

该功能只适用于已审核的单次直接运动。它不具备绕障规划、扫掠碰撞验证或自动核实审核记录的能力。route_checked 始终为 false。若直接运动途经障碍物，或起点、工具、负载、夹爪状态和已审核条件不符，请勿运行。此前的关节 Home 路线记录不适用。

确认 FCI 独占、现场停止装置可用、人员远离运动区域、工具负载和碰撞设置正确后，执行模式需要本地 PANDA_ROBOT_ADDRESS、交互式终端以及 --execute 和 --confirm-fci-and-collision-settings。连接时会应用碰撞设置。核对实时预览中的起点、姿态、关节角和转动量，直接回车取消。输入 cartesian-home 表示授权一次运动，程序会先复查起点。

一次绝对 CartesianMotion 异步提交，脚本持续监督直至 SDK 结束且两次新鲜静止样本均到位。已到位时跳过。若出现指令与实测姿态不一致，不会使用其他状态字段代替指令姿态。若出现反射、异常运动或 STOP UNCONFIRMED，按现场停止流程处置，不要自动重试。Python 轮询不能替代硬件保护或保证硬实时停止。
