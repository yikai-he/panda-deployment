# Reach 三步启动

两台电脑同步同一提交后重启控制器和策略。每轮启动 Policy 前摆放 40 mm 方块。默认用 10 个稳定样本估计方块中心的 Base XY，目标 Base Z 固定为 150 mm，以基座安装面为零点。训练时方块中心范围为 Base X 485–615 mm、Y −88–12 mm，高度在 80–250 mm 之间采样。建议在此 XY 区域摆放，核对 setup.json 和 setup.png，目标超出 TCP 工作区会拒绝就绪。回合内目标保持不变。七任务的实测 EE 合速度超过 40 mm/s 告警，超过 80 mm/s 停止，独立 Cartesian Home 共用该阈值。旧的本地任务、回合和限位文件不参与默认启动。

首次在 Opti 的 configs/local/opti.env 中设置 ROS_MASTER_URI、ROS_IP、PANDA_ROBOT_ADDRESS。已有环境变量也可直接使用。沿用 Noetic 和 ~/yxt/catkin_ws/devel。4090 使用 metaworld 环境及 configs/local/lab.env，ROS_STATE_TOPIC 应为 /panda_hardware/state。

保持 ROS Master、Robotiq 驱动在线，退出旧控制器及动作发送端。按实机流程确认 Home、闭爪反馈、工具、净空、FCI 独占、碰撞设置和物理急停。遇险按实验室急停流程处置。控制器上的软件停止命令为 `./scripts/reach stop`，关闭显示窗口不能停止机械臂。

先完成[SDK 与启动前检查](LAB_V3_TASKS_CN.md#六个-expert-共用的启动入口)。准备阶段控制器尚未启动，软件 stop 命令尚不可用。

1. 在 Opti 运行 `./scripts/reach controller --reviewed-home --confirm-fci-and-collision-settings`。保持前台运行。
2. 在 4090 运行 `./scripts/reach policy`。自动复用或启动 Reader，创建独立目录并加载 Reach SAC。检查本轮 setup.png、目标和跟踪状态，等到 REACH READY。就绪后可持续等待，不限人工操作时间。待命时相机和日志仍在运行，长时间不用时退出 policy。
3. 在 Opti 同一用户的另一个终端运行 `./scripts/reach run --reviewed-home`。这就是本轮实机启动指令，内部沿用本地授权 200 步及固定闭爪参数 255、5。不要同时运行其他发送端或另发授权。达标后仍继续至步数上限或保护停止。

待命时缺少新鲜、对齐的观测就会撤销就绪。仅在未授权、相机流和机器人状态会话未变时，Reach 跟踪恢复后会重新检查 10 个稳定样本，保留原始起点和目标。重新看到 REACH READY 后再执行 run。提前执行不会排队，恢复跟踪也不会自动启动。物体偏移超过 10 mm、Reader 或控制器会话变更时需重新初始化。

Reader 启动等待 15 秒，policy 进程启动和初始化总限时 300 秒。Reach 首次稳定采样限时 120 秒，每 5 秒打印进度和近期异常，跟踪恢复时复查仍限时 15 秒。控制器授权后首步仍限时 10 秒，旧版独立发送命令不变。启动超时、状态异常或连接中断时不自动重试。检查控制器停稳回执、disarmed 和 Idle。两端结束后查看本轮 outputs/reach_real_*/episode.json 和 execution.jsonl，核对 evaluation_complete。已在运行的外部 Reader 保留，由 policy 启动的 Reader 随本轮退出。再次实验时若控制器保持运行且起点仍符合条件，只重复步骤 2、3。

运行中若 FoundationPose 重新注册，控制器会刹停并等待，最长 15 秒。**暂停后可自动续跑，请勿进入工作区。** 无需重复 run。两端更新后须重启控制器、策略和旧版外部 Reader。详见[七任务暂停与恢复](LAB_V3_TASKS_CN.md#运行中-foundationpose-重新注册)。

## 画面、录像与结果

Policy 窗口初始大小为 1280 × 720，可拖动缩放。按 F 切换全屏，B 切换物体框，G 切换目标，D 切换调试线和数据。关闭窗口会结束录像，策略仍继续运行。

当 camera.yaml 中 live.camera.startup_hardware_reset 为 true 时，Lab-v3 实机 Policy 默认先按序列号和机型确认 L515，再重置一次、等待重连并检查稳定帧。请先退出其他占用相机的程序。如需恢复首次无帧超时后才重置的流程，在 live.camera 下加入 reset_before_stream: false。

在 4090 上任选一条命令启动本轮策略。

| 命令 | 录像 |
| --- | --- |
| `./scripts/reach policy` | 关闭 |
| `PANDA_VIDEO=raw ./scripts/reach policy` | raw.mp4，纯彩色画面 |
| `PANDA_VIDEO=overlay ./scripts/reach policy` | overlay.mp4，包含窗口当前显示的标注 |

录像由可视化子进程完成，需有图形显示。从首个 tracking 决策开始，按 8 fps 编码显示帧，保留原始分辨率，不录音或深度。显示繁忙会丢帧，重注册等待中可能重复上一帧，视频时长可能与实际时长不同。分析时序请使用日志。

Policy 退出时查看终端和当前实验目录的 summary.txt。完整评估按 task_success 判定，曾有有效动作后观测达标即可成功。最终达标单独表示第 200 步的结果。未完成评估时保留已观测数据，不计为完整成功或失败。达标观测比例只统计本轮有效评分步。

英文摘要使用 SUCCESS、FAILURE 和 INCOMPLETE。Stop reason 显示控制器结束码，Controller detail 在有底层故障信息时显示具体原因。查看旧实验时，在 Opti 的 ROS 日志中按 controller_session_id 查找 Panda episode 记录，检查 primary_failure_reason。故障回执增加了可选的 detail 字段，先更新 4090 再更新 Opti，重启两端进程后使用。
