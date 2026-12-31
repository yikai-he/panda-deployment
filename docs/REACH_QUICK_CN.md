# Reach 摆放、就绪与结果

两台电脑同步同一提交后重启控制器和策略。每轮启动 Policy 前摆放 40 mm 方块。默认用 10 个稳定样本估计方块中心的 Base XY，目标 Base Z 固定为 150 mm，以基座安装面为零点。训练时方块中心范围为 Base X 485–615 mm、Y −88–12 mm，高度在 80–250 mm 之间采样。建议在此 XY 区域摆放，核对 setup.json 和 setup.png，目标超出 TCP 工作区会拒绝就绪。回合内目标保持不变。Lab 策略执行时，实测 EE 合速度超过 40 mm/s 计入摘要，超过 80 mm/s 输出 WARNING。独立 Cartesian Home 保留速度保护。旧的本地任务、回合和限位文件不参与默认启动。

按[日常启动与停止](DAILY_STARTUP.md)操作，两端任务名使用 `reach`。快捷命令 `./scripts/reach` 等价于 `./scripts/lab reach`。默认控制器只等待一次新策略。确认闭爪、Home 和本轮目标后再启动策略，REACH READY 通过即自动执行一轮。只预演时在 Opti 启动控制器时指定 `--preview-ready`，核对 `PREVIEW ONLY`。准备阶段软件 stop 不可用。

待命时缺少新鲜、对齐的观测就会撤销就绪。仅在未授权、相机流和机器人状态会话未变时，Reach 跟踪恢复后会重新检查 10 个稳定样本，保留原始起点和目标。一旦自动启动已取消，恢复跟踪不会重新授权。物体偏移超过 10 mm、Reader 或控制器会话变更时需重新初始化。

Reader 启动等待 15 秒，policy 进程启动和初始化总限时 300 秒。Reach 首次稳定采样限时 120 秒，每 5 秒打印进度和近期异常，跟踪恢复时复查仍限时 15 秒。控制器授权后首步仍限时 10 秒，旧版独立发送命令不变。启动超时、状态异常或连接中断时不自动重试。检查控制器停稳回执、disarmed 和 Idle。两端结束后查看本轮 outputs/reach_real_*/episode.json 和 execution.jsonl，核对 evaluation_complete。已在运行的外部 Reader 保留，由 policy 启动的 Reader 随本轮退出。再次实验时确认停稳并退出旧进程，按[正式评估](DAILY_STARTUP.md#5-已验收任务的正式评估)重新启动控制器和策略。

运行中若 FoundationPose 重新注册，控制器会刹停并等待，最长 15 秒。**暂停后可自动续跑，请勿进入工作区。** 无需重复 run。两端更新后须重启控制器、策略和旧版外部 Reader。详见[七任务暂停与恢复](LAB_TASKS_CN.md#运行中-foundationpose-重新注册)。

## 画面、录像与结果

Policy 窗口初始大小为 1280 × 720，可拖动缩放。按 F 切换全屏，B 切换物体框，G 切换目标，D 切换调试线和数据。关闭窗口会结束录像，策略仍继续运行。

当 camera.yaml 中 live.camera.startup_hardware_reset 为 true 时，Lab 实机 Policy 默认先按序列号和机型确认 L515，再重置一次、等待重连并检查稳定帧。请先退出其他占用相机的程序。如需恢复首次无帧超时后才重置的流程，在 live.camera 下加入 reset_before_stream: false。

在 4090 上任选一条命令启动本轮策略。

| 命令 | 录像 |
| --- | --- |
| `./scripts/reach policy` | 关闭 |
| `PANDA_VIDEO=raw ./scripts/reach policy` | raw.mp4，纯彩色画面 |
| `PANDA_VIDEO=overlay ./scripts/reach policy` | overlay.mp4，包含窗口当前显示的标注 |
| `PANDA_VIDEO=both ./scripts/reach policy` | 同时保存 raw.mp4 和 overlay.mp4，使用同一批显示帧 |

录像由可视化子进程完成，需有图形显示。从首个 tracking 决策开始，按 8 fps 编码显示帧，保留原始分辨率，不录音或深度。显示繁忙会丢帧，重注册等待中可能重复上一帧，视频时长可能与实际时长不同。分析时序请使用日志。

Policy 退出时查看终端和当前实验目录的 summary.txt。完整评估按 task_success 判定，曾有有效动作后观测达标即可成功。最终达标对应本轮有效步数上限处的结果，见[步数与终态](LAB_TASKS_CN.md#实机步数上限与固定时域评估)。未完成评估时保留已观测数据，不计为完整成功或失败。达标观测比例只统计本轮有效评分步。

英文摘要使用 SUCCESS、FAILURE 和 INCOMPLETE。Stop reason 显示控制器结束码，Controller detail 在有底层故障信息时显示具体原因。查看旧实验时，在 Opti 的 ROS 日志中按 controller_session_id 查找 Panda episode 记录，检查 primary_failure_reason。故障回执增加了可选的 detail 字段，先更新 4090 再更新 Opti，重启两端进程后使用。
