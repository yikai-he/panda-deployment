# Phase 6F · lab-v3 Reach 末步受控停止与连续回合

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

**适用范围**　仅 `panda-reach-lab-v3` 的 `action-task` 正式启用。按任务身份自动选择，无需增加配置开关。旧 `panda-reach-v3`、Push、单次 XYZ、Home 和 Episode Reset 保持原运动语义。旧权重不能通过改任务名切换。未更改硬件阈值或训练参数。

## 执行顺序

```text
disarmed → 新授权及 Home、静止、夹爪检查 → armed → moving
  → 接纳末步，停止接纳新动作
  → 保持原有监督，等待 125 ms 周期到期
  → 有活动流时请求 CartesianPoseStopMotion
  → SDK 结束、确认机械臂停稳、复核夹爪和连接
  → 发布一次 stopped / task_step_limit → disarmed
```

- [调度](../../src/panda_deployment/control_protocol.py)沿用 8 Hz、每轴 20 mm、实测 TCP 参考。相同目标仍可去重。最后一步按接纳时刻计时，保持流式提交，无需抵达最后一个中间目标。轮询尽量在最后 25 ms 分成 15 ms 和 10 ms。125 ms 是停止请求的计划时刻，实际请求和停车都可能更晚。
- [控制器](../../scripts/panda_hardware_controller.py)在等待期间仍执行原有超时、连接、夹爪、状态新鲜度、工作区、接触、速度、跟踪和活动目标检查。人工停止无需等待周期结束。若没有活动运动，例如始终为零的动作，仍需检查新的静止反馈。
- [停止处理](../../src/panda_deployment/franky_motion.py)保留原有 StopMove 回退。此次收尾若平滑停止超时，即使回退成功也锁存故障。确认要求设备时间推进、Idle、关节速度满足原静止条件及运动检查通过。阻塞的 join 期间不能逐样本监督，返回后复核发送端和夹爪状态。夹爪须有已发送的全开指令和新鲜、匹配的到位反馈。仅发送停止指令不能视为到位。
- 正常收尾清理待处理动作、最近状态、适配器目标、计步与夹爪指令。控制器会话和递增序号保留。收尾期间排队的旧授权无效。每轮都要求新的本地授权和授权后的新状态。下一轮重新检查实测 Home、静止、联锁和夹爪。若已离开 Home，须先按现场流程独立复位。没有自动回程、自动恢复故障或自动重启推理。

## ROS 和任务判定

保留原 MotionResult 结构。下表区分运动结果和节点状态。[4090 客户端](../../scripts/ros_state_reader.py)按会话、本次发送过的状态序号匹配终态，并用请求 ID 过滤回执。

|事件|MotionResult|节点状态|客户端 episode_outcome|
|---|---|---|---|
|授权步数用完且正常收尾|stopped / task_step_limit|disarmed|horizon|
|主动中止且无故障|stopped / stop_requested|stopped|manual_stop|
|运动超时|failed / motion_completion_timeout|fault|motion_timeout|
|发送端丢失|failed / xyz_action_sender_disconnected|fault|sender_lost|
|停止过程失败或未确认|failed / controlled_stop_* 或 robotiq_stop_unconfirmed|fault|stop_unconfirmed|
|动作拒绝|首步可仅有拒绝回执，已有运动时可返回 failed / task_action_rejected|按原拒绝路径处理|action_rejected|
|其他故障|failed / 原故障码|fault|fault|

仅正常步数结束返回任务命令退出码 0。多个故障并存时保留首个故障，附加原因见控制端日志。客户端本身断线或没有收到结果时仍报通信错误。

[汇总日志](../../src/panda_deployment/diagnostics.py)中的 stop_confirmed 记录机械臂停止确认。夹爪或发送端故障仍可能使整轮失败。reach_lifecycle 中的 window_offset_ms 是收尾入口相对末步计划截止时刻的差值，提前中止时可能为负。window_geometry 取停止前的监督样本，idle_geometry 取确认后的样本。缺少本地目标时几何项为空。入圈只说明本地几何关系。远端目标一致性和 blocked 证据不足，task_success 保留为空。final_error_m 仍是实测 EE 到最后指令目标的距离。

## 验证边界

[集成测试](../../tests/test_hardware_execution.py)使用生产控制循环、模拟时钟、虚拟 ROS 和 Franky。覆盖 200 步后新授权 1 步、旧动作隔离、零动作、反向、人工停止、接触、总超时、夹爪反馈不匹配、停止期间断线、join 失败、回退及未静止等情形。模拟状态保持 Home，未执行 SAC 推理。实际带载停距、控制周期误差、夹爪反馈延迟及跨机通信仍需现场验证。

[Phase 6E](PHASE6E_POLICY_TERMINATION_CN.md) 中的动力学滞后和活动目标距离冲突依旧存在。三轴满幅请求合长 34.64 mm，若现场活动目标上限为 20 mm，可能在末步前触发保护。本次没有调高该限制。

完整离线回归共 862 项通过，包含本阶段新增的 19 项和已有 65 条控制器轨迹。因缺少模型或原生 SDK 跳过 5 项，排除 1 项 GPU 集成测试。已有回放参数生成器产生 1 条 pytest 弃用警告。

```bash
PYTHONPATH=src:. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -B -m pytest -q -p no:cacheprovider -rs tests -m 'not gpu_integration'
```
