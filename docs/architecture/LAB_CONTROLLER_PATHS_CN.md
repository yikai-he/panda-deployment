# Lab 控制器依赖核查

以部署分支的 [Lab 入口](../../scripts/lab) 为准。这里记录代码依赖和离线回放结果。实机操作见[日常启动与停止](../DAILY_STARTUP.md)。

## 哪些任务共用一个控制器

[公共任务契约](../../src/panda_deployment/lab_tasks.py) 中的 `TASKS` 包含七项，`HOME_TASKS` 包含六项。六个实机入口都使用 `action-task` 和 8 Hz 策略频率。

| 任务 | Lab 实机入口 | 夹爪 | 启动任务选择 |
|---|---|---|---|
| reach | 有 | 固定闭合 | 默认 Reach |
| button | 有 | 固定闭合 | 显式 lab_task |
| push_cuboid | 有 | 张开后策略控制 | 显式 lab_task |
| window_open | 有 | 张开后策略控制 | 显式 lab_task |
| window_close | 有 | 张开后策略控制 | 显式 lab_task |
| hammer | 有 | 张开后策略控制 | 显式 lab_task |
| push_cube | 无 | 离线固定闭合 | 仅离线检查 |

## 从启动到停止

1. Opti 的 [start_controller](../../scripts/lab_task.py) 依次运行 SDK 检查及启动错误恢复、任务 Home 和按需准备夹爪端点。错误恢复和 Home 共用一次 FCI 连接，成功后才启动 [ROS 节点](../../launch/panda_hardware_controller.launch)。初始化可能运动，常驻控制器的本地停止通道此时尚未建立。
2. 4090 的 [policy](../../scripts/lab_session.py) 读取控制器状态、启动推理子进程，再由 `reader.send_action_preview(..., execute_task_log=log)` 发送动作。子进程的 `--inference-only` 仅约束子进程。
3. Opti 默认经 `run_once` 等待新策略 READY 后发送一次授权。控制器显式指定 `--preview-ready` 时只验证 READY，不发送授权。[本地套接字](../../src/panda_deployment/controller_ipc.py)只接受匹配当前会话且未过期的单轮启动消息，停止优先。预演和只读模式不接受运动启动消息。独立 `run`、`--authorize-task` 和 `--authorize-motion-test` 已退役。保留 `lab TASK stop`。
4. [主循环](../../scripts/panda_hardware_controller.py) 接收动作，[控制器](../../src/panda_deployment/controller.py) 提交 XYZ，接受后由 [TaskGripper](../../src/panda_deployment/gripper.py) 按任务处理夹爪。保留回显、暂停恢复、制动及停止确认。

## Opti 控制循环

- ROS 回调 `receive_preview` 每条消息解码一次，保留最新一条请求或解析错误。回调不调用运动接口。控制线程在处理请求时报告错误。
- 每轮读取机械臂状态后，`supervise_inputs` 依次处理夹爪回显、发送端心跳、感知暂停和夹爪监督。暂停请求可以先于下一次动作周期处理。
- `arm_task` 和 `finish_task` 分别处理启动和正常末步停车。成功启动和末步停车后，下一次读取新测量值再发布状态。
- 预演、暂停恢复和执行通过 `measurement_for` 查找状态序号，各自保留原来的时效判定。内部构造的 `RobotCommand` 直接提交，外部序列化输入仍通过协议解码。提交前仍检查会话、顺序、时效、运动范围和中断信号。

## P12 Reader 调用迁移

[ROS Reader](../../scripts/ros_state_reader.py) 保留原命令行参数。直接使用 Python 接口时，`send_action_preview` 只接受一种输入。

| 用途 | 关键字参数 |
|---|---|
| 单次动作预览 | `action=values` |
| 日志预览 | `live_log=path` |
| 已获本地授权的任务流 | `execute_task_log=path`，其中 `path` 为 `pathlib.Path` |

原有执行调用需将 `live_log=path, execute_xyz=True, task=True` 一起替换为 `execute_task_log=path`。ROS 消息保留原字段。预览函数 `wait_for_policy_action` 移除了 `require_armed` 参数。内部发送循环 `send_task_actions` 移除了日志路径参数，要求调用方通过 `rows` 传入授权前打开的日志迭代器。

## P3 计步和末步等待

每次授权创建一个 [TaskProgress](../../src/panda_deployment/task_progress.py)。内部调用使用 `TaskProgress(period_ns, steps)`，第二个参数改为授权步数，原来的 `authorize()` 已移除。控制器仅在接受动作后计步，包括只更新夹爪的动作。`stop_step` 只能缩短本轮上限，预览和被拒绝的动作不改变上限。停止确认后，状态消息继续报告本轮最终步数。

8 Hz 下末步接纳后保留一个 125 ms 周期，期间继续监督故障和手动停止。[离线实验](../../offline_experiments/phase6e/episode.py)和实机主循环共用等待算法。P3 与 P2 的 122 个模拟场景逐项对比，夹爪指令及其时刻、回执及其时刻、停止结果均一致。比较忽略随机会话和请求标识。

## P2 兼容性变更

- 六项实机任务继续使用 `./scripts/lab TASK controller` 和 `./scripts/lab TASK policy`。发送端和控制器共用 `HARDWARE_POLICIES`。ROS 模式名 `action-task` 沿用，执行仅接受内置 Lab 任务配置和 8 Hz。旧策略、自定义执行配置和 `push_cube` 无法发起运动。
- 退役独立 `action-xyz`、本机单次运动、`--authorize-xyz`、`--execute-xyz-log` 和旧任务的夹爪待发队列。现用任务协议仍带有 `execute_xyz` 和 `task` 两个标志。套接字路径保留，旧单时间戳消息无法授权。
- 退役交互式 Episode Reset 和在线复位请求。非空 `--reset-config` 会在连接硬件前报错。旧路线仅支持 [panda_reset](../../scripts/panda_reset) 的 `--dry-run` 离线预览。任务 Home、独立 Cartesian Home、腕部和夹爪维护工具保留。
- `lab TASK controller --state-only` 运行采样检查。[panda_controller](../../scripts/panda_controller) 保留常驻只读和预览入口。

## 离线验证范围

P2 在 P1 的 124 个模拟场景中保留六个实机任务的 122 个场景。逐场景排除随机标识后，188 条夹爪指令、696 条回执和 118 条停止结果与 P1 一致。原有两项 push_cube 实机执行场景退出比较。另在[发送端测试](../../tests/test_object_execution.py)中验证 push_cube 的 SAC 和 BC 决策均无法发令。

### 历史基线

在 `test_production_loop` 的 124 个参数化用例中，用 Python 调用跟踪记录测试线程进入 `run_controller` 到返回之间的函数调用。按每个用例是否调用统计，含模拟故障和兼容场景。结果不能推断现场使用频率或单次执行耗时。

| 调用 | P0 基线 | P1 隔离后 |
|---|---:|---:|
| poll_xyz_access | 124 | 124 |
| submit_xyz_action | 122 | 122 |
| registration_hold | 22 | 22 |
| ResetRequests 初始化与 take | 各 124 | 各 0 |
| ResetRequests.cancel | 16 | 0 |
| prepare_reset_preview 和 execute_episode_reset | 各 0 | 各 0 |

P1 的[控制循环测试](../../tests/test_hardware_execution.py) 在禁用旧复位模块导入的情况下运行。两次回放的 188 条夹爪指令、700 条回执和 120 条停止结果一致。比较使用模拟时钟，排除每轮随机生成的会话和请求标识。

[启动测试](../../tests/test_task_home.py) 拦截外部进程，覆盖六项任务的默认自动启动及 READY 预演、初始化失败和 push_cube 拒绝。[入口测试](../../tests/test_franky_backend_ros.py) 检查已退役命令被拒绝。[路线测试](../../tests/test_episode_reset.py) 和 [IPC 测试](../../tests/test_controller_ipc.py) 分别验证离线路线与本机授权、停止。仓库外的旧脚本需要单独迁移。
