# Lab-v3 控制器依赖核查

以部署分支 `addfb21` 的 [Lab 入口](../../scripts/lab) 为准。这里记录代码依赖和离线回放结果。实机操作见[日常启动与停止](../DAILY_STARTUP.md)。

## 哪些任务共用一个控制器

[任务注册表](../../src/panda_deployment/lab_tasks.py) 中的 `TASKS` 包含七项，`HOME_TASKS` 包含六项。六个实机入口都使用 `action-task` 和 8 Hz 策略频率。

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

1. Opti 的 [start_controller](../../scripts/lab_task.py) 依次运行状态采样、SDK 检查、夹爪准备和任务 Home，成功后才启动 [ROS 节点](../../launch/panda_hardware_controller.launch)。初始化可能运动，常驻控制器的本地停止通道此时尚未建立。
2. 4090 的 [policy](../../scripts/lab_session.py) 读取控制器状态、启动推理子进程，再由 `reader.send_action_preview(..., execute_xyz=True, task=True)` 发送动作。子进程的 `--inference-only` 仅约束子进程。
3. Opti 有两条授权路径。手动运行经 `xyz-access --authorize-task`，预授权经 `run_once` 等待 READY 后发送一次。二者和 `lab TASK stop` 都依赖[本地套接字](../../src/panda_deployment/controller_ipc.py)。
4. [主循环](../../scripts/panda_hardware_controller.py) 接收动作，[控制器](../../src/panda_deployment/controller.py) 提交 XYZ，接受后由 [TaskGripper](../../src/panda_deployment/gripper.py) 按任务处理夹爪。保留回显、暂停恢复、制动及停止确认。

## 按优先级精简

| 候选 | 证据与处理范围 |
|---|---|
| 1. 旧 Episode Reset（已隔离） | 只有显式加载复位配置的控制器才创建复位请求对象、处理预览及执行复位。未配置时 IPC 直接拒绝交互预览和有效期内的确认，忽略直接复位请求。保留 [panda_reset](../../scripts/panda_reset) 的旧交互入口和独立 Cartesian Home。 |
| 2. 独立 XYZ 和本机单次运动 | 六个入口均未选择独立 action-xyz 或 LOCAL。先核对外部脚本和维护工具。action-task 同时启用 execute_xyz，提交、状态校验、停止和本地授权必须保留。 |
| 3. 旧夹爪待发队列 | 固定闭合任务直接返回，动态任务处理当前目标。只有两类以外的旧任务写入 pending。待核对旧任务支持范围后再移出队列及限频逻辑。 |
| 单独保留的辅助入口 | `lab TASK controller --state-only` 直接运行 controller_state_test.py。另有 [panda_controller](../../scripts/panda_controller) 提供常驻只读及预览模式。两种路径的调用者不同。 |

## 离线验证范围

在 `test_production_loop` 的 124 个参数化用例中，用 Python 调用跟踪记录测试线程进入 `run_controller` 到返回之间的函数调用。按每个用例是否调用统计，含模拟故障和兼容场景。结果不能推断现场使用频率或单次执行耗时。

| 调用 | P0 基线 | P1 隔离后 |
|---|---:|---:|
| poll_xyz_access | 124 | 124 |
| submit_xyz_action | 122 | 122 |
| registration_hold | 22 | 22 |
| ResetRequests 初始化与 take | 各 124 | 各 0 |
| ResetRequests.cancel | 16 | 0 |
| prepare_reset_preview 和 execute_episode_reset | 各 0 | 各 0 |

P1 的[控制循环测试](../../tests/test_hardware_execution.py) 在禁用旧复位模块导入的情况下运行。两次回放的 188 条夹爪指令、700 条回执和 120 条停止结果一致。比较使用模拟时钟，排除每轮随机生成的会话和请求标识。旧版复位另由[模拟 ROS 后端测试](../../tests/test_franky_backend_ros.py) 覆盖。

[启动测试](../../tests/test_task_home.py) 拦截外部进程，覆盖六项任务的普通及预授权启动、初始化失败和 push_cube 拒绝。后续修改还需运行 [复位测试](../../tests/test_episode_reset.py) 及 [IPC 测试](../../tests/test_controller_ipc.py)。未覆盖的外部 ROS 调用需要另查，不能仅凭零次调用删除接口。
