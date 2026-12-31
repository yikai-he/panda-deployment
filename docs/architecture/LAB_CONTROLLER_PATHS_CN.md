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
3. Opti 默认经 `run_once` 等待新策略 READY 后发送一次授权。控制器显式指定 `--preview-ready` 时只验证 READY，不发送授权。[本地套接字](../../src/panda_deployment/robot_state.py)只接受匹配当前会话且未过期的单轮启动消息，停止优先。预演和只读模式不接受运动启动消息。独立 `run`、`--authorize-task` 和 `--authorize-motion-test` 已退役。保留 `lab TASK stop`。
4. [主循环](../../scripts/panda_hardware_controller.py) 接收动作，[控制器](../../src/panda_deployment/controller.py) 提交 XYZ，接受后由 [TaskGripper](../../src/panda_deployment/gripper.py) 按任务处理夹爪。保留回显诊断、暂停恢复、制动及停止确认。

## Opti 控制循环

- ROS 回调 `receive_preview` 每条消息解码一次，保留最新一条请求或解析错误。回调不调用运动接口。控制线程在处理请求时报告错误。
- 每轮读取机械臂状态后，`supervise_inputs` 依次处理夹爪回显、发送端心跳、感知暂停和夹爪监督。暂停请求可以先于下一次动作周期处理。
- `poll_grant` 在控制线程处理本机启动和停止。一批请求中收到停止即取消排在前面的启动并消耗本轮启动机会。后续启动请求也不能重启本轮任务。
- `TaskProgress` 在尝试启动时创建，成功后记录 `start_sequence`，拒绝时丢弃。每次状态发布都从同一个对象读取起始序号和已接受步数。正常停车清理夹爪状态后保留最终计步。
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

每次授权创建一个 [TaskProgress](../../src/panda_deployment/control_protocol.py)。内部调用使用 `TaskProgress(period_ns, steps)`，第二个参数改为授权步数，原来的 `authorize()` 已移除。控制器仅在接受动作后计步，包括只更新夹爪的动作。`stop_step` 只能缩短本轮上限，预览和被拒绝的动作不改变上限。停止确认后，状态消息继续报告本轮最终步数。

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

## 运动监督如何影响实验

下表描述 Lab 流式执行。对照的本地 `action_execution_no_pc_robotiq2f_stack_cube_8hz_teng_touch.py` 在受控停车时通过末端线速度确认静止。该脚本中未见下表对应的独立姿态、授权漂移、接触标志和感知恢复检查。这个对照只覆盖 Python 脚本。

| 阶段 | 触发条件 | Lab 行为 |
|---|---|---|
| 首步前 | 实测 EE 相对授权位置漂移 > 45 mm | 记录原点漂移告警，无首步停稳窗口，仍核对 Idle 与有效反馈 |
| 目标提交 | 目标与当前指令的姿态差 > 0.0001 rad | 拒绝该目标，约束 XYZ 策略保持姿态 |
| 运动中 | 实测 EE 相对运动起点的完整旋转角 > 3° | 记录姿态告警，末步制动也记录 |
| 机械臂状态 | 模式不符或当前错误非空 | 优先报告模式或错误。当前错误可能已经包含硬件反射 |
| 机械臂标志 | 任一关节或笛卡尔接触、碰撞标志非零 | 单独接触只告警，碰撞仍拒绝或中断。夹爪 gOBJ 单独处理 |
| 感知暂停 | 首次有效暂停请求 | 制动并暂停动态夹爪任务，保持发送端心跳检查 |
| 暂停中 | 2 s 内未确认停稳、已停稳后漂移 > 0.25 mm、暂停达到 15 s 等 | 终止。恢复需匹配新鲜状态、暂停序号及夹爪条件，旧请求不能恢复运动 |

源码见 [运动检查](../../src/panda_deployment/franky_motion.py)、[监督与停车](../../src/panda_deployment/controller.py) 和 [ROS 暂停恢复](../../scripts/panda_hardware_controller.py)。

[离线审计](../../tools/audit_lab_motion.py)输出的 `contact.first_observed` 记录每种标志或当前反射错误首次出现的样本号和设备毫秒数。样本和轴均从 1 起算，笛卡尔第 3 轴为 Z。同帧只能说明同一次读取看到了这些信号。缺少记录不能证明没有触发。

`peak_tilt_deg` 只描述末端 Z 轴相对 Base Z 的倾斜。`peak_rotation_from_start_deg` 使用记录里的起始四元数和样本四元数，覆盖保存的整段记录，可能包含停车后样本。缺少起始姿态时返回 null。两者都不能还原授权原点漂移。`recorded_resumes` 仅统计包含暂停时长的已接受回执，无法涵盖尚未恢复就中断的暂停。

### Lab 预警回归

[合成状态测试](../../tests/test_lab_supervision_comparison.py)覆盖六个实机任务。分别注入 81 mm/s、两类 46 mm 偏差、3.1° 姿态变化、46 mm 授权原点漂移和仅接触信号，验证控制器发出告警且没有请求停止。接触与碰撞、设备错误、无效反馈或工作空间越界同时出现时，仍请求停止。通信、感知暂停与恢复见[主循环测试](../../tests/test_hardware_execution.py)。

[阈值与适用范围](../LAB_THRESHOLDS_CN.md)列出了实测告警与独立限制。离线测试不验证实物受力或制动距离。

## P27 控制器内部接口

- `Controller.supervise()` 使用当前控制器状态，无需传入任务名。每轮监督复用本轮工作空间检查解析的指令位置。下一轮重新解析原始状态。
- `check_robot_interlocks` 返回接触轴字典和检查过的指令位置。没有 TCP 工作空间时位置为 `None`。
- 实机流式目标使用 `validate_lab_target(raw, sample, command, limits, updating=...)`。独立维护工具继续使用 `planner_start`、`plan` 和原有平移限制。原 `make_motion` 调用改用 `cartesian_motion(sdk, target, orientation, limits.dynamics, hold=False)`，流式控制仍传 `hold=True`。
- 回合摘要分别保留请求目标和生效目标。两者指向同一目标时复用距离计算，拒绝新请求后仍按各自的目标报告。

## P31 部署规模与依赖审计

本次核查以 P15 候选版 `0a6b690`、引入轻量部署包前的 `7dee0a2` 和 P30 的 `84c6339` 为快照。表内每格为 Git 跟踪的 Python 文件数和行数，含空行、注释和包初始化文件。Shell 入口、二进制归档和未跟踪文件不计入 Python 统计。

| 范围 | P15 | 打包前 | P30 |
|---|---:|---:|---:|
| src | 50 / 12,761 | 55 / 12,952 | 46 / 11,764 |
| scripts | 27 / 4,013 | 27 / 3,853 | 10 / 2,794 |
| maintenance | 6 / 1,130 | 7 / 1,240 | 18 / 2,296 |
| 三者合计 | 83 / 17,904 | 89 / 18,045 | 74 / 16,854 |

从 P15 到 P30，前三个目录合计减少 9 个 Python 文件和 1,050 行。单看 src 和 scripts 会把移到维护目录的工具也计入精简量。P30 的 src 有 23 个顶层文件、14 个感知文件和 9 个任务文件。

### 运行依赖和重复代码

- 在本地 Python 环境单独导入 `scripts/panda_hardware_controller.py` 时，`sys.modules` 中有 21 个项目模块，含包本身。感知部分仅加载包和坐标变换，未加载 Torch、OpenCV 或 RealSense SDK。这个结果只覆盖导入阶段，未启动 ROS 节点。
- 扫描 src 和 scripts 的 Python 导入语句，含函数内导入，排除 `TYPE_CHECKING` 块。31 个文件引用 `lab_tasks`，16 个引用 `control_protocol`。两者分别承担任务契约和消息协议，建议保持独立。
- 比较 src、scripts 和 maintenance 中跨度至少 5 行的 596 个普通函数定义，未发现语法树完全相同的函数体。此方法无法识别变量改名或分支改写后的等价逻辑。
- `run_controller` 跨 337 行，含 16 个直接嵌套函数。优先核对状态交接和回调顺序，避免把 ROS、夹爪和停车确认合入更大的单文件。
- 六个源文件中出现 13 次 `200_000_000`。Reader、READY、状态锚点和感知对齐分别使用不同时间来源或边界条件。若整理这些值，先按用途验证临界时刻、过期与未来时间戳，保留各处的严格或包含边界。

### 部署包核查

P30 仓库共 387 个跟踪文件。[轻量部署包](../GITHUB_SYNC.md#轻量部署包)含 164 个普通文件，含生成的 LAB_COMMIT。解包后共 8,149,341 字节，其中 experts 占 5,142,486 字节，摆放图纸占 1,692,040 字节。图纸供现场打印和核对，删除图纸不会减少控制器导入的模块数。

优先修复随包文档的可用性。检查根 README 和 docs 下 Markdown 的相对链接，发现 26 处链接指向包外的 21 个不同路径，完整仓库中均存在。包括日常手册的动作审计工具和历史回放说明。建议在打包时将这些链接指向对应提交的完整仓库，并验证包内链接仍能离线打开。保留完整仓库中的相对路径。
