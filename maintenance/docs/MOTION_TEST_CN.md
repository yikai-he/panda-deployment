# OptiPlex 独立运动测试

> 本页记录早期测试协议。当前实机使用[六任务入口](../../docs/LAB_TASKS_CN.md#六个-expert-共用的启动入口)。旧启动和授权命令不适用于当前版本。

**闭合前提**　先核对[闭合夹爪反馈和指垫净空](../../docs/REAL_DEPLOYMENT_CN.md)。仅在独立确认空载闭合且反馈为 `ready_closed` 后授权。测试与正式 Reach 共用第四维 +1，控制器不自动夹紧。历史张开日志只供对照。

只适用于 Phase 6F 的 lab-v3 Reach。无需 4090、SAC 权重、相机、FoundationPose 或 ROS Reader。正式执行仍需本机 ROS Master、已就绪的 Robotiq、Hardware Controller、现场授权及批准的参数。不要同时运行其他控制器、复位或动作发送端。

[实机部署与环境](../../docs/REAL_DEPLOYMENT_CN.md) · [回合间复位](../../docs/CONTROLLER_CONFIGURATION_CN.md#cartesian-home-与转腕)

## 先准备停止

有危险时立即按现场流程使用物理急停，勿等待终端响应。参见 [Franka 产品手册第 106 页](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf#page=106)。

运行测试的终端按回车或 Ctrl+C 可请求软件停止。另开一个同用户、同 XDG_RUNTIME_DIR 的 OptiPlex 终端，在仓库根目录预先准备下列命令，需要停止时执行。

```bash
/usr/bin/python3 -B maintenance/panda_motion_test.py --stop
```

这条命令直接发送本地 stop 报文，不依赖 ROS、模型或测试进程。作用范围是使用该用户本机动作套接字的控制器，无法停止其他独立脚本。命令退出码 0 仅表示报文已发送。控制循环、SDK 阻塞和系统调度可能延迟响应。检查控制端停止回执、Idle 和静止反馈。未确认时按现场停机流程处理。人工中止后不会自动重新使能。

## 固定运动参数与预检

OptiPlex 单机测试无需限值 JSON、Policy YAML 或 lab.env。控制器从环境读取 PANDA_ROBOT_ADDRESS，沿用现场 ROS 网络和 Robotiq 驱动。控制器与速度测试共用 lab-v3 的 Base 到 World 变换、EE 局部 TCP 偏移 [0, 0, −0.07413163] m、8 Hz 和每轴 20 mm。

控制器固定使用 Franky 速度、加速度和 Jerk 因子 (0.05, 0.05, 0.05)。在授权回合内按相邻实测 EE 位置与机器人时间差估算三轴线速度合量。超过 40 mm/s 时记录 `measured_ee_speed_m_s` WARNING，持续超限时每 5 秒提醒，回落到 40 mm/s 或以下记录恢复。超过 80 mm/s 时触发已有停止及停稳确认流程。恰好 80 mm/s 时只告警。单轴规划上限 34 mm/s，三轴理论合速上限约 58.89 mm/s，距停止阈值约 21.11 mm/s。是否触发停止取决于实测合速度。采样监督不能保证瞬时速度或制动距离。

使用[固定工作区](../../docs/REAL_DEPLOYMENT_CN.md#lab-固定工作区)，保留 45 mm 跟踪及目标距离阈值、20 N·m 和 30 N 碰撞参数。静态预检仅核对配置。旧版启动命令需移除档位、限值和复位参数。独立 Cartesian Home 也使用同一份内置配置。

```bash
/usr/bin/python3 -B maintenance/check_reach_motion.py --steps 8
/usr/bin/python3 -B maintenance/panda_motion_test.py --zero
/usr/bin/python3 -B maintenance/panda_motion_test.py --axis x
```

检查返回 2 表示阻塞，1 表示有提示需复核，0 仅表示未发现静态冲突。默认预览不连接设备。正反向测试按 Robot Base 轴依次请求 +2 mm 三次、−2 mm 三次、零平移两次，每步都以最新实测位置为参考。该序列不保证返回 Home，2 mm 也不是实际运动范围上限。零平移仍会进入授权控制流程，要求夹爪预先闭合。

## 首步静止检查和拒绝回执

lab-v3 在授权时检查当前状态，首步提交前检查连续 3 帧新鲜反馈，授权当帧计入。仅允许前两帧中有一帧的最大关节速度绝对值超过 0.005 rad/s 且不超过 0.007 rad/s。末帧必须符合 0.005 rad/s。超过 0.007 rad/s 或规划器未静止时清空窗口。该峰值容差依据现场单帧观测设定，尚未实机验证。停稳确认、复位和回程验收继续使用 0.005 rad/s。首个请求等待窗口为 125 ms。等待期间继续轮询停止、状态和夹爪，提交前仍检查原有时效。已经开始运动的回合不使用此等待机制。

首步静止检查失败时，保留 `lab_reach_not_stationary` 和 fault 锁定，诊断分类为 `start_not_stationary`，详见 `failed_check`。只有收到匹配的首条拒绝回执并明确标记 `rejected_before_motion=true`、`arm_submitted=false`、`final_controller_state=fault` 时，测试端才直接以失败退出。该回执只说明本回合没有提交运动。停稳仍需现场核实。回执缺失、SDK 提交异常或已有接纳记录时保留原停止处理。不可重复授权或自动重试。

## 现场执行

仅在现场已核验工具配置、Home、整个路径净空、FCI 独占、碰撞设置和物理停止装置后使用。先处理历史夹爪异常，确认当前反馈正常。加载现场 Noetic 与 Robotiq 工作空间，按[部署总流程第 2 至 3 节](../../docs/REAL_DEPLOYMENT_CN.md) 设置网络、PANDA_ROBOT_ADDRESS 和 ROS_PACKAGE_PATH。

先退出 state-only，等待 FCI 释放。运动测试和 lab-v3 Reach 仅检查任务工作区与当前起点，不规划复位，不传 `home_review` 或 `cartesian_home_config`。启动时实测和指令 EE 均须在 MA Home 的 3 mm 和 0.5° 容差内，实测角速度上限为 0.016 rad/s。起点不符时拒绝授权，不自动复位。每次测试仍须现场核对本次运动并单独授权。

启动前核对现场工具坐标，启动后确认摘要中的 `builtin://lab-v3/reach`。此模式不加载相机外参和模型。

```bash
roslaunch panda_deployment panda_hardware_controller.launch \
  ros_mode:=action-task confirm_fci_and_collision_settings:=true
```

终端二先运行两步零平移。看到就绪后才在终端三授权。另留一个终端准备停止。等待授权窗口为 60 秒，超时后核对控制器状态。

```bash
/usr/bin/python3 -B maintenance/panda_motion_test.py --zero --execute
```

终端三使用独立测试授权入口，授权报文保留 rSP=255、rFR=5。固定闭合 Reach 只监测夹爪反馈，不向驱动发送这些寄存器。确认只有本次测试发送动作且仍在等待两步授权后执行。等待超时后不要补发授权。授权报文沿用通用任务协议，不校验发送端身份。

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 2
```

仅在两步正常结束、回到 disarmed、再次满足 Home 与现场条件后，才考虑单轴测试。每次单独授权。控制器在首条接纳回执中才返回剩余步数，填错步数可能已经提交了第一步，脚本检测到会请求停止。

八步测试的命令分别在终端二与终端三执行。先确认终端二明确显示正在等待 8 步授权。不得同时运行两种测试。

```bash
/usr/bin/python3 -B maintenance/panda_motion_test.py --axis x --execute
```

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 8
```

所有测试都要核对终端一的 `stop_confirmed=true`、`final_controller_state=disarmed` 和后续实测 Idle。手动停止后的 `stopped` 需要核实现场状态再重启。独立 Home 必须先退出控制器。

测试日志位于工作目录的 `motion-test-*.jsonl`。state 为实测 EE、速度和关节状态，request 为动作，receipt 为提交时测量与指令 TCP、目标和误差，result 为运动结果。正常结束应为 stopped / task_step_limit。采样峰速与接纳时的跟踪误差只能用于初步诊断，不能覆盖 SDK 阻塞期间的峰值，也无法据此确认满幅动作兼容性。

## 长序列速度测试

用于观察 lab-v3 在持续请求、反向和回程时的速度。控制器沿用正式的动作转换、Franky 规划、运动监督与末步结束流程。使用相同的内置坐标约定和运动限制，核对控制器启动输出中的配置路径、工作区、动力学和实测速度上限。测试端不另设速度，也无法从话题验证控制器加载的文件。旧版 Reach 的 100 mm 模型不适用。

取首个授权动作对应的实测虚拟 TCP 为原点，参考点只改变 Base X，Y/Z 偏差也会产生纠偏动作。每步将参考点与当前 TCP 的差向量旋转到 Policy World，除以每轴 20 mm 并逐轴限制在 [-1, 1]，夹爪动作固定为 -1。控制器以提交时的实测 TCP 为基准更新目标。实际步频受状态刷新和回执延迟影响。

| 步数 | 8 Hz 理想时长 | Base X 参考偏移 mm × 持续步数 |
|---|---|---|
| 64 | 8 s | 0×2 → +10×15 → −10×30 → 0×17 |
| 200 | 25 s | 0×2 → +10×19 → −10×40 → +10×40 → −10×40 → +10×40 → 0×19 |

两端相距 20 mm，换向时能否达到满幅取决于实际进度。参考点范围不能保证实际运动范围。回程只追踪起点，结束后仍要检查 Home。此测试不覆盖真实 SAC 的动作分布、三轴同时满幅、相机延迟或其他工作区。

### 离线预览

```bash
/usr/bin/python3 -B maintenance/check_reach_motion.py --steps 64
/usr/bin/python3 -B maintenance/panda_motion_test.py --speed-test 64
```

### 分次执行

完成上文短测与停止确认，复核整个往返范围和制动余量，确认控制器 disarmed、起点符合要求且只有本测试发送动作。保持停止终端可用。按上文启动同一 action-task 控制器，终端二运行

```bash
/usr/bin/python3 -B maintenance/panda_motion_test.py --speed-test 64 --execute
```

看到等待 64 步授权后，在终端三单独授权

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 64
```

核实正常末步、停稳和日志后，如需完整回合，再将检查、预览、发送、授权中的 64 都换成 200，重新核对现场条件。出现异常先停止并核实，勿自动重试。授权只约束步数与夹爪参数，无法识别动作序列。

### 读速度日志

长测正常结束后自动统计。也可在仓库根目录离线读取指定的测试日志。

```bash
/usr/bin/python3 -B maintenance/panda_motion_test.py --analyze motion-test-具体编号.jsonl
```

- EE 速度为首条请求后记录的平移速度模长，含末步收尾。P95 和峰值反映采样速度。检查回执频率及最大间隔，避免把发送延迟误判为规划慢。
- N 条接纳回执提供 N−1 个区间。每段比较前一条请求长度和相邻两条回执间的指令 TCP、实测 TCP 位移。指令位移来自控制器状态，未重建完整轨迹。
- 分段 X 速度按实测 TCP 净位移除以本机回执时间差估算，正负表示方向。最后一步之后无下一条回执，故不计入分段统计。中止日志仅代表已记录部分。

### 比较两次 64 步实机记录

在 OptiPlex 仓库根目录离线运行，支持 JSONL 和 gzip 压缩日志。只给一份文件时输出基线。第二份应为另一次单独完成的测试。

~~~bash
A=motion-test-1797793419194705056.jsonl
/usr/bin/python3 -B tools/compare_reach_speed.py "$A"
# B 设为另一轮实验的文件路径
/usr/bin/python3 -B tools/compare_reach_speed.py "$A" "${B:?请指定第二轮日志}"
~~~

- 比较相同参考点、20 mm 动作尺度和 8 Hz 设置下的完整记录。中段速度取负向行程中虚拟 TCP 距起点 X 不超过 5 mm 的样本，统计 EE 在负 X 方向的速度中位数。
- 换向用时从对应回执的本机接收时刻起算，直到 EE 沿新方向首次达到 3 mm/s。前冲相对该步提交时的 TCP 计算。状态时间戳、回执延迟及采样间隔会影响读数，前冲不能用于估算急停距离。
- 日志只包含发送端记录。另存控制器启动配置和 episode 摘要，核对实际加载的因子、停止确认和最终状态。比较工具不判定硬件是否允许提速。

## 六方向工作区检查

在 OptiPlex 预览全部六个方向。预览不连接设备。每次实测只允许一个方向，从 Home 沿 Robot Base 单轴接近边界再返回。脚本没有整臂避障或逆解可达性保证。先按上文核实控制器、工具、往返路径、制动余量和现场急停。保持测试区域清空，尤其注意桌面、底座、线缆和夹爪。不要在路径上放置方块。

```bash
/usr/bin/python3 -B maintenance/panda_workspace_test.py
```

| 参数 | 方向 | 默认从 Home 移动距离 |
|---|---|---:|
| front | +X | 280 mm |
| back | −X | 180 mm |
| left | +Y | 180 mm |
| right | −Y | 180 mm |
| up | +Z | 280 mm |
| down | −Z | 40 mm |

默认目标距对应边界 20 mm。该余量是测试目标的几何偏移，不保证足够制动。可用 `--distance-mm` 缩短行程，短程通过仅验证所选行程。先按上文启动 action-task。终端二示例为前方 10 mm 短程测试。省略距离参数会使用表中完整行程。

```bash
/usr/bin/python3 -B maintenance/panda_workspace_test.py front --distance-mm 10 --execute
```

看到等待 200 步授权后，再次核实方向和行程。终端三单次授权。授权只绑定步数，务必确保仅有本次动作发送端。回车、Ctrl+C 或上文的 `--stop` 可请求软件停止。

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 200
```

每回合 200 步，8 Hz，理想用时 25 秒。前 90 步逐步移动参考点，10 步保持，后 100 步对称返回。每次用新鲜实测 TCP 计算动作。决策采样时距参考超过 12 mm 或距所测边界不足 15 mm 会请求停止。保持阶段最后三次采样须连续在目标 2 mm 内，否则停止，不继续自动返回。异常后先核实停稳，不自动重试。

仅在收到匹配的末步结束回执、同会话有效 disarmed / Idle 反馈、关节静止且实测 EE 满足 Home 容差后，脚本才打印“单方向往返通过”并写入 `motion-test-*.jsonl` 的 `probe_complete`。最小边界余量按决策采样统计。下一方向须重新核对起点和授权。六条轴线均通过也无法证明边界面、角点或任意路径可达。
