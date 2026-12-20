# OptiPlex 独立运动测试

只适用于 Phase 6F 的 lab-v3 Reach。无需 4090、SAC 权重、相机、FoundationPose 或 ROS Reader。正式执行仍需本机 ROS Master、已就绪的 Robotiq、Hardware Controller、现场授权及批准的参数。不要同时运行其他控制器、复位或动作发送端。

[实机部署与环境](REAL_DEPLOYMENT_CN.md) · [回合间复位](CARTESIAN_HOME_CN.md)

## 先准备停止

有危险时立即按现场流程使用物理急停，勿等待终端响应。参见 [Franka 产品手册第 106 页](https://download.franka.de/documents/100010_Product%20Manual%20Franka%20Emika%20Robot_10.21_EN.pdf#page=106)。

运行测试的终端按回车或 Ctrl+C 可请求软件停止。另开一个同用户、同 XDG_RUNTIME_DIR 的 OptiPlex 终端，在仓库根目录预先准备下列命令，需要停止时执行。

```bash
/usr/bin/python3 -B scripts/panda_motion_test.py --stop
```

这条命令直接发送本地 stop 报文，不依赖 ROS、模型或测试进程。作用范围是使用该用户本机动作套接字的控制器，无法停止其他独立脚本。命令退出码 0 仅表示报文已发送。控制循环、SDK 阻塞和系统调度可能延迟响应。检查控制端停止回执、Idle 和静止反馈。未确认时按现场停机流程处理。人工中止后不会自动重新使能。

## 内置 MA20 运动测试参数

OptiPlex 单机测试可以省去限值 JSON、Policy YAML 和 lab.env。仍从环境读取 PANDA_ROBOT_ADDRESS，沿用现场 ROS 网络和 Robotiq 驱动。控制器与速度测试共用 lab-v3 的 Base 到 World 变换、EE 局部 TCP 偏移 [0, 0, −0.0792245] m、8 Hz 和每轴 20 mm。

| 内置档位 | 速度、加速度、Jerk 因子 | 理论单轴速度上限 |
|---|---|---|
| `baseline_a` | 0.0084904451、0.0090210980、0.0003469653 | 5.77 mm/s |
| `ma_normal` | 0.05、0.05、0.05 | 34 mm/s |

内置 `ma_normal` 在授权回合内按相邻实测 EE 位置与机器人时间差估算三轴线速度合量。超过 40 mm/s 时记录 `measured_ee_speed_m_s` WARNING，持续超限时每 5 秒提醒，回落到 40 mm/s 或以下记录恢复。超过 60 mm/s 时触发已有停止及停稳确认流程。恰好 60 mm/s 时只告警。单轴规划上限 34 mm/s，三轴理论合速上限约 58.89 mm/s，距停止阈值约 1.11 mm/s。是否触发停止取决于实测合速度。采样监督不能保证瞬时速度或制动距离。

内置 `baseline_a` 保持 10 mm/s 停止阈值，外部文件继续采用文件内的实测限值。两档保留 MA Home 各轴 ±20 mm 工作区、45 mm 跟踪及目标距离阈值、20 N·m 和 30 N 碰撞参数。静态预检仅核对配置，没有确认实机可完成 64 步。

以下命令只检查和预览，不连接设备。

```bash
/usr/bin/python3 -B scripts/check_reach_motion.py --ma20-profile baseline_a --steps 64
/usr/bin/python3 -B scripts/check_reach_motion.py --ma20-profile ma_normal --steps 64
/usr/bin/python3 -B scripts/panda_motion_test.py --speed-test 64
```

选用内置基线时，将下文控制器启动命令中的 `limits` 和 `action_preview_config` 两个参数一起替换成 `ma20_profile:=baseline_a`。直接调用 serve 时对应 `--ma20-profile baseline_a`。核对启动摘要中的 `builtin://ma20/baseline_a`。仅支持 action-task，禁止混用外部限值、动作 YAML 或 reset_config。未指定配置时不会自动选择档位。档位由控制器选择，测试端的步数参数不能切换档位。现场确认、独立授权和停止流程不变。

## 文件模式检查和预览

以下命令使用仓库根目录，假定现场文件采用下列名称。不要用示例或历史副本代替现场批准的参数。

```bash
LIMITS="$PWD/configs/local/ma20_review/limits.review.json"
/usr/bin/python3 -B scripts/check_reach_motion.py --limits "$LIMITS" --steps 8
/usr/bin/python3 -B scripts/panda_motion_test.py --zero
/usr/bin/python3 -B scripts/panda_motion_test.py --axis x
```

检查返回 2 表示阻塞，1 表示有提示需复核，0 仅表示未发现静态冲突。默认预览不连接设备。正反向测试按 Robot Base 轴依次请求 +2 mm 三次、−2 mm 三次、零平移两次，每步都以最新实测位置为参考。该序列不保证返回 Home，2 mm 也不是实际运动范围上限。零平移仍会进入授权控制流程并请求夹爪张开。

## 现场执行

仅在现场已核验工具配置、Home、整个路径净空、FCI 独占、碰撞设置和物理停止装置后使用。先处理历史夹爪异常，确认当前反馈正常。加载现场 Noetic 与 Robotiq 工作空间，按[部署总流程第 2 至 3 节](REAL_DEPLOYMENT_CN.md) 设置网络、PANDA_ROBOT_ADDRESS 和 ROS_PACKAGE_PATH。

先退出 state-only，等待 FCI 释放。终端一使用上面的 LIMITS。运动测试和 lab-v3 Reach 仅检查任务工作区与当前起点，不规划复位，不传 `home_review` 或 `cartesian_home_config`。启动时实测和指令 EE 均须在 MA Home 的 1 mm 和 0.002 rad 容差内，实测角速度上限为 0.016 rad/s。起点不符时拒绝授权，不自动复位。每次测试仍须现场核对本次运动并单独授权。

以下 YAML 仅提供固定的 lab-v3 坐标变换与任务标识，启动前须核对现场工具坐标一致性。此模式不加载相机外参和模型。

```bash
roslaunch panda_deployment panda_hardware_controller.launch \
  ros_mode:=action-task policy_hz:=8 confirm_fci_and_collision_settings:=true \
  limits:="$LIMITS" \
  action_preview_config:="$PWD/configs/policy_reach_lab_v3.example.yaml"
```

终端二先运行两步零平移。看到就绪后才在终端三授权。另留一个终端准备停止。等待授权窗口为 60 秒，超时后核对控制器状态。

```bash
/usr/bin/python3 -B scripts/panda_motion_test.py --zero --execute
```

终端三使用独立测试授权入口，固定 Robotiq 寄存器 rSP=255、rFR=5。确认这两个值符合现场要求、只有本次测试发送动作且仍在等待两步授权后执行。等待超时后不要补发授权。授权报文沿用通用任务协议，不校验发送端身份。

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 2
```

仅在两步正常结束、回到 disarmed、再次满足 Home 与现场条件后，才考虑单轴测试。每次单独授权。控制器在首条接纳回执中才返回剩余步数，填错步数可能已经提交了第一步，脚本检测到会请求停止。

八步测试的命令分别在终端二与终端三执行。先确认终端二明确显示正在等待 8 步授权。不得同时运行两种测试。

```bash
/usr/bin/python3 -B scripts/panda_motion_test.py --axis x --execute
```

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 8
```

所有测试都要核对终端一的 `stop_confirmed=true`、`final_controller_state=disarmed` 和后续实测 Idle。手动停止后的 `stopped` 需要核实现场状态再重启。独立 Home 必须先退出控制器。

测试日志位于工作目录的 `motion-test-*.jsonl`。state 为实测 EE、速度和关节状态，request 为动作，receipt 为提交时测量与指令 TCP、目标和误差，result 为运动结果。正常结束应为 stopped / task_step_limit。采样峰速与接纳时的跟踪误差只能用于初步诊断，不能覆盖 SDK 阻塞期间的峰值，也无法据此确认满幅动作兼容性。

## 长序列速度测试

用于观察 lab-v3 在持续请求、反向和回程时的速度。控制器沿用正式的动作转换、Franky 规划、运动监督与末步结束流程。使用相同的任务 YAML 坐标约定和同一份现场 limits，核对控制器启动输出中的配置路径、工作区、动力学和实测速度上限。测试端不另设速度，也无法从话题验证控制器加载的文件。旧版 Reach 的 100 mm 模型不适用。

取首个授权动作对应的实测虚拟 TCP 为原点，参考点只改变 Base X，Y/Z 偏差也会产生纠偏动作。每步将参考点与当前 TCP 的差向量旋转到 Policy World，除以每轴 20 mm 并逐轴限制在 [-1, 1]，夹爪动作固定为 -1。控制器以提交时的实测 TCP 为基准更新目标。实际步频受状态刷新和回执延迟影响。

| 步数 | 8 Hz 理想时长 | Base X 参考偏移 mm × 持续步数 |
|---|---|---|
| 64 | 8 s | 0×2 → +10×15 → −10×30 → 0×17 |
| 200 | 25 s | 0×2 → +10×19 → −10×40 → +10×40 → −10×40 → +10×40 → 0×19 |

两端相距 20 mm，换向时能否达到满幅取决于实际进度。参考点范围不能保证实际运动范围。回程只追踪起点，结束后仍要检查 Home。此测试不覆盖真实 SAC 的动作分布、三轴同时满幅、相机延迟或其他工作区。

### 离线预览

```bash
LIMITS="$PWD/configs/local/ma20_review/limits.review.json"
/usr/bin/python3 -B scripts/check_reach_motion.py --limits "$LIMITS" --steps 64
/usr/bin/python3 -B scripts/panda_motion_test.py --speed-test 64
```

### 分次执行

完成上文短测与停止确认，复核整个往返范围和制动余量，确认控制器 disarmed、起点符合要求且只有本测试发送动作。保持停止终端可用。按上文启动同一 action-task 控制器，终端二运行

```bash
/usr/bin/python3 -B scripts/panda_motion_test.py --speed-test 64 --execute
```

看到等待 64 步授权后，在终端三单独授权

```bash
/usr/bin/python3 -B scripts/panda_hardware_controller.py xyz-access --authorize-motion-test 64
```

核实正常末步、停稳和日志后，如需完整回合，再将检查、预览、发送、授权中的 64 都换成 200，重新核对现场条件。出现异常先停止并核实，勿自动重试。授权只约束步数与夹爪参数，无法识别动作序列。

### 读速度日志

长测正常结束后自动统计。也可在仓库根目录离线读取指定的测试日志。

```bash
/usr/bin/python3 -B scripts/panda_motion_test.py --analyze motion-test-具体编号.jsonl
```

- EE 速度为首条请求后记录的平移速度模长，含末步收尾。P95 和峰值反映采样速度。检查回执频率及最大间隔，避免把发送延迟误判为规划慢。
- N 条接纳回执提供 N−1 个区间。每段比较前一条请求长度和相邻两条回执间的指令 TCP、实测 TCP 位移。指令位移来自控制器状态，未重建完整轨迹。
- 分段 X 速度按实测 TCP 净位移除以本机回执时间差估算，正负表示方向。最后一步之后无下一条回执，故不计入分段统计。中止日志仅代表已记录部分。

### 比较两次 64 步实机记录

在 OptiPlex 仓库根目录离线运行，支持 JSONL 和 gzip 压缩日志。只给一份文件时输出基线。第二份应为另一次单独完成的测试。

~~~bash
A=motion-test-1797793419194705056.jsonl
/usr/bin/python3 -B scripts/compare_reach_speed.py "$A"
# B 设为另一轮实验的文件路径
/usr/bin/python3 -B scripts/compare_reach_speed.py "$A" "${B:?请指定第二轮日志}"
~~~

- 比较相同参考点、20 mm 动作尺度和 8 Hz 设置下的完整记录。中段速度取负向行程中虚拟 TCP 距起点 X 不超过 5 mm 的样本，统计 EE 在负 X 方向的速度中位数。
- 换向用时从对应回执的本机接收时刻起算，直到 EE 沿新方向首次达到 3 mm/s。前冲相对该步提交时的 TCP 计算。状态时间戳、回执延迟及采样间隔会影响读数，前冲不能用于估算急停距离。
- 日志只包含发送端记录。另存控制器启动配置和 episode 摘要，核对实际加载的因子、停止确认和最终状态。比较工具不判定硬件是否允许提速。
