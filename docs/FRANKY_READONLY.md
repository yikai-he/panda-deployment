# Franka 只读状态验收

独立适配器借用既有所有者的 `Robot.state`，也可解析 libfranka 0.9.2 官方
`echo_robot_state` 的输出。两者都产出独立诊断记录，`execution_disabled` 恒为
`true`。本机 ROS 硬件节点复用同一读数解析。速度估计或夹爪开度缺失时发布
`null`。 [硬件节点指南](REAL_DEPLOYMENT_CN.md#3-状态发布与启动检查)

## Franky 与 libfranka 版本

本地以 CPython 3.8 检查了 Franky v0.9.1 的两个 x86_64 wheel。PyPI 默认 wheel
加载 libfranka **0.13.3**。release 中
`libfranka_0-9-2_wheels.zip` 的 CPython 3.8 wheel 加载 **0.9.2**，并暴露
`Robot.state`、`RobotState` 和 `Duration.to_msec()`。现场仍须核对实际加载的
库、机器人系统版本及 FCI 兼容性。
[Franky v0.9.1 release](https://github.com/timschneider42/franky/releases/tag/v0.9.1)
· [PyPI wheel](https://pypi.org/project/franky-panda/0.9.1/)

Franky v0.9.1 构造 `Robot` 时会调用 `setCollisionBehavior`。其 `state` 属性在
该对象有活动控制循环时返回缓存，否则调用 libfranka `readOnce()`。独立只读验收
使用经现场核对的官方 libfranka 示例。适配器的借用接口由现有所有者提供对象和连接生命周期。
[Franky 构造与状态源码](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/robot.cpp)
· [libfranka 0.9.2 只读示例](https://github.com/frankarobotics/libfranka/blob/0.9.2/examples/echo_robot_state.cpp)

## 样本字段

| 内容 | 来源和单位 |
|---|---|
| `ee_position_base_m`、`ee_quaternion_base_xyzw` | `RobotState.O_T_EE` 的实测 EE 位姿。以列优先读取齐次矩阵，得到 Robot Base 中 XYZ 米和单位四元数 XYZW。EE 为机器人配置的末端坐标系。 |
| `joint_positions_rad`、`joint_velocities_rad_s` | 同一状态样本的 `q`、`dq`，按 Panda 关节 1–7 顺序，单位 rad 和 rad/s。 |
| `commanded_cartesian_velocity_base` | `O_dP_EE_c` 的最后命令 twist。Franky v0.9.1 的 `current_cartesian_velocity` 也来自它。基座 XYZ 线速度为 m/s，基座 XYZ 角速度为 rad/s。 |
| `estimated_cartesian_velocity_base` | 在同一状态源内，用两次实测 `O_T_EE` 的位置差和基座相对旋转除以 `velocity_dt_ms` 对应的设备时间间隔。首样本、时间不可用、时间重复或回退时为 `null`，并记录原因。读失败清空前一帧；重连后新建适配器。该估计仅供诊断。 |
| `robot_mode`、`current_errors`、`last_motion_errors` | SDK 报告的工作模式、当前活动错误名和上一段运动错误名。未知值为 `null`，空数组表示 SDK 报告该组没有错误。 |
| `robot_time_ms` | `RobotState.time`，机器人计时器的毫秒读数，用于同一源的样本间隔计算。 |
| `host_observed_unix_ns`、`host_observed_monotonic_ns` | Python 取得 SDK 样本或解析输入行后记录的主机时间。管道和日志回放中的值代表本次接收或解析时刻。计算速度和设备采样间隔使用设备计时器。 |

不可用的可选量记为 `null`。缺少有效位姿、`q` 或 `dq` 时拒绝该样本。当前
Franky v0.9.1 wheel 没有暴露用于独立计算 `J(q) @ dq` 的 Model API。现场应比较
估计速度与经确认的实际速度来源，再决定后续停稳验收方式。官方 echo 以文本打印
状态，采样间隔及数值精度受输出影响。
[libfranka 状态字段](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot_state.h)
· [Franky 笛卡尔字段实现](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/include/franky/robot.hpp#L247-L253)

## Robotiq 只读反馈

已有驱动的 `Robotiq2FGripper_robot_input` 可通过 `read_robotiq_registers(message)`
解析。函数只接收调用方已经取得的输入消息，并保留本机观察时间。

- `gPO` 是编码器位置码，`gPR` 是请求位置回显，`gCU` 是电机电流反馈码。
- `gACT`、`gGTO`、`gSTA`、`gOBJ`、`gFLT` 保留为激活、动作请求状态、
  夹爪状态、物体检测状态及故障的原始寄存器。
- 此解析器把 `width_measured_m` 和 `width_estimated_m` 留空。启用了 Robotiq 反馈的
  Hardware Controller 可另用现场经验公式计算 `gripper_width_m`。物理指尖间距仍需独立测量。
  [同一 Master 上读取 Robotiq 反馈](REAL_DEPLOYMENT_CN.md#2-optiplex-环境与夹爪)
  [输入消息](https://github.com/ros-industrial-attic/robotiq/blob/master/robotiq_2f_gripper_control/msg/Robotiq2FGripper_robot_input.msg)
  · [Robotiq 2F 手册](https://assets.robotiq.com/website-assets/support_documents/document/online/2F-85_2F-140_Instruction_Manual_Gen_HTML_20190619.zip/2F-85_2F-140_Instruction_Manual_Gen_HTML/Content/4.%20Control.htm)

## 控制电脑验收

把经过审查的版本放入机器人控制电脑上独立的 `panda-deployment` checkout。
使用现场已有的 Python 3.8 环境及 Franky 安装。版本探测只做 import，自
`/proc/self/maps` 读取当前进程实际加载的 libfranka 版本。诊断解析使用现有 NumPy，
已在 Python 3.8 + NumPy 1.24 验证，可直接运行源码，无需安装整个感知项目。
以下命令可以在控制权交接前运行，`FRANKY_CAPTURE` 指向已有本地记录。

```bash
cd "$PANDA_DEPLOYMENT_REPO"
/usr/bin/python3 -B maintenance/check_franky_readonly.py --check-sdk
/usr/bin/python3 -B maintenance/check_franky_readonly.py --from-echo "$FRANKY_CAPTURE"
```

目标版本检查应显示 `matches_target_python_abi_and_versions: true`。现场使用的
`/usr/bin/python3` 若与经审批的 Franky 环境不同，请在上面和下面统一使用现场已核对的
Python 3.8 解释器。

### 查找现有的官方 echo 并核对动态库

先查 `PATH`、本机安装目录和现有 SDK 构建目录。在 libfranka 源码构建树中通常位于
`build/examples/echo_robot_state`，已安装的示例可位于相应安装前缀的 `bin/`。
以下命令只检查文件。若 SDK 在其他磁盘，用已知的构建根目录缩小搜索范围。
[libfranka 0.9.2 示例构建与安装定义](https://github.com/frankarobotics/libfranka/blob/0.9.2/examples/CMakeLists.txt)

```bash
command -v echo_robot_state
find "$HOME" /opt /usr/local /usr/bin -name echo_robot_state -xtype f -executable -print 2>/dev/null
```

把确认来源的候选路径设为 `LIBFRANKA_ECHO`。先用 `readelf` 检查 ELF 声明的依赖和
查找路径，再对可信二进制用 `ldd` 检查**验收环境实际解析到的库**。保持与之后运行时相同的
shell 环境，包括已配置的 `LD_LIBRARY_PATH`。

```bash
test -x "${LIBFRANKA_ECHO:?Set the approved libfranka echo path}"
readelf -d "$LIBFRANKA_ECHO" | grep -E 'NEEDED|RPATH|RUNPATH'
ldd "$LIBFRANKA_ECHO" | grep -F libfranka
# 将 LIBFRANKA_SO 设为 ldd 输出中 => 后的库路径
readlink -f "${LIBFRANKA_SO:?Set the libfranka path reported by ldd}"
```

官方 0.9.2 的 ABI 名称可能显示为 `libfranka.so.0.9`。跟随符号链接后的最终文件通常是
`libfranka.so.0.9.2`。结合该库的安装包版本或构建记录确认补丁版本及来源。若 `ldd`
显示 `not found`、缺少可核对的版本或出现其他版本，先由现场负责人核对依赖。静态链接
版本通过构建记录核查。Python 的 `--check-sdk` 仅检查 Python 进程的加载结果。
[libfranka 版本属性](https://github.com/frankarobotics/libfranka/blob/0.9.2/CMakeLists.txt#L75-L81)
· [ldd 手册](https://man7.org/linux/man-pages/man1/ldd.1.html)

### 交接后采样

用现场批准的本地方式提供 `PANDA_ROBOT_ADDRESS` 和新的私有输出文件路径
`FRANKY_DIAGNOSTICS`。

1. 获得现有控制器所有者和现场负责人同意。由所有者按现有规程确认机器人处于批准的静止
   状态并释放 FCI 控制连接。台架现场确认控制权归属及停止装置，由人员监督。
2. 确认 FCI 兼容性、连接独占条件以及原版只读示例退出行为后，运行下面的有限采样。
   出错或遇到已有连接时停止验收并交还给现场人员处理。
3. 成功时命令整体返回 0，诊断文件包含 101 个样本。核对机器人时间、设备模式、当前错误、
   关节顺序、基座 EE 位姿及各速度来源。确认退出后只读连接释放，再由现场人员交回控制权。
   对夹爪仅检查已授权驱动发布的原始输入反馈和接收新鲜度。

```bash
(
  set -e -o pipefail -o noclobber
  umask 077
  cd "${PANDA_DEPLOYMENT_REPO:?Set the reviewed checkout path}"
  timeout --signal=INT --kill-after=2s 15s \
    "${LIBFRANKA_ECHO:?Set the approved echo executable}" \
    "${PANDA_ROBOT_ADDRESS:?Set the local robot address}" |
    /usr/bin/python3 -B maintenance/check_franky_readonly.py --from-echo - --require-complete \
    > "${FRANKY_DIAGNOSTICS:?Set a new private JSONL output path}"
)
```

## 后续执行接口验收

- **绝对 EE 目标**。继续复用控制协议的基座 XYZ 米和单位 XYZW。校验后的 TCP 候选先用
  已验收标定转为 EE 目标。现场需验证 `Affine` 的四元数参数顺序、`CartesianMotion`
  的 `ReferenceType.Absolute` 参考帧、异步提交、目标替换和异常边界。分别报告指令接受、
  运动完成和错误。
- **受控停止**。用一个硬件所有者串行化命令接纳与停止；先关闭接纳、清除待发命令和锁存故障，
  再验证 `CartesianPoseStopMotion` 与有界 `join_motion(timeout)` 的版本行为。
  停稳确认须依据经验证的实际线速度和角速度，并单独验证 SDK 阻塞及超时路径。
- **连续夹爪**。保留 SAC 连续 driver 值作为诊断输入。未来单独验证物理开度映射、速度和
  力限制、`rPR/rSP/rFR` 取值、输入反馈、夹持确认、失联及停止时的夹爪策略。运动和夹爪
  执行仍需独立验收及授权。
