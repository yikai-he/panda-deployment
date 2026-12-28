# Phase 6C 实机 Reach 动力学兼容性审查

> 文中以路径标注的历史实验结果或旧模型未随仓库提供。

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../DAILY_STARTUP.md)。

审查范围为部署仓库 dec3674 及当前工作树。未连接硬件，未运行策略或训练。只增加本报告、[离线探针](../../offline_experiments/phase6c/probe.cpp)和[逐工况数据](../../offline_experiments/phase6c/results.csv)。

**结论**　保留单轴 20 mm 请求与每 125 ms 实现 20 mm 是两个不同的验收目标。前者在目标合法且适配器使用正确模型契约时可实现。后者即使采用 Franky 默认参考，静止首周期也只完成 11.91 mm。单独提高速度上限对现场参数的首周期没有改善。没有足够证据推荐任何新硬件阈值。

## 1. 上线前的三个问题

1. **模型契约不匹配。** [部署端](../../src/panda_deployment/policy.py#L43-L89)与旧权重（`../../artifacts/panda-reach-red-cube-1040384/manifest.json#L9`）使用 0.100 m、8 Hz、measured。本文 0.020 m 是待评估的新契约。同一归一化动作送入旧适配器会产生五倍请求。应按模型独立匹配 manifest、适配器、观测和动作尺度，保留旧模型语义。
2. **工作区先于规划生效。** 用户上次贴出的任务配置 EE 最低 Z 为 200 mm，[MA Home](../../src/panda_deployment/cartesian_home.py#L14) 的 EE 为 149 mm。若沿用该配置，起点就会被拦截。Home 专用工作区不代表任务工作区。下文只比较平移响应，假设在合法内部位置，不代表实际准入。
3. **启动和更新要分开。** [流式授权](../../scripts/panda_hardware_controller.py#L272-L301)检查新鲜状态、速度、Idle、接触、工作区和已有运动；[首次流式提交](../../src/panda_deployment/franky_motion.py#L405-L421)跳过严格 planner_at_rest，不能由此证明指令导数为零。建议在新控制会话起点核对实测与指令位姿、静止和指令导数。连续更新则保留运动状态。不要用固定非零初速度补偿响应慢。

## 2. 从 SAC 到机器人

- [目标生成](../../scripts/panda_hardware_controller.py#L726-L777)使用提交时最新实测 TCP。本文在 Policy World 用 T=M+0.020·action_xyz，单轴最大 20 mm，三轴最大 34.641 mm。实机 [ActionAdapter](../../src/panda_deployment/action_adapter.py#L88-L130) 对 measured 不做增量预算缩放，仍裁剪至训练目标盒，再转回 Base 下的 EE 目标。固定姿态下平移增量相同。相同目标可跳过重发，零动作可替换未到达目标。
- [准入](../../src/panda_deployment/franky_motion.py#L284-L296)对流式 Reach 检查 M 与指令 C 的偏差、工作区和投影端点，不套用普通单次移动的合并预算。授权后首次提交前仍有起点漂移检查。[执行中](../../scripts/panda_hardware_controller.py#L447-L512)同时检查实测到指令、实测到活动目标的距离，姿态、接触、碰撞、时效及超时仍独立生效。
- [动力学解析](../../src/panda_deployment/franky_motion.py#L57-L95)要求 Reach 显式 approved_dynamics。用户提供的历史配置合量为 0.010 m/s、0.025 m/s²、0.25 m/s³。按各量分别除以 √3 和 SDK 对应单轴基准，得到 RelativeDynamicsFactor (0.00849045, 0.00902110, 0.000346965)。普通因子逐项相乘，本项目未另设 Robot 全局因子。旧 MA 的全局 0.05 仅作独立对照。
- [实测监督](../../src/panda_deployment/franky_motion.py#L317-L349)复用 max_speed_m_s，对[实测 EE 相邻位姿与设备时间差](../../src/panda_deployment/franky_readonly.py#L152-L165)估算的线速度取合量，超过阈值触发异常。该阈值不除 √3。加速度和 Jerk 用于规划，本层没有同名实测超限判断。调整速度配置会同时改变规划与监督。不能把不同规划组与旧监督直接组合部署。
- [任务提交](../../scripts/panda_hardware_controller.py#L370-L414)以绝对 CartesianMotion 异步更新，中间目标到达后保持，末次改为有限运动。任务末次、显式停止与故障中断是不同路径。

## 3. Franky 0.9.1 连续性

[版本门禁](../../src/panda_deployment/franky_sdk.py#L20-L49)及[连接入口](../../src/panda_deployment/franky_motion.py#L488-L499)要求 Python 3.8、franky-panda 0.9.1、libfranka 0.9.2。此前 OptiPlex 的 ldd 确认了 0.9.2，曾通过该门禁进入实机预览。本次核对 v0.9.1 源码，未重新读取现场安装包或验证二进制与上游逐字一致。

|时间点|位置|速度和加速度|
|---|---|---|
|新会话|无上一指令时取 O_T_EE_c|O_dP_EE_c、O_ddP_EE_c|
|同流异步替换|优先取 previous_command|再次读取机器人返回的指令导数，转到新的局部参考系|
|同一运动内部|Ruckig 输出回填输入|同步回填速度、加速度|

依据为 [MotionGenerator](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/motion_generator.cpp#L23-L65)、[CartesianWaypointMotion](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/cartesian_waypoint_motion.cpp#L19-L82) 和 [WaypointMotion](https://github.com/TimSchneider42/franky/blob/v0.9.1/include/franky/motion/waypoint_motion.hpp#L94-L129)。因此不会按 8 Hz 强制归零，但新规划初值与上一条理想轨迹末样本可能因滤波、时延和指令跟踪而不同。测量值用于策略重定目标，规划器初值来自指令侧。

[FER 接口规范](https://frankarobotics.github.io/docs/robot_specifications.html)给出的平移速度、加速度和 Jerk 边界为 1.7、13、6500（SI），还须满足关节及初末条件。[Franky 内部轴限](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/cartesian_waypoint_motion.cpp#L116-L134)为 0.4×1.7、0.4²×10、0.4³×6500，其中加速度使用肘部常数 10。[因子与同步方式](https://github.com/TimSchneider42/franky/blob/v0.9.1/include/franky/motion/waypoint_motion.hpp#L160-L179)进一步约束规划。以下各组只在该平移参考范围内比较，未验证关节、负载或现场许可。

## 4. 离线结果

复用 Phase 3C 独立 Ruckig 0.6.5。三轴、固定姿态、理想反馈 M=C，每 125 ms 重定目标，目标末速度与加速度为零，1 ms 采样。每次承接规划位置、速度、加速度。未模拟姿态、肘部、物理跟踪、通信、监督中断或策略推理。表中滞后是周期末目标到规划位置的距离，无法从该试验测出实机 M−C 跟踪误差或任务成功率。

### 静止首周期及连续同向

|配置|单轴 v/a/j 上限 SI|20 mm 首步 / 滞后 mm|34.641 mm 对角首步 / 滞后 mm|单轴第8步 mm|连续1秒累计 mm|首目标不更新时到达 ms|
|---|---|---|---|---:|---:|---:|
|现场历史|0.005774 / 0.014434 / 0.144338|0.047 / 19.953|0.081 / 34.560|0.722|4.330|3964.1|
|旧 MA 0.05|0.034 / 0.080 / 20.8|0.606 / 19.394|1.050 / 33.591|4.250|26.710|1017.1|
|SDK 默认参考|0.68 / 1.6 / 416|11.909 / 8.091|20.626 / 14.015|17.292|133.133|227.5|

|单轴首步|峰速 m/s|峰加速度 m/s²|峰 Jerk m/s³|仅非零初速时位移 mm|仅非零初加速度时位移 mm|
|---|---:|---:|---:|---:|---:|
|现场历史|0.001083|0.014434|0.144338|0.407|0.093|
|旧 MA 0.05|0.009846|0.080|20.8|2.731|0.620|
|SDK 默认参考|0.175821|1.600|416|30.381|12.138|

非零初值分别取该组单轴上限的 50%，用于独立敏感性测试。SDK 初速 0.34 m/s 时周期末已越过目标 10.381 mm。真实连续更新还包括同时非零的导数，例如 SDK 首步末速度 0.16090 m/s、加速度 −1.6 m/s²。

**单因素对照**　只将现场速度上限换成 SDK 基准，首步仍为 0.04661 mm，第八步变为 1.601 mm。反过来从 SDK 基准只降低速度、加速度或 Jerk 至现场对应值，首步分别为 0.700、0.113、0.047 mm。现场 Jerk 需要约 100 ms 才能将加速度从零推到上限，启动主要受 Jerk 和加速度影响。持续同向后速度上限主导。各因素相互作用，差值不可相加。

### 反向、零动作与停止

从连续 8 次 +X 满幅后的同一状态分别分支，之后保持新目标不再刷新。反向延迟为首次采到负 X 速度的时间，前冲为相对切换位置沿原方向的最大位移。回稳时间是规划回到切换位置且末速度、加速度为零的理论时长。

|配置|反向首周期有符号位移 mm|反向延迟 ms|反向前冲 mm|零动作前冲 mm / 回稳 ms|受控停止前冲 mm / 回稳 ms|
|---|---:|---:|---:|---:|---:|
|现场历史|+0.675|451|1.437|1.437 / 1140.3|0.020 / 15.6|
|旧 MA 0.05|+3.644|427|7.290|7.290 / 1032.6|0.426 / 58.0|
|SDK 默认参考|−0.866|59|2.707|2.707 / 142.5|2.707 / 142.5|

- 初态不同会改变排序。只走一个周期就反向时，三组延迟依次为 276、131、101 ms。SDK 三轴同时从满幅正向切至满幅反向，目标间隙从 34.641 增至峰值 **48.654 mm**，125 ms 时仍有 47.826 mm。即使 M=C，沿用 45 mm 活动目标阈值也有触发风险。若保留原 10 mm/s 监督，快速参考组还可能更早中断。该对照没有预测现场实际停机次序。
- 静止零动作均无位移。运动中一次零动作将目标重设为最新测量位置，连续发零会再次重定位，不能当作停机。正常末次动作仍以任务因子到达最后目标。
- [中断分支](../../scripts/panda_hardware_controller.py#L554-L574)只有未结束且无故障的流式中断才尝试 [CartesianPoseStopMotion](../../src/panda_deployment/franky_motion.py#L436-L460)。Franky [停止定义](https://github.com/TimSchneider42/franky/blob/v0.9.1/include/franky/motion/stop_motion.hpp#L30-L39)采用相对单位位姿和 [MAX_DYNAMICS](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/relative_dynamics_factor.cpp#L29-L33)，覆盖常规因子。模型据此使用 SDK 基准和 TimeIfNecessary。故障 StopMove、反射停止、通信延迟和静止确认没有建模。**表中距离不能用作现场安全净空或急停距离。**

## 5. 建议与验证边界

1. 先为 20 mm 模型独立核对尺度、TCP、工作区、姿态及初始状态，尤其核实实际 Robotiq、工具变换和负载与控制柜设置一致。之前出现过 cartesian_reflex 和未确认停止，本研究无法确定原因。
2. 现场版本可通过现有 franky_sdk.check_sdk() 离线复核。应记录每次新目标前后的时间戳、M、C、目标、O_dP_EE_c、O_ddP_EE_c 和控制周期分布，核对首次启动和同流替换的差异。只有现场轨迹才能判断实际速度估算噪声、跟踪误差、物理前冲及停止确认时间。
3. 后续联合评估 v/a/j、反向和制动余量，保留独立实测监督；建议将规划与实测速度参数的审批分开。验收同时看目标是否完整、周期响应、误差、保护触发和任务成功率。现场数据不足以选定新参数，本次不改控制代码、阈值或训练契约。

## 6. 复现及验证

按 [Phase 3C README](../../offline_experiments/franky_dynamics/README.md) 准备校验过的 Ruckig 源目录 T。从部署仓库根执行：

```bash
D=offline_experiments/phase6c
g++ -std=c++17 -O2 -I"$T/include" "$D/probe.cpp" \
  "$T"/src/{brake,position-step1,position-step2,velocity-step1,velocity-step2}.cpp -o "$T/phase6c"
"$T/phase6c" > "$T/phase6c.csv"
cmp "$T/phase6c.csv" "$D/results.csv"
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src:. PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider \
  tests/test_action_adapter.py tests/test_reach_supervision.py tests/test_controller_configuration.py
```

- 7 组 × 19 行，同行序列存在共享初态，非独立样本。CSV 的 axis_* 是单轴上限，peak_* 是前 125 ms 合量峰值，Jerk 取每毫秒加速度差商。dx_mm 为 X 有符号净位移。hold_ms 表示持续持有目标的规划时长。反向及零位移分支延长至至少轨迹结束，forward_mm 是 X 前冲，path_mm 是累计路径，negative_v_ms 为 −1 表示未出现负向速度。peak_gap_mm 对正向只取前 125 ms，其余按延长区间。
- 复用 Phase 3C 静态库并从校验过的归档重编，结果逐字节一致。探针检查初态衔接、逐轴导数界和回稳终态。旧版 Ruckig 在 GCC 13 优化编译时有模板及数组边界警告，另用 ASan/UBSan 复跑本组样本无报错，输出一致。沙箱不支持 LeakSanitizer，未检查泄漏。相关离线测试 101 项通过。
