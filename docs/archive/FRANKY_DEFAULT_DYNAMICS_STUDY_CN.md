# Phase 3C｜Franky 默认动力学与 SAC 控制兼容性

> 文中以路径标注的历史实验结果或旧模型未随仓库提供。

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../DAILY_STARTUP.md)。

**结论**　Reach 的首步冲突发生在规划前。Push 在规划前就已把平均请求从 4.447 mm 缩至 0.244 mm。仅换成默认动力学，能让规划器更快到达这些小目标，无法恢复目标路程。原始大目标对动力学又非常敏感，因此需要分别评估目标生成、轨迹响应和准入监督。

[复现及数据字典](../../offline_experiments/franky_dynamics/README.md) · 逐场景结果（`../../offline_experiments/franky_dynamics/results/reference01`） · [Phase 3B 报告](POLICY_SUPERVISION_STUDY_CN.md)

## 1. 数据与动力学配置

A 直接读取 Phase 3B 的 study01 配置、目标与首次停止记录。B 使用 [Franky v0.9.1 锁定的 Ruckig 0.6.5](https://github.com/pantor/ruckig/tree/3d25a80f7382da5b1bb0b65202a3ff5eb2ec211c) 独立计算默认参考，另用 A 的参数做配对规划。C 读取原始 ManiSkill 和 MJX 轨迹。每项 100 个独立测试场景，沿用行号整除 20 选择评估种子。没有重新采集、训练或闭环推理。

### 表 1　动力学配置比较

|参数|Phase 3B 合成配置|Franky 默认规划基准|原始仿真配置|物理含义|
|---|---|---|---|---|
|速度 m/s|合量 0.010，单轴 0.005774|单轴 0.68|原生 IK/关节控制|轨迹速度上限|
|加速度 m/s²|合量 0.025，单轴 0.014434|单轴 1.6|无同义 Ruckig 输入|速度变化上限|
|Jerk m/s³|合量 0.25，单轴 0.144338|单轴 416|无同义 Ruckig 输入|加速度变化上限|
|目标位置预算|20 mm|无同义统一距离限制，B 保留 A 的判定|原生目标盒|授权、提交及运行监督|
|策略更新|Reach 8 Hz，Push 20 Hz|同一目标时序，规划采样基准 1 ms|物理频率分别 96、400 Hz|目标周期不同于实时周期|

[Franky 规划器源码 116–134 行](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/cartesian_waypoint_motion.cpp#L116-L134) 已包含内部缩放。[Robot 和 Motion 默认因子](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L837-L925)及 [Waypoint 因子](https://github.com/TimSchneider42/franky/blob/v0.9.1/include/franky/motion/waypoint_motion.hpp#L164-L176) 均为 1，分量相乘。A 的合量按项目公式除以 √3。B 单轴上限约为 A 的 **117.8、110.9、2882.1 倍**，不能据此推算实测速度倍数。

仅规划固定姿态的三个平移轴，时间同步、静止起步、目标速度和加速度为零。每次更新继承上一段的规划位置、速度和加速度。真实 Franky 还读取[机器人指令状态](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/cartesian_waypoint_motion.cpp#L19-L35)。本模型不含姿态、肘部、libfranka 滤波限速、机器人动力学或通信时延。真实实验室配置未知。

## 2. Reach 首个 125 ms

### 表 2　100 个首步均值

|指标|Original ManiSkill|Phase 3B 条件|Franky Default Reference|
|---|---:|---:|---:|
|SAC 请求位移|115.737 mm|115.737 mm|115.737 mm|
|目标距起点|115.737 mm|115.737 mm|115.737 mm|
|首周期位移|实测 82.735 mm|反事实规划 0.078 mm|反事实规划 16.800 mm|
|20 mm 位置预算超限|无该检查|100/100|100/100|
|目标保持不变的完整规划时长|无同义量|17.601 s|0.501 s|

A 列的规划量为本次补算。完整合成空间中，100 个起点均因 Base Y 略小于 0 在提交前停止。单独看距离，首步目标最小 99.30 mm，全部超过 20 mm。此时 M=C，共享预算直接等于目标距离。所有后续规划均为反事实，不能计为已执行。默认规划首周期有 92 个场景位移不超过 20 mm，仍然全部目标超限。

在请求约 100 mm 的子集（90–110 mm，37 个场景）中，平均请求 **104.92 mm**。ManiSkill 移动 **75.66 mm**，默认规划移动 **14.47 mm**，分别距请求幅度差 29.26 和 90.45 mm。逐场景记录（`../../offline_experiments/franky_dynamics/results/reference01/reach.csv`）

Reach 首步目标与周期位移（`../../offline_experiments/franky_dynamics/results/reference01/figures/01_reach.png`）

两套动力学的首周期轨迹，纵轴不同（`../../offline_experiments/franky_dynamics/results/reference01/figures/02_response.png`）

## 3. Push 的目标推进与规划响应

### 表 3　100 条固定序列，每条 200 步、10 秒

|指标|Original MJX|Phase 3B 条件|Franky Default Reference|
|---|---:|---:|---:|
|平均 SAC 请求增量|4.447 mm|4.447 mm|4.447 mm|
|平均目标增量|4.013 mm|0.244 mm|0.244 mm|
|部署速度限幅率|无此环节|82.655%|82.655%|
|每回合累计目标路程|802.64 mm|48.81 mm|48.81 mm|
|目标路程 / 秒|80.26 mm/s|4.88 mm/s|4.88 mm/s|
|提交时目标到规划位置间距|指令量未知|1.067 mm|0.244 mm|
|周期末规划剩余间距|指令量未知|0.924 mm|约 0 mm|
|首个 50 ms 位移|实测 3.538 mm|规划 0.005 mm|规划 0.289 mm|
|每周期平均位移|实测 3.895 mm|规划 0.173 mm|规划 0.244 mm|

原始请求相对上一仿真目标累加，未裁剪请求路程均值 889.39 mm。MJX 训练盒裁剪后为 802.64 mm。原生目标与动作前实测位置相距 15.924 mm，不能当作 Franky 跟踪误差。A/B 采用相同的已适配目标，名义每步上限 0.289 mm，200 步理论最多 **57.74 mm**。该值限制累计目标路程，不直接限制方块位移。B 最长小目标规划时间仅 30.99 ms，仍无法改变 48.81 mm 的目标路程。

**交叉对照**　改用原始 MJX 目标序列时，自定义 / 默认规划的提交间距为 156.97 / 5.81 mm，周期末剩余 156.64 / 1.94 mm，首周期规划移动 0.005 / 2.632 mm。即使平均周期位移接近（默认 3.917、MJX 实测 3.895 mm），起步和逐步响应仍有差异。所有组沿用固定目标，包含停止后的反事实部分。

Push 目标来源与规划动力学交叉对照（`../../offline_experiments/franky_dynamics/results/reference01/figures/03_push.png`）

**首次事件与跟踪误差**　A 原始完整空间记录中，59 个场景提交时路径越界，平均第 1.034 步、0.0017 s。其余 41 个在提交前因活动目标误差中止，平均第 5.854 步、0.243 s。B 保留这份原始判定，不将原始仿真 M 与新规划 C 的差当作跟踪误差。

另做理想跟随位置探针，显式假设 M=C，跟踪误差为 0，实机值未知。沿用 Phase 3B 的授权、空间、活动目标与共享预算检查。两套动力学跟随适配目标时各有 81 个场景空间拒绝，事件均值第 9.025 步、0.401 s，19 个未停。单看距离两组均无拒绝。换成原生目标，单看距离时自定义组 100 个场景超限，默认组 3 个。未停按右删失处理。该探针只覆盖位置条件，其他保护仍保留原设计，未模拟实测速率、接触、故障或时序判定。场景及事件明细（`../../offline_experiments/franky_dynamics/results/reference01/push.csv`）

Phase 3B 的配对闭环只加入增量限幅就从 32/100 成功降至 0/100，因此该限幅足以解释那组对照的下降。对于未限幅目标，自定义规划响应也可能形成瓶颈。此次固定回放未估计默认动力学的任务成功率。

## 4. 职责与最小架构建议

### 表 4　功能职责

|功能|当前项目|Franky 是否已提供|独立作用|建议|
|---|---|---|---|---|
|Maximum Step|授权、共享预算、活动目标、单次范围|无等价统一阈值|有|按物理含义分别记录|
|Maximum Velocity|规划换算、Push 推进、实测速率监督|规划部分|有|分清目标、指令与测量速度|
|Maximum Acceleration|实验合量配置和换算|有|实验边界|统一换算入口|
|Maximum Jerk|实验合量配置和换算|有|实验边界|交由规划器生成轨迹|
|Push Delta Clipping|累计前改变增量|无策略级等价功能|有|显式记录请求和适配目标|
|Cartesian Trajectory Generation|提交异步绝对目标|有|无需重复规划|复用 Franky|
|Tracking Error Supervision|共享预算及 Reach 的 M−C 监督|无同义阈值|有|与目标剩余距离分开|
|Workspace Boundary|实验空间、状态和路径检查|无同义边界|有|独立保留|

[位置检查](../../src/panda_deployment/franky_motion.py#L136-L151) 使用 ‖T−C‖+‖M−C‖，另有起点授权与[运行中监督](../../scripts/panda_hardware_controller.py#L456-L479)。非流式运动还检查相对起点的位移。首动诊断保留 2 mm 默认及上限，普通任务明确读取 max_step_m，研究使用 20 mm。Reset 也据此分段。轨迹平滑不能替代这些职责，流式任务也没有据此设置统一累计路程上限。

**最小建议**　保持现有保护及参数不变，将目标适配、任务准入与运行监督、Franky 动力学换算明确为三个职责，统一记录原始目标、适配目标、已接纳目标和指令状态。Franky 可承担连续规划。证据支持精简职责和重复换算，不能支持放宽保护。OptiPlex 7040 实际参数、有效全局因子、同步 M/C/T、真实跟踪偏差、接触响应及闭环成功率仍需现场核验。本轮未实施架构变更。
