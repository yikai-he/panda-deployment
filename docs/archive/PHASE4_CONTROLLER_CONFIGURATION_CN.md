# Phase 4A / 4B｜控制器参数职责与 Franky 动力学配置

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../DAILY_STARTUP.md)。

## 1. 目的与边界

以 main 分支 1d31638 上已有 Phase 1–3C 的工作树为基线。为共享阈值明确用途，让所有 CartesianMotion 使用同一份已解析参数。原有 JSON、YAML、命令行、启动脚本及 ROS 协议保持兼容。没有新增可调参数或 Franky 默认动力学执行模式。

## 2. 模块职责及数据流

1. [franky_motion.py](../../src/panda_deployment/franky_motion.py) 的 Limits.load 解析现场 JSON，保留工作空间、碰撞阈值、预览容差、超时及状态时效校验。ResolvedDynamics.parse 处理动力学来源、字段及历史上限。预览和时效校验后再检查因子范围，保持多项无效时的报错顺序。
2. [控制器](../../scripts/panda_hardware_controller.py) 在任务开始前计算 Push 目标增量预算。ActionAdapter 继续处理动作参考、积分、裁剪和接纳。控制器负责授权、监督、异步提交、完成及停止。手动入口、单次执行、流式 Push/Reach、最终动作和 Reset 仍走 make_motion。
3. [episode_reset.py](../../src/panda_deployment/episode_reset.py) 从同一份 Limits 派生分段预算。外部验证请求通过 validator_limits 明确列出原有 11 个字段，避免内部结构变更影响请求或摘要。静态和动态预览直接使用控制器持有的限制。
4. [diagnostics.py](../../src/panda_deployment/diagnostics.py) 复用原有几何计算和结束摘要。保留配置、因子及实测速度字段，新增 theoretical_planner_axis_limits_si，依次记录全局因子为 1 时的单轴理论速度、加速度和 Jerk。无新增硬件读取或逐周期写入。

## 3. 共享参数的内部语义

M 为实测 EE，C 为指令 EE，T 按上下文为候选或活动目标。令 L 为 max_step_m，V 为解析后 max_speed_m_s。内部只读角色均由原始值派生，配置文件不能单独覆盖这些角色。

|原始值|内部角色|用途及不变条件|
|---|---|---|
|L|initial_displacement_limit_m|初始授权范围和授权后的起点漂移|
|L|motion_displacement_limit_m|非流式运动相对起点位移及手动位移|
|L|translation_budget_m(limits)|规划间距 ‖T−C‖ 加跟踪误差 ‖M−C‖ 不超过 L|
|L|tracking_error_limit_m|Reach 流式运行期间 ‖M−C‖ 不超过 L|
|L|target_error_limit_m|活动目标误差 ‖M−T‖ 及提交失败原因映射|
|L|reset_entry_limit_m|静态 Reset 入口容差在 (0,L]，落点容差仍单独处理|
|L|reset_segment_limit_m|动态分段上限 L/2，初始间隙 g≥L 拒绝，首段保留 (L−g)/2 规则|
|V|dynamics.velocity_m_s|配置合量，作为规划换算输入|
|V|task_target_speed_m_s、push_increment_m|仅流式 Push 按 (V/√3) × round(10⁹/hz) / 10⁹ 计算目标增量上限|
|V|measured_velocity_limit_m_s(limits)|实测线速度估计的合量阈值 V，不进行单轴换算|

## 4. 动力学来源与换算

|来源|选择和验证|换算分母基准，依次为 m/s、m/s²、m/s³|
|---|---|---|
|legacy|未提供批准对象且允许旧配置。默认及封顶为 0.005、0.025、0.25|1.7、13、6500|
|first_move|首动诊断沿用 legacy，忽略批准对象。步长默认及封顶 2 mm，超时默认及封顶 5 s|1.7、13、6500|
|approved_dynamics|非首动且批准对象存在，三项必须完整、有限、正数。Reach 执行必须显式提供|0.68、1.6、416|

存在 safety 时从该对象取步长、legacy 速度及 approved_dynamics，其他情况下从根对象取。legacy 加速度和 Jerk 始终读取根对象。普通执行的步长必填。缺失或错误的批准字段不会回退。

对每个配置合量 x 和对应基准 b，按原顺序计算 f = x / (b × √3)，要求 0 < f ≤ 1。三个因子在加载时计算并缓存，make_motion 仅向 SDK 传递一次。理论单轴上限始终为 f 乘以 [Franky 0.9.1 单轴规划基准](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/cartesian_waypoint_motion.cpp#L116-L134)。legacy 的历史分母差异仍会影响结果。

## 5. 等价验证

- 相关原测试重构前后均为 351 项通过。其中 65 条冻结轨迹与 controller_1d31638.json 完全一致，SHA-256 为 `a25096362aa40f3d211c706ffd5c941dd68fb9c836e956614d4d665b619fd1ee`。
- 对重构前工作树与新实现做 216 组加载对照。69 组成功、147 组拒绝。比较配置字段、模拟 Motion 参数与调用顺序、目标推进速度、异常类型及文本，结果一致。
- [新增测试](../../tests/test_controller_configuration.py) 21 项，含首动、上下限、非法数值、错误优先级、实测速度和两个完整动态 Reset 请求摘要。最终相关测试共 372 项通过。CPython 3.8.20 独立完成控制器与手动入口导入、语法编译和新增 21 项测试。完整相关套件运行于 Python 3.12.3。
- 使用项目根目录执行以下离线回归。测试使用模拟 SDK 和 ROS，不连接实机。

```bash
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=src:. \
python3 -m pytest -p no:cacheprovider -q tests/test_{controller_replay,panda_first_move,franky_backend_ros,action_adapter,episode_reset,franky_readonly,lab_startup,controller_configuration}.py
```

按 Phase 2 的九个生产文件加 panda_cartesian_move.py、franky_sdk.py 统计，物理行数 3878 → 3947，控制器 1855 → 1852，run_controller 含回调的 AST 跨度 421 → 419。净增 69 行，主要用于不可变配置、具名预算和明确的外部序列化边界。原有因子公式和 SDK 构造各一处，重构后仍各一处。

## 6. 未改变的行为及后续问题

保持动作尺度、位置准入、Push 限幅、速度监督、工作空间、碰撞及故障处理、授权和时序、运动完成、停止确认、夹爪及 Reset 行为。未重新运行 Phase 3 实验，也未验证现场设备、实时性能或实际运动轨迹。今后可独立研究授权范围、跟踪容差、目标距离、目标推进与规划动力学的关系，当前仍使用原始同源阈值。
