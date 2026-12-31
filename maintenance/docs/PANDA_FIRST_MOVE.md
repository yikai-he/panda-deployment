# Panda 单步平移诊断（历史）

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

判定目标是机械臂按指定方向完成一次可辨认的低速平移。单步入口独立运行，使用 Franky
0.9.1 和 libfranka 0.9.2。输入是 **Robot Base** 下的单轴毫米位移。参考官方单次
`CartesianMotion` 的用法，以 SDK 的上一命令位姿为起点，保留其姿态，并构造基座下的
绝对目标。官方示例中的 `Relative` 使用 EE 轴。
[Franky 0.9.1 Python 示例](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/README.md#L186-L199)
· [Franky 单步轨迹起点](https://github.com/timschneider42/franky/blob/5333929ee51cf27d54803399166aaa0ddbc75fd3/src/motion/cartesian_waypoint_motion.cpp#L19-L35)

## 当前可用范围

本页保留早期单轴平移诊断的坐标约定。`maintenance/panda_first_move.py` 和 `maintenance/panda_cartesian_move.py` 只用于离线预览和模拟回归。当前 FCI 入口拒绝这些脚本的独立硬件连接。旧手动执行流程已停用。

- 预览参数参见 `python3 maintenance/panda_first_move.py --help` 和[控制参数](../../docs/CONTROLLER_CONFIGURATION_CN.md)。
- 当前实机操作见[六任务启动流程](../../docs/LAB_TASKS_CN.md#六个-expert-共用的启动入口)。
