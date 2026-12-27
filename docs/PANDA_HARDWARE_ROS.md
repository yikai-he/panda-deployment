# Lab-v3 双机 ROS 与动作授权

现场接线、上电、碰撞设置和工具检查见[实机操作](REAL_DEPLOYMENT_CN.md)。同一时间只有一个客户端可以占用 FCI。

## 双机只读状态验收

Opti 使用[单次状态采集](DAILY_STARTUP.md#2-验证状态流)。这条命令不会启动常驻 ROS 发布者。4090 的 `configs/local/lab.env` 必须使用同一 Master、本机 `ROS_IP`、`ROS_STATE_TOPIC=/panda_hardware/state` 和当前用户私有的 `ROS_STATE_DIR`。

### 同一 Master 上读取 Robotiq 反馈

按[夹爪检查](REAL_DEPLOYMENT_CN.md#2-optiplex-环境与夹爪)确认开度和状态持续更新。固定闭爪任务检查闭合反馈，动态任务核实 TCP 表与夹爪限位。

### 启动与授权

使用[五任务入口](LAB_V3_TASKS_CN.md#五个-expert-共用的启动入口)。控制器完成夹爪与 Home 准备后发布状态，策略端管理本轮 Reader 和动作发送。请勿同时启动旧 Reader 或第二个策略实例。核对 setup.png 和任务 READY 后再在 Opti 单独授权。

## 停止与异常

遇险按现场急停流程处置。控制器运行后使用 `./scripts/lab button stop` 请求软件停止，并核实停稳回执。该命令不能停止启动准备或独立回零。详见[停止与交接](REAL_DEPLOYMENT_CN.md#7-停止与交接)。
