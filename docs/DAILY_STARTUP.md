# 实验室日常启动

六个实机任务均采用**启动即自动初始化**。已通过停车和自动启动验收的任务可用[两终端 READY 自动启动](LAB_V3_TASKS_CN.md#自动初始化与单轮预授权)。下文说明预演及手动授权模式。以下命令以 `button` 为例，整轮在两台机器上使用同一任务名。先看[任务表与摆放条件](LAB_V3_TASKS_CN.md#六个-expert-共用的启动入口)。`push_cube` 仅供离线检查。

> **先确认如何停止。** 遇险按实验室物理急停流程处置。准备夹爪、回位或转腕时，ROS 控制器尚未运行，`lab TASK stop` 无法停止这些动作，启动终端 Ctrl+C 只能请求中止。控制器运行后的软件停止和回执见[停止与交接](#6-停止与交接)。关闭画面不会停止机械臂。

首次部署依次核对[双机同步](GITHUB_SYNC.md)、[环境与标定](LAB_SETUP_CN.md)、[现场准备](REAL_DEPLOYMENT_CN.md)和 [Opti 原生制动模块](../native/final_brake/README.md)。此前发生过非预期多关节运动和[末步停车失败](FINAL_STOP_AUDIT_CN.md)。请按现场复核结果决定能否进入运动阶段。

## 1. 离线核对

确认上一轮已停稳，退出旧控制器、策略、Reader 和预授权进程。在两台机器的仓库根目录核对 `git status -sb` 和 `git rev-parse HEAD`。确认代码一致、现场改动已核实。以下命令均不连接设备。

**4090 · metaworld 环境**　检查本机现场配置、模型和策略。核对权重路径与任务名。

```bash
./scripts/lab button check
./scripts/panda_policy --task button
```

**Opti · 系统 Python**　核对控制参数、修补版 Franky 及该任务的绝对目标。

```bash
/usr/bin/python3 -B scripts/lab_setup.py check --role controller --task button
./scripts/panda_reset --cartesian-home --task button --check-sdk
```

## 2. 验证状态流

**Opti**　保持 ROS Master 和夹爪驱动在线，确认 FCI 独占。核对 `configs/local/opti.env` 中的 `ROS_MASTER_URI`、`ROS_IP`、`PANDA_ROBOT_ADDRESS`。下面两条命令读取硬件状态，不发送运动指令。

```bash
./scripts/lab button gripper
./scripts/lab button controller --state-only
```

第二条命令采集 10 帧，保存 JSONL 后退出。核对 Idle、错误、接触、位置与姿态。采样缺口记入 `gaps_after_index_ms`，不单独阻止启动。启动判定允许各关节速度达到 0.1 rad/s，现场仍需确认机械臂已静止。它不持续发布 ROS 状态。`home_action` 仅描述采样对应的动作，不验证路径或夹爪。需要复查时将下列路径换成终端显示的实际文件。

```bash
/usr/bin/python3 -B scripts/controller_state_test.py button --diagnose outputs/controller_state_记录号.jsonl
```

## 3. 准备控制器

**从此步开始可能实际运动。** 先核实空载夹爪、工具、负载、碰撞设置、工装、线缆、全程净空、制动距离和物理急停，人员离开工作区。检查异常时停止测试。Button 使用闭爪和 0°，两项窗口任务使用张开和 +90°。单独执行[腕部回零](LAB_V3_TASKS_CN.md#button-固定转腕与独立回零)另有空载张开要求，不能与控制器同时运行。

**Opti 终端 A**　运行命令即确认已核验[夹爪端点和任务 Home](LAB_V3_TASKS_CN.md#控制器启动时的任务-home)及整条路径。保持前台。通过状态及 SDK 检查后，可能立即激活并全行程开合夹爪、回位或转腕，期间不会再提示输入。以下命令不含 `--when-ready`，确认控制器已启动、保持 disarmed 和 Idle 后，再选择下方流程。

```bash
./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings
```

## 4. 新权重首次现场复核

仅在没有其他发送端、授权或自动等待进程时进行。**本节不授权策略运动。** 复核结束后退出策略，不接着执行第 5 节的授权命令。

- **Button 或其他任务的 READY 预演**　Opti 终端 B 运行 `./scripts/lab button run --preview-ready`，看到等待提示后，在 4090 启动 `PANDA_VIDEO=overlay ./scripts/lab button policy`。核对 `No authorization sent`、`setup.png` 和 `setup.json`。Button R8 仿真留出集有 93/100 局达到 25 mm 过压阈值。15 mm 激活判据不提供按压深度保护，接触前须单独评估行程和受力。
- **窗口首步复核**　[开窗](WINDOW_OPEN_CN.md)保持全关，在 4090 运行 `./scripts/lab window_open review`。[关窗](WINDOW_CLOSE_CN.md)从全关沿 Base −X 打开 80 mm，运行 `./scripts/lab window_close review`。每次只检查一项，取 10 帧核对起点、目标和 `review.json`。此时不要启动 policy 或 run。

记录两端提交、控制器会话和输出目录。此前有 576 ms 决策间隔触发 500 ms 看门狗，READY 通过不能验证运动中持续出帧或停车表现。

## 5. 已验收任务的正式评估

仅用于现场已验收的任务。确认第 3 节控制器处于 disarmed、Idle，没有等待中的预授权。

1. **4090** 运行 `./scripts/lab button policy`。核对本轮 `setup.png`、摆放、目标、跟踪状态和任务 READY。就绪撤销或提示异常时不要授权。
2. **Opti 终端 B** 现场确认后运行 `./scripts/lab button run --reviewed-home`，授权一轮。运行中重新注册可能暂停后自动续跑，人员保持在工作区外。

默认最多接纳 200 步，首次确认成功后最多再接纳 10 步。固定 200 步实验在启动策略时设置 `PANDA_FIXED_HORIZON=1`。两种模式分开统计，详见[步数和终态](LAB_V3_TASKS_CN.md#实机步数上限与固定时域评估)。

[自动初始化与单轮预授权](LAB_V3_TASKS_CN.md#自动初始化与单轮预授权)是另一路径。仅在停车和自动启动均完成现场验收后使用，不与本页的手动授权或预演混用。

## 6. 停止与交接

- **控制器已运行**　同一用户在 Opti 另一终端执行 `./scripts/lab button stop`，向本机当前控制器请求软件停止。发送成功不等于已停稳。准备阶段和独立回零不受此命令控制。
- **正常结束**　核对停稳回执、Idle 和现场静止状态，保持相机与 Reader 工作直至终态记录完成。检查 `outputs/<任务>_real_<id>/` 下的 `summary.txt`、`episode.json` 和 `execution.jsonl`，核对 `step_limit`、`executed_steps` 和 `evaluation_complete`。
- **异常**　出现超时、反射、故障或 `STOP UNCONFIRMED` 时按[现场停机与交接流程](REAL_DEPLOYMENT_CN.md#7-停止与交接)处理，保留两端日志，不自动重试。
