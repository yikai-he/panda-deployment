# 实验室日常启动

以下以 Button 为例。两端在同一部署分支的仓库根目录核对 `git status -sb` 和 `git log -1 --oneline`。首次部署看[双机同步](GITHUB_SYNC.md)、[标定](LAB_SETUP_CN.md)和[现场准备](REAL_DEPLOYMENT_CN.md)。切换版本前先停稳并退出旧进程。

## 1. 离线核对

4090 在 metaworld 环境检查现场文件与权重。

```bash
./scripts/lab button check
./scripts/panda_policy --task button
./scripts/lab window_close check
./scripts/panda_policy --task window_close
```

Opti 核对修补版 SDK 和各任务的绝对目标。Button 使用固定配置，不需要设置试验变量。

```bash
./scripts/panda_reset --cartesian-home --task button --check-sdk
./scripts/panda_reset --cartesian-home --task window_close --check-sdk
./scripts/panda_wrist_zero --check-sdk
```

## 2. 验证状态流

Opti 保持 ROS Master 和夹爪驱动在线，退出旧控制器，确认独占 FCI。配置 `configs/local/opti.env` 中的 `ROS_MASTER_URI`、`ROS_IP`、`PANDA_ROBOT_ADDRESS`。使用本机已核实的地址。

```bash
./scripts/lab button gripper
./scripts/lab button controller --state-only
```

第二条命令只采集 101 帧后退出。检查 Idle、当前错误、接触、采样连续性、位置与姿态。Button 使用 0°、闭爪。独立回零仍要求空载张开，完成后应重新检查任务端点。关窗使用 +90°、张开。检查失败时先排查原因。

## 3. 无运动诊断

使用上一步保存的文件离线检查。在下列命令中替换记录路径。诊断不授予运动权限。

```bash
/usr/bin/python3 -B scripts/controller_state_test.py button --diagnose outputs/controller_state_记录号.jsonl
```

## 4. 新权重首次现场复核

六个实机任务的[自动初始化与单轮预授权](LAB_V3_TASKS_CN.md#自动初始化与单轮预授权)可合并到 Opti 控制器命令，追加 `--auto-init --when-ready`。看到 Waiting 提示后再启动 4090 策略，无需另开终端运行 run。

每次只检查一项。关窗时把第 2 节命令中的 `button` 换为 `window_close`。确认状态流、任务端点和现场条件后，按[控制器准备流程](LAB_V3_TASKS_CN.md#六个-expert-共用的启动入口)启动所选任务。准备阶段可能实际开合夹爪、转腕和回位，须先检查路径、线缆、工装、负载、碰撞设置和物理急停。以下检查要求控制器保持 disarmed、Idle，退出旧策略与预授权进程。

- Window Open Push V3 在 4090 运行 `./scripts/lab window_open review`。按[开窗采集步骤](WINDOW_OPEN_CN.md)保持全关，核对单点采集结果、Base +X 方向及目标。
- Window Close Push V3 在 4090 运行 `./scripts/lab window_close review`。按[关窗采集步骤](WINDOW_CLOSE_CN.md)预先沿 Base −X 打开 80 mm，采一组 10 帧。核对 setup.png 和 review.json，关窗方向为 Base +X。该命令不发送动作。
- Button R8 在 Opti 第二终端运行 `./scripts/lab button run --preview-ready`，看到等待提示后，60 秒内在 4090 运行 `PANDA_VIDEO=overlay ./scripts/lab button policy`。核对 `No authorization sent` 和 setup.png，退出策略。仿真留出集有 93/100 局达到 25 mm 过压阈值。激活判定为 15 mm，程序没有按压深度保护。接触前须单独评估行程和受力。
- 首测记录两端提交、控制器会话和输出目录。此前有 576 ms 决策间隔触发 500 ms 看门狗，READY 通过不能验证运动中持续出帧或停车表现。出现超时、反射或停稳未确认时停止测试并保留两端日志。

## 5. 已验收任务的正式评估

按[六任务启动流程](LAB_V3_TASKS_CN.md#六个-expert-共用的启动入口)在 Opti 启动控制器、4090 启动策略，最后在 Opti 独立授权。控制器准备阶段可能移动夹爪和机械臂。只需回零时看[独立回零](LAB_V3_TASKS_CN.md#button-固定转腕与独立回零)，不要同时启动控制器。停机和异常见[交接流程](REAL_DEPLOYMENT_CN.md#7-停止与交接)。
