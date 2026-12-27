# 实验室日常启动

以下以 Button 为例。两端在同一部署分支的仓库根目录核对 `git status -sb` 和 `git log -1 --oneline`。首次部署看[双机同步](GITHUB_SYNC.md)、[标定](LAB_SETUP_CN.md)和[现场准备](REAL_DEPLOYMENT_CN.md)。切换版本前先停稳并退出旧进程。

## 1. 离线核对

4090 在 metaworld 环境检查现场文件与权重。

```bash
./scripts/lab button check
./scripts/panda_policy --task button
```

Opti 核对修补版 SDK 和两个方向的绝对目标。Button 使用固定配置，不需要设置试验变量。

```bash
./scripts/panda_reset --cartesian-home --task button --check-sdk
./scripts/panda_wrist_zero --check-sdk
```

## 2. 验证状态流

Opti 保持 ROS Master 和夹爪驱动在线，退出旧控制器，确认独占 FCI。配置 `configs/local/opti.env` 中的 `ROS_MASTER_URI`、`ROS_IP`、`PANDA_ROBOT_ADDRESS`。使用本机已核实的地址。

```bash
./scripts/lab button gripper
./scripts/lab button controller --state-only
```

第二条命令只采集 101 帧后退出。检查 Idle、当前错误、接触、采样连续性、位置与姿态。Button 目标是 +90°。独立回零后 `task_home=false` 且 `home_action=wrist` 符合预期。检查失败时先排查原因。

## 3. 无运动诊断

使用上一步保存的文件离线检查。在下列命令中替换记录路径。诊断不授予运动权限。

```bash
/usr/bin/python3 -B scripts/controller_state_test.py button --diagnose outputs/controller_state_记录号.jsonl
```

## 4. 已验收任务的正式评估

按[五任务启动流程](LAB_V3_TASKS_CN.md#五个-expert-共用的启动入口)在 Opti 启动控制器、4090 启动策略，最后在 Opti 独立授权。控制器准备阶段可能移动夹爪和机械臂。只需回零时看[独立回零](LAB_V3_TASKS_CN.md#button-固定转腕与独立回零)，不要同时启动控制器。停机和异常见[交接流程](REAL_DEPLOYMENT_CN.md#7-停止与交接)。
