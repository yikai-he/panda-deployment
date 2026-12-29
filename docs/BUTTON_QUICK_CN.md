# Button R8 · 20 轮 Expert 实验

先按[每日启动](DAILY_STARTUP.md)核对双机版本、退出 Reach 旧进程并确认现场已停稳。每轮均须确认按钮完全释放、固定牢靠，夹爪空载闭合且开合轴沿 Base X，MA Home 0°。控制器启动即可运动。人员进入摆放区域前须按现场流程确保设备不会启动。

**接触风险**　[项目记录](LAB_V3_TASKS_CN.md#button-摆放与启动检查)中 R8 仿真 100 轮有 93 轮达到 25 mm 过压阈值。15 mm 为激活判据，软件没有按压深度上限保护，首次判定后还可能接纳 10 步。现场尚未验证行程、受力、停止和撤离路径时，仅做离线检查与独立相机摆放。

## 4090 · 首次检查及每轮摆放

在项目根目录执行。相机测试只需在首次检查时运行，确认 min_distance.actual_mm 为 250。分割模型 models/red_button_yoloseg_best.pt 由本机提供。

```bash
conda activate metaworld
./scripts/lab button check
./scripts/panda_policy --task button
python3 scripts/check_realsense_startup.py --config configs/local/camera.yaml --camera l515 --frames 60
python3 scripts/button_place.py --trial 1
```

[20 轮表](../configs/defaults/button_plan_20.csv)分为四组，每组包含中心和四个偏移位置各一次，目标偏航为 0°。每轮只改摆放编号 1 至 20。青框对齐完全释放的 65 mm 方形帽顶，右侧为顶面俯视，P/N 切换，Q 退出释放相机。桌面默认与基座安装面齐平，其他高度加 `--table-z-mm` 和实测毫米数。此图只辅助目测，不判定对齐或净空。

## Opti · 现场复核

保持 ROS Master 和唯一的 Robotiq 驱动正常，FCI 独占。独立检查后确认静止、Idle、无故障，按现场许可启动控制器。每个新终端进入项目根目录。

```bash
/usr/bin/python3 -B scripts/lab_setup.py check --role controller --task button
./scripts/panda_reset --cartesian-home --task button --check-sdk
./scripts/panda_reset --cartesian-home --task button --dry-run
./scripts/lab button gripper
./scripts/lab button controller --state-only
```

人员撤出，确认工具、负载、碰撞设置、整段路径、制动距离和物理急停后才能执行下条命令。准备阶段软件 stop 不生效。

```bash
./scripts/lab button controller --reviewed-home --confirm-fci-and-collision-settings
```

首次预演在另一 Opti 终端运行 `./scripts/lab button run --preview-ready`，等待提示后在 4090 执行 `./scripts/lab button policy --trial preview`。确认 No authorization sent，检查 setup.png 和 setup.json，退出预演策略。预演不验证真实接触。

## 已验收后的正式回合

1. 确认控制器保持 disarmed、Idle，起点符合要求且无预授权。4090 执行 `PANDA_VIDEO=both ./scripts/lab button policy --trial expert_01`。
2. 核对 BUTTON READY、释放时帽中心高度、目标 Z 比初始低 15 mm、训练范围和 TCP 余量。确认摆放与计划相符。训练范围外的 XY 或偏航会在 setup.json 和 summary.txt 中标记。使用 `--when-ready` 时这类偏差不会阻止自动启动，现场须事先核实摆放、标定和接触条件。目标越出带余量的 TCP 工作空间或观测无效时仍禁止启动。
3. Opti 另一终端执行 `./scripts/lab button run --reviewed-home`，只授权一轮。运行中软件停止使用 `./scripts/lab button stop`。遇险按实验室物理急停流程处置。
4. 保留相机和 Reader 至终态写入。确认停稳并按现场流程解除接触、恢复初态。不得假设策略会自动抬起或控制器自动回位。故障或停车未确认时停止实验并保留日志。

4090 输出位于 `outputs/trials/button/expert_01/`。20 轮使用同一组名。记录 episode_success、final_success 和中断数。实际开关触发、是否回弹及过压另行记录。
