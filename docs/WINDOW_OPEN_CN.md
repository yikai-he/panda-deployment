# Window Open 实机布局

开窗使用 `window_open` 和 Push V3 Jaw90 3.072M 权重。与[关窗](WINDOW_CLOSE_CN.md)共用 +90° Home 和动态夹爪。两者的模型、摆放和初始开度不同。开窗尚未完成实机验证。

从机械臂基座看，窗框在左侧，相机画面右侧。轨道与桌边平行，沿 Base +X 向外推开。窗框平面距 Home TCP 横向约 200 mm，关闭时把手中心比 Home TCP 向前约 90 mm。单位为 mm。

| 位置 | Base X | Base Y | Base Z |
|---|---:|---:|---:|
| 全关把手中心 | 525 | 91 | 180 |
| 本轮名义目标 | 655 | 91 | 180 |

红标中心高 220，换算把手中心时扣除 40。模拟中把手伸出 75、窗扇宽 205 为估算值。每轮只采集全关点。单点无法验证是否已关到底、轨道方向或可用行程。现场确认轨道沿 Base +X、偏角不超过 5°、行程能覆盖目标并留有制动余量。

## 20 轮 Expert 摆放

[计划表](../configs/defaults/window_open_plan_20.csv)分 4 组，每组包含中心 (525, 91) 和四个偏移点 (525 ± 10, 91 ± 5) mm。每轮都从全关开始。确认机械臂停稳、旧控制器与策略已退出、现场允许进入后，在 4090 的 metaworld 环境运行

```bash
python3 maintenance/window_open_place.py --trial 1
```

编号为 1 到 20。青框对齐全关时红标顶面，右侧放大图中十字对齐顶面中心。金色箭头表示沿 Base +X 的 130 mm 名义行程。按 N、P 切换，Q 退出释放相机。仅使用相机，无 ROS 指令。默认桌面 Base Z 为 0 mm，红标顶面按 CAD 高出桌面 245 mm。若桌面不同，可用 `--table-z-mm` 指定实测值。核实实物高度和外参，投影仅辅助摆放。每轮重新固定窗框，实际目标按实测起点生成。

## 双机检查

1. 任务名使用 `window_open`，按[日常手册](DAILY_STARTUP.md)完成离线和只读检查。停稳且未授权时将窗户完全关闭并固定窗框。
2. 现场负责人确认全程净空和停止方案后，按[预演步骤](DAILY_STARTUP.md#4-新权重首次现场复核)启动带 `--preview-ready` 的控制器。此步可能实际开爪、回位或转腕。

3. 控制器保持 disarmed、Idle 且夹爪张开。4090 运行 `./scripts/lab window_open review`。预览和策略启动均自动采集 10 帧（8 Hz 下约 1.1 秒），至少 9 帧有效、最后两帧有效且有效样本跨度至少 1 秒，稳定后冻结全关把手中心。保持窗户关闭，无需按 Enter。
4. 核对 `outputs/window_review_*/` 下的 `setup.png`、`setup.json` 和 `review.json`。确认 `setup_valid` 为真，全关把手中心位于 X 525 ± 20、Y 91 ± 10、Z 180 ± 15 mm 范围内。目标的 X 比实测起点大 130 mm，Y、Z 保持不变。核对 TCP 余量。review 仅做首步推理，不发动作和 READY。首步投影不能验证整条轨迹。

## 验收后的单轮自动开始

完成[现场停车与自动启动验收](LAB_TASKS_CN.md)后，退出旧控制器与策略，保持 ROS Master 和唯一夹爪驱动运行。复核夹爪空载、回位与 +90° 转腕路径、线缆、窗框、行程、FCI 和碰撞设置，人员撤离并值守物理急停。Opti 执行以下命令会立即准备夹爪并可能转腕、回位。初始化期间软件 stop 不可用。

```bash
./scripts/lab window_open controller --reviewed-home --confirm-fci-and-collision-settings
```

等 Opti 显示 `Waiting for a new window_open policy`，4090 运行

```bash
PANDA_VIDEO=both ./scripts/lab window_open policy --trial expert_01
```

READY 后自动执行一轮。等待无总超时，撤销等待用 Ctrl+C 并确认退出。每轮结束确认停稳并退出两端进程后再进入摆放流程。20 轮沿用同一组名，数据在 `outputs/trials/window_open/expert_01/`。摆放编号独立，在计划表 directory 列手记对应目录。每轮 summary.txt 列出实测起点和目标，setup.json 保留检查结果。起点 XY 超出训练范围仅警告并记录，仍可自动启动。高度或端点工作区不合格会阻止启动。

## 单轮评估

完成现场验收后，保持全关，按[自动单轮评估](DAILY_STARTUP.md#5-已验收任务的正式评估)操作。策略每轮重新采集全关起点。启动策略前确认摆放和目标，READY 通过后自动开始。

开窗进度为当前把手 Base X 减去本轮全关时的 Base X。正向位移达到 100 mm 即几何达标，侧移、抬升和反向位移不计入开度，默认连续 3 次后再执行至多 10 步。视觉达标不能确认实体接触是否正确。保留原始日志用于现场复核。
