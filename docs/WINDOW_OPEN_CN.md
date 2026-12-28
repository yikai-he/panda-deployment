# Window Open 实机布局

开窗使用 `window_open` 和 Push V3 Jaw90 3.072M 权重。与[关窗](WINDOW_CLOSE_CN.md)共用 +90° Home 和动态夹爪。两者的模型、摆放和初始开度不同。开窗尚未完成实机验证。

从机械臂基座看，窗框在左侧，相机画面右侧。轨道与桌边平行，沿 Base +X 向外推开。窗框平面距 Home TCP 横向约 200 mm，关闭时把手中心比 Home TCP 向前约 90 mm。单位为 mm。

| 位置 | Base X | Base Y | Base Z |
|---|---:|---:|---:|
| 全关把手中心 | 525 | 91 | 180 |
| 本轮名义目标 | 655 | 91 | 180 |

红标中心高 220，换算把手中心时扣除 40。模拟中把手伸出 75、窗扇宽 205 为估算值。每轮只采集全关点。单点无法验证是否已关到底、轨道方向或可用行程。现场确认轨道沿 Base +X、偏角不超过 5°、行程能覆盖目标并留有制动余量。

## 双机检查

1. 停稳并退出旧控制器、策略和 Reader。同步两台机器的版本。4090 在 metaworld 环境运行 `./scripts/lab window_open check`。Opti 按[制动扩展说明](../native/final_brake/README.md)核对安装，运行 `./scripts/panda_reset --cartesian-home --task window_open --check-sdk`、`./scripts/lab window_open gripper` 和 `./scripts/lab window_open controller --state-only`。后三项不发运动命令。
2. 按[启动前检查](LAB_V3_TASKS_CN.md)复核路径、工具、制动距离、FCI、碰撞设置和物理急停。停稳且未授权时将窗户完全关闭并固定窗框。现场负责人确认后，Opti 可运行 `./scripts/lab window_open controller --reviewed-home --confirm-fci-and-collision-settings`。这一步可能实际开爪、回位或转腕。
3. 控制器保持 disarmed、Idle 且夹爪张开。4090 运行 `./scripts/lab window_open review`。预览和策略启动均自动采集 10 帧（8 Hz 下约 1.1 秒），至少 9 帧有效、最后两帧有效且有效样本跨度至少 1 秒，稳定后冻结全关把手中心。保持窗户关闭，无需按 Enter。
4. 核对 `outputs/window_review_*/` 下的 `setup.png`、`setup.json` 和 `review.json`。确认 `setup_valid` 为真，全关把手中心位于 X 525 ± 20、Y 91 ± 10、Z 180 ± 15 mm 范围内。目标的 X 比实测起点大 130 mm，Y、Z 保持不变。核对 TCP 余量。review 仅做首步推理，不发动作和 READY。首步投影不能验证整条轨迹。

## 单轮策略

确认实际工装、夹爪和接触路径适用后，保持全关。4090 运行 `PANDA_VIDEO=overlay ./scripts/lab window_open policy`，每轮自动重新采集全关起点。确认 `WINDOW_OPEN READY`、摆放和目标后，Opti 另一终端使用 `./scripts/lab window_open run --reviewed-home` 单轮授权。软件停止用 `./scripts/lab window_open stop`，初始化阶段按[启动前检查](LAB_V3_TASKS_CN.md)处置。

开窗进度为当前把手 Base X 减去本轮全关时的 Base X。正向位移达到 100 mm 即几何达标，侧移、抬升和反向位移不计入开度，默认连续 3 次后再执行至多 10 步。视觉达标不能确认实体接触是否正确。保留原始日志用于现场复核。
