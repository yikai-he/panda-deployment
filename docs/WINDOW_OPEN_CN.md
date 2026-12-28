# Window Open 实机布局

开窗使用 `window_open` 和 Push V3 Jaw90 3.072M 权重。与[关窗](WINDOW_CLOSE_CN.md)共用 +90° Home 和动态夹爪。两者的模型、摆放和标定顺序不同。开窗尚未完成实机验证。

从机械臂基座看，窗框在左侧，相机画面右侧。轨道与桌边平行，沿 Base +X 向外推开。窗框平面距 Home TCP 横向约 200 mm，关闭时把手中心比 Home TCP 向前约 90 mm。单位为 mm。

| 位置 | Base X | Base Y | Base Z |
|---|---:|---:|---:|
| 全关把手中心 | 525 | 91 | 180 |
| 本轮名义目标 | 655 | 91 | 180 |
| 全开把手中心，仅采集参考 | 730 | 91 | 180 |

红标中心高 220，换算把手中心时扣除 40。模拟中把手伸出 75、窗扇宽 205 为估算值。全开参考超出 TCP 的 X 上限 700，不用于机械臂运动。

## 双机检查

1. 停稳并退出旧控制器、策略和 Reader。同步两台机器的版本。4090 在 metaworld 环境运行 `./scripts/lab window_open check`。Opti 按[制动扩展说明](../native/final_brake/README.md)核对安装，运行 `./scripts/panda_reset --cartesian-home --task window_open --check-sdk`、`./scripts/lab window_open gripper` 和 `./scripts/lab window_open controller --state-only`。后三项不发运动命令。
2. 按[启动前检查](LAB_V3_TASKS_CN.md)复核路径、工具、制动距离、FCI、碰撞设置和物理急停。停稳且未授权时将窗户置于全开。现场负责人确认后，Opti 可运行 `./scripts/lab window_open controller --reviewed-home --confirm-fci-and-collision-settings`。这一步可能实际开爪、回位或转腕。不得用策略运动代替采集参考点。
3. 控制器保持 disarmed、Idle 且夹爪张开。4090 运行 `./scripts/lab window_open review`。先采集全开参考的 30 个稳定样本。看到提示后在现场允许接近且机械臂停稳、未授权时，沿 Base −X 将窗扇恢复到全关。保持窗框不动，退出操作区，在 4090 终端按 Enter，再采 30 个稳定样本。
4. 核对 `outputs/window_review_*/` 下的 `open_reference.png`、`setup.png`、`setup.json` 和 `review.json`。水平全行程应为 205 ± 15 mm，开窗方向与 Base +X 夹角不超过 5°。确认全关把手中心、目标点和 TCP 余量。review 仅做首步推理，不发动作和 READY。首步投影不能验证整条轨迹。

## 单轮策略

确认实际工装、夹爪和接触路径适用后，按上述条件重新置于全开。4090 运行 `PANDA_VIDEO=overlay ./scripts/lab window_open policy`，每轮都要重新采集全开参考和全关起点。确认 `WINDOW_OPEN READY`、摆放和目标后，Opti 另一终端使用 `./scripts/lab window_open run --reviewed-home` 单轮授权。软件停止用 `./scripts/lab window_open stop`，初始化阶段按[启动前检查](LAB_V3_TASKS_CN.md)处置。

目标从全关点沿实测轨道向外 130 mm。按训练契约，观测把手沿轨道开度达到 100 mm 即几何达标，默认连续 3 次后再执行至多 10 步。视觉达标不能确认实体接触是否正确。保留原始日志用于现场复核。
