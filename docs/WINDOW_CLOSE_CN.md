# Window Close Push V3 现场准备

使用 4.096M Jaw90 权重。CPU 留出集成功 99/100，尚未验证实机。旧版 +24° 摆放图和全开起步流程不适用。

## 初始姿态与夹具

- EE Home 为 Base (435, −38, 149) mm，绕 Base Z 转 +90°，XYZW 为 (0, 0, 0.707107, 0.707107)。夹爪张开，回合内由策略控制，标称初始 TCP 高度 88.75 mm。
- 窗框宽 500 mm、高 300 mm，轨道长 410 mm，全行程 205 mm。按机器人 Base 坐标摆放。标称关闭端把手中心为 (605, −167, 180) mm。向 −X 打开 80 mm 后，把手中心约为 (525, −167, 180) mm，关窗方向沿 +X。
- 红标中心高 220 mm，程序沿 Base Z 减 40 mm 得到把手中心。保持红标可见。程序只测起点，沿 Base +X 加 80 mm 推算关闭目标。现场需核对实际开度、轨道方向和净空，单点定位无法测出这些信息。
- 现场先用 `./scripts/panda_reset --cartesian-home --task window_close --dry-run` 核对姿态。启动前按[任务手册](LAB_V3_TASKS_CN.md)检查腕部转动路径与夹具、台面、线缆的净空。

## 只读检查与采集

1. 4090 在 metaworld 环境执行 `./scripts/lab window_close check`。确认上轮已停稳、旧控制器和相机程序已退出。在机械臂停止、无动作授权时固定窗框，从全关位置沿 Base −X 打开 80 mm，清空操作区。
2. Opti 核对 FCI、碰撞设置和现场净空后运行 `./scripts/lab window_close controller --reviewed-home --confirm-fci-and-collision-settings`。此命令可提示准备夹爪，检查空载及全行程净空。保持控制器 disarmed、Idle、夹爪张开。
3. 4090 运行 `./scripts/lab window_close review`。它复用状态 Reader，独占相机，不发布动作或 READY。保持窗户静止，程序自动采一组 10 帧，至少 9 帧有效、最后两帧有效且有效样本跨度至少 1 秒。无需移动窗户或按 Enter。不要同时运行 policy 或 run。
4. 查看 outputs/window_review_*/ 下的 setup.png、setup.json 和 review.json。检查红标、把手中心、推算目标及 TCP 余量。first_delta_along_close_mm 是首步请求在关窗方向上的投影，正值指向关闭端。首步可能仅用于接近把手，不能验证整段轨迹或接触。几何不符时 review 仍可保存诊断，返回非零退出码。

## 正式实验

确认道具及动作路径适用后，保持 80 mm 初始开度。4090 运行 `PANDA_VIDEO=overlay ./scripts/lab window_close policy`，每轮只在起点重新采集一组 10 帧。确认 WINDOW_CLOSE READY、场景和目标后，Opti 才可使用 `./scripts/lab window_close run --reviewed-home`。软件停止用 `./scripts/lab window_close stop`。紧急情况按实验室急停流程处理。

正式流程检查初始把手中心在 Base (525 ±27, −167 ±14, 180 ±15) mm 范围内、红标高度 220 ±15 mm，初态和目标均须保留 4 mm TCP 余量。把手中心距推算目标的三维距离 ≤25 mm 即几何达标。实际开度与 80 mm 的差值会直接影响目标精度，几何达标不能证明窗户已完全关闭。
