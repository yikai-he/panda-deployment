# Window Close 现场准备

![摆放图](window_close_placement.png)

[打印用 PDF](window_close_placement.pdf)

## 道具与坐标

保留红色胶带。现场窗框宽 500 mm、高 300 mm，轨道长 410 mm，把手全程 205 mm。按照片视角，左端关、右端开。照片无法确定机器人 Base 中的运动方向。图中 XY 仅为关窗方向 +24° 的示例，实际由本轮两端采集决定。把手相对窗框的朝向以及机械臂、夹爪、线缆的净空仍需现场核对。

把手上下缘为 280 和 80 mm，中心高 180 mm。红标高 50 mm，中心高 220 mm。两个窗户任务共用的红标 CAD 高度已改为 50 mm，横截面暂沿用模型。内置 window_close 沿 Base Z 减 40 mm 得到把手中心。相机原始位姿保留在 perception.jsonl。setup.json 的 initial 和 captured_goal 存把手中心，placement 保存两个红标中心、行程、方向和边界余量。目标取关闭时的把手中心，运行中保持固定。成功要求把手中心距目标不超过 8 mm，连续 3 次有效判断。

## 先做只读检查

1. 4090 在 metaworld 环境执行 `./scripts/lab window_close check`。确认上轮已停稳、旧控制器和相机程序已退出。在机械臂停止、无动作授权时固定窗框，完全关闭窗户，清空操作区。
2. Opti 核对 FCI、碰撞设置和现场净空后运行 `./scripts/lab window_close controller --confirm-fci-and-collision-settings`。此命令可提示准备夹爪，检查空载及全行程净空。保持控制器 disarmed、Idle、夹爪张开。
3. 4090 运行 `./scripts/lab window_close review`。它复用状态 Reader，独占相机，不发布动作或 READY。待关闭端 30 个稳定样本采完，看到开窗提示后，在现场允许接近且机械臂停稳、未授权时完全打开窗户。保持窗框不动，退出操作区，在 4090 终端按 Enter，再采 30 个样本。不要同时运行 policy 或 run。
4. 查看 outputs/window_review_*/ 下的 goal.png、setup.png、setup.json 和 review.json。检查红标、把手中心、开关方向及 TCP 余量。first_delta_along_close_mm 是首步请求在关窗方向上的投影，正值指向关闭端。首步可能仅用于接近把手，不能验证整段轨迹或接触。几何不符时 review 仍可保存诊断，返回非零退出码。

## 正式实验

确认道具及动作路径适用后，将窗户恢复到关闭端。4090 运行 `PANDA_VIDEO=overlay ./scripts/lab window_close policy`，每轮重新采集上述两个端点。确认 WINDOW_CLOSE READY、场景和目标后，Opti 才可使用 `./scripts/lab window_close run`。软件停止用 `./scripts/lab window_close stop`。紧急情况按实验室急停流程处理。

正式流程要求关窗方向在 Base +X 朝 +Y 的 19° 至 29° 内，两个把手中心均位于 TCP 目标范围内并保留 4 mm 余量。现场初始检查采用行程 205 ±15 mm、红标高度 220 ±15 mm、两端高度差不超过 8 mm。这些为软件筛查值，尚待实机验证。若方向相反，核对采集顺序和道具朝向，禁止交换目标与初态来通过检查。现有 Expert 训练把手中心高 150 mm、全程 220 mm。实际高度差 30 mm，且把手可能位于轨道另一侧，端点通过仍无法确认策略适用性。
