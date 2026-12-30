# 一次性状态检查

独立进程使用 libfranka 0.9.2 的 Robot::read 读取 10 个样本。避免构造 franky.Robot 时写碰撞阈值。不会发布 ROS 状态或动作，不会解除项目隔离。需要独占已有 FCI 连接条件，不能与运行中的控制器并用。没有现场设备测试。

在已配置项目私有运行库的 Opti 仓库根目录，使用 Python 3.8 和 -I -B 运行 `scripts/panda-state-review.pyz`。--read 后接现场 FCI 的 IPv4 地址，--replay 后接已经保存的原始 JSONL。两者互斥。真实采集只在 outputs 写入新的原始记录。静态采样结果不能证明运动和制动安全。

read.cpp 是采集程序，synthetic.cpp 仅输出模拟帧。使用 Franky 离线复核的 Ubuntu 20.04 用户空间、旧 libstdc++ ABI 和隔离 libfranka 构建。build.py 在打包前检查已审核的二进制指纹和 Robot 符号。归档中的 runtime.json 仅记录私有运行库目录名和所需动态库的 SHA-256。构建脚本从 franky_sdk.py 提取清单。模拟数据最后一帧注入 Reflex、Z 碰撞标志及损坏的指令矩阵。测试包括完整 10 帧回放和拒绝截断数据。

采集回调只将 10 个完整的 RobotState 逐帧复制到预分配的缓冲区。结束读取并释放连接后再格式化输出。保留原始时间戳，不补帧、不重试。这样减少了回调内的工作量，但不能保证不发生设备时间缺口。仅凭缺口无法判断网络是否丢包。

## Opti 控制器只读测试

确认没有其他进程使用 FCI 后，在 Opti 仓库根目录执行以下命令。需要已安装的项目私有 Franky 运行库。只读采集包随 Git 更新，路径为 `scripts/panda-state-review.pyz`。不再读取 Downloads 中的旧包。只提取并校验归档中的 state_read 二进制。

```bash
PANDA_ROBOT_ADDRESS=192.168.178.12 ./scripts/lab button controller --state-only
```

采集结束后程序用内置任务参数将第 1 和第 10 帧送入 Controller.read，随后退出。末端速度估算使用首末帧的设备时间差，正常间隔为 9 ms。程序检查所有帧中的错误、接触、碰撞、关节速度和矩阵末行。不会连接 ROS、操作夹爪、修改碰撞设置或驱动关节。task_home 表示最后一个样本是否满足目标 Home 位姿容差。需要转腕时仅显示预览角度。退出码 0 仅说明只读检查完成，不能表示已到达目标或已验证运动路径。

已有记录可用以下指令离线重放。

```bash
/usr/bin/python3 -I -B scripts/controller_state_test.py button --replay outputs/panda_readonly_1798393910527138771.jsonl
```

## 采样不连续时的离线诊断

使用 `/usr/bin/python3 -B scripts/controller_state_test.py button --diagnose outputs/记录文件.jsonl` 查看记录内的时间缺口、末帧实测和指令位姿误差、关节位置与 J7 速度峰值。支持新记录 10 帧和历史记录 101 帧，要求时间严格递增和有效变换。程序不补帧、不调用控制器、不生成运动预览。索引从 0 开始，`[8, 2]` 表示第 9 帧与第 10 帧相隔 2 ms。退出码 0 仅表示已生成报告。停车后采集的记录无法还原先前转腕时的速度。`--read` 只接受 10 帧。`--replay` 兼容 101 帧历史记录，每 20 帧复核一次。两者都报告缺口，不单独因缺口拒绝，仍要求控制器复核的反馈满足时效限制。
