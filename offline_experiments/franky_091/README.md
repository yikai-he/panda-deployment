# Franky 0.9.1 关节运动事故离线复核

本分支保留 cce9bf4 的隔离。以下工作不需要连接机械臂。补丁未安装到 Opti，任务控制器、自动转腕、Home 和共用 FCI 入口仍禁用。

## 可复现实验

在部署仓库根目录执行以下离线测试。第一个命令需要本地 Franky Git 仓库含 v0.9.1 提交、C++17 和 Eigen3。第二个命令需要项目测试环境。

```bash
python3 offline_experiments/franky_091/check_relative.py /path/to/franky
PYTHONPATH=src:. python3 -m pytest -q tests/test_task_home.py
```

脚本从固定提交取出 JointState 类和 setNewWaypoint 函数体，在临时目录使用 Eigen 向量代替 Ruckig 的数组并编译。第 0 行测试零相对位移，第 1 行测试 J7 相对位移 −0.02 rad，第 2 行测试绝对目标。原版前两项复现丢失当前位置的问题。修正版零相对位移保留全部当前位置，第二项只改变 J7，绝对目标保持原语义。此测试未运行控制循环、动力学规划或真实制动。输入使用事故预览时的近似角度，缺少异常瞬间的完整时序。

[上游关节目标转换](https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/joint_waypoint_motion.cpp#L32-L42) 对按值返回的 position() 临时副本做了加法。[关节停车构造](https://github.com/TimSchneider42/franky/blob/v0.9.1/include/franky/motion/stop_motion.hpp#L16-L23) 使用相对零目标。relative-position.patch 将计算结果保存到局部向量。部署程序仍禁止发送这种替代停车轨迹。

## 状态和停车判定

- 关节阶段按控制模式读取实测 O_T_EE、期望 O_T_EE_d、q/dq 和 q_d/dq_d。工作空间检查和跟踪检查使用同一来源。实测或期望矩阵无效就拒绝继续，禁止用另一矩阵代替。进入和交还笛卡尔控制需要有效且符合 Home 的 O_T_EE_c。事故当时哪个字段无效仍缺少现场原始帧。[字段定义](https://frankarobotics.github.io/libfranka/latest/structfranka_1_1RobotState.html)
- J1–J6 对实测与期望分别检查 0.005 rad 偏移和 0.005 rad/s 速度。沿用已有廊道和静止阈值，作为离线候选值。J7 仍检查范围、角速度、跟踪和末端姿态。
- 异常时沿用 stop 与 join，禁止提交新关节轨迹。发生 SDK 错误、碰撞、接触、Reflex、反馈异常、偏移或无法确认停车时保留原始错误，禁止报告停车成功。同步阻塞的 SDK 调用期间没有连续监测，不具备独立实时安全功能。
- 仅在测试替身中模拟切换。覆盖五任务 25 种起终点组合，其中三条不同方向的完整模拟轨迹串联 Reach、Button、Hammer 和 Reach。相同 Home 无须转腕。另用事故终点关节数据与模拟反馈混合注入故障。没有完整实机轨迹或碰撞模型，不能据此认定路径、工具、线缆和制动净空合格。

恢复前仍需现场负责人复核原始事件、安装工具与负载、完整 SDK 构建和停止行为，以及各条路径的实际净空。禁止将此补丁作为恢复实机的依据。

## 项目内离线 SDK 检查

在 Opti 的部署仓库根目录执行 `/usr/bin/python3 -I -B ~/Downloads/franky-review.pyz`。首次运行从归档读取修补版扩展，从当前用户已有的 franky_panda.libs 复制四个指纹匹配的依赖，只写入项目的 .runtime/franky-091-review1。再次运行只校验。需要系统 Python 3.8 能在隔离模式下导入 NumPy。工具不创建 Robot 或 Gripper，不运行控制器。仅运行可信来源且校验过的归档。

检查包内和磁盘文件、已加载模块与动态库来源，拒绝旧版已加载、额外文件、符号链接重定向或指纹不匹配。使用本机文件指纹检测误用，不能防御已被控制的主机。matches_target_python_abi_and_versions 为 true 仅代表导入与接口检查通过，execution_disabled 始终为 true。共用 FCI 连接仍禁止，不能将检查结果用作运动许可。
