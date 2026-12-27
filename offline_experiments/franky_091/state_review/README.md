# 一次性状态检查

独立进程使用 libfranka 0.9.2 的 Robot::read 读取 101 个样本。避免构造 franky.Robot 时写碰撞阈值。不会发布 ROS 状态或动作，不会解除项目隔离。需要独占已有 FCI 连接条件，不能与运行中的控制器并用。没有现场设备测试。

在已配置项目私有运行库的 Opti 仓库根目录，使用 Python 3.8 和 -I -B 运行 panda-state-review.pyz。--read 后接现场 FCI 的 IPv4 地址，--replay 后接已经保存的原始 JSONL。两者互斥。真实采集只在 outputs 写入新的原始记录。静态采样结果不能证明运动和制动安全。

read.cpp 是采集程序，synthetic.cpp 仅输出模拟帧。使用 Franky 离线复核的 Ubuntu 20.04 用户空间、旧 libstdc++ ABI 和隔离 libfranka 构建。build.py 在打包前检查已审核的二进制指纹和 Robot 符号。模拟数据最后一帧注入 Reflex、Z 碰撞标志及损坏的指令矩阵。测试包括完整 101 帧回放和拒绝截断数据。
