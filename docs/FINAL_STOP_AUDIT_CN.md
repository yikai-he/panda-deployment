# Lab 共用控制器末步停车审计

2026-12-28 · 部署源码 `190de1f` · Button R8 会话 `d13fc256f4a546e99e7af97f37b7de1e`

**结论**　实机末步停车失败。共用控制器按时间切换轨迹，切换时机械臂仍有速度。Franky 继承笛卡尔指令速度和加速度，但位置可能取自另一阶段的信号，停车规划还会改变动力学上限并产生回程。实机关节指令连续性和 FCI 调度稳定性均未通过验证。Window 共用该逻辑，本次事件证据只覆盖 Button。

## 事件与制动时机

依据 Opti 的 ROS 日志和 4090 的 `button_real_ee5268f8024b4695a764a03b815f87f8`。4090 记录工作树有改动，不能据此认定两端与审计源码逐字节一致。

- 策略第 83 步判成功，继续 10 步。Opti 接受并提交 93 步，拒绝 0 步。
- 10:53:38.911 记录 interrupt，Move，无当前错误。实测速度 40.236 mm/s，限制 80 mm/s。实测与当前指令位置相差 0.515 mm，**当前指令位置距末步目标仍有 20.566 mm**。两项距离分别通过实测、指令、末次提交位置的欧氏距离计算。小跟踪误差不能证明目标已经到达。
- 10:53:39.159 join 报 cartesian_motion_generator_joint_velocity_discontinuity 和 cartesian_motion_generator_joint_acceleration_discontinuity。错误日志沿用旧快照。10:53:39.161 新读数为 Reflex，最终 fault，stop_confirmed=false。248 ms 是两条日志的间隔，无法定位首次异常周期。日志未指示碰撞。
- `scripts/panda_hardware_controller.py:239–263,430–460,882–889,938–940` 和 `src/panda_deployment/control_protocol.py` 中，Button、Window 末步仍为流式目标，按提交返回后的时间加一个策略周期（本例 125 ms）设定截止，主循环到期请求停车。没有到位或速度归零前提。普通停车记录 stop_requested，不能据此判断为人工取消。
- `controller.py:414,629–665` 与 `diagnostics.py:386–409,522` 记录的 131.016 ms 从动作处理时间戳到 stop 入口。调度起点稍晚，实际 SDK 提交还经过夹爪处理或轮询及日志，故不能将差值 6.016 ms 归因于调度抖动。需要分别记录截止、stop 入口、move 调用和首次执行新轨迹的回调时间。

## Franky 轨迹衔接

核对 Franky v0.9.1（5333929）和 libfranka 0.9.2。本地构建的扩展与本地部署副本 SHA-256 一致，未远程核对 Opti 已加载的二进制。

1. `src/motion/motion_generator.cpp`、`src/motion/cartesian_waypoint_motion.cpp:21–83` 优先取上一条 Franky 输出位姿，缺失时用 O_T_EE_c。速度和加速度取 O_dP_EE_c、O_ddP_EE_c 并转换坐标系。libfranka 的 `src/control_loop.cpp:227–245` 默认滤波并限速，原始位姿与反馈指令可能不同。即使速度、加速度初值正确，也不能保证关节空间连续。
2. `include/franky/motion/stop_motion.hpp` 使用相对单位位姿和 MAX_DYNAMICS。`src/relative_dynamics_factor.cpp` 与 `include/franky/motion/waypoint_motion.hpp` 使停车采用全量规划上限。单平移轴速度、加速度、加加速度从任务的 0.034、0.08、20.8 变为 0.68、1.6、416（SI）。这些是规划约束，不能作为实测速度或硬件保护值。
3. 离线探针复用 SDK 初始化、坐标转换与输出函数，按停车定义构造单航点，Ruckig 每步 1 ms。输入取停车前约 3.66 ms 龄的快照，假设姿态为单位旋转、上一条原始位姿等于反馈指令、无肘部目标。初始 Z 速度 +34.000 mm/s，加速度近零。首毫秒 +33.792 mm/s、−0.416 m/s²，第 23 ms 前行至 +0.426 mm，随后反向最低 −23.200 mm/s，第 58 ms 回到起点。合成用例加入非零加速度和 X 偏移 50 µm，首步 X 位移由 −27.334 变为 +22.686 µm。两例均通过六维初值断言。未模拟滤波、逆解、通信、末端保持或实际回调间隔，不能据此判定反射根因。
4. 另见 `cartesian_waypoint_motion.cpp:66–72` 的 delbow_c[6] 和 ddelbow_c[6] 越界风险（数组长度 2）。输入 enabled 默认全真，单航点初次设置未走该分支。多航点需单独审计。

## 实时通信和调度

异常报告 control_command_success_rate=0.97。[RobotState 字段说明](https://frankarobotics.github.io/libfranka/latest/structfranka_1_1RobotState.html)定义最近 100 条控制命令的成功比例。0.9.2 的 `src/robot_impl.cpp:22–35` 使用倒数第二帧并按末样本缺包数修正，本次无末样本连续缺包附注。不能据此定位为网卡丢包。早先 Opti 的 RT 内核标记为 1，网卡累计 RX dropped 187。静态采集有 2–4 ms 间隔，也有连续 1 ms 的窗口。以上均不足以验证本次运动时段的线程调度。

Opti 可在已有进程运行时做两次只读快照，无需启动运动。先确认路由对应网卡及控制器 PID，再填入下方变量。

```bash
ip route get "$PANDA_ROBOT_ADDRESS"
pgrep -af '[p]anda_hardware_controller.py'
read -rp 'NIC PID > ' nic pid
bash offline_experiments/franky_091/opti_timing.sh "$nic" "$pid" 30
```

比较同一 TID 的调度类别、实时优先级、累计排队时间增量，以及网卡和主机 UDP 错误增量。快照可能漏掉短生命周期线程，累计值无法给出最坏延迟。仍需同一制动窗口内的 SDK 逐周期记录，按机器人时间对齐回调周期、原始位姿、反馈指令位姿及导数、q_d、dq_d、ddq_d、命令成功率与异常标志，检查首个关节跳变与调度延迟的先后。不要在实时回调内同步写盘。

## 保护与复现

`src/panda_deployment/franky_motion.py:604–650` 异步提交后阻塞 join，期间 Python 主循环无法逐帧复查。超时或提交失败按原路径处理，已提交后 join 抛错保留故障。`controller.py:664–705` 独立检查新状态，Reflex 未判为停稳。本次未修改碰撞、限速、异常停车或控制循环。下一项离线对照应在相同输入下比较现行回程和连续减速至静止的轨迹，保持末步时间边界及保护，避免直接延长末步追赶剩余目标。

在仓库根目录，B 指向已有 Franky 审计构建目录（含 src、build20、libs 和 libfranka-0.9.2）。

```bash
B=/tmp/f091-build
clang++ -Wl,-rpath-link,"$B/libs" -std=c++17 -O1 -Wno-unknown-warning-option -D_GLIBCXX_USE_CXX11_ABI=0 \
  -DFRANKA_0_8 -DFRANKA_0_9 -I"$B/src/include" -I"$B/src/ruckig/include" \
  -I"$B/libfranka-0.9.2/include" -I/usr/include/eigen3 \
  offline_experiments/franky_091/stop_probe.cpp "$B/build20/libfranky.a" \
  "$B/build20/ruckig/libruckig.a" "$B/libs/libfranka-1b28511d.so.0.9.2" -pthread -o /tmp/panda-stop-probe
LD_LIBRARY_PATH="$B/libs" /tmp/panda-stop-probe
python -B -m pytest -q tests/test_hardware_execution.py tests/test_controller_state_test.py
```

两组测试合计 163 项通过。只读脚本在开发机回环接口完成自测，未在 Opti 运行。
