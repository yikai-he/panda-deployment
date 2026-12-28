# Lab-v3 正常末步制动

仅用于正常结束的笛卡尔动作流。末步在 8 Hz 时间窗口结束时切换，不延长末步追赶目标。手动取消、感知暂停、关节转腕、Home、有限目标和已有故障沿用原路径。制动中发生异常或超时，控制器保留故障并按原停车逻辑处理。SDK 线程已因异常退出时仍需独立确认停稳。

## Opti 部署

使用匹配本次源码的 `_final_brake.so`，目标为 Opti x86-64、CPython 3.8、项目 franky-091-review1 与 libfranka 0.9.2。该文件位于 Git 忽略的 `.runtime` 内，单独拉取源码不会安装它。保持原 Franky 目录不变。配套压缩包随本分支分发。控制器退出后，在 Opti 执行以下离线检查。

```bash
cd ~/yikai/panda-deployment
mkdir -p .runtime
unzip -o native/final_brake/opti.zip _final_brake.so -d .runtime
/usr/bin/python3 -B scripts/panda_cartesian_home.py --task button --check-sdk
/usr/bin/python3 -B scripts/panda_cartesian_home.py --task window_close --check-sdk
```

两次均应显示 `final_brake_checked: true` 和 `execution_disabled: true`。启动前会核对扩展 SHA-256 和 Franky 基类。没有自动降级到旧制动的路径。4090 无需安装此扩展。

## 设计与验证

- 通过 Franky MotionGenerator 在交接回调读取上一条滤波前位姿与当前 O_dP_EE_c、O_ddP_EE_c。Ruckig 以基座坐标系分轴求解零末速度、零末加速度，停止位置自由。保持任务动力学因子，未启用 MAX_DYNAMICS。无 Python 实时回调。
- 每次输出检查末端指令速度、EE 和指垫工作空间。到达停止位置后保持 20 个附加回调，让滤波器收敛。控制器以 20 ms 等待间隔检查反馈、跟踪误差、夹爪、停止请求与连接，仍要求新鲜 Idle 和关节静止。
- 制动距离依赖交接状态。Button 事故快照在 1 ms 周期复现中，末端位移约为 (−4.746, −1.391, +7.290) mm，含保持约 449 ms。原始位姿和实际回调时序没有记录，测试使用单位姿态。独立的稳态 Z 轴试验经 libfranka 默认滤波和限速后，最终速度约 4.1e−9 m/s。两者都不包含实际机器人逆解、负载、网络及工装碰撞判定。低速且初始加速度指向反向时，有限加加速度可能导致微小换向，算法没有回到交接位姿的目标。
- 现场复测前应复核制动余量，尤其是接触工装附近。需用 Opti 的 FCI 实际记录验证关节连续性和通信时序。离线检查不授予运动权限。

## 维护者复现

在项目根目录执行 `bash native/final_brake/build.sh /tmp/f091-build`。参数指向原 Franky 审计构建树，需包含 Focal sysroot、CPython 3.8 头文件、pybind11、Franky 0.9.1 修订版及配套 Ruckig 静态库、libfranka 0.9.2 头文件和运行库。脚本先跑 C++ 回调和滤波测试，再编译扩展。指纹与项目固定值相符才安装。更换工具链后应独立复核差异。
