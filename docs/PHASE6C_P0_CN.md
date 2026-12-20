# Phase 6C P0 实施与验收

本次覆盖 Reach 模型契约、MA Home 与任务工作区、规划速度与实测速度监督、反向动作的活动目标距离。未修改现场配置、模型权重、训练参数、超时或位置保护。原始分析见[动力学审查](PHASE6C_HARDWARE_DYNAMICS_CN.md)。

## 1. 双机契约

|部署任务标识|原始模型|单轴尺度|频率|夹爪|
|---|---|---:|---:|---|
|panda-reach-v3|原有红方块模型|100 mm|8 Hz|策略第四维|
|panda-reach-lab-v3|MA Home 的 lab-v3 Reach|20 mm|8 Hz|固定张开，第四维 −1|

保留 lab.env 和独立任务 YAML。两台电脑使用同一份[新任务模板](../configs/policy_reach_lab_v3.example.yaml)，相机与目标字段仍需填写，模型目录按 YAML 位置解析。旧版 YAML、旧权重继续配套使用。lab-v2 的固定闭合夹爪契约不能套用。

[导出器](../scripts/export_cube_policy.py)读取原生 Actor .pt 和配套训练代码，通过 lab-v3 场景库摘要校验，重建动作掩码，比较部署推理与原生 Actor。示例仅离线导出，不启动控制器。输出目录须为新目录。

```bash
PYTHONPATH=../maniskill-parallel-rl/src python scripts/export_cube_policy.py \
  --checkpoint "$TRAINED_REACH_ACTOR" --output artifacts/panda-reach-lab-v3
```

[模型加载](../src/panda_deployment/policy.py)检查源契约、环境与任务标识，[推理端](../src/panda_deployment/inference.py)按任务限频，ROS 复用 policy_task 做精确匹配。新模型固定张开，拒绝其他夹爪指令。保留真实夹爪开度反馈及其估计误差。35 mm 仅为几何到达提示，无法据此证明实物无接触。新版没有改变旧版 50 mm 诊断。

## 2. Home 与速度配置

- 沿用 MA 的 EE 位置 (435, −38, 149) mm 和单位四元数。固定虚拟 TCP 相对该 EE 偏移 (0, 0, −79.2245) mm，对应 Base (435, −38, 69.7755) mm。几何来自模型，工具安装、负载、外参和现场净空仍需复核。
- [控制器](../scripts/panda_hardware_controller.py)在新任务执行前检查任务工作区是否包含 Home。ROS launch 新参数 cartesian_home_config 对应 CLI 的 --cartesian-home-config，指向现场已审核的 [Cartesian Home 配置](../configs/cartesian_home.example.json)。复用它的容差和角速度检查，任务工作区仍取任务 limits。不会自动回位或合并工作区。
- 新任务要求 action-task 及 Robotiq 反馈。授权与首次提交时复核 F_T_EE、实测和指令位姿、静止条件及夹爪打开状态。流式更新不重复要求回到 Home，不重置速度和加速度。
- [配置模板](../configs/panda_cartesian_move.example.json)中 approved_dynamics 下的 max_speed_m_s、max_acceleration_m_s2、max_jerk_m_s3 用于规划。新字段 measured_ee_speed_limit_m_s 与 approved_dynamics 同级，独立限制实测 EE 线速度合量。新任务需显式填写。旧文件缺省时维持原实测上限；显式 null、非有限或非正值拒绝。首动模式仍保留原限幅。若不同任务共用一个 limits 文件，新字段也会作用于读取它的其他运动，请分开管理现场文件。
- 自动迁移不会解决工作区冲突。未填现场审核值的模板不能直接执行。

## 3. 反向兼容性

在部署仓库根执行。R 指向 Phase 3C 的 Ruckig 0.6.5 目录，含 include 和 libruckig.a。此命令只读取 limits 并调用刚编译的独立规划器。

```bash
set -eu
D=offline_experiments/phase6c
T=$(mktemp -d)
g++ -std=c++17 -O2 -I"$R/include" "$D/probe.cpp" "$R/libruckig.a" -o "$T/probe"
python3 -B "$D/check_reach.py" "$TASK_LIMITS" "$T/probe"
```

[检查程序](../offline_experiments/phase6c/check_reach.py)使用 20 mm、8 Hz，分别在连续 1 至 8 次三轴正满幅后立即反向。各反向分支独立保持至回稳。输出每次更新后首周期速度峰值的最大值、目标距离峰值、相对阈值余量、末次有限目标的最长规划时间。返回 1 表示有冲突，0 仅表示所测项目未发现冲突。工作区检查涵盖名义起点及首步目标盒，未覆盖整条空间路径。假定实测等于规划位置，无跟踪误差、时延或接触。

|离线复核|结果|
|---|---|
|历史任务工作区|Home EE 低于任务下界 51 mm|
|历史速度监督|继承 0.010 m/s，新任务缺少独立确认|
|历史配置最坏反向|第 3 步后，37.753 mm；相对 45 mm 剩余 7.247 mm|
|历史配置最长持有目标|4751 ms，超过现有末次等待上界 2000 ms|
|SDK 默认参考最坏反向|第 1 步后，48.654 mm；相对 45 mm 超出 3.654 mm|

实际控制器仍执行原有拒绝和停止逻辑。诊断新增 action_reversals、reversal_peak_target_distance_m、reversal_target_margin_m。反向指相邻接纳动作 XYZ 点积小于零，峰值统计反向目标有效期间的实测距离，包含触发越界的采样。没有观测到反向采样时峰值和余量为空。超限不会自动扩大目标阈值。

## 4. 离线验证边界

- 使用原有 64 条模型样本复算，最大绝对误差 1.26×10⁻⁶ 以内。新模型以 CPU ManiSkill lab-v3 原生契约和未训练 Actor 临时导出，10 条合成观测的最大误差 2.99×10⁻⁸ 以内。仅证明导出与推理一致。仓库没有可用于本次验证的已训练 lab-v3 权重。
- 旧 Python 3.12 仿真环境生成临时 checkpoint 后退出时报段错误，项目 Python 3.10 环境重跑正常退出。未将临时权重放入部署目录。
- [新增回归测试](../tests/test_phase6c.py)覆盖任务错配、掩码、坐标、速度分离、Home、目标保护和反向检查。原始 133 行 Ruckig 输出复跑一致。
- 全仓离线回归 814 项通过，5 项因其他模型资产或原生 SDK 不可用而跳过，排除 1 项 GPU 集成测试。
