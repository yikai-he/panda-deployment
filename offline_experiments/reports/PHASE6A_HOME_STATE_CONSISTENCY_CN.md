# Phase 6A｜仿真与实机 Home State 一致性审查

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

**可以进入 Phase 6B 的离线设计和验证，尚不具备实机自动复位的验收依据。** 六任务共用的候选应优先取当前 `lab-v2` 的 `button-open-360`。历史 Reach 七关节角仍是 `lab-v1` Reach 的默认值。选择哪个版本取决于实验协议，不能把两个 Home 的结果混作同一组。现有部署没有把任何一组关节角作为复位命令。

| 结论 | 证据状态 |
|---|---|
| A　七关节索引、正方向、零点约定和标称模型 | VERIFIED，官方 Panda 模型与本地模型一致 |
| B　仿真 FK 与实际初始化 | VERIFIED，v1 复用归档，v2 单次 CPU reset 与独立 FK 对照 |
| C　实验室实际七关节、EE、TCP 和开度一致性 | REQUIRES HARDWARE，未取得同一时刻的实机数据 |
| 仿真动态指垫中心与部署固定 EE 偏移 | MISMATCH，模型表达不同。实机固定偏移在特定开度的准确性 UNKNOWN |
| 两端使用相同物理夹持中心 | PARTIALLY VERIFIED，仿真有明确内表面定义，部署只实现了代理点换算 |
| 现场 Home、工具变换、负载、限制与验收容差 | UNKNOWN，部署目录无 configs/local，示例与历史值均不作为现场配置 |

本文中 M 指相邻仓库 `maniskill-parallel-rl/`，L 指其中 `src/maniskill_parallel_rl/`，D 指部署仓库 `src/panda_deployment/`，H 指 `scripts/panda_hardware_controller.py`。行号对应审查时工作树。未修改生产代码、配置、训练资产或硬件，未运行 Episode。

## 1. 哪个 Home 生效

`LabEnv` 缺省选择 v1，显式构造 `LabV2` 才使用 v2。v2 从 `lab_v2.json` 读取统一 Home，只有 diagnostic 模式允许诊断 Home 覆盖。其 reset 白名单不接受任意 reset_mode。不能仅凭新版文件存在推断上游程序选用了 v2。见 L/envs/real_world.py:31–55,128–175，L/envs/lab_v2.py:9–35,43–85，L/lab_protocol.py:9–15,81–82,105–112。

| 任务 | lab-v1 默认臂 | v1 实际 TCP，B 下 mm，约数 | lab-v2 非诊断默认 | 起始机器人与场景变化 |
|---|---|---|---|---|
| reach | R | (450,0,300) | U | v1 默认 fixed_robot，可显式 randomized_robot。方块与支撑块独立于机器人抽样 |
| push | D0 | (440,0,200) | U | 机器人固定，物体布局另设 |
| button | U | (440,0,360.005) | U | v1 用 Button 专用关节覆盖 |
| window_open | D0 | (440,0,200) | U | 窗户布局和关节状态单独设置 |
| window_close | D0 | (440,0,200) | U | 关窗起始窗扇状态另设 |
| hammer | D0 | (440,0,200) | U | 工具与钉子单独初始化 |

七维单位均为 rad。U 详见下一节。R = [0.61485789, −0.39301158, −0.54839183, −2.28492004, −0.21549006, 1.93698396, −1.39149435]。D0 = [0.60754426, −0.31516982, −0.59429319, −2.48696271, −0.21824281, 2.21158062, −1.40252611]。

- **固定模式由 q 决定**。初始化直接写入 7 臂关节和 6 个全开手指关节，驱动目标同步设定。配置 TCP 是名义参考，运行时由连杆 FK 得出实际 TCP。v1 Reach 仅在选择随机机器人且非中心布局时，以 home_tcp 加扰动及开爪偏移构造 IK 目标。v2 的 home.tcp 和 velocity 不作为独立位置、速度命令。
- ManiSkill 3.0.1 的 `agents/base_agent.py:398–408` 写 qpos、清零 qvel 和 qf。此次 v2 读取全部 13 个速度均为零，手指 q 均为零。未见 reset 后额外沉降步或用目标坐标修正机械臂。缓存的 previous 和 arm.target 用实际初始观测更新，Reach 另将 G 设为 reset 后方块中心。没有据此推断第一物理步之后仍完全静止。
- 依据为 M/configs/real_world.json:28–41、M/configs/lab_v2.json:173–187,271–318、L/agents/panda_robotiq.py:18–53,55–86、L/envs/real_world.py:128–229、L/envs/tabletop.py:371–399。复核 M/docs/results/lab_v1_reach/resets.json:2,5310,9394,16079,22764,29449 六个中心记录，以及 M/docs/results/lab_v2/placements 下六份 JSON 各 10 条，60 条 robot_initial_qpos 均等于 U 加六个零。布局记录是配置证据，不等于 60 次重新实测。

## 2. 七关节映射与独立模型

下表使用 U。Hardware Name 表示 Panda 轴号，libfranka 返回有序数组，没有随样本传输 URDF 名称。限位是官方 Panda 与仿真模型的标称位置范围，不能代替现场约束。各轴均绕**该关节局部 +Z** 右手正转，轴系经过各段固定旋转，不能按 Base 的同一 Z 轴解释。

| Joint | Simulation Name | Hardware Name | U (rad) | U (deg) | Hardware Mapping | Limits (rad) | 状态 |
|---|---|---|---:|---:|---|---|---|
| 1 | panda_joint1 | J1 | 0.62815374 | 35.99056 | +q[0] | [−2.8973,2.8973] | VERIFIED |
| 2 | panda_joint2 | J2 | −0.44883318 | −25.71625 | +q[1] | [−1.7628,1.7628] | VERIFIED |
| 3 | panda_joint3 | J3 | −0.52131018 | −29.86887 | +q[2] | [−2.8973,2.8973] | VERIFIED |
| 4 | panda_joint4 | J4 | −2.17573692 | −124.66054 | +q[3] | [−3.0718,−0.0698] | VERIFIED |
| 5 | panda_joint5 | J5 | −0.22251811 | −12.74935 | +q[4] | [−2.8973,2.8973] | VERIFIED |
| 6 | panda_joint6 | J6 | 1.77509805 | 101.70563 | +q[5] | [−0.0175,3.7525] | VERIFIED |
| 7 | panda_joint7 | J7 | −1.37425602 | −78.73907 | +q[6] | [−2.8973,2.8973] | VERIFIED |

本次读取 active_joints 的前七项顺序正如上表，之后依次为左外、左内、右外、右内指节及左右内指关节。panda_joint8 是固定段，link7 到 F 沿局部 Z 加 0.107 m，不占 q 索引。未发现符号反转、度与弧度混用、附加零位角或夹爪索引混入。实机读取原样保留 q 与 dq，见 D/franky_readonly.py:93–110,133–140 和 [libfranka 0.9.2 RobotState](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot_state.h#L229-L245)。

**独立对照**　实际加载 M/.assets/panda-robotiq/robot.urdf:26–166,300–384。M/tools/prepare_robot.py:25–42,60–77 从 ManiSkill panda_v2.urdf 保留 link0–8 并装配 Robotiq，因此该上游文件不算独立证据。本次另读取 [Franka 官方 Panda Xacro 0.7.1](https://github.com/frankarobotics/franka_ros/blob/0.7.1/franka_description/robots/panda_arm.xacro#L63-L312) 的第 63、96、129、162、214、247、280、308 行起八段。展开 arm_id 与 ±π/2 后逐段比较 parent、child、origin、axis 和 limit，全部一致。对官方定义逐段乘固定变换与轴角旋转，和本地 FK 的 B→F 比较，U 差 0 m（0 mm）、0 rad（0°），R 差 1.12×10⁻¹⁶ m（1.12×10⁻¹³ mm）、9.38×10⁻¹⁷ rad（5.37×10⁻¹⁵°）。这是标称模型对照，未测实机零位、制造误差或基座安装。

## 3. 坐标关系与 Panda Hand 配置

记 T_A_B 把 B 中坐标变到 A，平移列用 A 表达。下图箭头表示从父系到子系的位姿链。

```text
W (Policy World) ── T_W_B ── B (panda_link0)
  └── G 任务目标点              └── FK(q) ── F (panda_link8)
                                            ├── Desk NE ── EE ── T_EE_TCP(w) ── TCP
                                            └── 安装件 ── P ── T_P_TCP(w) ──── TCP
```

两条链描述同一个物理点。若给 TCP 约定随掌部的方向，则有完整刚体等式。

```text
T_B_TCP  = T_B_EE × T_EE_TCP
         = T_B_F × T_F_P × T_P_TCP
T_EE_TCP = inverse(T_F_EE) × T_F_P × T_P_TCP
T_F_EE   = T_F_NE × T_NE_EE
p_B_TCP  = p_B_EE + R_B_EE × p_EE_TCP
```

| 变换 | 旋转和平移 | 来源与可信范围 |
|---|---|---|
| W←B | 固定 Rz(+π/2)，平移 (0,0.16,0) m，即 (−y,x+0.16,z) | 仿真 BASE，L/agents/panda_robotiq.py:36–42，L/envs/tabletop.py:153。部署模板 legacy/configs/policy_reach_cube_ros_smoke.yaml:7–11 相同，现场 UNKNOWN |
| B←F | 随七关节变化，含旋转、平移 | 上节标称 FK |
| F←EE | 可含旋转与平移，固定工具配置下保持不变 | Panda Hand 名称不足以确定实际数值。需读 F_T_EE、F_T_NE、NE_T_EE。EE 原点是所配置运动端点在 F 下的平移列 |
| B←EE | 随机械臂运动 | O_T_EE 是实测配置端点，O_T_EE_c 是指令端点，均非直接的 Robotiq 指垫位置 |
| F←P | 仿真 ft_mount 为单位变换，gripper_mount 为 Rz(π)、(0,0,0.0523005) m | M/tools/prepare_robot.py:60–77，URDF:373–384。仿真已合入适配距离，不能再加一遍 41.5 mm。实际安装 UNKNOWN |
| P←TCP | 位置为两内表面中点，随开度 w 变化。若采用掌部方向则相对旋转为单位阵 | L/controllers/cartesian.py:12–16,31–41。两点本身不能定义唯一三维姿态 |
| EE←TCP | 部署仅实现 EE 系固定三维平移，未配置独立 TCP 旋转 | D/action_adapter.py:60–85。现场标定 UNKNOWN |
| G | W 下目标点，无须假设目标旋转 | lab Reach 从方块初始位置获得，部署旧 Reach 模板为独立坐标，二者任务语义不同 |

[libfranka 0.9.2 字段定义](https://github.com/frankarobotics/libfranka/blob/0.9.2/include/franka/robot_state.h#L30-L112) 区分名义端点、实际配置端点和负载。用户提供的现场条件为实际安装 Robotiq 2F，Desk 工具及动力学选择 Panda Hand。**工具类型 MISMATCH**。刚体偏移不修正质量、质心、惯量、重力和接触估计。没有实际负载数据，无法量化动力学偏差。当前 Reader 只提取部分状态，不能用其既有 EE XYZ 反推全部安装变换。

## 4. 真实部署各环节

| 环节 | 代码实际行为 | 依据 |
|---|---|---|
| 读状态 | 列主序解码 O_T_EE，提取 XYZW、7 维 q 和 dq | D/franky_readonly.py:93–110,133–140，H:232–249 |
| 复位 | 本地交互授权，固定或动态路线均以 robot_base 下 initial_ee_position_base_m 和 ee_quaternion_base_xyzw 为终点，要求保持姿态，逐段检查 EE 和静止 | scripts/panda_reset:1–2，D/episode_reset.py:195–254，H:889–1018 |
| 关节验收 | Dynamic 有 7 维范围窗口，未指定 q_home，也没有最终逐关节目标误差检查 | D/episode_reset.py:51–60,169–178，H:954–975,1002–1010 |
| 夹爪 | 回程后恢复 Robotiq rPR/rSP/rFR。已到位可直接确认，提交后要求更新反馈、命令回显、gOBJ=3 且 gPO 差 ≤3 计数。反馈年龄上限 300 ms，提交后 5 s 超时 | H:55–60,1261–1285,1635–1690 |
| Observation | 按实测 EE 姿态旋转固定偏移，再转 W。物体与开度另入观测 | D/inference.py:113–120,138–144,265–282,326–329 |
| Reach Action | 用提交时实测 EE 重建 TCP，W 下生成并裁剪目标，再用目标保持姿态反算 EE。SDK 收到绝对 EE 位姿，无附加工具 frame | H:730–783，D/action_adapter.py:70–129，D/franky_motion.py:424–430，[Franky 绑定](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L837-L855) |
| Workspace / 成功 | Workspace 和运动误差检查 EE。旧 Reach 成功诊断用 W 下代理 TCP 到独立 G ≤50 mm。lab Reach 用实际指垫中心，另要求 15 mm、持续 0.2 s、开度、支撑、位移和接触条件 | D/franky_motion.py:281–292,312–324,362–372，D/inference.py:459–461，L/envs/real_world.py:454–467，M/configs/lab_v2.json:173–187 |

**未发现同一路径重复加偏移或把 EE 局部偏移直接加到 Base。** Observation 与 Adapter 分别从独立原始 EE 样本计算，目标侧用逆运算。在姿态不变、无裁剪且相同固定偏移时，纯增量前后可抵消，但仍影响策略所见位置和到达判断。Reset 本身只定义 EE，未补偿或验收 TCP。EE 工作空间也不能证明夹爪包络合规。若现场 EE 已在夹持中心，额外非零偏移可能重复补偿，需现场排除。

模板 legacy/configs/policy_reach_cube_ros_smoke.yaml:16–25 的 (0,0,−0.099) m 标为历史估计。旧仓库 `action_execution_no_pc_robotiq2f_longhorizon_yikai.py:43–54` 用 Base Z 加 0.10 m 构造特定绝对目标，不能作为任意姿态的工具标定。现场私有值、实际安装轴向和 EE 原点均未知，所以不输出假定的硬件 TCP 数值。

## 5. 开度与动态 TCP

仿真从左右 inner_finger_pad Link 实时位姿得到内表面点 pᵢ = p_link − 0.003175 R_link[:,1] m，取两点均值为 TCP，间距为宽度。观测宽度为 clip(w/0.085,0,1)。IK 在每次 set_action 时计算当前局部偏移 R_W_Pᵀ(p_W_TCP−p_W_P)，按目标掌部姿态旋转并从目标 TCP 扣除，交给掌部 IK。它使用当前开度，未预知动作执行末的开度。普通环境在控制周期内保持关节目标。额外的同步实验脚本也用相同两点中点检查残差与速度，不能将其实验性完成逻辑当作默认环境行为。见 L/controllers/cartesian.py:12–16,31–58、L/observations.py:14–24、L/envs/real_world.py:230–253、M/scripts/compare_lab_v2_scale.py:25–53。

**三点静态几何核算**　固定 U，复用 M/scripts/lab_robot.py:79–111 的对称指节 FK，内指关节与驱动反号。全开取 0 rad，半开按全开宽度一半求根，闭合取 URDF 外指节上限 0.81 rad。未强求零宽度，闭合极限仍有模型间距。下表 B 下 P、TCP 的 XY 均约 (0.440,0) m，局部偏移 XY 约为零。末列表示沿用全开偏移的误差模，实际 TCP 沿 B 的负 Z 移动。

| 状态 | 驱动角 rad | 宽度 mm | P 的 Z mm | TCP 的 Z mm | P→TCP 局部 Z mm | 相对全开误差 m / mm |
|---|---:|---:|---:|---:|---:|---:|
| 全开 | 0 | 86.011511 | 490.329031 | 360.005031 | 130.324000 | 0 / 0 |
| 半开 | 0.43282106 | 43.005755 | 490.329031 | 348.199532 | 142.129498 | 0.01180550 / 11.80550 |
| 闭合极限 | 0.81 | 0.373096 | 490.329031 | 346.123400 | 144.205630 | 0.01388163 / 13.88163 |

这些是模型几何量，未模拟接触、变形、负载或实际手指间隙。三点不用于拟合完整开度曲线。**不能从这三个样本推断极值或单调性**。开度固定且可重复、同一装配且已实测标定时，Reset 完成后可用该开度的固定偏移验收。回程中夹爪尚未恢复，仍需按实际工具状态检查净空。SAC 变开度时若要保持指垫中心语义，需要开度相关的标定或直接测量。lab Reach 强制打开夹爪，固定开度场景可以单独验证。

**宽度口径 MISMATCH**　H:57–60,224–230 将 gPO 换算为 clip((229−gPO)/226 × 0.08,0,0.08) m。D/robot_state.py:21,32–36 再除以 0.085，最大归一化值约 0.94118。仿真全开为 1，模型宽度与部署可表达上限相差 0.00601151 m（6.01151 mm）。这是软件表示差，不能当作实机真实宽度误差。需要实测 gPO 与内表面间距、夹持中心的关系。

## 6. FK 与数值误差

复用 L 的机器人资产与 M/scripts/lab_robot.py:37–103。v1 读取六任务中心 reset 归档。v2 仅对 LabV2('reach', purpose='diagnostic') 进行一次 CPU reset（seed 7，center=True），读取 active_joints、q、dq、link8、Palm 与观测，未执行动作。将世界位姿左乘 inverse(T_W_B)。位置单位 m，四元数下表为 XYZW，仿真 Pose 原始为 WXYZ，四元数正负等价。

| 条件 | B 下 Flange XYZ | B 下 Palm XYZ | B 下 TCP XYZ |
|---|---|---|---|
| R 全开，URDF FK | (0.450000001,0,0.482624500) | (0.450000001,0,0.430324000) | (0.450000001,−0.000000001,0.300000000) |
| R 全开，v1 归档 | 未用 | 未用 | (0.450000134,0.000000007,0.300000191) |
| U 全开，URDF FK | (0.440000000,0.000000004,0.542629531) | (0.440000000,0.000000004,0.490329031) | (0.440000000,0.000000004,0.360005031) |
| U 全开，v2 实际 reset | (0.440000143,0.000000090,0.542629480) | (0.440000143,0.000000098,0.490328968) | (0.440000143,0.000000105,0.360004961) |

R、U 的 F 姿态均约为 (0.707107,0.707107,0,0)，P 均约为 (0.707107,−0.707107,0,0)。采用随掌部方向时 TCP 同 P。W 下 U 的 TCP 约 (0,0.600,0.360005) m，掌部 WXYZ 约 (0,1,0,0)。FK 全开宽度 0.086011511 m，v1 归档 0.086011469 m，相差约 4.13×10⁻⁸ m（0.0000413 mm）。

位置用欧氏范数，姿态用 R₁ᵀR₂ 的最小旋转角，由 Rotation.magnitude() 计算。使用未舍入的原始数值。

| 对照 | 位置误差 m | mm | 姿态误差 rad / ° |
|---|---:|---:|---|
| R 名义 TCP (0.45,0,0.30) 与 FK | 1.4242e−9 | 0.000001424 | 配置只给位置 |
| R 名义 TCP 与 v1 reset | 2.3291e−7 | 0.00023291 | 同上 |
| R FK 与 v1 reset | 2.3273e−7 | 0.00023273 | 掌部 3.6446e−7 / 0.00002088 |
| U 名义 TCP (0.44,0,0.36) 与 FK | 5.03065e−6 | 0.00503065 | 配置只给位置 |
| U 名义 TCP 与 v2 reset | 4.96466e−6 | 0.00496466 | 同上 |
| U TCP FK 与 v2 reset | 1.87997e−7 | 0.00018800 | TCP 无独立姿态 |
| U 法兰 FK 与 v2 reset | 1.74532e−7 | 0.00017453 | 1.84857e−7 / 0.00001059 |
| U 掌部 FK 与 v2 reset | 1.82311e−7 | 0.00018231 | 1.50326e−7 / 0.00000861 |

**解释**　两组固定初始化均非常接近名义 TCP。U 的约 0.005 mm 差异在双精度 FK 中也存在，属于名义目标与配置 q 的几何残差。仿真与 FK 的更小差异符合浮点计算量级。两者都远小于开度引起的几何变化。现场零点、装配、负载及标定误差无法从这些数字估计。

## 7. 实机现状与统一 Home 设计

当前 Fixed 与 Dynamic 共用 EE 终点。Dynamic 按当前位置、净空平面和终点分段，依赖现场可执行验证器。两模板没有可执行的现场目标，见 maintenance/configs/episode_reset.example.json:2–11、maintenance/configs/episode_reset_dynamic.example.json:2–19、D/episode_reset.py:64–117,133–180。Reset 可脱离 SAC 进程和 FoundationPose，但启动仍绑定 action-xyz/action-task、Policy YAML 和 Robotiq，见 H:97–119,1068–1079,1825–1850。

下面仅为文档结构，null 表示待批准或标定，不能解释为零或跳过检查。

```yaml
home:
  id: button-open-360
  joint_order: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7]
  home_joint_positions_rad: [0.62815374, -0.44883318, -0.52131018, -2.17573692, -0.22251811, 1.77509805, -1.37425602]
  gripper_width_m: null
  tcp_reference: inner_pad_surface_midpoint
site_calibration:
  revision: null
  flange_to_ee: null
  flange_to_palm: null
  tcp_offset_model: null
  gripper_width_model: null
acceptance:
  joint_tolerance_rad: null
  tcp_position_tolerance_m: null
  orientation_tolerance_rad: null
  gripper_tolerance_m: null
```

- q 是唯一臂目标。夹爪目标为实测物理宽度，另由现场映射到寄存器。仿真全开几何作为对照，不能假设实机可实现该宽度。现场标定单独存放并关联工具版本。物体、Goal 和实验布局由场景层提供。
- expected_flange、expected_ee、expected_tcp 及方向从 q、FK、工具链和开度派生为只读验收记录，保留独立实测参考作交叉核验。避免把派生位姿再次作为可编辑运动目标。位置统一 B 下 m，角度 rad，外部四元数逐项标 XYZW，姿态误差用旋转角。
- 验收还需新鲜状态、Idle、实际 dq、规划停止和夹爪稳定确认。缺标定、容差、现场批准或有效安全配置均不可进入实机执行。仿真数据不提供运动授权。

## 8. Phase 6B 可行性与最小范围

项目要求 franky-panda 0.9.1 和 libfranka 0.9.2，D/franky_motion.py:484–497。核对的是指定版本公开源码，7040 实际安装版本和运行行为仍需现场确认。

| 能力 | 源码结论 |
|---|---|
| 绝对七关节运动 | VERIFIED，[JointState 与七维转换](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L594-L617)，[JointMotion](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L778-L797) 默认 Absolute、有限完成 |
| 动力学 | PARTIALLY VERIFIED，[RelativeDynamicsFactor](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L207-L217) 存在。直接 JointMotion 的 Python 构造签名为 double，不能假设接收三分量对象。JointWaypointMotion 绑定显式接收该对象。不可照搬 Cartesian 平移因子 |
| 异步与完成 | VERIFIED，[JointPositions 的 move、join_motion、poll_motion](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L927-L942)。SDK 完成后仍须实测验收 |
| 中断、受控停止 | PARTIALLY VERIFIED，有 [JointPositionStopMotion](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L865-L868) 和 [Robot.stop](https://github.com/TimSchneider42/franky/blob/v0.9.1/python/python.cpp#L981-L986)。现有平滑停止用 CartesianPoseStopMotion，不能直接套用。实际制动距离、异常路径和停止确认 REQUIRES HARDWARE |
| 关节反馈 | VERIFIED，H:232–249 读取实际 q、dq。没有复位目标关节闭环验收 |

建议仅在现有控制器增加独立复位职责。复用 H:852–877,1113–1138,1382–1424 的本地预览确认、停止策略、清旧动作和会话切换，H:1261–1285 的夹爪恢复，H:575–643 的停止确认和故障锁定。H:1877 创建的同一 Robot 和状态读取器应由控制器独占。复位模式不加载 Policy Adapter，不能并行启动第二个 FCI 连接。复位期间禁止策略接管，成功返回 disarmed，下一轮重新授权。

**关节路径必须另行验证。** D/franky_motion.py:263–292,362–417 的 Cartesian 段预算、直线工作空间、固定姿态和 EE 目标残差不能证明关节路径安全。需核对关节顺序、单位、初始与目标 q、实际和指令 q/dq、逐轴位置余量与速度、加速度、jerk、跟踪偏差、逐轴最终误差及超时。对与实际规划器一致的完整返回轨迹或保守包络做全臂自碰撞、连杆、适配器、夹爪全开度、可能持物及制动余量检查，覆盖桌面、相机、支撑件、物体可能区域和工装。对段间也需连续碰撞验证或有证据的保守界，不能只查采样端点。路径不确定、物体超出已验证布局或状态偏离时拒绝或受控停止。保留全程在线状态、接触、碰撞、超时、停止回读和 fault 处理。静止后再恢复夹爪，并按最终开度重验 TCP。现有 D/franky_motion.py:433–482 的停止流程需按运动模式区分并复核。

先保留已验证的 Fixed/Dynamic 返回路线作为可选路径，不强制每个任务同时采用两种模式。某些终点可能需要先安全退出接触区，再从已验证区域进入关节返回。最终统一 q 与中途路径是两项独立要求。Phase 6B 首先做离线配置校验、路径验证及 Fake SDK 生命周期测试，现场批准前不执行实机运动。

## 9. 最少现场证据与直接回答

1. **关节与坐标**　确认 Panda 型号、SDK 版本及 Base 定义。取得同一静止样本的 q、dq、O_T_EE、O_T_EE_c、F_T_EE、F_T_NE、NE_T_EE、时间与 Robot Mode。用 O_T_EE × inverse(F_T_EE) 交叉核对法兰 FK。单姿态不能排除全部关节符号或零偏问题，优先使用已有不同姿态记录。
2. **工具与开度**　确认 Robotiq 型号、安装方向、适配板和传感器尺寸，测 T_F_P 或独立测 T_EE_TCP。记录 Home 开度下 gPO、物理内侧间距、两指垫中心和掌部方向。变开度任务补全开、半开、闭合的同步读数与重复性，必要时补开闭回差。独立核对 Desk 的负载质量、质心、惯量与真实总成。
3. **复位许可**　确认现场批准的起始区域、障碍与物体变化范围、关节及运动限制、停止验证和验收容差。经批准后再以重复测量评估构型、TCP 和夹爪复现性。

| 问题 | 回答 |
|---|---|
| 1. q 能否作候选 | 可以，跨任务优先 U，复现 v1 Reach 用 R。不能直接当作已批准目标 |
| 2. 是否到达配置 TCP | 仿真近似达到，R 和 U 的实测差分别为 2.3291e−7 m（0.00023291 mm）和 4.96466e−6 m（0.00496466 mm） |
| 3. 两端 TCP 是否同义 | 仿真明确，部署代理点尚未实测对齐 |
| 4. 实机偏移正确吗 | UNKNOWN，不能由 Panda Hand 名称或历史值判断 |
| 5. 重复或遗漏 | 未见软件重复旋转或加偏移。Reset 缺 TCP 验收，SAC 缺开度相关项。物理上是否重补偿取决于现场 EE |
| 6. 是否需要动态补偿 | 可重复固定开度可标定单点，变开度精确夹持需动态模型或实测 |
| 7. 软件可解决什么 | 统一关节顺序和单位、派生几何、开度映射接口、任务解耦、状态验收及路径验证 |
| 8. 必须测什么 | 工具与负载、开度曲线、基座与端点、实际误差、停止性能和环境净空 |
| 9. 能否进入 6B | 可进入离线设计和验证，现场数据与完整路径许可尚缺 |
