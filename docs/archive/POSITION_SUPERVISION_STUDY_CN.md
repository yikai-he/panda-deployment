# Phase 3A · Panda 连续 SAC 的位置误差监督

> 文中以路径标注的历史实验结果或旧模型未随仓库提供。

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../DAILY_STARTUP.md)。

**离线研究，未接入实机。** 基线为 main 的 `1d31638` 加当前未提交的 Phase 1/2 修改。[实验入口](../../offline_experiments/position_supervision/README.md) · 本次结果（`../../offline_experiments/position_supervision/results/20261219T143145077330Z`） · [前两阶段设计](HARDWARE_CONTROLLER_REFACTOR_CN.md)

## 1. 研究动机（Research Motivation）

研究问题是共享位移预算在什么情况下排除反馈动作、能保护什么、其他观测量能否提供额外信息。合成偏差矩阵中，Push 与 Reach 合计 840 条轨迹有 330 条未达到 200 步；其中 167 条的拒绝没有同时触发 B 的独立告警。这里使用特意跨越边界的均匀场景组合，没有估计实机故障概率。观测到的差异不足以认定哪条被拒动作物理安全。

## 2. 当前控制器设计（Current Controller Design）

对照 `scripts/panda_hardware_controller.py` 中的 arm、supervise、submit_xyz_action、submit 和 handle_action，以及 `franky_motion.py`、`action_adapter.py` 的实际分支。

- 授权时记录实测 EE 原点。armed 期间检查实测位置距原点的偏移。Push 首目标直接查距原点，Reach 首目标经 check_translation 的 authorized_start 分支检查；原点、M、C 相同时由共享预算覆盖。流式更新没有全程离原点 L 的限制。
- 新一轮先监督旧活动目标。运动中检查互锁、工作空间、速度；流式 Reach 独立检查 M−C；两任务检查 M 到当前活动目标及姿态。非流式另有相对起点、静止与落点检查。若已停，此轮候选仅作分析。未要求每个更新前到达或静止。
- 动作经最新样本和已接纳的适配器状态计算。固定姿态下检查命令方向、共享预算和 M、C、T、M+(T−C) 四点空间。错误映射可优先返回 target_outside_workspace 或 target_step_limit，保留底层 shadow_check。M−T 在这里影响拒绝映射，并非额外逐点到达门槛。
- 接纳后才推进策略状态。Reach 与最近下发目标（首次用 C）相差超过 1e−12 m 才更新手臂；Push 要求 XYZ 非零且累计目标发生变化。末步若有未结束运动，即使目标相同也发送有限运动。显式位置拒绝终止任务；过期状态包例外、会话检查和队列覆盖沿用前两阶段的真实控制器回归，合成研究不生成这些包。
- 纯位置实验使用原 ActionAdapter、check_translation、check_motion_safety、check_motion_envelope，模拟有效授权、恒定合法姿态、无接触碰撞、有效连接与反馈、单一未结束流。每个策略时刻代表一个有效控制快照，速度按策略间隔估算。未用 125 ms 代替控制器的设备采样 TTL。中间监督帧、实际 SDK 完成、静止确认、夹爪、实时抖动、网络及最终期限没有被这一投影模拟。

## 3. 数学定义（Mathematical Definitions）

绝对位置均用 Robot Base 的 EE，代码输入单位 m，下文数值用 mm。Mₜ 取当前实测，Cₜ 取同快照的 O_T_EE_c，Tₜ 为待审候选，Tₜ₋₁ 为前一接纳目标，M₀ 为授权实测，L 为 max_step_m。最新下发与最新接纳可不同。TCP 通过标定平移及旋转映射；两份 smoke YAML 在本姿态下取 EE 加 (0,0,−99) mm，基座到世界为 (−y,x+160,z) mm。该偏移未经实机验证。

aₜ 为世界系无量纲策略动作，前三维乘任务尺度得到 requested；Push 另有范数限幅得到 limited。动作在训练盒内裁剪，再转回基座 EE。Δx 为处理后相对当前参考的增量（Push 相对旧目标，首步和 Reach 相对 M）。固定姿态及同一变换下方可相减。d_request 在 Reach 可显著不同于 ‖Δx‖。原始夹爪分量固定 0。

| 量 | 定义 | 逐步 CSV |
|---|---|---|
| 跟踪向量、误差 | e=M−C，r=‖e‖ | error_xyz、track_mm |
| 规划剩余距离 | p=‖T−C‖ | plan_mm |
| 目标距离 | q=‖T−M‖ | target_mm |
| 请求变化 | d=‖T−Tₜ₋₁‖，首步空 | request_mm |
| 共享预算、余量 | B=r+p，R=L−B | budget_mm、remaining_mm |
| 原点位移 | ‖M−M₀‖，另记首目标 ‖T−M₀‖ | origin_mm、auth_mm |
| 方向 | cosθ=e·Δx/(r‖Δx‖)，任一零向量时空 | angle_cos |
| 增长 | rₜ−rₜ₋₁、qₜ−qₜ₋₁，除以时间间隔得速率 | track_delta_mm、target_delta_mm、growth_mm_s、target_growth_mm_s |
| 新旧目标比较 | q−‖Tₜ₋₁−Mₜ‖，负值表示新目标更近 | change_vs_active_mm |

注意，同一 M 下比较新旧目标与相邻两帧 q 的差分不同。时间从零开始，动作从 1 编号。方向扫描的 angle 是设计角，零向量的实测 angle_cos 仍为空。

## 4. 基线分析（Baseline Analysis）

三角不等式给出 q ≤ r+p=B，且 r≤B、p≤B。因此在精确算术和同一快照上，B≤L 蕴含三项均合格。反向推论不成立。例 r=5、p=17、q=12，单独均 ≤20，B=22。d 和距授权原点的距离还取决于历史，不能由此推出。不同帧的 M、C 已改变，提交时 B 合格也不能保证下一帧旧目标距离或跟踪误差合格。姿态、空间、速度、时序和互锁均不能由 B 代替。

[oracle.csv][oracle] 对照冻结文件中可一一对应的 44 条场景，逐条比较接纳数、拒绝数、模拟提交数、首次拒绝步、拒绝原因。包含两任务、五档偏差、四类输入、两条交替及阻塞与慢跟踪。全部一致。原有 65 条 Fake ROS/Robot/Clock 测试另行运行真实 run_controller，核对完整摘要。二者范围不同，不能把其余新合成轨迹称为完整控制器仿真。

## 5. 对照方案（Compared Supervision Schemes）

| 方案 | 独立问题 | 输出 |
|---|---|---|
| A 当前基线 | 当前位置门控将怎样处理 | 唯一推进接纳状态的方案 |
| B 独立量 | r、p、q、d、首目标距原点各自是否 >L | 每项标志和并集，另存 origin_over，移动时不计入并集 |
| C 方向 | 相同 r 下几何边界如何变化 | B>L、夹角、解析区间、余量和目标靠近程度 |
| D 时间 | 偏差是否持续或增长 | 五帧窗口、连续异常、增长信号；原瞬时监督始终保留 |
| E 任务 | 新增量、累计目标、最新实测参考有何不同 | 任务特定参考及历史；覆盖表只用 q 或 d 超 L 作对照标志 |
| F 综合诊断 | 组合信号能发现哪些模式 | 突变、无响应、增长、累计领先、稳定偏差、回落、滞后相容、正常相容或 Unknown |

先生成 A 轨迹，再让 B–F 逐帧读取同一任务、时间、M/C/T、动作与配置。影子方案不影响 A。coverage.csv 的 both_flag 仅表示同帧均有信号，不能证明同一物理原因。both_clear 为均无信号，baseline_only 为仅 A 拒绝，extra_alert 为 A 接纳但有提示，unknown 为先行监督中止。判定差异见 [分歧明细][disagree]。

## 6. 实验设置（Experimental Setup）

[完整配置][config] 与 [版本及源码哈希][meta]。初始 M=(250,125,500) mm，合成基座空间 [0,1]³ m，L=20 mm，批准配置对应 10 mm/s、25 mm/s²、250 mm/s³，期限 60 s。默认 8 Hz，最长 200 个动作。下列数量合计 2657 条序列或单点，120235 次实际到达模拟准入的请求，不含反事实尾段。

| 编号 | 设计 | 数量 |
|---|---|---:|
| 1 | 两任务 × 12 档偏差 × ±X/±Y/±Z/单位 (1,1,1) × 同向、反向、零、纠偏、交替 | 840 |
| 2 | 两任务 × 12 偏差 × 11 幅值 × 0°/90°/180°，单点 | 792 |
| 3 | 两任务 × 12 偏差 × 0° 至 180° 每 5°，另做 101² 点 XY 网格 | 888 + 122412 网格点 |
| 4 | 两任务 × 2 频率 × 7 响应/方向条件 | 28 |
| 5 | Push 九种推进和反馈规则 | 9 |
| 6 | 两任务 × 10 种测量 × 5 固定种子 | 100 |
| 7 | 本工作树的历史记录清查 | 0 条可用实机序列 |
| 8 | 两种精度 × 5 原点 × 7 方向 × 3 边界位置 | 210 |

偏差为 0、1、2、3、4、5、6、8、10、12、15、20 mm。幅值为 0、0.01、0.02、0.05、0.10、0.12、0.20、0.30、0.50、0.75、1。默认 Push 0.04、Reach 0.12。+X 为基座方向，实际策略世界输入为 +Y。

**固定轨迹**包括单点实验和给定的传感器序列。中止后标记 counterfactual=True，冻结最后接纳参考，不再推进。**闭环合成**包括实验 1、4、5；状态由 A 的接纳和响应模型更新，第一次拒绝或先行中止即结束。不同频率、模型和反馈规则会产生不同轨迹，不能逐帧作因果配对。没有 B–F 替代接受后的轨迹。

接纳率和显式拒绝率分母为 attempted，先行监督中止不算动作拒绝。completion 仅为达到试验步数上限，单点仅表示通过该点。motion_complete 与 task_success 留空。summary.csv 的比率汇总动作，误差按轨迹统计，离散度为组内样本标准差；随机对照只在同场景五种子内计算。

## 7. 合成动力学假设（Synthetic Dynamics Assumptions）

记 cap(v,h) 为按范数截断到 h，dt=1/f。以下公式用 mm。

- 实验 1 直接指定 C=M−bu。正反及交替时 M′=M+cap(T−M,0.2)，其余固定 M。纠偏输入沿 −u，大小 min(1,b/任务尺度)。外加偏差不会因动作自动消失。
- 实验 4 起始 M=C。C′=C+cap(T−C,9dt)。理想 M′=C′；一阶 M′=M+(C′−M)(1−exp(−dt/τ))，τ=0.15 或 1.2 s；延迟 0.5 s；限速 4 mm/s；速度和加速度模型将期望速度截到 8 mm/s，再把速度变化限到 20dt mm/s。第七组用慢一阶响应，在 t=2 s 反转。没有模拟关节、接触、真实插补或 jerk 动力学。
- 实验 5 固定 C=M 隔离目标累积。理想跟随、每步跟随差值的 22%、每步 0.05 mm、完全不动、前 15 步后不动、步骤 9–20 暂停后恢复（其余最多 1.1 mm/步）、每 40 步反转、持续同向、反馈纠偏。后三组最多 0.2 mm/步，反馈 a=clip((10−旧目标领先量)/5,−1,1)，首步 1。
- 实验 6 给定 C 沿 X 每秒增加 2 mm。除 clean 外加 σ=0.06 mm 的高斯噪声。第 21 帧开始分别注入 +4 mm、单帧或四帧 +12 mm、0.15 mm/帧漂移、幅值 3 mm 周期 8 帧的正弦、冻结、延迟 6 帧或 6 mm 指数回落（15 帧时间常数）。标签为注入区间，包含数值暂时为零的帧；clean 和仅高斯为阴性。种子 17、31、47、71、101 全部保留。

## 8. Reach 结果（Reach Experimental Results）

实验 1 两任务等权分配场景。若只看请求通过率，长轨迹会贡献更多请求，掩盖首步失败。下表来自 [overview.csv][overview]。

| 任务 | 接纳/尝试 | 手臂提交 | 显式拒绝率 | 达 200 步 | 提前结束 | 仅共享预算触发 |
|---|---:|---:|---:|---:|---:|---:|
| Push | 49512/49692 | 36512 | 0.362% | 240/420 | 42.86% | 98/180 |
| Reach | 54002/54152 | 25504 | 0.277% | 270/420 | 35.71% | 69/150 |

Reach 正向 12 mm、+X 偏差下，0/1/2/3 mm 均接纳 200 步；4 mm 已出现浮点首拒，5/6/8/10/12/15/20 mm 均首拒。5 mm 时 p=17、r=5、q=12、R=−2 mm；反向 p=7、R=8 mm，200 步通过。正向七种轴合计 28/84 达到上限，反向 77/84。恒定纠偏 78/84。交替动作在上一目标未到达时可被接纳，实验 1 的 Reach 有 5771 个已接纳点触发 B 的额外标志（前后目标变化 d 超限）。不能用候选到实测的距离代替目标替换幅度。

[图 1 接纳率][1] · [图 2 首次拒绝][2] · [图 3 平均余量][3]。图 2 纵轴为对数，无拒绝处留空，重合的系列可查 [逐回合表][episodes]。

## 9. Push 结果（Push Experimental Results）

固定姿态下，Push 以已接纳目标为参考。令 uₙ 为适配后增量，sₙ=Mₙ₊₁−Mₙ，首点以 M₁ 播种。候选领先向量 gₙ=Tₙ−Mₙ 满足

$$g_1=u_1,\qquad g_{n+1}=g_n+u_{n+1}-s_n,\qquad B_n=\|g_n+e_n\|+\|e_n\|.$$

同向、无裁剪、C=M、固定每步增量 u 和推进 s 且 0≤s<u 时，gₙ=nu−(n−1)s。严格超过 L 的首步为

$$n_* = \left\lfloor (L-s)/(u-s)\right\rfloor +1.$$

若已存在沿动作方向的恒定偏差 r，将上式中的 L 换成 L−2r，并把首步下界设为 1；反向须保留绝对值。若是恒定目标滞后 h（Mₙ=Tₙ₋₁−h），则 gₙ=h+u，不会按步增长。比例响应 sₙ=αgₙ 则 gₙ₊₁=(1−α)gₙ+u，极限 u/α。只在该假设和未裁剪区间适用。

a=1 的原始 5 mm 请求在 8 Hz 下经 10/(√3×8) 得 u=0.7216878365 mm。完全阻塞时第 28 步 g≈20.2073，慢跟踪 s=0.05 时第 30 步 g≈20.2006，均与公式相符。此时 r 恒为零，单独监视 r 会漏掉累计领先。

| 场景 | 接纳 | 首次拒绝/相对时间 | F 首次提示 | q 峰值 mm |
|---|---:|---|---:|---:|
| 理想 | 200 | — | — | 0.722 |
| 比例 22% | 200 | — | 5 | 3.280 |
| 慢跟踪 | 29 | 30 / 3.625 s | 5 | 20.201 |
| 不动 | 27 | 28 / 3.375 s | 5 | 20.207 |
| 中途停止 | 42 | 43 / 5.250 s | 18 | 20.207 |
| 暂停恢复 | 200 | — | 11 | 9.382 |
| 每 40 步反转 | 200 | — | 5 | 10.634 |
| 恒定同向 | 37 | 38 / 4.625 s | 5 | 20.024 |
| 反馈纠偏 | 200 | — | 5 | 10.000 |

F 会在可恢复、正常比例响应中提示。仅凭前五个点无法把潜在阻挡、夹持、测量冻结或正常延迟区分开。实验 1 的固定实测纠偏也会持续累积 Push 目标，+X 的 1/3/5/10 mm 均在第 28 步被拒。实验 5 的反馈策略读取旧目标领先量，因而产生不同闭环轨迹。

![Push 目标领先][7]

[图 8 两种误差][8] · [图 9 正常、受阻及恢复][9]。图 7 的 M 和 C 重合是有意设置。

## 10. 方向敏感性（Directional Sensitivity Analysis）

Reach 在未裁剪、固定姿态和标定下有 T=M+Δx。令 a=‖Δx‖，r=‖M−C‖，L=20 mm，则

$$B=r+\sqrt{r^2+a^2+2ra\cos\theta},\quad \|\Delta x+e\|\le L-r.$$

三维接纳域是球心 −e、半径 L−r 的闭球（r>L 时空集）。实机候选还要过姿态、工作空间、授权和其他保护。对 r≤L，沿射线的 a 必须非负并落在

$$-r\cos\theta\ \pm\sqrt{(L-r)^2-r^2\sin^2\theta}$$

两个根之间。根号内小于零或上根为负时没有非负解。对 r,a 均正的情况也可直接查 cosθ≤(L²−2Lr−a²)/(2ra)。

- 同向 B=2r+a；反向 B=r+|r−a|，允许 max(0,2r−L)≤a≤L；垂直 B=r+√(r²+a²)，要求 a²≤L²−2Lr。
- r=0 允许 a≤L；0<r<L/2 时原点在球内，每个方向有正长度区间。r=L/2 时零动作在边界，非零必须有负投影。
- L/2<r<L 时原点在球外，零动作被排除，反向纠偏还存在最小幅度；r=L 仅 Δx=−e；r>L 无解。零动作 B=2r，完全回到命令位置 B=r，二者的物理意义不同。零向量不定义夹角。
- 例如 r=12、旧目标距离 8，若改为 T=M，则 q 从 8 降至 0，B=24 仍拒绝。这是解析反例。实验 1 中实际拒绝行未出现新目标严格更近的实例。接近 M 不保证规划器从 C 所需运动小。共享预算可约束最坏情况下的两段路径，物理价值需额外证据。

| Reach 偏差 mm | 同向/反向 B，mm | 理论最小角度 | 5° 网格首次通过 | 接纳方向/37 |
|---:|---:|---:|---:|---:|
| 1 | 14 / 12 | 0° | 0° | 37 |
| 3 | 18 / 12 | 0° | 0° | 37 |
| 4 | 20 / 12 | 0° | 5° | 36 |
| 5 | 22 / 12 | 62.18° | 65° | 24 |
| 8 | 28 / 12 | 109.47° | 110° | 15 |
| 10 | 32 / 12 | 126.87° | 130° | 11 |
| 12 | 36 / 12 | 141.06° | 145° | 8 |
| 15 | 42 / 18 | 162.85° | 165° | 4 |
| 20 | 52 / 28 | 无 | 无 | 0 |

方向非对称指标为固定幅度下反向接纳标志减同向标志，另存同向预算减反向预算。在 5 mm 下 Reach 两指标为 1 和 10 mm，Push 为 0 和 0.4 mm。角度网格等权，与在球面按面积取样不同。4 mm 的差异见第 14 节。

![图 4 方向扫描][4]

## 11. 时间特征（Temporal Error Analysis）

D 的五样本窗口记录均值、最大值、总体标准差、RMS、首末斜率与持续长度。斜率 >1 mm/s 或 r>2 mm 连续三帧提示，持续时长为连续帧数/f。瞬时对照是 r>2 mm。F 再考虑单帧 |Δr|>1.5 mm 及窗口内 q 增长 >1 mm；按突变、无响应、增长、领先、稳定偏差、回落等顺序给出模式。标签和布尔告警分别保留。所有参数只用于描述性研究，未接入控制器。

### 11.1 正常滞后和反转

实验 4 的非反转六组均达到 200 步。Reach 慢一阶的 r 峰值为 10.247/10.574 mm（8/20 Hz），限速组为 11.5/11.8 mm。M 落后 C，继续同向时 e 反向，预算可维持约 12 mm。慢一阶 2 s 反转后动作与 e 同向，分别在第 17/41 步触发 B=28.624/29.158 mm，d=23.087/23.635 mm。两例同时触发其他单项标志；不可只归咎于共享预算，也没有注入障碍。

Push 的原始 0.2 mm 在 8/20 Hz 分别为 1.6/4.0 mm/s；高幅输入触发限幅后每步上限分别为 0.72169/0.28868 mm，每秒同为 5.7735 mm。慢一阶的 r 峰值分别为 1.822/4.700 mm。Reach 的 12 mm 是重定位请求，不能直接乘频率作为实际速度。200 次采样的首末跨度为 24.875/9.95 s，不能按相同步数推断相同时间。

![图 12 步数与秒][12]

### 11.2 合成异常

以注入帧为阳性。共同前缀含 8371 行，包括停止帧，对 80 个有注入的回合按首次命中统计延迟，未命中不算零延迟。P/R 为精确率和召回率。基线事件是主动拒绝或先行中止，作为描述性对照，未用作真值。

| 共同前缀方法 | TP / FP / TN / FN | P / R / F1 | 命中事件 | 命中平均延迟 s |
|---|---|---|---:|---:|
| 瞬时 2 mm | 1111 / 0 / 5600 / 1660 | 1 / .401 / .572 | 70 | .389 |
| D | 1269 / 0 / 5600 / 1502 | 1 / .458 / .628 | 80 | .109 |
| F | 1269 / 0 / 5600 / 1502 | 1 / .458 / .628 | 80 | .109 |
| 共享预算超限 | 32 / 0 / 5600 / 2739 | 1 / .012 / .023 | 32 | 3.020 |
| A 终止事件 | 72 / 0 / 5600 / 2699 | 1 / .026 / .051 | 72 | 2.186 |

[完整固定轨迹][detection] 含 20000 帧，其中 11629 帧为反事实。D 为 6022/0/9150/4828，F1=.714；F 为 7401/876/8274/3449，F1=.774。F 的 876 个误报包含突变恢复和停止后冻结参考造成的假性累计领先，不能外推为运行中的误报率。共同前缀零误报也不能证明通用性。延迟场景中 Reach 的 F 命中全部五个事件，但仅检出 20/900 个注入帧。实验 4 未注入故障，D 对已接纳 Push/Reach 仍额外提示 403/1616 次，故不应以 D 或 F 替代安全门控。

| 实验 6，每任务每组 5 种子 | Push 接纳数，均值±样本 SD | Reach 接纳数，均值±样本 SD |
|---|---:|---:|
| 干净、仅高斯（各组） | 200±0 | 200±0 |
| 偏置突入、单帧、四帧、指数回落（各组） | 20±0 | 20±0 |
| 振荡 | 21±0 | 21±0 |
| 漂移 | 115.2±0.45 | 47.6±0.55 |
| 冻结 | 84±0 | 83±0 |
| 延迟 | 164±80.50 | 164±80.50 |

100 回合中 52 次速度监督先中止，5 次旧目标运动范围中止，15 次预算拒绝，28 次达到步数。突入 4 mm 的传感器偏置与从授权时就存在的静态偏差有不同的速度表现。延迟组每任务四次达到步数，一次因速度中止。高斯噪声的 σ 与实际传感器无标定关系。

[图 10 异常事件检出][10] · [图 13 五种子依赖][13] · [共同前缀明细][prefix]

## 12. 动作空间错配（Action Space Mismatch）

世界 XYZ 原始动作范围 [−1,1]³。忽略训练盒裁剪、固定姿态下，令 H 为世界到基座的旋转，Reach 的可行集合为

$$[-1,1]^3\cap\{a:\|100Ha+e\|\le L-r\}.$$

本配置球内点最大范数 ≤20 mm，完全位于 100 mm 半边长的旋转立方体内。因此公共预算的三维体积占比为 4π(L−r)³/(3×200³)，相对无偏差球为 (1−r/L)³，r>L 时取零。若接近训练盒边界，实际原始动作接纳域要取裁剪映射的原像。多个原始动作可以映射到同一目标。以下几何比例不等于 SAC 动作概率，也不涵盖所有实机保护。

| r，mm | XY 网格接纳率 | 相对无偏差球体积 | 占原始 XYZ 立方体 |
|---:|---:|---:|---:|
| 0 | 76.87% | 100% | 0.41888% |
| 3 | 55.63% | 61.41% | 0.25724% |
| 5 | 43.33% | 42.19% | 0.17671% |
| 8 | 27.62% | 21.60% | 0.09048% |
| 10 | 19.22% | 12.50% | 0.05236% |
| 15 | 4.84% | 1.56% | 0.00654% |
| 20 | 0.0098% | 0% | 0% |

XY 网格在 [−20,20]² mm 均匀包含两个端点，Δz=0，e 沿 +X。101² 点的边界计数与连续面积有差异，r=20 的唯一格点无体积。[原始比例][area]。

![图 5 接纳域][5]

[图 6 动作空间比例][6]。实验 2 三方向与 11 幅值逐点等权，Push 接纳 274/396、限幅 180/396，Reach 接纳 155/396、裁剪 24/396。原始位移与适配后差向量范数均值为 0.922 和 1.667 mm。Reach 在 r=5 时沿 0°/90°/180° 实测网格最大通过幅值分别为 0.05/0.12/0.20，连续同向理论上限 0.10 的等号在此原点发生舍入拒绝。0.20 的逆向值也不代表其余原点必然可用。按实际最早失败的 shadow_check 分解，363 次拒绝中 154 次为首目标原点门槛，209 次为共享预算。没有硬件工作空间拒绝；训练盒裁剪单独统计。实验 3 的 308 次拒绝均由共享预算触发。

## 13. 保护覆盖与局限（Safety Coverage and Limitations）

实验 1 按 A 和 B 的逐点对照。独立量同时多项超限的点为 Push 12、Reach 17。新增信号不一定说明动作异常。

| 任务 | 均无信号 | 同时标记 | A 拒绝、B 未提示 | A 接纳、B 提示 | 未判定 |
|---|---:|---:|---:|---:|---:|
| Push | 49512 | 82 | 98 | 0 | 0 |
| Reach | 48231 | 81 | 69 | 5771 | 0 |

若用 B 并集替代共享预算，将改变至少 167 次拒绝的覆盖，还会给已接纳的目标替换增加限制。不同方案的判定不用于重新推进轨迹。实验 6 有 57 次先行监督停止，独立动作对照标为 unknown。不能从候选余量为正推定可以越过速度、工作空间、姿态或硬件保护。对单帧异常，等待连续帧数本身会增加检测延迟；未让时间分析推迟 A 的任何停止。

[图 11 终止分布][11] · [保护覆盖][coverage] · [逐步明细][ticks]。原始表中可搜索 failed check 对应的 shadow_check、receipt_reason 和 supervision。跟踪向量字段实际为 error_x、error_y、error_z。

**真实数据缺口。** 当前项目含冻结测试、两份复位示例和模型清单，未发现可配对的历史 Panda episode、live_results.jsonl、ROS bag、硬件动作回执或 MotionResult 序列。清查仅限本工作树，不包含实验室其他机器。见 [inventory.csv][inventory]。没有补造 C 或把测试数据当作实测。仅有终止摘要时无法重建误差变化。

后续最小采集集为 session、episode、动作序号和关联状态序号，设备时间及接收/提交/监督单调时刻，同快照 M、C 及姿态，候选、已接纳、已下发 T，TCP 标定和坐标变换，动作与限幅原因，原点、任务、L、动力学配置、期限、回执和最终结果。判别阻挡还需要独立的接触/碰撞、力矩、速度、模式与数据新鲜度证据。只有位置时物理原因保持 Unknown。

## 14. 数值稳定性（Numerical Stability）

共享预算沿用 hypot(T−C)+dist(M,C)，比较严格 >L。取 T=M，Mₓ=0.25 m、Cₓ=0.24 m，则 2×abs(0.25−0.24)=0.020000000000000018 m。10 mm 零动作可因此首拒。Reach 4 mm 偏差加 12 mm 同向动作也处于等号边界，+X 的 R≈−1.735×10⁻¹⁴ mm；−X 实验中先通过两次，第 3 步拒绝。

[数值扫描][float] 将标量原点 0、0.125、0.25、0.5、1 m 复制到三轴，按七个单位方向构造 10 mm 偏差，以 nextafter 向近/远方向调整非零分量一个可表示数。每种精度每类 35 例。

| 输入存储 | 略小通过 | 数学等号通过 | 略大通过 |
|---|---:|---:|---:|
| float32 | 35/35 | 27/35 | 0/35 |
| float64 | 35/35 | 12/35 | 0/35 |

表中使用相应存储精度做差，math.dist 和 math.hypot 返回 Python 浮点数，另列 2×dist 和 NumPy 同精度求和。float32 是对照。没有改变生产公式、舍入或容差，也不能由此推断低精度更合适。

## 15. 主要发现（Main Findings）

1. **RQ1、RQ2**。共享预算可排除看似合理的反馈动作。Reach 5 mm 偏差正向首拒，反向完成 200 步；正常一阶滞后叠加反转也会拒绝。方向差异来自 e 与 Δx 的合成。
2. **RQ3**。Reach 可行域平移并缩小，偏差 5 mm 时三维体积较零偏差减少约 57.81%。实际策略影响取决于动作分布、裁剪及现场状态，当前无法给出实机比例。
3. **RQ4、RQ5**。跟踪误差描述实测与规划器，目标间变化描述替换，目标距离描述剩余任务请求。Push 在 r=0 时仍可因累计目标超前中止；Reach 在 q 固定时仍可因方向反转中止。可以共用几何量和保护证据，任务解读需分别处理。
4. **RQ6**。趋势能提高部分注入的可见性，但也会把正常滞后标成增长，把冻结测量和真实不响应混淆。单靠位置不能确认阻挡。
5. **RQ7、RQ8**。同帧预算对 r、p、q 有数学包含关系。不同时间的旧目标、跟踪误差和瞬时互锁仍有独立价值。持续无响应、累计领先或大幅目标替换值得保留保护覆盖，不能据此判定每次拒绝都必要。离线证据支持分项归因和诊断验证，尚不支持删除或放宽保护。

## 16. Phase 3B 建议及复现（Recommendations）

优先验证**保持 A 作为参照的任务分项影子诊断**。先在获批历史轨迹上对齐提交前与监督后时刻，分层报告 Push 目标领先、Reach 反转、共享预算唯一触发、多项同时触发及先行互锁。再用独立标注比较误报、漏检、延迟和 Unknown 比例，并核实数值边界与坐标标定。任何控制语义修改均另行设计、评审和实验室验证。本次未实施 Phase 3B。

```bash
# 在 panda-deployment-github 根目录
export PYTHONPATH="$PWD/src:$PWD" PYTHONDONTWRITEBYTECODE=1
unset PANDA_ROBOT_ADDRESS
python3 -m offline_experiments.position_supervision.run
python3 -m offline_experiments.position_supervision.run --experiment 6 --seeds 17 31 47 71 101
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PANDA_GPU_REGRESSION=0 python3 -m pytest -p no:cacheprovider -q -ra --tb=short
sha256sum -c offline_experiments/position_supervision/before.sha256
git diff --check
```

两次全量实验的 episode_metrics、coverage、detection、oracle 四张表逐字节一致。[测试记录][pytest] 中 615 项通过、7 项跳过，含原 102 项控制器回归、其中 65 项冻结轨迹，以及 24 项新增离线研究测试。跳过项涉及 GPU、模型、PyTorch 和原生 RealSense 对照。Python 3.12.3，NumPy 1.26.4，Matplotlib 3.6.3。没有执行真实硬件操作。输出目录按 UTC 隔离，图表均另存同名矢量 PDF。

[1]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/01_bias_acceptance.png
[2]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/02_bias_first_rejection.png
[3]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/03_bias_mean_remaining.png
[4]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/04_direction.png
[5]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/05_region.png
[6]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/06_ratio.png
[7]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/07_push.png
[8]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/08_push.png
[9]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/09_block.png
[10]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/10_detection.png
[11]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/11_endings.png
[12]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/12_rates.png
[13]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/figures/13_seeds.png
[oracle]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/oracle.csv
[disagree]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/disagreement_cases.csv.gz
[config]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/config.json
[meta]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/metadata.json
[overview]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/overview.csv
[episodes]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/episode_metrics.csv
[detection]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/detection.csv
[prefix]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/detection_prefix.csv
[area]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/area.csv
[coverage]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/coverage.csv
[ticks]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/timestep_metrics.csv.gz
[inventory]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/inventory.csv
[float]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/float.csv
[pytest]: ../offline_experiments/position_supervision/results/20261219T143145077330Z/pytest.txt
