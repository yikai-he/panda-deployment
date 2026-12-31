# Panda 控制器配置

当前六项实机任务从[日常启动](DAILY_STARTUP.md)进入，使用内置参数。下表还列出历史工具和离线解析接口。

## 文件与优先级

| 入口 | 生效配置 | 来源标识 |
|---|---|---|
| `load_offline()` | [统一离线默认值](../configs/defaults/simulation.json) | simulation_default |
| `load_offline(path)` | 仅含 position_limits 的文件逐项覆盖默认位置参数，可附 offline_only=true。完整研究文件独立解析 | offline_explicit |
| Lab Reach 的 `--state-only`、默认 `--preview-only`、`action-task` 和独立 Cartesian Home | `Limits.lab_reach()`，固定为 `builtin://lab/reach` | hardware_explicit |
| 其他模式的 `serve --limits PATH`、launch 的 `limits:=PATH`、单次运动工具 | `Limits.load(PATH)` 只读指定的现场文件，建议放在 `configs/local/panda_cartesian_move.json` | hardware_explicit |

历史实验的 `load_offline`、Push 步长和目标越界检查已移至 `offline_experiments.motion`，仅完整仓库包含该模块。离线和实机各自选择入口，没有跨模式回退。Phase 5B 归档分析默认读取统一配置，支持 `--limits`。历史 Phase 3 研究仍显式指定其冻结数值，以便复现。示例为仅调整离线跟踪阈值的文件，目标阈值仍为 20 mm。

```json
{"offline_only": true, "position_limits": {"tracking_error_limit_m": 0.015}}
```

## 现场文件

从[空白模板](../maintenance/configs/panda_cartesian_move.example.json)另存到本地私有目录，仅在尚无现场文件时创建。用现场批准值填入，选填项若不使用应删除对应键，不能保留 null。现场文件不填写 offline_only、configuration_source 或 execution_mode。示例采用平铺结构。沿用嵌套 safety 时，工作区、position_limits、规划参数、measured_ee_speed_limit_m_s、max_state_age_ns、watchdog_timeout_ns 从 safety 读取，其余表中字段放在根对象。

| 参数 | 离线默认或有效值 | 实机要求及单位 |
|---|---|---|
| position_limits.tracking_error_limit_m | 0.020 m | Reach 必填，实测到当前指令 EE，m |
| position_limits.target_error_limit_m | 0.020 m | Reach 必填，实测到活动目标 EE，m |
| 预警比例及两项预警阈值 | 0.8，均为 0.016 m | 复用 diagnostics.NEAR_FRACTION，分别乘现场限值，非 JSON 输入 |
| initial_displacement_limit_m、motion_displacement_limit_m、reset_entry_limit_m | 各 0.020 m | 同属 position_limits，普通配置必填，分别用于起点漂移、非流式位移和复位入口，m |
| position_limits.translation_budget_m | 0.020 m | 单步、复位等必填。无复位的 Reach 连续控制和独立预览可省略，连续目标不受该值限制，m |
| workspace_min_base_m、workspace_max_base_m | [0,0,0] 至 [1,1,1] | 必填，Robot Base XYZ 三轴下界严格小于上界，m |
| existing_uniform_torque_threshold_nm、existing_uniform_force_threshold_n | 1、1 | 必填，现场已有统一碰撞设置，N·m、N |
| relative_dynamics_factor | 无默认值 | Franky 单个因子或速度/加速度/Jerk 三项因子 |
| measured_ee_speed_limit_m_s | 无独立离线默认值 | 新格式和 Lab 实机任务均须显式指定，实测 EE 线速度合量上限，m/s |
| approved_dynamics 下的 max_speed_m_s、max_acceleration_m_s2、max_jerk_m_s3 | 0.010、0.025、0.25 | 兼容旧配置，三项合量单位依次为 m/s、m/s²、m/s³，与新格式二选一 |
| max_state_age_ns、watchdog_timeout_ns | 有效上限 100000000 ns | 可选，正整数，与已有 100 ms 上限一起取最小值 |
| motion_timeout_s、position_tolerance_m | 60 s、0.00025 m | 普通模式可选，后者为预览容差，上限 0.25 mm |

**所有离线数值都是研究参考，未经现场批准。** 离线 JSON 沿用 approved_dynamics 字段表达原研究的三项合量。实机不会从该文件继承任何数值。控制器拒绝非空 `--reset-config`。[静态模板](../maintenance/configs/episode_reset.example.json)和[动态模板](../maintenance/configs/episode_reset_dynamic.example.json)仅供 `./scripts/panda_reset --dry-run` 离线路线检查。

## Franky 规划因子

新文件使用 `relative_dynamics_factor`。统一值 `f` 表示三个因子都取 `f`。也可以写成数组 `[速度因子, 加速度因子, Jerk 因子]`。数值因子必须是 (0, 1] 内的有限数，不接受数字字符串、布尔值或 null。这三个因子分别作用于不同的导数，和 XYZ 方向无关。控制器逐次向 CartesianMotion 传入 RelativeDynamicsFactor，不设置 Robot 全局倍率。

**Lab 六个实机任务** 的策略执行固定使用三个 0.05 因子、8 Hz、每轴 20 mm。实测 EE 平移合速度超过 40 mm/s 计入摘要，超过 80 mm/s 输出 WARNING。启动时省略档位和 limits，外部参数不能覆盖。详见[历史运动测试](../maintenance/docs/MOTION_TEST_CN.md)。独立 Cartesian Home 保留速度保护。

其他文件入口仅接受数值因子。旧文件中的普通运动字符串别名已移除，对应数值为 `0.05`。实测速度上限仍需独立填写。

**从现有文件等价迁移**。先用下方命令读取旧文件，复制输出的完整三项因子。在副本中删除整个 `approved_dynamics` 对象，填入 `relative_dynamics_factor`。保留原来的实测速度上限、工作区、位置监督、碰撞参数及超时。以下片段仅用于复现 MA20 的 64 步基线，不能代替完整现场文件。

```json
{
  "relative_dynamics_factor": [0.008490445135141555, 0.009021097956087904, 0.0003469653060033809],
  "measured_ee_speed_limit_m_s": 0.01
}
```

```bash
/usr/bin/python3 -B maintenance/check_reach_motion.py --limits configs/local/ma20_review/limits.review.json --steps 64
/usr/bin/python3 -B maintenance/check_reach_motion.py --limits configs/local/ma20_review/limits.franky-equivalent.json --steps 64
```

核对两个文件的三项因子和实测上限。旧文件的三个因子不同，统一为一个数会改变响应。检查脚本只做静态校验，返回 1 表示有提示，2 表示阻塞。

- 两个新字段同级。使用 `safety` 时都放在其中。不能同时填写新因子和旧 SI 规划字段。缺少显式实测速度上限时新格式拒绝加载。原有 SI 文件仍可使用，旧入口的回退规则不变。
- Franky 0.9.1 在全局倍率为 1 时，平移单轴理论上限分别为因子乘以 (0.68, 1.6, 416)，对应合量由各单轴值乘以 √3 推算。改变因子不会跟着改变实测速度监督。实测 EE 线速度合量超过独立阈值时，仍执行原有停止流程。
- 任务和独立运动测试使用同一个控制器。Cartesian Home 使用相同的三个因子。Joint Home 仍使用独立关节因子。首次单轴诊断必须使用原首动配置，不能传入新因子配置。

## 检查生效值

控制器和单次运动工具启动时在标准错误输出配置摘要。核对 configuration_source、configuration_path、execution_mode、两项误差和预警的 m/mm 值。configured_* 为生效合量，relative_dynamics_factor 为解析后的三个规划因子，theoretical_planner_axis_limits_si 为理论单轴值。预警阈值供 Reach 连续监督使用。Episode 摘要也记录来源与路径。

在项目根目录只解析配置即可检查，不启动 ROS 或设备。以下默认检查离线配置，检查无复位 Reach 现场文件时，将第一行的 `python3 -` 替换为 `python3 - configs/local/panda_cartesian_move.json`。

```bash
PYTHONPATH=src python3 - <<'PY'
import json, sys
from panda_deployment.franky_motion import Limits
from panda_deployment.diagnostics import configuration_summary
site = len(sys.argv) > 1
if site:
    limits = Limits.load(sys.argv[1], reach_only=True, require_approved_dynamics=True)
else:
    from offline_experiments.motion import load_offline
    limits = load_offline()
print(json.dumps(configuration_summary(limits, "action-task" if site else "offline"), indent=2))
PY
```

文件不存在、必填字段缺失、限值非正或非有限、动力学不完整、残留 max_step_m 均会报错。禁止将带离线标记的文件用于硬件，即使已改名。通过格式校验不代表现场批准，也不授予运动权限。修改现场 JSON 后需重新启动控制器加载。

`configs/local/` 已被 .gitignore 排除，目前无受跟踪文件。用 `git check-ignore -v configs/local/panda_cartesian_move.json` 和 `git ls-files configs/local/` 检查，后者应为空。正常更新代码会保留未跟踪的私有文件。不要强制添加，另行备份，避免使用会清除忽略文件的清理命令。

## Cartesian Home 与转腕

任务 Home 在控制器启动时准备。先在仓库根目录运行 `./scripts/panda_reset --cartesian-home --task button` 查看绝对目标，加 `--check-sdk` 可离线检查 SDK 构造器。实际动作需要在[任务启动](LAB_TASKS_CN.md#控制器启动时的任务-home)时逐次核对并确认。直接 Cartesian 运动和旧版七关节复位入口已移除。

只需把 Button 夹爪转回 MA 0° 时，使用[独立回零](LAB_TASKS_CN.md#button-固定转腕与独立回零)。该操作要求夹爪已张开且 EE 位于 Home XYZ，不会规划接近路径。异常停机见[停机与交接](REAL_DEPLOYMENT_CN.md#7-停止与交接)。

### 首次实机验证记录（历史版本）

版本 `7699ca3`，前序实验为 8 步 Base X 往返。下表来自独立脚本的 `start_state` 和 `completed`，坐标为 Robot Base 下的 EE。上一回合停止反馈与复位启动时的测量时刻不同。

| 项目 | 复位启动 | 完成 | 目标或容差 |
|---|---:|---:|---:|
| X（mm） | 435.355 | 434.696 | 435.000 |
| Y（mm） | −37.756 | −37.864 | −38.000 |
| Z（mm） | 147.348 | 148.557 | 149.000 |
| 到 Home 的距离（mm） | 1.707 | 0.554 | ≤ 1.000 |
| 姿态误差（°） | 0.0938 | 0.0656 | ≤ 0.1146 |

该次实测角度终值为 0.001145 rad。现场使用 10 mm/s 规划与实测速度上限、25 mm/s² 规划加速度、250 mm/s³ 规划 Jerk、45 mm 跟踪阈值、60 s 超时，碰撞参数为 20 N·m 和 30 N。数值用于复现实验记录，不能直接套用到其他安装。一次短程成功无法证明长距离返回、绕障、重复精度或紧急制动性能。
