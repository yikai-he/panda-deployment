# Panda 控制器配置

## 文件与优先级

| 入口 | 生效配置 | 来源标识 |
|---|---|---|
| `Limits.load_offline()` | [统一离线默认值](../configs/defaults/simulation.json) | simulation_default |
| `Limits.load_offline(path)` | 仅含 position_limits 的文件逐项覆盖默认位置参数，可附 offline_only=true。完整研究文件独立解析 | offline_explicit |
| 控制器 `serve --limits PATH`、launch 的 `limits:=PATH`、单次运动工具 | `Limits.load(PATH)` 只读指定的现场文件，建议放在 `configs/local/panda_cartesian_move.json` | hardware_explicit |

离线和实机各自选择入口，没有跨模式回退。Phase 5B 归档分析默认读取统一配置，支持 `--limits`。历史 Phase 3 研究仍显式指定其冻结数值，以便复现。示例为仅调整离线跟踪阈值的文件，目标阈值仍为 20 mm。

```json
{"offline_only": true, "position_limits": {"tracking_error_limit_m": 0.015}}
```

## 现场文件

从[空白模板](../configs/panda_cartesian_move.example.json)另存到本地私有目录，仅在尚无现场文件时创建。用现场批准值填入，选填项若不使用应删除对应键，不能保留 null。现场文件不填写 offline_only、configuration_source 或 execution_mode。示例采用平铺结构。沿用嵌套 safety 时，工作区、position_limits、approved_dynamics、max_state_age_ns、watchdog_timeout_ns 从 safety 读取，其余表中字段放在根对象。

| 参数 | 离线默认或有效值 | 实机要求及单位 |
|---|---|---|
| position_limits.tracking_error_limit_m | 0.020 m | Reach 必填，实测到当前指令 EE，m |
| position_limits.target_error_limit_m | 0.020 m | Reach 必填，实测到活动目标 EE，m |
| 预警比例及两项预警阈值 | 0.8，均为 0.016 m | 复用 reach_warnings.NEAR_FRACTION，分别乘现场限值，非 JSON 输入 |
| initial_displacement_limit_m、motion_displacement_limit_m、reset_entry_limit_m | 各 0.020 m | 同属 position_limits，普通配置必填，分别用于起点漂移、非流式位移和复位入口，m |
| position_limits.translation_budget_m | 0.020 m | 单步、复位等必填。无复位的 Reach 连续控制和独立预览可省略，连续目标不受该值限制，m |
| workspace_min_base_m、workspace_max_base_m | [0,0,0] 至 [1,1,1] | 必填，Robot Base XYZ 三轴下界严格小于上界，m |
| existing_uniform_torque_threshold_nm、existing_uniform_force_threshold_n | 1、1 | 必填，现场已有统一碰撞设置，N·m、N |
| approved_dynamics 下的 max_speed_m_s、max_acceleration_m_s2、max_jerk_m_s3 | 0.010、0.025、0.25 | Reach 运动必须完整提供，合量单位依次为 m/s、m/s²、m/s³ |
| max_state_age_ns、watchdog_timeout_ns | 有效上限 100000000 ns | 可选，正整数，与已有 100 ms 上限一起取最小值 |
| motion_timeout_s、position_tolerance_m | 60 s、0.00025 m | 普通模式可选，后者为预览容差，上限 0.25 mm |

**所有离线数值都是研究参考，未经现场批准。** 离线 JSON 沿用 approved_dynamics 字段表达原研究的三项合量。实机不会从该文件继承任何数值。其他入口的 Legacy 换算与首次单轴诊断的独立 2 mm、5 s 上限保持原规则。复位路线、夹爪和验证器另用 `--reset-config`，见[静态模板](../configs/episode_reset.example.json)和[动态模板](../configs/episode_reset_dynamic.example.json)。

## 检查生效值

控制器和单次运动工具启动时在标准错误输出配置摘要。核对 configuration_source、configuration_path、execution_mode、两项误差和预警的 m/mm 值。configured_* 为生效合量，relative_dynamics_factor 为换算因子，theoretical_planner_axis_limits_si 为理论单轴值。预警阈值供 Reach 连续监督使用。Episode 摘要也记录来源与路径。

在项目根目录只解析配置即可检查，不启动 ROS 或设备。以下默认检查离线配置，检查无复位 Reach 现场文件时，将第一行的 `python3 -` 替换为 `python3 - configs/local/panda_cartesian_move.json`。

```bash
PYTHONPATH=src python3 - <<'PY'
import json, sys
from panda_deployment.franky_motion import Limits
from panda_deployment.diagnostics import configuration_summary
site = len(sys.argv) > 1
limits = Limits.load(sys.argv[1], reach_only=True, require_approved_dynamics=True) if site else Limits.load_offline()
print(json.dumps(configuration_summary(limits, "action-task" if site else "offline"), indent=2))
PY
```

文件不存在、必填字段缺失、限值非正或非有限、动力学不完整、残留 max_step_m 均会报错。禁止将带离线标记的文件用于硬件，即使已改名。通过格式校验不代表现场批准，也不授予运动权限。修改现场 JSON 后需重新启动控制器加载。

`configs/local/` 已被 .gitignore 排除，目前无受跟踪文件。用 `git check-ignore -v configs/local/panda_cartesian_move.json` 和 `git ls-files configs/local/` 检查，后者应为空。正常更新代码会保留未跟踪的私有文件。不要强制添加，另行备份，避免使用会清除忽略文件的清理命令。
