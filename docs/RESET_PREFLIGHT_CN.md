# Reach 现场配置与复位预检

当前 lab-v3 使用[独立 Cartesian Home](CARTESIAN_HOME_CN.md)。以下为历史路线与其他复位方式的预检，不是 MA20 的启动前置步骤。

不带参数的 `panda_reset` 仍使用旧版 EE 笛卡尔路线（fixed 或 dynamic）。固定七关节 Home 使用 `panda_reset --joint-home`，详见[关节复位指南](JOINT_HOME_CN.md)。

## 两台电脑

在各自的部署仓库根目录确认分支为 main，再更新。保留现有私有配置，有冲突时不要强制覆盖。

```bash
git status -sb
git pull --ff-only origin main
git log -1 --oneline
```

## RTX 4090

复位不需要启动感知、Reader、SAC 或动作发送端。若 ROS Master 或 Robotiq 驱动在这台电脑上运行，保持现场已有服务。后续 L515 推理使用 [环境模板](../configs/lab_reach_l515.env.example) 和 [任务模板](../configs/policy_reach_cube_l515.example.yaml)。对应的私有文件为 configs/local/lab.env 和 configs/local/policy_reach_cube.yaml。感知文件、标定和模型另行保留。使用 L515 时显式指定 `--camera l515`。

## OptiPlex 7040

检查脚本入口与模拟复位。测试需要已有的 pytest 环境，不需要 ROS Master、相机或设备连接。

```bash
bash -n scripts/panda_reset
./scripts/panda_reset --help
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="" python3 -B -m pytest -p no:cacheprovider -q \
  tests/test_episode_reset.py tests/test_franky_backend_ros.py -k reset
```

如需核对已批准的笛卡尔路线，将同一份私有 Reach YAML、现场运动限制、复位 JSON 放在本机 configs/local/。以下只做配置解析，不初始化 Franky 或 ROS。成功只表示配置可加载。

```bash
PYTHONPATH=src:scripts /usr/bin/python3 -B - <<'PY'
from pathlib import Path
from panda_hardware_controller import load_preview_adapter
from panda_deployment.franky_motion import Limits
from panda_deployment.episode_reset import ResetPlan
site = Path("configs/local")
adapter = load_preview_adapter(site / "policy_reach_cube.yaml")
limits = Limits.load(site / "panda_cartesian_move.json", require_approved_dynamics=True)
plan = ResetPlan.load(site / "episode_reset.json", limits)
print(adapter.policy_task, "dynamic" if plan.dynamic else "fixed", "Cartesian EE", plan.targets[-1])
PY
```

[现有固定路线离线预览](PANDA_HARDWARE_ROS.md#fixed-route-setup-and-manual-fallback) 需要传入实际 EE 起点。动态路线还需要现场验证器。交互命令 `./scripts/panda_reset` 依赖本机已加载 reset_config 的 action-xyz 或 action-task 控制器及夹爪反馈。它会先停止策略，确认后能移动机械臂并恢复夹爪。不要用它进行纯离线预检。
