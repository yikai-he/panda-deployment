# Lab-v3 配置索引

日常操作见[启动手册](../docs/DAILY_STARTUP.md)。首次准备见[现场配置](../docs/LAB_SETUP_CN.md)。从仓库根目录运行命令。

| 用途 | 配置来源 |
|---|---|
| 两机共用的任务契约 | [tasks/](tasks/) 下的七个 YAML。实机支持六项，`push_cube` 仅离线。正式会话固定使用[随仓 Expert](../experts/manifest.json) |
| 内置控制参数和工具几何 | [lab_tasks.py](../src/panda_deployment/lab_tasks.py) 和 [franky_motion.py](../src/panda_deployment/franky_motion.py)。正式控制器拒绝外部限位覆盖 |
| 视觉模型和几何 | [lab_perception.yaml](lab_perception.yaml)、[lab_yolo_registry.json](lab_yolo_registry.json)、[lab_cad/](lab_cad/)。另行准备[私有权重](../models/README.md) |
| 4090 现场配置 | 按 [lab.env.example](lab.env.example) 建立 `local/lab.env`。相机、外参和 FoundationPose 使用 `local/` 下的 YAML |
| Opti 现场配置 | `local/opti.env` 或已核实的当前环境变量。夹爪反馈端点见[现场说明](../docs/REAL_DEPLOYMENT_CN.md#optiplex-夹爪的可选闭合端点) |
| 回放和独立诊断 | [lab_episode.example.yaml](lab_episode.example.yaml) 和 `local/episodes/`。显式指定 `--episode` 才会使用自定义文件 |

`python3 scripts/lab_setup.py init` 只补齐缺失的五个现场模板。需要七个离线回合模板时加 `--with-examples`，旧参数 `--ipc DIR` 也会生成这些示例。模板中的空值需现场核实，不能直接作为有效标定。`local/tasks/` 不覆盖仓库任务契约。私有配置留在本机，换机时按[双机同步说明](../docs/GITHUB_SYNC.md)迁移。

[legacy/](legacy/) 收纳旧版感知、L515 单任务和状态估计模板。根目录的 `policy_*_smoke.yaml`、`policy_reach_lab_v3.example.yaml`、`episode_reset*.json`、`panda_cartesian_move.example.json` 保留原路径，供兼容工具与回归测试使用。历史模板不参与日常实机启动。

## 按任务设置夹爪

`push_cuboid`、`window_open`、`window_close` 和 `hammer` 可在各自的 `configs/tasks/<task>.yaml` 中增加顶层 `gripper`。以 [Hammer](tasks/hammer.yaml) 为例，以下内容与当前默认值相同。

```yaml
gripper:
  speed: 255
  force: 5
```

两项均可省略，缺省值来自 `lab_tasks.DYNAMIC_TOOL`。数值为 Robotiq 寄存器字节，`force` 的单位不是 N。只允许整数，速度范围 0–255，力度范围 0–5。夹爪寄存器上限、Franka 受力保护和 TCP 边界不能由任务 YAML 覆盖。固定闭爪任务和离线 Push Cube 不接受该字段。

Opti 的夹爪准备和任务授权使用同一份配置。执行 `./scripts/panda_controller --task hammer` 可离线查看 `dynamic_tool` 下的有效值和上限。只在停机并退出会话后修改，两台机器同步配置后重新启动。寄存器在上限内仍需核验抓取、回显和保持能力。

任务文件保留 `training_goal`。成功条件由 `lab_episode.py` 执行。旧的描述字段 `goal`、`success` 已从七个任务契约移除，独立实验的 episode 配置格式保持不变。

正式推理在单次会话内复用同一份已校验的任务配置，覆盖策略、目标计算、观测构造和感知资源检查。每次启动重新读取配置。两台主机各自校验本机文件。
