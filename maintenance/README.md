# Lab 维护工具

日常实验使用 [Lab 启动手册](../docs/DAILY_STARTUP.md)。本目录的运动诊断可能连接硬件，运行前请核对各工具的模式和现场条件。历史文档中的参数和命令仅用于追溯。

| 用途 | 入口 | 说明 |
|---|---|---|
| 回放记录的 Home 状态 | [preview_cartesian_home.py](preview_cartesian_home.py) | 离线读取状态和配置 |
| 复位路线检查 | [episode_reset.py](episode_reset.py) | 由 `./scripts/panda_reset --dry-run` 调用 |
| 首次单轴测试 | [panda_first_move.py](panda_first_move.py) | 与单次平移共用实现，限制为 2 mm |
| 单次平移 | [panda_cartesian_move.py](panda_cartesian_move.py) | 基座坐标系中的末端位移 |
| 运动测试 | [panda_motion_test.py](panda_motion_test.py) | 单轮动作测试和速度记录 |
| 工作空间测试 | [panda_workspace_test.py](panda_workspace_test.py) | 单方向往返 |
| 多方向测试 | [panda_workspace_suite.py](panda_workspace_suite.py) | 分段调用单方向测试 |

日常包保留上表中的复位路线检查、下方现场辅助工具和 Push Cuboid 摆放图纸。需要其他运动工具或历史资料时，使用[含全部维护资料的部署包](../docs/GITHUB_SYNC.md#轻量部署包)。

## 现场辅助工具

从仓库根目录运行，原命令中的 `scripts/` 换为 `maintenance/`，参数不变。旧版视觉启动器仅在完整仓库的 `legacy/start_live_policy.sh` 提供。

| 用途 | 文件 |
|---|---|
| SDK 与只读状态 | `check_project_franky.py`、`check_franky_readonly.py` |
| Reach 运动检查 | `check_reach_motion.py` |
| 相机与桌面 | `check_realsense_startup.py`、`check_l515_table_plane.py` |
| 标定与感知 | `lab_calibrate.py`、`check_lab_yolo.py`、`hammer_nail_diagnose.py` |
| 试验摆位 | `button_place.py`、`window_open_place.py` 共用 `placement_camera.py` |

## 历史记录

[首次平移](docs/PANDA_FIRST_MOVE.md) · [运动与工作空间测试](docs/MOTION_TEST_CN.md) · [复位预检](docs/RESET_PREFLIGHT_CN.md)

[独立维护模板](configs/)用于路线和单轴运动检查。[摆放资料](placement/)保留原始 PNG 与可打印 PDF。历史图纸可能使用旧坐标或旧夹具，现场以[当前任务手册](../docs/LAB_TASKS_CN.md)为准。
