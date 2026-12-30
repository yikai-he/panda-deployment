# Opti 维护工具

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

除 `episode_reset.py` 外，原 `scripts/` 下同名入口均保留为相对符号链接。修改实现时只编辑本目录。独立 Python 工具从仓库根目录导入 `maintenance`，并将 `src` 加入 Python 搜索路径。

## 历史记录

[首次平移](docs/PANDA_FIRST_MOVE.md) · [运动与工作空间测试](docs/MOTION_TEST_CN.md) · [复位预检](docs/RESET_PREFLIGHT_CN.md)
