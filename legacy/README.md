# 旧版感知和推理工具

这些文档保留原有实验背景。现场操作请从[日常启动](../docs/DAILY_STARTUP.md)进入。

旧版文档由 `docs/legacy/` 迁到本目录。旧配置和 Smoke 样例集中在 [configs/](configs/)，便于复现既有实验。当前 Lab 会话无需加载这些模块。

| 用途 | 程序 |
|---|---|
| 输入录像和旧版 GPU 回归 | [replay_perception.py](replay_perception.py) |
| 旧版实时视觉 | [start_live_policy.sh](start_live_policy.sh) · [live_perception.py](live_perception.py) |
| 旧版推理与离线调度 | [inference.py](inference.py) · [dry_run_sac_control.py](dry_run_sac_control.py) |
| 旧方块策略导出 | [export_cube_policy.py](export_cube_policy.py) |

## 旧版说明

- [实验室离线与 USB 感知快速开始](docs/LAB_DEPLOYMENT_QUICKSTART.md)
- [Historical KUKA v7 GPU regression on Google Colab](docs/COLAB_GPU_REGRESSION.md)
- [Panda deployment GPU container](docs/DOCKER.md)
- [Live RGB-D Perception](docs/LIVE_PERCEPTION.md)
- [Panda 感知到策略推理](docs/POLICY_INFERENCE.md)
- [Panda SAC 离线控制层](docs/SAC_CONTROLLER.md)
