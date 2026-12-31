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

## P24 感知模块路径

在完整仓库中运行历史工具，Python 导入路径需包含仓库根目录和 `src/`。旧版回放、GPU 回归和状态估计使用 `legacy.perception` 下的 `runtime`、`regression`、`kalman`、`state_estimation`。原 `panda_deployment.perception.segmenter` 中的 `YoloSegmenter`、`YoloInferenceConfig`、`RedCubeCandidateConfig` 和 `select_red_cube_candidate` 迁到 `legacy.perception.red_cube`。共享的 `analyze_mask_geometry(mask)` 只计算像素几何，深度尺寸由历史红方块筛选器计算。

Lab 使用 `lab_pipeline.InstanceMask`。跟踪、丢失恢复和掩码校验仍由主包提供。轻量部署包不包含旧版感知模块。
