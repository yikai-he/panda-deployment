# 历史研究与验收记录

部分实验结果和旧模型只在原实验机保留，文中的文件路径用于定位对应记录。现场操作请从[日常启动](../docs/DAILY_STARTUP.md)进入。

## 按问题查找

| 目标 | 实验目录 |
|---|---|
| 对照 Hammer 接触记录和预警 | [hammer_contact](hammer_contact/README.md) |
| 查找 SDK 状态读取和停车复核 | [franky_091](franky_091/README.md) |
| 比较 Franky 动力学 | [franky_dynamics](franky_dynamics/README.md) |
| 分析策略和位置监督 | [policy_supervision](policy_supervision/README.md) · [position_supervision](position_supervision/README.md) |
| 比较 Reach 闭环与同步执行 | [reach_ruckig](reach_ruckig/README.md) · [reach_synchronous](reach_synchronous/README.md) |
| 查阅动力学、回合终止和末步时间窗 | [phase6c](phase6c/) · [phase6d](phase6d/) · [phase6e](phase6e/) |

此目录不参与日常 Lab 启动，Docker 构建上下文也排除该目录。完整离线回归会使用这里的脚本和数据。历史报告原位于 `docs/archive/`，维护专项文档见[维护工具](../maintenance/README.md)。

## 阶段报告

- [OptiPlex 早期独立运动测试](../maintenance/docs/MOTION_TEST_CN.md)
- [Phase 3C｜Franky 默认动力学与 SAC 控制兼容性](reports/FRANKY_DEFAULT_DYNAMICS_STUDY_CN.md)
- [Panda Hardware Controller 诊断与等价重构](reports/HARDWARE_CONTROLLER_REFACTOR_CN.md)
- [Panda 单步平移诊断（历史）](../maintenance/docs/PANDA_FIRST_MOVE.md)
- [Phase 4A / 4B｜控制器参数职责与 Franky 动力学配置](reports/PHASE4_CONTROLLER_CONFIGURATION_CN.md)
- [Phase 5A｜Reach 目标管理与运动监督解耦](reports/PHASE5A_REACH_SUPERVISION_CN.md)
- [Phase 5B — Reach 分级运动监督与控制器生命周期](reports/PHASE5B_REACH_LIFECYCLE_CN.md)
- [Phase 6A｜仿真与实机 Home State 一致性审查](reports/PHASE6A_HOME_STATE_CONSISTENCY_CN.md)
- [Phase 6C 实机 Reach 动力学兼容性审查](reports/PHASE6C_HARDWARE_DYNAMICS_CN.md)
- [Phase 6C P0 实施与验收](reports/PHASE6C_P0_CN.md)
- [Phase 6C P1 · Reach 动力学联合评估与实测诊断](reports/PHASE6C_P1_CN.md)
- [Phase 6D · Reach 回合结束与运动停止](reports/PHASE6D_EPISODE_TERMINATION_CN.md)
- [Phase 6E · Reach 末步执行一个周期后受控停止](reports/PHASE6E_POLICY_TERMINATION_CN.md)
- [Phase 6F · lab-v3 Reach 末步受控停止与连续回合](reports/PHASE6F_HARDWARE_TERMINATION_CN.md)
- [Phase 3B｜已训练 Panda SAC 策略与位置监督的离线兼容性](reports/POLICY_SUPERVISION_STUDY_CN.md)
- [Phase 3A · Panda 连续 SAC 的位置误差监督](reports/POSITION_SUPERVISION_STUDY_CN.md)
- [Historical deployment context](reports/PROJECT_STATUS.md)
- [Phase 4C｜Reach 最大目标步长的离线闭环验证](reports/REACH_RUCKIG_CLOSED_LOOP_CN.md)
- [Phase 5F｜等待每次运动完成后，Reach SAC 还能稳定到达目标吗？](reports/REACH_SYNCHRONOUS_EVALUATION_CN.md)
- [Reach 现场配置与复位预检](../maintenance/docs/RESET_PREFLIGHT_CN.md)
- [历史 SAC Mock ROS1 验收](reports/SAC_MOCK_ROS.md)
