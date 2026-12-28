# Phase 3A · Position supervision (offline only)

在项目根目录运行。需要已有 NumPy、PyYAML、Matplotlib 和 Python ≥3.10，测试使用 pytest。运行器只使用纯计算函数和合成数组，没有 ROS 或 Franky 执行入口。所有文件写入本目录 results 下的新 UTC 子目录。原项目忽略 results，分享研究结果时请单独打包。

```bash
export PYTHONPATH="$PWD/src:$PWD" PYTHONDONTWRITEBYTECODE=1
python3 -m offline_experiments.position_supervision.run
python3 -m offline_experiments.position_supervision.run --experiment 6 --seeds 17 31 47 71 101
python3 -m offline_experiments.position_supervision.run --experiment 8 --no-plots
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PANDA_GPU_REGRESSION=0 python3 -m pytest -p no:cacheprovider -q
sha256sum -c offline_experiments/position_supervision/before.sha256
```

- 默认 config.json 是研究输入，可用 --config 指定副本。主题、测量坐标、模型公式及监督假设见[研究报告](../../docs/archive/POSITION_SUPERVISION_STUDY_CN.md)。请勿把实验配置用于硬件。
- baseline.py 只复用生产 ActionAdapter、RobotMeasurement、运动安全与位移纯检查。scenarios.py 按 A 建立轨迹，analysis.py、metrics.py 事后对同一组点计算 B–F。extras.py 处理平面、数值和历史清单。plotting.py 只读输出 CSV。
- episode_metrics.csv 中 id 与 timestep_metrics.csv.gz、disagreement_cases.csv.gz 的 id/step 关联。M/C/T/prior/error/delta/requested/limited/tcp/target_tcp 带 xyz 后缀，单位为基座米。raw 为策略世界无量纲分量。bias、带 mm 后缀的距离和摘要中的位置误差均以 mm 计，增长率 mm/s。seconds 为相对时间，step 从 1 开始。
- attempted=False 表示监督先中止或已进入反事实尾段。此时 T 仅为离线候选。shadow_admit 只描述候选准入。receipt_reason 仅记录实际到达准入的合成拒绝。空值表示不可得或不适用。motion_complete、task_success 从未推断。
- summary.csv 在相同实验、任务、场景和频率上汇总，overview.csv 汇总到任务。detection_prefix.csv 是各方法的共同前缀；detection.csv 中影子指标使用完整传感器轨迹，baseline 仍限于前缀。coverage.csv 为按步的信号一致性，不验证物理安全。
- oracle.csv 只比较默认输入可直接映射的 44 个场景。完整 65 条 SDK/ROS 轨迹由 tests/test_controller_replay.py 比较。旧配置、基线或源码变化后请重新审查适用性。before.sha256 是本研究开始时 120 个原有非缓存项目文件的快照。
- 图 1–3、11、13 用 episode_metrics.csv，图 4 用 sweeps.csv，图 5–6 用 region.csv，图 7–9、12 用 timestep_metrics.csv.gz，图 10 用 detection.csv。没有真实日志时第 7 项只写 inventory.csv。输出目录不可复用。
