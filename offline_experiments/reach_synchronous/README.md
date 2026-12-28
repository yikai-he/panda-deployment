# Phase 5F 同步 Reach

> 文中以路径标注的历史实验结果或旧模型未随仓库提供。

[中文报告](../../docs/archive/REACH_SYNCHRONOUS_EVALUATION_CN.md) · 逐场景统计（`results/episodes.csv`） · 影子监督（`results/shadow.csv`） · 汇总（`results/summary.json`）

仅用于 CPU ManiSkill 仿真。旧的独立坐标目标 panda-reach-v3，不能用 lab-v1 的 Cube 目标模型替换。依赖与 [Phase 4C](../reach_ruckig/README.md) 相同。保留相邻训练仓库、资产、study01 原始 A、Phase 4C 原始 B 和 audit100.json。没有硬件或 ROS 入口。

## 复现

在 panda-deployment-github 根目录，用 Bash 设置 V 为 Phase 4C 的 Python 3.12 解释器，T 为 Phase 3C 的 Ruckig 0.6.5 目录，含 include 和原 libruckig.a。构建脚本核对静态库 SHA-256，读取 4C stream.cpp，只改输出窗口和 flush 时刻，不写回原文件。静态库如需重建，按 Phase 4C 的相同工具链构建并核实哈希。分析已有结果只需最后两行，无需编译或启动仿真。

```bash
set -eu
F=offline_experiments/reach_synchronous
S=$(realpath ../maniskill-parallel-rl)
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=$PWD/src:$PWD:$S/src PANDA_ROBOTIQ_ASSETS=$S/.assets/panda-robotiq
unset PANDA_ROBOT_ADDRESS
T="$T" bash "$F/build.sh"
"$V" "$F/run.py" "$T/sync5f" 0 5
"$V" "$F/verify.py" 5
"$V" "$F/batch.py" "$T/sync5f" 8
"$V" "$F/verify.py" 100
python3 "$F/analyze.py"
```

verify.py 使用模型环境，analyze.py 使用 NumPy、PyYAML、Matplotlib。Linux 批处理在加载库后 fork，每个子进程独立创建仿真环境和规划器。机器资源有限时可用 run.py 加参数规划器路径、起始行、结束行（不含）、步幅（默认 1）代替 batch.py。首次运行从空的 results/trajectories 开始，先运行 0–4，再补 5–99。每条 NPZ 完整写入后原子改名，重启跳过已存在的场景。若需从零重做，请在独立副本中保留配置并使用空轨迹目录。复核会重算推理和完成条件、核对旧归档哈希，不推进物理。仿真进程沿用 Phase 4C 的正常关闭和原生析构规避方式。

## 数据

- config.json 是本次冻结的实验条件，物理时钟 96 Hz。更改合同或时间分辨率需要重新验证实现，不能只替换 JSON。
- trajectories/000.npz 至 099.npz。每次决策记录 obs、action、before（规划起点）、target、next、success、status。start_tick 和 end_tick 为零基左闭右开物理切片，结束时刻为 end_tick/96。三个 observation 时间字段均为仿真秒，首帧历史时间为 0。wall_s 从 reset 前至记录整理完毕，不含压缩与模型加载。
- 每个物理步保存 motion（零基决策索引）、tcp、velocity（后向差分）、arm_velocity（7 关节）、path（计划总时长和三轴位置、速度、加速度）、sent（IK 输入）、ik_failed、finished、stationary、residual。规划结束后保持最后参考并继续正常 IK 和物理驱动。物理量用 SI 单位。
- episodes.csv 每组每场景一行，距离列后缀 mm，时间 s。first 从 1 起，decision_hit 表示推理前曾命中，once 表示步末曾命中，exit 表示步末曾离开。at25 为空代表此时没有观测。physical_* 仅用于 C。shadow.csv 逐场景分别记录两类监督。summary.json 的布尔均值是场景比例，not_*_scenes 是未满足条件的行号，history_s 按最小、中位、P95、最大排列。
- 结果目录中的 audit5.json 和 audit100.json 提供配对及轨迹 SHA-256。metadata.json 保存训练环境、部署模型与来源校验信息。图表可单独由 analyze.py 重新生成。
