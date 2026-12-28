# Phase 4C 独立 Reach 仿真

> 文中以路径标注的历史实验结果或旧模型未随仓库提供。

[中文结果](../../docs/archive/REACH_RUCKIG_CLOSED_LOOP_CN.md) · 逐场景统计（`results/episodes.csv`） · 分阶段统计（`results/stages.csv`） · 一致性检查（`results/audit100.json`）

只在部署仓库根目录执行。需要同一工作区内的 maniskill-parallel-rl、对应资产、Phase 3B study01、Phase 3C reference01 和原模型。已有结果可直接分析，无需启动仿真。Python 分析依赖 NumPy、PyYAML、Matplotlib 和 Noto Sans CJK。仿真和策略复核沿用 [Phase 3B](../policy_supervision/README.md) 的 CPU 环境，Python 3.12、Torch 2.9.1、NumPy 1.26.4、SAPIEN 3.0.3、ManiSkill 3.0.1、Gymnasium 1.1.1、pytorch-kinematics 0.7.6。

```bash
set -eu
C=offline_experiments/reach_ruckig
S=$(realpath ../maniskill-parallel-rl)
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=$PWD/src:$PWD:$S/src PANDA_ROBOTIQ_ASSETS=$S/.assets/panda-robotiq
unset PANDA_ROBOT_ADDRESS
python3 "$C/analyze.py"
python3 "$C/figures.py"
```

如需在新工作副本复现，先设置 V 指向上述临时环境的 Python，T 指向 Phase 3C 的 Ruckig 源码目录。本次直接链接原 libruckig.a，SHA-256 为 4873fb2019e74468ccbb1e7b16846c7169f0773fe81066d50c6ea240766280ce。若原临时构建已清理，可按 [Phase 3C](../franky_dynamics/README.md) 的下载和校验步骤取得锁定源码后构建。无需执行旧实验。

```bash
if [ ! -f "$T/libruckig.a" ]; then
  (cd "$T" && g++ -std=c++17 -O2 -Iinclude -c src/{brake,position-step1,position-step2,velocity-step1,velocity-step2}.cpp &&
   ar rcs libruckig.a brake.o position-step1.o position-step2.o velocity-step1.o velocity-step2.o)
fi
g++ -std=c++17 -O2 -I"$T/include" "$C/stream.cpp" "$T/libruckig.a" -o "$T/stream4c"
"$V" "$C/run.py" "$T/stream4c" 0 5
"$V" "$C/verify.py" 5
"$V" "$C/run.py" "$T/stream4c" 5 100
"$V" "$C/verify.py" 100
python3 "$C/analyze.py"
python3 "$C/figures.py"
```

run.py 参数为可执行文件、起始行、结束行（不含）、可选步幅。已有完整文件会跳过。本次后 95 行分四个 CPU 进程执行，起始行 5–8，步幅 4。仿真脚本只作为独立进程使用。首次冒烟在保存五条轨迹后进程退出时报段错误，五条记录通过独立复核。后续脚本在正常完成并显式关闭规划器、仿真环境和文件后使用 os._exit 跳过解释器析构。四个进程均返回 0。临时环境安装提示继承的 httpcore 与 h11 版本冲突，实验未使用 HTTP 客户端。

## 文件约定

- results/000.npz 至 099.npz 每个文件对应一个 B 场景。obs、next、action 是 200 步的策略输入、下一观测和原始动作。target 为绝对世界坐标目标。start 为步首规划位置、速度、加速度。before、after 为规划起终位置。path 为 200 × 12 × 10，列为完整计划时长和采样时的位置、速度、加速度各三轴，均为 SI 单位。sent 为传给 IK 的实际笛卡尔参考。ik_failed 逐子步记录。distance 是步末距离，success 是环境当步判断。
- audit5.json 和 audit100.json 记录配对文件摘要与验证误差。策略重新计算只做一致性验证。summary.json 是场景均值。episodes.csv 的 first 从 1 起，seconds 使用仿真时钟。stages.csv 中 issue、stops 和各 over 列为计数，除以 n 得比例。reversal、unfinished 为比例。距离统计用 mm。
- metrics_A.npz 与 metrics_B.npz 以场景、步排列。distance、start_distance、request、measured、residual、planned、tracking 用 mm。其余几何间距用 m。B 的 gap、plan_gap、track、budget、old 为步首请求、规划到目标、测量到规划、共享预算用量及上一目标误差。post_track、post_target、post_outside 含最后一步。drift 和 initial 为首步授权漂移和目标距离。outside 系列保存各工作空间判据。
- issue 仅评估候选，stops 先监督当前状态再判断准入。geo_ 仅隔离合成工作空间。沿用 Phase 3B 码表，0 通过、1 状态越界、2 活动目标超差、3 首步目标超限分类、4 共享预算超限、5 线段越界、6 跟踪超差。码 3 是历史归类。实际相同起点时首步也由共享预算判定。B 的 pre、underlying、receipt 分别保留原监督、底层准入异常及返回原因。end 是首个停止前可接纳的步数，first_reason 是首个原因。空字符串表示通过。每个周期都假定前一目标已生效，仅首个拒绝前的前缀可由监督流程实际到达。
