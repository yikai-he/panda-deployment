# Phase 3B 离线复现

入口位于 panda-deployment-github 根目录。原始工作区须保留同级的两个训练项目、旧部署项目的 Push 导出件和当前 Reach 导出件。仅使用普通 Python，禁用 -O，保留断言。不要在 ROS 启动文件或控制器进程中导入采集器。下面是本轮各阶段命令的可重放版本。使用全新 STUDY；采集断点恢复时沿用原值和相同代码、模型、环境。已完成的 NPZ 不覆盖，未完成的 .partial 不参与后处理。分析输出以排他方式写入，重算请新建结果目录并链接原数据。

```bash
set -eu
D=$PWD
W=$(dirname "$D")
P=$D/offline_experiments/policy_supervision
M=$W/mjx-parallel-rl
S=$W/maniskill-parallel-rl
export STUDY=study-$(date -u +%Y%m%dT%H%M%SZ)
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=$D/src:$D
export PANDA_ROBOTIQ_ASSETS=$S/.assets/panda-robotiq
export XLA_PYTHON_CLIENT_PREALLOCATE=false
unset PANDA_ROBOT_ADDRESS
A=$HOME/anaconda3/bin/python
J=$M/.venv/bin/python
TMP=$(mktemp -d)
git -C "$M" archive a43ae012cd56ea77074812ffc78f1474940ef7f5 src | tar -xf - -C "$TMP"
"$A" -m venv --system-site-packages "$TMP/scene"
T=$TMP/scene/bin/python
"$T" -m pip install --no-cache-dir --only-binary=:all: sapien==3.0.3 mani-skill==3.0.1 gymnasium==1.1.1 numpy==1.26.4 pytorch-kinematics==0.7.6
"$A" "$P/parity.py"
PYTHONPATH=$PYTHONPATH:$TMP/src "$J" -u "$P/collect_mjx.py" --smoke
PYTHONPATH=$PYTHONPATH:$S/src "$T" -u "$P/collect_maniskill.py" 0 1 --smoke
PYTHONPATH=$PYTHONPATH:$TMP/src "$J" -u "$P/collect_mjx.py"
PYTHONPATH=$PYTHONPATH:$TMP/src "$J" -u "$P/collect_mjx.py" --all
PYTHONPATH=$PYTHONPATH:$TMP/src "$J" -u "$P/collect_mjx.py" --adapt
PYTHONPATH=$PYTHONPATH:$S/src "$T" -u "$P/collect_maniskill.py" 0 1 --all
mod=offline_experiments.policy_supervision
"$A" -m "$mod.verify" --parity
python3 -m "$mod.verify"
python3 -m "$mod.run" simulation
python3 -m "$mod.run" replay
python3 -m "$mod.run" frequency
python3 -m "$mod.supplement"
python3 -m "$mod.supplement" --wrapper
"$A" -m "$mod.diagnostics"
python3 -m "$mod.run" plots
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PANDA_GPU_REGRESSION=0 python3 -m pytest -p no:cacheprovider -q -ra
```

采集实际使用三个独立 CPU 场景进程，Reach 参数分别为 0 3、1 3、2 3 加 --all，先单进程 smoke 再并行。复现可用上面的串行命令。CPU 版 JAX 可运行 MJX。若换 GPU 工作站，必须复核依赖版本、数值一致性和场景重复性。不要将 GPU 结果混写进这批 CPU 数据。软件包只装在临时环境，实际安装日志见 dependencies.txt。原机 base 有 Torch 2.9.1，系统 Python 有 NumPy、PyYAML、Matplotlib。离线统一分析无需模拟器。

只重画 21 张图可从部署根目录执行以下命令，输入 CSV 无需重跑 Actor。

```bash
P=$PWD/offline_experiments/policy_supervision
export STUDY=plots-$(date -u +%Y%m%dT%H%M%SZ)
mkdir -p "$P/results/$STUDY/metrics"
for f in "$P/results/study01/metrics/"*.csv*; do
  if [ "$(basename "$f")" != figure_index.csv ]; then ln -s "$f" "$P/results/$STUDY/metrics/"; fi
done
PYTHONPATH=$PWD/src:$PWD python3 -m offline_experiments.policy_supervision.run plots
```

## 文件解释

- common.py 管理采集格式、SHA-256、逐步连续性及原子发布。collect_mjx.py 和 collect_maniskill.py 分环境采样，parity.py 生成部署向量，verify.py 核验五次重复及目标契约。每个 NPZ 对应一个场景和评估种子，使用 np.load(..., allow_pickle=False) 读取，metadata 是 JSON 字符串。模型及环境详情由任务名关联至根目录的 JSON。raw 是 tanh 前的均值，Reach 依据相同输入逐条重算，保存在 metrics/reach_logits.npz。模型输出 action 与实际输入 env_action 仅在 push_adapted 有差异，原始数据缺少此键时等于 action。
- step 从零开始，seconds 是提交前时刻，obs 和 next 是相邻观测。distance 是动作后距离。before、after 是世界系 TCP 目标，adapted 是目标前后差，Reach 相对测量位置的增量使用 after - tcp。displacement 是测量变化。previous、difference 仅 199 项，对齐第二步起。contact 列顺序见 mjx.json 的 diagnostics。没有 Franky commanded 量，不能用关节参考或 after 填补。
- replay.py 复用 Phase 3A、原 ActionAdapter 和标量检查。run.py 生成 CSV 和影子判定。statistics_io.py、supplement.py、diagnostics.py 实现按场景抽样、对照及附加验证。*_shadow.npz 为场景 × cases × 步。issue 表示单步候选，stops 加入提交前监督，geo_ 去掉合成空间。码值 -1 未知、0 通过、1 状态越界、2 上一目标误差、3 首步目标过远、4 合并预算、5 路径越界、6 跟踪超限。3 表示首步距离条件，M=C 的 Reach 同源时底层由共享预算检出。end 为接纳长度，200 表示右删失。*_masks.npz 单独存接纳及严格晚于停止事件的反事实标志。每种偏差的已接纳路径由 T 截取前 end 个并保持末值，end=0 时无目标。
- CSV 步号从 1 开始，空首次停止步表示无事件。timestep_metrics 中 M/T/sim/accepted/delta 为米，B0/B5、plan5、tracking5 为毫米；pre 包括首次成功当步或失败全程。counterfactual、accepted 列用完整空间零偏差。frequency.csv.gz 使用 SI，frequency_comparison 的 progress、track、target、max_B 用毫米。paired.csv 的 through_success 为逐场景等权，compatibility 的 pre 为逐步加权。图表来源见 metrics/figure_index.csv。
