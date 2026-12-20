# Phase 3C 独立平移参考

从部署仓库根目录运行，要求已有 Phase 3B study01、Python 3.10+、NumPy、Matplotlib、PyYAML、pytest 和 C++17。只编译 Franky v0.9.1 [锁定的 Ruckig 源码](https://github.com/pantor/ruckig/tree/3d25a80f7382da5b1bb0b65202a3ff5eb2ec211c)，无需安装 Franky、ROS 或仿真引擎。新结果目录必须尚不存在。

```bash
set -eu
P=offline_experiments/franky_dynamics
R=$P/results/replay-$(date -u +%Y%m%dT%H%M%SZ)
T=$(mktemp -d)
curl -fLsS https://codeload.github.com/pantor/ruckig/tar.gz/3d25a80f7382da5b1bb0b65202a3ff5eb2ec211c -o "$T/otg.tar.gz"
echo "0c53d8a757867e8a1373b7736e40b7dbd535d5c30a2f8a6eadde66de5a384e23  $T/otg.tar.gz" | sha256sum -c -
tar -xzf "$T/otg.tar.gz" --strip-components=1 -C "$T"
g++ -std=c++17 -O2 -I"$T/include" "$P/otg.cpp" "$T"/src/{brake,position-step1,position-step2,velocity-step1,velocity-step2}.cpp -o "$T/otg"
export PYTHONPATH=$PWD/src:$PWD PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=$T/mpl
RUCKIG_PROBE=$T/otg PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q "$P/test_study.py"
python3 -m offline_experiments.franky_dynamics.study "$T/otg" "$R"
python3 "$P/figures.py" "$R"
```

- reach.csv 每场景一行，位置坐标以 m 记录。reach_plans.npz 的 custom/default 顺序为场景、1–125 ms、10 列。所有首步规划均为反事实。
- push.csv 每行是一场景、一种目标来源和一套规划约束。native 指原始 MJX 目标序列，adapted 指 Phase 3B 限幅目标序列。frozen 是原 Phase 3B 完整空间首次事件，跨行重复作为参照。box 和 geometry 是假定精确跟随的新增位置探针，分别保留和隔离合成空间。步从 1 起，时间从 0 s 起，无事件留空。tracking_assumed_mm 由假设固定，实际跟踪误差未知。
- push_plans.npz 每条轨迹 200 步，requested 为原始目标参考加请求增量，native 为训练盒处理后的实际仿真目标。measured 和 measured_after 为原始仿真对应步首、步末测量。baseline_end 为原始参照接纳长度，零基索引大于等于该值的规划输出均为未接纳目标的反事实分析。所有新增规划路径均仅作离线比较，未用于更新策略。
- 两个 NPZ 的规划结果末维均为该次目标若保持不变的总规划时长 s、指令位置 XYZ、速度 XYZ、加速度 XYZ，均 SI 单位。采用 Phase 3B 的 Base EE 代理坐标，固定姿态。Push 取每 50 ms 末状态承接下一目标。CSV 的 gap_pre/post 是目标到当前/周期末规划位置的距离。重绘只需 CSV、reach_plans.npz 及一个不存在 figures 的新目录。
