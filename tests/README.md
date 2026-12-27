# 部署测试

从部署仓库根目录运行。下面的测试使用模拟硬件和录制数据。完整离线测试包括兼容性与历史实验，GPU 实测默认关闭。

```bash
PANDA_GPU_REGRESSION=0 python3 -m pytest -q -rs
```

单独核对控制器和停机行为时，可运行以下子集。

```bash
python3 -m pytest -q tests/test_controller_replay.py tests/test_hardware_execution.py \
  tests/test_reach_admission.py tests/test_reach_lifecycle.py tests/test_stop_feedback.py \
  tests/test_policy_finalization.py tests/test_franky_backend_ros.py
```

## 回放与安全检查

[控制器回放](test_controller_replay.py)将一次运行的轨迹与[历史基线](controller_1d31638.json)比较，并对同一回合检查故障主因、次因、分类、末步状态和停止反馈。历史基线有 65 个键。Push 和 Reach 在零偏差下的零动作与修正动作相同，各回放一次并核对两个键。工作区拒绝场景另行验证。

接触、碰撞、反射、SDK 故障等可能产生相同的停止结果，仍按不同输入独立回放。修改时钟、日志或监督条件的用例单独运行。新增同输入的诊断时，在同一回合增加断言，避免在测试之间共享可变机器人状态。

## 文件导航

| 原阶段 | 当前测试 |
|---|---|
| 6C | [Reach 启动条件与运动范围](test_reach_admission.py) |
| 6C P1 | [停稳反馈与轨迹](test_stop_feedback.py) |
| 6D | [几何终态和超时](test_reach_lifecycle.py) |
| 6E | [末步决策与时序](test_policy_finalization.py) |
| 6F | [硬件控制循环与授权](test_hardware_execution.py) |

测试模块只从生产代码和 [helpers](helpers/) 导入公共对象。模拟设备与时钟在 [hardware.py](helpers/hardware.py)，回放和日志捕获在 [replay.py](helpers/replay.py)，输入构造在 [perception.py](helpers/perception.py)，现场限位样例在 [limits.py](helpers/limits.py)。[conftest.py](conftest.py) 注册 [Cartesian Home 夹具](helpers/cartesian.py)，Button 双向转腕和停车回归位于 [test_task_home.py](test_task_home.py)。
