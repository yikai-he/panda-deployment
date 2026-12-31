# Panda 感知到策略推理

> 旧版工具资料，保留用于回放与兼容性检查。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

## 部署 artifact

烟测配置使用任务 `panda-push-cube-v3` 的单任务 SAC actor。原生格式为
`native-sac-v1`，由 Flax `actor.msgpack` 和原始 manifest 构成。部署使用
导出的本机 artifact，配置中的 `task_id` 应为空。
[部署输入契约](../../docs/architecture/panda_mjx_contract.md)

## 观测、坐标和动作

有效的 FoundationPose 输出从原始 CAD 坐标映射到当前相机光学坐标。
策略使用米制仿真 world 坐标。配置中的每个 SE(3) 矩阵都以
`T_parent_child` 表示 child 到 parent 的变换。

```text
T_policy_world_object =
    T_policy_world_base @ T_base_camera @ T_camera_object @ T_cad_task_object
```

实验归档中的 CAD 包围盒为 `[-0.02,+0.02]` m，原点位于立方体中心，
与仿真 body 原点同义。模板用单位阵表示测试所选的 CAD 轴对应关系。
对称立方体的姿态可能有多个等价解，物理轴对应仍需标定时核对。
仿真 base 在 world 的位置为 `[0,0.16,0]` m、绕 +Z 转 +90°。
模板中的相机外参是显式测试单位阵，标记 `uncalibrated`。校正 RGB-D 的
`camera_frame` 必须与对应的外参定义一致。正式外参可替换配置矩阵和标定说明。
 [烟测配置](../../legacy/configs/policy_push_cube_smoke.yaml)

| 索引 | 内容 |
|---|---|
| `0:3` | TCP XYZ。训练用内侧两指垫中点，当前为手输 world 米制坐标 |
| `3` | 当前夹爪开度。训练用两指垫间距除以 0.085 m 后裁到 [0,1]，当前为手输比率 |
| `4:7` | 立方体中心 XYZ，world 米制坐标 |
| `7:11` | 立方体 XYZW 单位四元数，符号分支与训练的 JAX 转换一致 |
| `11:18` | 任务未使用的 Object 2，完整七维零 |
| `18:36` | 上一次成功策略步的 18D 当前块 |
| `36:39` | 手输 world 米制目标 XYZ，运行期间固定 |

原生 SAC 使用无额外归一化的 `float32[39]`。两层 256 宽 ReLU 后，
确定性模式为 `tanh(mean)`，训练的 log-std 头参与原生格式验证。
输出为 `float32[4]`，每项在 `[-1,1]`。
训练的 `cartesian-dls-pd-v1` 在仿真 world 轴上以 `0.005 × a[:3]`
米为增量更新上一 Cartesian 目标，第四维为仿真夹爪 driver 的输入，
在模拟器中映射到 `0.41 × (1 + a[3])`。本项目输出模型的四个原值。
训练时钟为 20 × 2.5 ms，即 20 Hz。烟测每处理一帧最多推理一次并记录实际
调用间隔。实时新鲜度以主机 monotonic 接收时间计算，默认上限 200 ms。

首次推理取 `previous=current`。仅成功预测后提交历史。丢失、重注册、
stream epoch 变化以及输入或推理出错都会清除历史。
无效位姿、错误 frame/object、过期帧、非法矩阵、非有限或错误维度的观测，
以及缺失机器人状态或目标都会阻止该帧出 Action。加载或推理失败时动作
是 `null`，并记录 `failure_code`、`failure_reason` 和历史重置原因。
例如有效观测上的运行错误保留 observation，`action_valid` 仍为 false。
设置错误会保留已经产生的纯感知输出并返回非零退出码。

运行级 metrics 只保存一次手动输入、标定矩阵、校验结果和模型 digest。
每帧记录源帧号、时间戳、位姿、推理延迟、处理 FPS、观测和动作，视频继续
使用 `video_frame_index` 对应帧。报告记录 `execution_mode: inference_only`。

## 导出与 CPU 一致性

导出器在隔离 CPU 环境调用同一训练版本的原生 Flax loader 和
`greedy`。原生 loader 检查 checkpoint digest、参数树和 dtype。
导出把 Dense 的 `[in,out]` kernel 转置为 PyTorch 的 `[out,in]` 权重，
保留 bias；NPZ 仅包含三个推理层的数值数组。部署端用
`allow_pickle=False` 加载并检查 SHA-256、格式、完整契约、shape 和 dtype。

导出器用合成观测覆盖历史变化和多角度位姿，以 `1e-5` 作为动作误差阈值。
可用自己持有的 `parity.npz` 对照部署端的输出。

导出只需在训练端或有只读训练源码的验证环境运行。
设置 `CHECKPOINT` 指向原始 checkpoint，`TRAINING_SRC` 指向已授权的训练源码根目录。

```bash
PYTHONPATH="$TRAINING_SRC" JAX_PLATFORMS=cpu \
  python legacy/export_cube_policy.py --checkpoint "$CHECKPOINT" \
  --output /path/to/new/panda-push-cube-1000448
```

## ROS1 机器人状态

在线可将 `robot_state.source` 设为 `ros1`。诊断配置沿用未验证的 base frame 假设。
硬件状态源使用实测 EE 四元数旋转 `tcp_offset_ee_m`，以历史偏移估计 TCP，再转换到
Policy World。旧 ROS 状态源沿用 `ee_proxy`。夹爪开度仍按 0.085 m 归一化。
TCP 参考设为 `unavailable` 时仍记录原始状态，动作记为 `null`。
ROS 状态接收时间、相机年龄和两者的接收时间差参与有效性检查。
Reader 断开、重启及无效状态会清除策略步历史。离线回放继续使用手动输入。
[ROS 数据契约、门控和双终端验收](../../docs/ROS_STATE_ACQUISITION.md)

## Reach Cube

The ManiSkill red-cube actor uses task `panda-reach-v3` and object variant
`red-cube`. Select it with [the Reach ROS profile](../../legacy/configs/policy_reach_cube_ros_smoke.yaml).
The same red-cube pose and 39D input layout are used. Reach samples the previous observation
on its 8 Hz decision clock and takes an independent 3D TCP goal.

Export the selected PyTorch actor in a CPU environment with the matching training source available.
The exporter verifies deterministic inference parity before writing the three deployment files.

```bash
PYTHONPATH="$TRAINING_SRC" python legacy/export_cube_policy.py \
  --checkpoint "$REACH_CHECKPOINT" --output artifacts/panda-reach-red-cube-1040384
```

In the private copy of the Reach ROS YAML, set the artifact path, goal, and site calibration.
Use `ROS_STATE_TOPIC=/panda_hardware/state` in the local lab environment and select the profile
with `bash legacy/start_live_policy.sh --mode ros --policy-config "$REACH_POLICY_YAML"`.
For state-only action preview, load the same Reach YAML on the controller. A Reach request carries
the task label, and the adapter uses the measured TCP with a 0.1 m per-axis scale before the existing
hardware increment and motion checks. [State-only preview](../../docs/LAB_TASKS_CN.md#七任务控制器只读预览)

## 同步到实验室

GitHub 同步部署代码。继续使用现场已有的推理 artifact，目录下应有
`manifest.json`、`model.npz` 和 `parity.npz`。保留个人手动 Policy YAML 中的
`artifact` 路径及相对路径基准。需要从其他机器补齐 artifact 时，走已获授权的实验室文件传输渠道。
[GitHub 迁移与实验室本地资产](../../docs/GITHUB_SYNC.md)
