# 七任务离线标定和现场预检

在部署仓库根目录执行。以下命令不启动相机、ROS、机械臂或夹爪。已有配置保存在 configs/local，初始化只创建缺失文件。换机器时要单独迁移已复核的现场文件。

## 1. 初始化

```bash
python3 scripts/lab_setup.py init --serial f1422689
```

序列号取自旧 lab.env，到现场核对。第一次运行可以加 `--sdk` 指向 pyrealsense2 包的绝对目录，已有 camera.yaml 请直接编辑。L515 使用 2.54.2.5684。[pyproject.toml](../pyproject.toml) 的通用 realsense 可选依赖要求更高版本，请使用已验证的 L515 专用包目录。按 [ROS Reader 模板](../configs/lab.env.example) 准备 configs/local/lab.env，填写 LAB_ROOT、ROS_MASTER_URI 和 ROS_IP，并限制为本用户可读写。预检只解析指定变量的简单赋值，支持引用前面定义的变量，不执行 shell。实际启动 Reader 时脚本会加载该文件，只使用已审核的本地内容，并执行 `chmod 600 configs/local/lab.env`。相机及 FoundationPose 的配置以对应 YAML 为准。

- 七任务共用 camera.yaml。核对序列号、SDK 和 L515 彩色光学坐标系。lab.env 为 ROS Reader 提供 ROS_STATE_DIR 与 ROS_STATE_TOPIC。新建 episode 默认继承该 IPC 目录。已有 episode 中显式填写的 ipc_directory 必须和 Reader 一致。
- 已有的 configs/local/foundationpose.yaml 保留实验室路径。新机器单独迁移这份私有文件，或将模板中的 repository 和 cpp_build 替换为本机仓库及 C++ 编译目录的绝对路径。核对 metaworld 环境。weights 留空时检查仓库下的 weights。单独存放时填实际目录。
- 标定原始记录请参考 [测量模板](../configs/lab_measurements.example.yaml)。所有位置用米，所有矩阵左乘列向量。

## 2. 先复核已有 L515 外参

在 configs/local/lab_measurements.yaml 只保留 l515.reference 和 l515.check。记录测量来源，并填写分布在工作区内的多组独立同名点，每组依次为彩色光学系 XYZ 和 Robot Base XYZ。已有矩阵包含彩色到深度的变换，无需再乘一次。

```bash
python3 scripts/lab_calibrate.py configs/local/lab_measurements.yaml \
  --compare configs/local/calibration.yaml --output outputs/l515-review-01
```

查看 residuals.json 的 existing_validation，包含逐点误差、均方根和最大误差，单位毫米。该模式只输出报告。如需重新拟合，加入 l515.fit，至少三对不共线点，另留独立 check 点。使用新的输出目录。没有旧矩阵时去掉 --compare。拟合会额外输出 calibration.yaml 和独立验证误差 validation。

## 3. Hammer 现场测量

可以只保留 nail 或 pads 段，运行同一脚本并去掉 --compare。每次指定新的输出目录。

- nail 填入 L515 彩色光学系下的绿色正面零位中心、压入后中心、独立测得的行程和机构向上方向。计算朝外 +X，沿 −X 偏移 5 mm 得到零位盘心。检查 travel_error_mm 并按[钉盘标定说明](LAB_PERCEPTION_CN.md#hammer-钉盘标定)复核几何和滑动方向。
- pads 按 ROS 开度递增记录，覆盖 0 到 0.080 m，建议加入中间开度。每行使用同一时刻的 T_base_ee 和两个指垫中心的 Base 坐标。检查 separation_minus_feedback_mm 和中间开度的插值误差。将复核后的 pads.yaml 中同一张 pad_offsets_by_width_m 表填入各动态任务的 episodes/<任务>.yaml 和 <任务>.limits.json，保留其余字段。
- 输出目录已存在时程序拒绝覆盖。新外参和钉盘文件均为 uncalibrated。按实际任务精度要求复核并保留记录后，才将通过复核的值写入 configs/local 对应文件、更新外参 reference 和相应 status 为 calibrated。工具不自动批准测量结果。

## 4. 配置和检查

以下文件均相对 configs/local。Reach 默认在 tasks/reach.yaml 填写 Policy World 下的固定目标，也可在回合配置中选择[自动目标或复用设置](LAB_V3_TASKS_CN.md#授权前初始化)。在 episodes/<任务>.yaml 配置回合参数。push_cube 和 window_open在该文件与 <任务>.limits.json 填入相同的实测 tcp_offset_ee_m。两个 Window 任务还需 closed_marker_base_m 和 opening_axis_base。六个任务的控制限位按实际现场审批值填写，push_cuboid、button、window_close 和 hammer 还需实测开度表、TCP 工作空间及夹爪参数。运行入口及参数见[任务说明](LAB_V3_TASKS_CN.md)。

```bash
# 同一份现场文件上检查两端配置和 TCP 一致性，暂时忽略策略
python3 scripts/lab_setup.py check --skip-policy
# 推理机按任务检查可信的 SAC 或 BC 单文件，执行一次 39D 零向量推理
python3 scripts/lab_setup.py check --role gpu --task hammer --checkpoint /models/hammer.pt
# 控制机只检查本机控制配置
/usr/bin/python3 scripts/lab_setup.py check --role controller
```

省略 --task 检查七个任务。默认从各任务 artifact 读取策略，可在 tasks/<任务>.yaml 覆盖。任一检查失败退出码为 1，修复后重新运行，某些后续错误会在先决条件满足后显示。分机检查不跨机器比对文件。通过只说明所选静态检查和可选策略试算成功，仍需单独验证 SDK 加载、GPU 推理时延、相机质量、ROS 时序和实机运动条件。
