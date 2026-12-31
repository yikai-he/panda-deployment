# 七任务离线标定和现场预检

在部署仓库根目录执行。以下命令不启动相机、ROS、机械臂或夹爪。已有配置保存在 configs/local，初始化只创建缺失文件。换机器时要单独迁移已复核的现场文件。

## 两端环境

**OptiPlex** 直接从仓库运行源码。ROS1 Noetic 与现场 Franky 使用系统 CPython 3.8，仓库的 pip 安装入口要求 Python 3.10+，因此保留现场解释器和 SDK。离线控制配置检查只需 NumPy 和 PyYAML，可在仓库根目录执行以下命令。

```bash
/usr/bin/python3 -B scripts/lab_setup.py check --role controller
```

这项检查不验证 ROS 驱动、项目修补版 Franky 和原生制动组件。连接设备前仍须按[日常启动](DAILY_STARTUP.md)核对。

**4090** 上的 ROS Reader 和会话进程继续使用系统 Python。感知与策略进程使用 `metaworld`。仅在全新的 Python 3.10+ 离线环境中按用途选择以下一项。

```bash
# 只检查 SAC 或 BC
python3 -m pip install -e '.[policy]'

# 检查感知与策略的 Python 依赖
python3 -m pip install -e '.[policy,vision,yolo]'
```

完整感知还需配置匹配的 CUDA、FoundationPose、原生扩展和相机 SDK。L515 使用下文指定的专用包，通用 `realsense` 可选依赖用于其他受支持的设备。已有环境可直接运行 `python3 maintenance/check_lab_yolo.py` 核对登记表、CAD 和权重摘要。加 `--csv` 做图像评估时才会加载视觉模型。

## 1. 初始化

```bash
python3 scripts/lab_setup.py init --serial f1422689
```

默认只补齐 `camera.yaml`、`calibration.yaml`、`nail_axis.yaml`、`lab_measurements.yaml` 和 `foundationpose.yaml`。已有文件保持原样。日常任务使用内置回合设置。需要离线回放或独立诊断时，可另行生成七个任务的示例。

```bash
python3 scripts/lab_setup.py init --with-examples
```

旧命令中的 `--ipc DIR` 也会启用示例生成，只为新建的回合模板写入目录。正式运行仍从 `lab.env` 获取 ROS 状态目录。

序列号取自旧 lab.env，到现场核对。第一次运行可以加 `--sdk` 指向 pyrealsense2 包的绝对目录，已有 camera.yaml 请直接编辑。L515 使用 2.54.2.5684。[pyproject.toml](../pyproject.toml) 的通用 realsense 可选依赖要求更高版本，请使用已验证的 L515 专用包目录。按 [ROS Reader 模板](../configs/lab.env.example) 准备 configs/local/lab.env，填写 LAB_ROOT、ROS_MASTER_URI 和 ROS_IP，并限制为本用户可读写。预检只解析指定变量的简单赋值，支持引用前面定义的变量，不执行 shell。实际启动 Reader 时脚本会加载该文件，只使用已审核的本地内容，并执行 `chmod 600 configs/local/lab.env`。相机及 FoundationPose 的配置以对应 YAML 为准。

- 七任务共用 camera.yaml。核对序列号、SDK 和 L515 彩色光学坐标系。lab.env 为 ROS Reader 提供 ROS_STATE_DIR 与 ROS_STATE_TOPIC。新建 episode 默认继承该 IPC 目录。已有 episode 中显式填写的 ipc_directory 必须和 Reader 一致。
- 已有的 configs/local/foundationpose.yaml 保留实验室路径。新机器单独迁移这份私有文件，或将模板中的 repository 和 cpp_build 替换为本机仓库及 C++ 编译目录的绝对路径。核对 metaworld 环境。weights 留空时检查仓库下的 weights。单独存放时填实际目录。
- 标定原始记录请参考 [测量模板](../configs/lab_measurements.example.yaml)。所有位置用米，所有矩阵左乘列向量。

## 2. 先复核已有 L515 外参

在 configs/local/lab_measurements.yaml 只保留 l515.reference 和 l515.check。记录测量来源，并填写分布在工作区内的多组独立同名点，每组依次为彩色光学系 XYZ 和 Robot Base XYZ。已有矩阵包含彩色到深度的变换，无需再乘一次。

```bash
python3 maintenance/lab_calibrate.py configs/local/lab_measurements.yaml \
  --compare configs/local/calibration.yaml --output outputs/l515-review-01
```

查看 residuals.json 的 existing_validation，包含逐点误差、均方根和最大误差，单位毫米。该模式只输出报告。如需重新拟合，加入 l515.fit，至少三对不共线点，另留独立 check 点。使用新的输出目录。没有旧矩阵时去掉 --compare。拟合会额外输出 calibration.yaml 和独立验证误差 validation。

## 3. Hammer 现场测量

可以只保留 nail 或 pads 段，运行同一脚本并去掉 --compare。每次指定新的输出目录。

- nail 填入 L515 彩色光学系下的绿色正面零位中心、压入后中心、独立测得的行程和机构向上方向。计算朝外 +X，沿 −X 偏移 5 mm 得到零位盘心。检查 travel_error_mm 并按[钉盘标定说明](LAB_PERCEPTION_CN.md#hammer-钉盘标定)复核几何和滑动方向。
- pads 按 ROS 开度递增记录，覆盖 0 到 0.080 m，建议加入中间开度。每行使用同一时刻的 T_base_ee 和两个指垫中心的 Base 坐标。检查 separation_minus_feedback_mm 和中间开度的插值误差。将复核后的 pad_offsets_by_width_m 写入 lab_tasks.py 的 DYNAMIC_TOOL。
- 输出目录已存在时程序拒绝覆盖。新外参和钉盘文件均为 uncalibrated。按实际任务精度要求复核并保留记录后，才将通过复核的值写入 configs/local 对应文件、更新外参 reference 和相应 status 为 calibrated。工具不自动批准测量结果。

## 4. 配置和检查

七任务共用内置实验参数，预检和实机启动都忽略本地任务覆盖文件与限位 JSON。相机、外参、ROS 和模型运行环境仍按现场配置。实测工具与窗户几何缺失时，预检会报告对应缺项。参见[任务说明](LAB_TASKS_CN.md)。

```bash
# 同一份现场文件上检查两端配置和 TCP 一致性，暂时忽略策略
python3 scripts/lab_setup.py check --skip-policy
# 推理机按任务检查可信的 SAC 或 BC 单文件，执行一次 39D 零向量推理
python3 scripts/lab_setup.py check --role gpu --task hammer --checkpoint /models/hammer.pt
# 控制机只检查本机控制配置
/usr/bin/python3 scripts/lab_setup.py check --role controller
```

省略 --task 检查七个任务。六个实机任务默认核对随仓 Expert。独立检查其他权重时，指定 `--task` 和 `--checkpoint`。任一检查失败退出码为 1，修复后重新运行，某些后续错误会在先决条件满足后显示。分机检查不跨机器比对文件。通过只说明所选静态检查和可选策略试算成功，仍需单独验证 SDK 加载、GPU 推理时延、相机质量、ROS 时序和实机运动条件。
