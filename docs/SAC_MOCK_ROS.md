# SAC Mock ROS1 部署与验收

控制电脑上的 Noetic 节点只实例化 Mock Backend。4090 侧用系统 Noetic Python 运行
State Reader 和 Command Bridge，用现有 Conda 环境运行合成探针。日常
`start_ros_reader.sh` 仍走兼容旧控制器的只读路径。Mock 使用独立状态文件与锁，
供新协议的 Reader 和 Bridge 使用。

| Topic 或记录 | 用途 |
|---|---|
| `<namespace>/state` | `std_msgs/String` 中的 `robot_state`，报告模拟 EE 状态、控制器状态、会话及故障。 |
| `<namespace>/candidate` | `std_msgs/String` 中的 `robot_command`，带会话、序号、原始发送时间和有效期的候选绝对 EE 位姿。 |
| `<namespace>/receipt` | `std_msgs/String` 中的 `command_receipt`，记录 Mock 接纳或拒绝及原因。 |
| `sac_mock_probe.py` 报告 | 分别记录原始 4D action、累计 TCP、候选 EE、匹配的 receipt、合成状态反馈和 Watchdog fault。 |

命名空间默认为 `/panda_sac_mock`，可选用其子命名空间。ROS topic 重映射会被拒绝。
`motion_completion` 为 `not_reported`。验收据同会话的后续状态检查合成 EE 是否变化。
4090 的私有 IPC 目录保存 `mock-latest.json`、`scoped-command.json` 和
`scoped-receipt.json`。每个文件只保留最新值。
两台机器使用有效的共同系统时间，Bridge 和控制器均检查原始有效期。Watchdog 在控制端用
本地 monotonic 时钟从最近一次接纳开始计时，达到通信超时阈值时锁存故障。重复和乱序命令会被拒绝。

## 控制电脑 Catkin 部署

在控制电脑上更新独立的 panda-deployment checkout。将 `CATKIN_WS` 和
`PANDA_SAC_PROJECT` 设为该机器上真实的路径，保持这些值在私人环境中。

```bash
export CATKIN_WS=/path/to/existing/catkin_ws
export PANDA_SAC_PROJECT=/path/to/panda-deployment
cd "$PANDA_SAC_PROJECT"
git pull --ff-only origin main
source "$CATKIN_WS/devel_cb/setup.bash"

/usr/bin/python3 -B scripts/deploy_sac_mock_catkin.py --workspace "$CATKIN_WS"
/usr/bin/python3 -B scripts/deploy_sac_mock_catkin.py --workspace "$CATKIN_WS" --apply
```

第一条部署命令检查 Python 3.8、Noetic 环境、目标目录及现有文件。第二条仅安装
`src/teng_arduino/scripts/panda_sac_controller_yikai.py` 和
`src/teng_arduino/launch/panda_sac_controller_yikai.launch`。更新前会显示差异并为
带项目标记且属于当前用户的旧文件保存同目录私有备份。薄入口从 `PANDA_SAC_PROJECT`
加载仓库。共享 Catkin 元数据和消息定义由现有环境提供。

## 隔离的 ROS Master

在控制电脑的一个终端启动专用 Master。以下端口用于示例。在两台电脑的其他终端分别
设置 `MOCK_MASTER_URI` 指向该独立 Master，`MOCK_ROS_IP` 填写当前终端所在电脑
可被另一端访问的本机地址。单机可用 `127.0.0.1`。这两项由操作者设置。

```bash
source "$CATKIN_WS/devel_cb/setup.bash"
export ROS_MASTER_URI="$MOCK_MASTER_URI" ROS_IP="$MOCK_ROS_IP"
unset ROS_HOSTNAME
roscore -p 11451
```

在控制电脑的另一个终端启动 Mock 节点。默认 `enable_mock:=false` 提供只读状态。
验收显式启用 Mock 后，首个通过会话、序号和时效检查的命令才会尝试进入 Mock 活动态。

```bash
source "$CATKIN_WS/devel_cb/setup.bash"
export ROS_MASTER_URI="$MOCK_MASTER_URI" ROS_IP="$MOCK_ROS_IP"
unset ROS_HOSTNAME
roslaunch teng_arduino panda_sac_controller_yikai.launch \
  mock_namespace:=/panda_sac_mock/acceptance enable_mock:=true
```

## 4090 启动与验收

先在 4090 的项目根目录执行 `git pull --ff-only origin main`。创建私有目录并记录输出。
下面的 Reader 和 Bridge 分别在独立系统 Noetic 终端运行。两个终端设相同的
`MOCK_IPC` 和 `MOCK_NAMESPACE`，使用专用 Master。将 `NOETIC_SETUP` 设为该机
已有的系统 Noetic setup 文件。

```bash
MOCK_IPC=$(mktemp -d /tmp/panda-sac-mock.XXXXXXXX)
printf '%s\n' "$MOCK_IPC"
```

```bash
# Terminal 1 on the 4090
unset PYTHONPATH PYTHONHOME
source "$NOETIC_SETUP"
export ROS_MASTER_URI="$MOCK_MASTER_URI" ROS_IP="$MOCK_ROS_IP"
unset ROS_HOSTNAME
/usr/bin/python3 -B scripts/ros_state_reader.py \
  --state-dir "$MOCK_IPC" --mock-namespace /panda_sac_mock/acceptance
```

```bash
# Terminal 2 on the 4090
unset PYTHONPATH PYTHONHOME
source "$NOETIC_SETUP"
export ROS_MASTER_URI="$MOCK_MASTER_URI" ROS_IP="$MOCK_ROS_IP"
unset ROS_HOSTNAME
/usr/bin/python3 -B scripts/ros_sac_command_bridge.py \
  --state-dir "$MOCK_IPC" --mock-namespace /panda_sac_mock/acceptance
```

在 4090 的 Conda 终端，先检查 Reader 的 `reader_status` 已为 `receiving`，
然后运行探针。终端使用相同的 `MOCK_IPC`。

```bash
/usr/bin/python3 -B scripts/ros_state_reader.py --inspect \
  --state-dir "$MOCK_IPC" --mock-namespace /panda_sac_mock/acceptance

(
  set -e -o pipefail
  umask 077
  source configs/local/lab.env
  unset PYTHONPATH PYTHONHOME
  source "$CONDA_SH"
  conda activate "$CONDA_ENV"
  unset PYTHONPATH PYTHONHOME
  "$CONDA_PREFIX/bin/python" -B scripts/sac_mock_probe.py \
    --state-dir "$MOCK_IPC" --mock-namespace /panda_sac_mock/acceptance \
    | tee "$MOCK_IPC/probe-report.json"
)
```

探针使用合成 4D 动作和合成坐标变换，通过现有 Adapter 与 Scheduler 得到候选。
成功报告包含 `accepted: true`、`motion_completion: not_reported`、更新后的合成
EE 状态和断流后的 `command_watchdog_timeout`。停止供给命令后产生的故障锁存在当前
Mock 会话内。重复验收时仅结束并重启本次 Mock 节点和桥接会话。

历史 `inference_only` 日志继续由 `dry_run_sac_control.py` 开环回放。EE proxy 误差
描述累计候选与历史记录之间的差，不能作为实机跟踪误差使用。真实 Franky、夹爪和
现场物理安全验收保持在另一个阶段。 [离线控制层](SAC_CONTROLLER.md)
