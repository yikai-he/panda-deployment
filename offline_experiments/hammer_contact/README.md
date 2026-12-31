# Hammer 下降受阻离线回放

在本目录运行，输入 Opti 的单轮接触记录。脚本只读文件，不连接机器人。

```bash
python3 replay.py --drop-one /path/to/contact_SESSION_START.json > screen.csv
python3 -m unittest -v test_replay
```

每行比较一个离线假设。使用录制时的 TCP 高度差（实际比目标高至少 5 mm），用过去至少 40 ms 的实测 EE 位移估算垂直速度（绝对值不超过 5 mm/s），以免夹爪开合改变 TCP 偏移而被误判为手腕运动。加上基座系 Fz ≤ −N 的条件并连续满足至少 20 ms，记录首个匹配样本。position_only 是去掉力条件的对照。所有参数都是探索性的，未用于实机。

仅在 Move 且有命令时计算。设备时间重复、倒退、间隔超过 50 ms 或关键字段缺失会重置窗口。遇到错误、碰撞标志或 Reflex 立即结束，触发帧不参与预测。样本编号从 0 开始。device_lead_ms 和 host_lead_ms 分别以设备和主机时间计算至首个记录到 cartesian_reflex 的样本的间隔，不代表制动时间。没有记录到该错误时不推算提前量。

可选 --drop-one 对每个反射前样本各做一次删除回放，报告试验次数、漏检次数和仍检出时最小提前量。各次使用同一条轨迹。只有一次故障记录时无法估算正常操作误报率、其他工况检出率或停车距离。

## Hammer P0 离线对照

在仓库根目录运行，输入 Hammer 实验压缩包。

```bash
python3 -m offline_experiments.hammer_contact.compare_p0 /path/to/hammer_real_*.zip > hammer_p0.json
```

按已接受的动作比较三项。用指令 TCP 与提交时实测 TCP 的差值估算相对参考点偏移，用固定全开偏移重算同一目标对应的 EE 高度，最后统计取消回显等待后按目标变化发送的次数。输出包含总计、分轮统计和逐步数据。回放固定了原始观测和动作，无法预测新指令下的实际接触力或成功率。
