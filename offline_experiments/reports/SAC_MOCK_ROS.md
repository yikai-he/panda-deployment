# 历史 SAC Mock ROS1 验收

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

双机 Mock Controller、IPC Command Bridge、Probe、Catkin 安装工具、Mock Launch 和配套
测试归档在 Git 提交 `bb80a4bbc14b4c3f4d9dba32ae85915143cde0be`。如需在隔离环境复现，
可查看该版本的历史验收指南。

```bash
git show bb80a4b:docs/SAC_MOCK_ROS.md
```

当前版本的控制电脑只使用[硬件 Controller Launch](../../docs/REAL_DEPLOYMENT_CN.md#3-状态发布与启动检查)。已安装的历史
Mock 入口可随对应版本的工作树继续用于历史验收。两者各有独立的 Topic 和运行说明。
