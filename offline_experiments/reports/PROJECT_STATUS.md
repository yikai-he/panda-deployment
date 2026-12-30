# Historical deployment context

> 历史记录，文中的版本、限位与命令仅供追溯。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

The project began with offline RGB-D perception using YOLO-Seg and
FoundationPose. The opt-in GPU regression exercises the V7 recording path,
including registration, tracking and recovery. Supplied recordings and model
assets are required for that regression. [GPU regression procedure](../../legacy/docs/COLAB_GPU_REGRESSION.md)

The Panda deployment adds USB RealSense acquisition, diagnostic policy inference,
and read-only ROS1 robot state. See the architecture and lab startup instructions
for the current interfaces and validation steps.
[Runtime architecture](../../docs/architecture/README.md) · [Lab startup](../../docs/DAILY_STARTUP.md)
