# Historical deployment context

The project began with offline RGB-D perception using YOLO-Seg and
FoundationPose. The opt-in GPU regression exercises the V7 recording path,
including registration, tracking and recovery. Supplied recordings and model
assets are required for that regression. [GPU regression procedure](COLAB_GPU_REGRESSION.md)

The Panda deployment adds USB RealSense acquisition, diagnostic policy inference,
and read-only ROS1 robot state. See the architecture and lab startup instructions
for the current interfaces and validation steps.
[Runtime architecture](architecture/README.md) · [Lab startup](DAILY_STARTUP.md)
