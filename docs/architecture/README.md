# Panda Deployment Architecture

```mermaid
flowchart TD
    Disk["Recorded aligned RGB-D"] --> P["YOLO-Seg and CUDA FoundationPose<br/>tracking and recovery"]
    USB["RealSense D456 via USB<br/>aligned and rectified RGB-D"] --> P
    P --> Pose["Raw ObjectPoseEstimate"]
    Pose --> KF["Optional shadow position Kalman filter"]
    KF --> Diag["state_estimation.jsonl"]
    Pose --> TF["SE(3) to policy world"]
    Cal["YAML transforms<br/>camera extrinsic currently uncalibrated"] --> TF
    TF --> Obs["39D observation"]
    Manual["YAML manual TCP and gripper or live ROS1 state proxy"] --> Obs
    Goal["YAML manual goal"] --> Obs
    Hist["Previous accepted policy observation"] --> Obs
    Obs --> Policy["CPU PyTorch cube SAC actor"]
    Policy --> A["Raw 4D action or null"]
    Pose --> Out["JSONL, metrics, live preview and MP4"]
    A --> Out
```

Both CLIs share the perception pipeline and optional `PolicySession`. The
policy session gates the current pose and input age, builds one observation per
processed frame and records the result. The preview and MP4 share a renderer.
Replay also keeps its pose CSV and NPY formats. Inference uses only the local
exported artifact and existing PyTorch. The explicit frame and task contract
belongs to that artifact. [Perception internals](current_perception_architecture.md)
· [Policy contract](../POLICY_INFERENCE.md)

Replay and live share one optional position estimator. It consumes validated
visual translations or a missing measurement and reports a separate estimate,
its covariance, and trust status. [Position estimator](current_perception_architecture.md#position-estimation)

The current boundary ends at diagnostic action output. A separate ROS1 process
can supply reported Panda EE and gripper readings with local receive times.
Measured TCP geometry, camera extrinsics, state synchronization and a
measured task goal remain future work. [ROS1 and IPC data flow](../ROS_STATE_ACQUISITION.md)
· [Training contract reference](panda_mjx_contract.md)
