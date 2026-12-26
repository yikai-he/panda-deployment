# Panda Deployment Architecture

## Lab-v3 deployment

All seven tasks use the same [entry points](../LAB_V3_TASKS_CN.md). The GPU host
loads one SAC checkpoint or one multi-head BC checkpoint. The selected task
sets the observation targets, goal geometry, success rule and gripper mode.

```mermaid
flowchart TD
    RGBD["L515 RGB-D"] --> P["YOLO and FoundationPose or nail depth"]
    P --> L["Latest pose set"]
    State["Controller feedback"] --> Reader["ROS reader and local snapshot"]
    Reader --> H["Timestamped TCP and gripper history"]
    H --> D["8 Hz decision clock"]
    L --> D
    D --> G["Disarmed setup and frozen goal"]
    G --> E["39D observation and episode scoring"]
    E --> A["LabPolicy.act"]
    A --> F["frames.jsonl"]
    F --> S["ROS sender"]
    S --> C["Hardware controller"]
    Auth["Local authorization"] --> C
    C --> State
```

| Module | Responsibility |
|---|---|
| lab_site.py | Resolve episode settings and check site geometry and camera inputs |
| policy_state.py | Validate incoming ROS snapshots |
| lab_async.py | Align observations, reject stale samples and follow a single authorization |
| lab_initialization.py | Estimate stable positions, capture or reuse a goal and save setup.json before authorization |
| lab_episode.py | Initialize the goal, build observations and score the fixed horizon |
| lab_policy.py | Validate the actor contract, select a BC head or SAC actor and mask actions |
| action_adapter.py | Apply measured TCP geometry and convert actions to targets |
| controller.py | Admit, supervise and stop motion |
| gripper.py | Check Robotiq feedback, ownership and gripper commands |
| episode_reset.py | Validate and execute separately requested resets |

The ROS node owns device connections and the polling loop. The controller
reports accepted steps. A completed evaluation includes the fresh post-stop
observation after step 200. Calibration and physical acceptance remain site
responsibilities. See [site checks](../LAB_SETUP_CN.md).
