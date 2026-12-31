# Panda Deployment Architecture

## Lab deployment

[Lab 控制器依赖核查](LAB_CONTROLLER_PATHS_CN.md)

All seven tasks support offline checks. Six tasks use the [Lab launcher](../DAILY_STARTUP.md) with their bundled SAC checkpoints. Independent policy checks also support multi-head BC. The selected task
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
| lab_episode.py | Freeze the goal, build observations and track the fixed horizon |
| tasks/ | Configure task goals, compute placement reports and evaluate success geometry |
| lab_policy.py | Check PT checkpoints and Reach NPZ directories, select a BC head or SAC actor and mask actions |
| action_adapter.py | Apply measured TCP geometry and convert actions to targets |
| franky_sdk.py | Stage and verify the private Franky runtime, inspect the ABI and load the brake extension on request |
| franky_readonly.py | Decode read-only measurements and estimate velocity |
| franky_motion.py | Validate limits and supervise Cartesian motion primitives |
| controller.py | Admit, supervise and stop motion |
| gripper.py | Check Robotiq feedback, ownership and gripper commands |

The ROS node owns device connections and the polling loop. The controller
reports accepted steps. A completed evaluation includes the fresh post-stop
observation at the effective step limit. By default, the episode ends at step 200 or ten steps after the first confirmed success, whichever comes first. See [evaluation modes](../LAB_TASKS_CN.md#实机步数上限与固定时域评估). Calibration and physical acceptance remain site
responsibilities. See [site checks](../LAB_SETUP_CN.md).

## P5, P8 and P9 module migration

The Lab launcher and the offline CLI commands keep their existing paths. For Python callers, the following imports have moved.

| Previous module | Current module |
|---|---|
| `panda_deployment.perception.rgbd` | `panda_deployment.perception.interfaces` |
| `panda_deployment.legacy.artifacts`, `panda_deployment.policy_artifacts` | `panda_deployment.lab_policy` |
| `panda_deployment.legacy.inference` | `legacy.inference` |
| `panda_deployment.legacy.scheduler` | `legacy.dry_run_sac_control` |
| `panda_deployment.episode_reset` | `maintenance.episode_reset` |

Only the NPZ loader ships in the Python package among these four modules. Run the other tools from a checkout. For direct imports, include the repository root and its `src` directory on the Python path. The read-only `state_review` module stays in the package because Lab startup uses it to capture and validate the robot state.

## P6 Franky imports

Use `panda_deployment.franky_sdk` for the previous `project_franky` functions. The old `final_brake.install` and `final_brake.make_brake` functions are now `franky_sdk.install_brake` and `franky_sdk.make_brake`. The loader checks the pinned SDK before loading the native brake extension. Importing the module alone loads neither native component.

The standalone state reader packages a JSON manifest of runtime library hashes. It can replay recorded samples without the Python package. The SDK and state inspection commands keep their previous paths.

## P25 controller and diagnostic imports

| Responsibility | Previous module | Current location |
|---|---|---|
| Local grants, stop datagrams and socket lifecycle | `controller_ipc` | `robot_state` |
| Step timing and termination classification | `task_progress` | `control_protocol.TaskProgress`, `control_protocol.episode_outcome` |
| Reach motion warnings and asynchronous events | `reach_warnings`, `motion_warnings` | `diagnostics.EventLog`, `diagnostics.ReachWarnings` |
| Hammer descent warnings and replay | `hammer_shadow`, `motion_warnings` | `tasks.hammer.DescentScreen`, `tasks.hammer.finite`, `tasks.hammer.summarize_descent` |
| Contact window and threshold report | `threshold_report` | `contact_trace.threshold_report` |
| Wrist trace during Home | `home_trace` | `cartesian_home.HomeTrace` |

The Hammer descent screen uses only the Python standard library so offline Hammer replay can run without ROS, NumPy or Franky. The Opti contact writer computes peaks and formats the threshold report in its background thread. The ROS topic and the `threshold_report` and `hammer_shadow` JSON fields retain their names. Episode accounting stays in `diagnostics`. The 4090 reads reports and writes trial summaries through `experiment_log`.

## P26 Home and policy imports

- `task_wrist.WristTransfer` moved to `cartesian_home.WristTransfer`. Opti prepares the wrist at Home. The GPU uses `lab_initialization` for camera observations and goal setup.
- The previous `policy` module's frame constants, action checks and timing now live in `action_adapter`. Use `lab_policy` for observation validation, mean inference and model loading.
- During automatic Home, `open_robot` verifies the SDK once after the gripper guard starts. The Home checks use that module to probe motion constructors and the brake before opening FCI. A failed check prevents connection. The separate `--check-sdk` process only probes constructors.
- SDK verification stays independent of NumPy and state decoding. The standalone SDK inspection archive contains `franky_sdk.py` and the package initializer. Measured state decoding uses `franky_readonly.py`.
