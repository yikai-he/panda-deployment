# Current RGB-D Perception

Lab uses `lab_pipeline.InstanceMask` and the shared tracker. V7 cube ranking, GPU regression, and shadow estimation live in the [full repository](../../legacy/README.md) and are excluded from the Lab export.

```mermaid
flowchart TD
    Disk["Recorded RGB and depth PNGs + camera.json"] --> Source["RecordedSequenceSource"]
    USB["RealSense USB color and depth"] --> RS["RealSenseCameraBackend<br/>SDK alignment and pinhole rectification"]
    RS --> Live["LiveFrameSource"]
    Source --> Frame["RGBDFrame"]
    Live --> Frame
    Frame --> State{"PerceptionPipeline"}
    State -->|Initial frame or lost| YOLO["YOLO-Seg single-object detection"]
    YOLO --> Mask["Validate selected mask"]
    Mask --> Register["FoundationPose.register"]
    State -->|Tracking| Track["FoundationPose.track_one"]
    Register --> Validate["Pose checks"]
    Track --> Validate
    Validate -->|Tracking failed| YOLO
    Validate --> Pose["ObjectPoseEstimate in camera optical frame"]
    Pose --> Replay["Replay NPY / CSV / diagnostics"]
    Pose --> JSONL["Live JSONL / metrics"]
    Pose --> Optional["Optional 39D observation and CPU policy"]
    Pose --> KF["Optional position Kalman filter"] --> Shadow["Shadow diagnostics only"]
    ROS["ROS1 EE/gripper reader and private latest-state file"] --> Optional
    Goal["Manual goal and optional manual robot state"] --> Optional
    Optional --> Overlay
    Optional --> JSONL
    Pose --> Overlay["Shared live CAD overlay and telemetry"]
    Frame --> Overlay
    Overlay --> Preview["Latest-only GUI preview"]
    Overlay --> Video["MP4 in processing order"]
```

| Boundary | Implementation |
|---|---|
| Input | [Sources](../../src/panda_deployment/perception/sources.py) and [frame types](../../src/panda_deployment/perception/interfaces.py) carry RGB uint8, aligned float32 depth in metres, K, camera ID and optional timestamps. Zero depth is invalid. |
| Detection | [YoloSegmenter](../../src/panda_deployment/perception/segmenter.py) uses the configured device and chooses one candidate by class, RGB-D geometry and optional pose hint. Nominal detection and recovery share the selector. |
| Pose estimation | [FoundationPoseEstimator](../../src/panda_deployment/perception/foundationpose.py) verifies the configured assets, initializes CUDA only on construction, and requires fresh tracking state after registration. The output is a 4×4 transform from native CAD to camera coordinates. |
| State and exceptions | [PerceptionPipeline](../../src/panda_deployment/perception/tracker.py) validates masks and poses, emits invalid output after failed recovery, and uses the last valid pose only as a detection hint. Detector or estimator exceptions during registration/recovery become diagnostics. An exception in the optional drift detector is inconclusive while the tracker passes its primary checks. |
| USB | RealSense uses one SDK per process. The backend requests independent native color and depth profiles, aligns depth to color in the SDK, then rectifies RGB and depth onto their shared pinhole grid using the active camera calibration. It returns owned arrays and tracks monotonic arrival separately from SDK timestamps. A confirmed disconnect ends the session. [Backend](../../src/panda_deployment/perception/realsense.py) · [SDK loader](../../src/panda_deployment/perception/realsense_sdk.py) |
| Live acquisition | [LiveFrameSource](../../src/panda_deployment/perception/sources.py) keeps only the latest camera frame and exposes a no-frame deadline. A new stream epoch or camera frame ID resets tracking and discards the old pose hint. |

Legacy v7 profiles explicitly use detector-specific eligibility gates for YOLO
masks, including geometric and depth constraints. The general profile checks
every candidate against its configured mask thresholds. Recorded fallback masks
pass the same generic checks before they can be registered.

Perception estimates the camera-frame pose of one red cube. Either CLI can
pass an accepted estimate into the optional diagnostic stage. Live mode can
also read the latest controller state from a private file with explicit
age, receive skew, and unverified EE proxy checks. Replay uses manual robot
state. [Pipeline overview](README.md) · [ROS1 state and IPC diagram](../ROS_STATE_ACQUISITION.md)

L515 publishes the `l515_color_optical_frame` ID. The RGB, depth, detector mask,
pose input and visualization sizes follow the shared color grid. L515 policy
diagnostics use their own explicit uncalibrated extrinsic.
[L515 deployment](../LAB_SETUP_CN.md)

## Position estimation

`PositionKalmanFilter` estimates the six-component state `[px, py, pz, vx, vy, vz]`
from XYZ observations. The state uses metres and metres per second. Its covariance
is ordered position then velocity, with units m², m²/s for cross terms, and m²/s²
respectively. The filter uses `float64` NumPy. Its caller supplies one fixed
coordinate frame and clock per sequence. `reset()` discards history,
`update(position_m, timestamp_ns, reinitialize=False)` advances and corrects,
and `predict(timestamp_ns)` advances a frame with no measurement. Each call
consumes that timestamp once.
[Filter implementation](../../legacy/perception/kalman.py)

For elapsed seconds \(\Delta t\), the upper-right block of the constant-velocity
transition `F` is `Δt I`, and `H = [I 0]`. The white acceleration model adds
`Q = [[Δt³ D / 3, Δt² D / 2], [Δt² D / 2, Δt D]]` to `F P Fᵀ`. Correction uses
`ν = z − H x⁻`, `S = H P⁻ Hᵀ + R` and `d² = νᵀ solve(S, ν)`. A gate rejection
retains the propagated state and covariance. Accepted corrections use a linear
solve for `K` and the Joseph covariance update
`(I − KH) P⁻ (I − KH)ᵀ + K R Kᵀ`, followed by symmetrization.

The shared adapter estimates translation of the existing CAD origin in the
declared optical frame. Use a fixed camera for meaningful object velocity.
Replay uses the recorded capture time in integer nanoseconds. Live uses host
acquisition monotonic nanoseconds, including with RealSense device-local time.
This timestamp is an application-receive proxy. Missing, duplicate or reversed
timestamps emit timing diagnostics and leave the prior intact. Stream changes
in camera frame ID, stream epoch or object ID reset the filter. Each playback
episode has a new adapter, and callers that reuse an adapter can call `reset()`.
[Shared adapter](../../legacy/perception/state_estimation.py)

A valid `REGISTERED` or `REREGISTERED` pose initializes a fresh prior with zero
nominal velocity and configured covariance. It deliberately bypasses the
innovation gate so a tracker recovery can start in a different location.
A `TRACKED` measurement still needs to pass the gate when an existing prior
is available. A gap above `max_dt_s` discards the prior, and the next valid
measurement can initialize. Without a prior a missing measurement yields no
position. With a prior, prediction carries measurement age and consecutive
miss count. An estimate becomes untrusted if the age or largest principal
position standard deviation exceeds its configured limit. Long occlusions,
biased tracks, and errors in upstream re-registration can still produce large
errors. The filter has no rotation estimate. Its position-level trust field
is independent of `ObjectPoseEstimate.valid`.

Use a stand-alone configuration as shown below. Matrices may be three diagonal
entries or a symmetric 3×3 matrix. `R` is positive definite, and `D` and the
initial covariances are positive semidefinite.
[Experimental YAML](../../legacy/configs/state_estimation_shadow.yaml)

| Parameter | Meaning and initial experimental value |
|---|---|
| `mode` | `disabled` by default, `shadow` in the example. Shadow writes `state_estimation.jsonl` after the raw Policy path. It has no command output or feedback to FoundationPose. |
| `acceleration_spectral_density_m2_s3` | `D`, diagonal `0.25 m²/s³`. Increase with measured acceleration or model mismatch. |
| `measurement_covariance_m2` | `R`, diagonal `(5 mm)²`. Estimate using reference-aligned residuals at representative ranges, viewpoints and visibility. Account for systematic bias and correlated tracking errors separately. |
| `initial_position_covariance_m2` | Position prior, diagonal `(5 mm)²`. Fit to registration errors. |
| `initial_velocity_covariance_m2_s2` | Velocity prior, diagonal `(0.2 m/s)²`. Reflect uncertainty in initial motion. |
| `innovation_gating`, `mahalanobis_squared_threshold` | Enable the gate and set the squared statistic limit. The example uses `11.3449` (3-DOF χ² 99%). `7.8147` is the 95% starting point. Check rejection rates on held-out data. |
| `max_prediction_age_s`, `max_position_std_m`, `max_dt_s` | Diagnostic limits `0.30 s`, `0.06 m`, `1.0 s`. Set age and uncertainty budgets using measured dropout behavior and allowable position error. |

Each JSONL row carries stream identifiers, raw status and translation,
measurement disposition, estimate source, covariance, measurement age, miss
count and timing. Gate rejections carry innovation and squared Mahalanobis
distance. Perception rejections keep the original failure reason. The first
row captures effective settings. The offline comparison keeps the recorded
raw measurement separate from noise and dropout injection. Shadow timing and
I/O add work to each processed frame, so check throughput and camera drops
when running on the lab host. [Evaluation and commands](../LAB_PERCEPTION_CN.md)
