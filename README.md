# Panda Deployment

**实机入口**　[中文部署总流程](docs/REAL_DEPLOYMENT_CN.md) · [Cartesian Home 复位与实测记录](docs/CARTESIAN_HOME_CN.md) · [OptiPlex 独立运动测试](docs/MOTION_TEST_CN.md)

Standalone RGB-D perception and diagnostic policy inference for Franka Panda.
Recorded sequences and USB RealSense D455 or L515 can supply poses for one
red cube. The optional policy stage builds the verified 39D Panda observation
and evaluates a trained cube SAC actor on CPU. The output is a logged and
displayed 4D action in inference-only mode.

- [Daily lab startup and one-time configuration](docs/DAILY_STARTUP.md)
- [Public GitHub repository and lab migration](docs/GITHUB_SYNC.md)
- [Lab environment and replay acceptance](LAB_DEPLOYMENT_QUICKSTART.md)
- [Policy contract and checkpoint parity](docs/POLICY_INFERENCE.md)
- [Offline SAC action adapter](docs/SAC_CONTROLLER.md)
- [Panda hardware ROS1 controller and launch](docs/PANDA_HARDWARE_ROS.md)
- [Franka read-only status diagnostics and lab acceptance](docs/FRANKY_READONLY.md)
- [Runtime architecture](docs/architecture/README.md)
- [Position Kalman filter and diagnostics](docs/architecture/current_perception_architecture.md#position-estimation)
- [Live preview, video and timestamps](docs/LIVE_PERCEPTION.md)
- [Container and CUDA setup](docs/DOCKER.md)
- [Historical perception regression](docs/COLAB_GPU_REGRESSION.md)

## Local verification

```bash
python -m pip install -e '.[test]'
python -m pytest -ra
```

CPU tests use mock perception models and camera sources. The native action
parity test also uses PyTorch and the exported checkpoint when available. The
`policy` extra supplies PyTorch in a new environment if needed. The lab uses
its existing PyTorch. The GPU regression is opt-in via `PANDA_GPU_REGRESSION=1`
and still uses the original 429-frame acceptance criteria and recording.
The V7 reproduction profiles retain their original detector gates.
[Historical deployment context](docs/PROJECT_STATUS.md)

## Run perception

Copy `configs/perception.yaml` into `configs/local/` and set your YOLO weights,
CAD in metres, FoundationPose checkout and weights directory. Each
FoundationPose predictor loads its `config.yml` and `model_best.pth` through
the checkout's `weights/` path. Mount or link the configured weights there.
Full perception uses CUDA FoundationPose. YOLO can also run independently on
CPU with compatible weights.

```bash
python scripts/replay_perception.py \
  --input /path/to/rectified_episode \
  --config configs/local/perception.yaml \
  --output /path/to/new/replay --save-reproducibility-manifest
```

An episode contains paired numeric `rgb/*.png`, `depth/*.png`, and
`camera.json` with `K`, metric depth scale and optional optical frame ID and
timestamps. Replay expects aligned pinhole images. The lab validator prepares
an archive with supported distortion and optionally imports RGB timestamps
before replay. Replay writes `poses.npy`, `poses.csv`, `metrics.json` and its
effective configuration. Use the live CLI for USB input, streamed JSONL,
a latest-only preview and optional MP4.

## Enable diagnostic inference

Set the artifact, explicit extrinsic status and transforms, manual TCP,
gripper opening and fixed goal in a copy of
[`configs/policy_push_cube_smoke.yaml`](configs/policy_push_cube_smoke.yaml).
Pass it to either CLI with `--policy-config`. Without the flag the CLIs run
perception only. With it, inspect the nested `policy` field in
`live_results.jsonl` or `policy_results.jsonl` and run metadata in the metrics
file. Live preview and recording use the same action overlay.

The default policy smoke configuration uses manual robot state. For live
operation, the optional ROS1 reader receives the controller's EE position and
estimated gripper width. Policy use of the EE as an unverified TCP proxy
requires explicit configuration. The camera test extrinsic remains
`uncalibrated`. Lab D456 perception-to-policy inference with manual robot
state has passed. Use the daily launchers for USB and ROS on the lab computer.
[ROS1 state acquisition and verification](docs/ROS_STATE_ACQUISITION.md)

## Evaluate position estimation

Position estimation defaults to `disabled`. Pass
`--state-estimation-config configs/state_estimation_shadow.yaml` to replay,
live, or the full lab replay to write a separate `state_estimation.jsonl`.
Shadow mode estimates XYZ position and velocity in the camera frame solely
for diagnostics. Policy inference uses its existing raw-pose path and gates.
Use a fresh output directory for each run. [Lab examples](LAB_DEPLOYMENT_QUICKSTART.md#位置估计-shadow-mode)

Run the five-method comparison without a camera, visual models, or Policy.
The synthetic trajectory includes starts, stops, variable sampling and skipped
camera frames. All methods see the same seeded perturbations.

```bash
KF_WORK=$(mktemp -d /tmp/panda-kf.XXXXXXXX)
python scripts/evaluate_state_estimation.py --synthetic --seed 2026 --scenario mixed \
  --state-estimation-config configs/state_estimation_shadow.yaml --output "$KF_WORK/mixed"
```

Use `--input /path/to/poses.csv` or one live, policy or shadow JSONL episode
to compare recorded measurements. Recorded input defaults to `clean`, which
preserves its measurements and dropouts. For injected faults use `--scenario`
with `random-dropout`, `occlusion`, `noise`, `outliers`, `drift`,
`reregistration`, or `mixed`. For example, `--scenario occlusion
--occlusion-seconds 0.1 0.25 0.55` removes measurements in three windows.
These are simulated gaps in the measurement stream. Physical occlusion can
also corrupt pose measurements accepted upstream.

The comparison writes `metrics.json` and `trajectory.jsonl`. It calculates
translation RMSE and MAE against synthetic truth or an independent CSV
supplied with `--ground-truth`. The CSV must supply
`frame_id,stream_epoch,frame_number,x_m,y_m,z_m` for each input frame, in the
same optical coordinate frame. With raw recordings alone, use the
availability, recovery, uncertainty and raw-disagreement metrics. Add
`--assume-static` for a recording confirmed stationary. Static jitter is the
mean displacement between consecutive trusted estimates during static
intervals. Error metrics use each method's trusted frames, so compare
availability and error together. Recovery timing reports the elapsed time since
the first gap frame and the delay after measurements resume, ending at a trusted,
measurement-backed estimate. The motion-lag fit uses trusted estimates against
independent moving ground truth at 5 ms increments. Filter computation time
excludes perception, Policy and log I/O.
