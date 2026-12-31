# Live RGB-D Perception

> 旧版工具资料，保留用于回放与兼容性检查。实机操作请使用[当前日常手册](../../docs/DAILY_STARTUP.md)。

The live entry point consumes an aligned RGB-D source via the `CameraBackend`
interface. It writes one JSONL record per processed frame and a final metrics
file. Model initialization follows the same configuration as replay.

## Live CAD pose window

Add `--show` to the live command to display the current RGB frame with the
CAD bounding box and the object axes (X red, Y green, Z blue). The projection
uses the current frame's pinhole `K` and `T_camera_object`. RealSense supplies
rectified frames. The telemetry panel shows translation in metres, quaternion
in XYZW order, tracking status, rolling processed FPS, inference and end-to-end
latencies, successful/attempted recoveries, frame number, and the run's valid pose ratio.
When a frame is lost or invalid its image and status are shown without pose
geometry. End-to-end latency is unavailable if the frame has no acquisition
monotonic timestamp.

Press **Q**, **Esc**, or close the window to stop. Leave out `--max-frames`
for continuous operation. HighGUI runs on the main thread and takes the latest
processed frame from a single-slot buffer. Camera acquisition and inference
can continue while the display renders. When recording is also enabled, the
window displays the latest already-rendered video image.

On Linux, use a reachable X11 or XWayland display and an OpenCV build with
HighGUI support. The GUI is checked before starting camera streaming. To run
from a headless terminal use the regular entry point without `--show`.
[Lab commands](LAB_DEPLOYMENT_QUICKSTART.md#realsense-usb-验收)

## Record the CAD pose video

Use `--save-visualization` with or without `--show`. Both use the same pose
renderer. Recording renders and writes every processed frame in order, even
when the GUI skips old preview frames. Use a fresh `--output` directory per run.
In recording mode, Ctrl+C, **Q**, **Esc**, or closing the window lets the
in-flight frame finish and closes the MP4. [Lab recording commands](LAB_DEPLOYMENT_QUICKSTART.md#realsense-usb-验收)

`live_tracking.mp4` uses MP4 with `mp4v` and a constant playback FPS. The
default is 10, with `--video-fps` available to set another playback rate. Camera
FPS is the configured sensor rate. The HUD's processing FPS comes from the
intervals between completed results. Neither sets the video's playback FPS.
Playback is time-scaled when the chosen rate differs from processing throughput.

In recording mode, `live_results.jsonl` includes `video_frame_index`, a zero-based
index set after a frame is submitted to the writer. It is `null` for a processed
frame whose rendering or submission failed. `frame_number`, `stream_epoch`,
and `timestamp_ns` retain their source meanings. Divide the index by playback
FPS for nominal video time. Capture timing comes from the log when available.
`live_metrics.json` includes a `video` object with filename, FourCC, playback
FPS, encoded image size (including the HUD), and the number of frames submitted
successfully. The MP4 is opened for the first rendered frame. Confirm
decodability and frame count by reopening it.

`inference_ms` and `end_to_end_ms` still stop at inference completion. They
exclude the current frame's policy evaluation, rendering and encoding. End-to-end starts at the
frame's host monotonic acquisition time. The writer is synchronous, so rendering,
encoding, and disk I/O can affect subsequent processed FPS and camera drops.
[OpenCV VideoWriter](https://docs.opencv.org/4.10.0/dd/d9e/classcv_1_1VideoWriter.html)

## Direct USB RealSense

Select `--backend panda_deployment.perception.realsense:create_camera` and use
`live.camera` from the lab YAML, or override camera fields with `--backend-config`.
The optional `pyrealsense2` SDK initializes only when this backend starts.
Set a supported RGB and Z16 stream profile and quote the serial if multiple
devices are present. Legacy `width` and `height` supply defaults for both
streams. `color_width`, `color_height`, `depth_width` and `depth_height` can set
each native size independently. The L515 template requests 1280×720 RGB and
640×480 Z16 at 30 Hz. The SDK projects depth onto the 1280×720 color grid.
[L515 profile](../../configs/realsense_l515.yaml) · [SDK alignment source](https://github.com/realsenseai/librealsense/blob/v2.54.2/src/proc/align.cpp)

The backend then rectifies
both images to the same pinhole grid for Brown–Conrady, Modified Brown–Conrady,
and Inverse Brown–Conrady color calibrations. A profile with zero distortion
coefficients can skip remapping. The map is built from the active profile at
startup. RGB uses linear interpolation and depth uses nearest-neighbor. The
backend converts the aligned Z16 sample to metres and uses the sensor extrinsics
to express that depth along the color optical axis. Field checks should
compare known distances and grid alignment on the actual hardware.
[Lab USB commands](LAB_DEPLOYMENT_QUICKSTART.md#realsense-usb-验收) · [SDK projection source](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/rs.cpp#L3699) · [SDK alignment source](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/proc/align.cpp#L84)

The D455 launcher uses the active Conda SDK. For L515, set `camera_model: l515`
and point `sdk_package_dir` at the companion environment's `pyrealsense2` package.
The loader checks the exact distribution version, native extension ABI and
loaded origin in the main inference process before opening a camera. Each
process uses one SDK for its full lifetime. The SDK path is read from the YAML
after the launcher clears the inherited `PYTHONPATH`.
[Camera selection and private setup](../../docs/LAB_SETUP_CN.md)

RealSense startup requires 10 consecutive valid RGB-D pairs by default. Each
attempt has a 5-second frame deadline after opening the SDK pipeline. A timeout
releases the session, then waits 2.5 seconds before a fresh attempt. There are
at most 3 attempts by default. Each attempt builds its own SDK alignment and
rectification state. The live CLI starts continuous acquisition on the ready
session before loading the models. Warm-up frames are discarded, and the first
session has `stream_epoch: 0`. Its value advances with each startup attempt.

The startup log reports success, cancellation, or failure per attempt. It
counts polls without an SDK frameset, missing RGB/depth, duplicate or older
frames, clock-domain mismatches, excessive skew and other validation failures
separately. Empty polls between frames are normal. A rejected frameset breaks
the warm-up streak. Mixed timestamp domains are rejected. The default 20 ms
skew gate compares RGB and depth in a common SDK system or global time domain.
Two `hardware_clock` labels identify the timestamp type. An established common
time base is required to subtract the readings, so those pairs currently rely
on SDK frameset pairing and their skew remains unverified. Separately,
`timestamp_ns` carries a host-domain timestamp only when the SDK returns system
or global time. Host monotonic time records application receipt in every case.

The L515 RGB and depth implementations in SDK 2.54.2 register
`global_time_enabled` with a default of off. The SDK reports `global_time` only
when the clock conversion is ready. Set `live.camera.enable_global_time: true`
or pass `--enable-global-time` to the camera-only diagnostic to request it.
The backend checks support on both sensors before setting either option, then
reads the actual domain for both frames in each pair. The default configuration
uses the SDK's own settings. [L515 RGB source](https://github.com/realsenseai/librealsense/blob/v2.54.2/src/l500/l500-color.cpp#L48-L63) · [L515 depth source](https://github.com/realsenseai/librealsense/blob/v2.54.2/src/l500/l500-device.cpp#L138-L154) · [SDK clock conversion](https://github.com/realsenseai/librealsense/blob/v2.54.2/src/global_timestamp_reader.cpp#L280-L304)

Ordinary startup retry stops and reopens the SDK session. The opt-in
`live.camera.startup_hardware_reset` path applies when warm-up times out with
only empty SDK polls and a startup attempt remains. It finds a unique device
by the configured serial after releasing the session. The SDK invalidates the
old handles when submitting the reset. A fresh query checks for the same serial
after the settling interval. A new SDK session then validates RGB-D warm-up.
After startup, a timeout or disconnect ends acquisition and releases the session.
[Lab setup and startup checks](../../docs/LAB_SETUP_CN.md) · [SDK reset contract](https://github.com/realsenseai/librealsense/blob/v2.56.5/include/librealsense2/h/rs_device.h#L72-L78) · [Similar upstream startup report](https://github.com/realsenseai/librealsense/issues/15424)

`live_metrics.json` includes `camera_startup` for RealSense. It records the
attempt count and outcomes, reset enablement, reset request count, whether each
request was submitted, time spent settling and waiting for re-enumeration, and
the corresponding warm-up outcome. It also records the selected SDK and the
active profile. `Camera ready` marks successful warm-up. Run
`maintenance/check_realsense_startup.py --camera l515 --config /path/to/perception.yaml --serial SERIAL`
for a camera-only JSON report on stdout. Add `--frames 300` to capture new
pairs after warm-up and report unique stream counters, aligned shapes, nonzero
depth coverage, actual timestamp domains, and skew for comparable timestamps.
`pairs_within_threshold` counts only accepted pairs with comparable timestamps.
An exit status of zero indicates successful capture. Check
`capture.sync_validation` separately. Logs go to stderr.
[Lab comparison commands](../../docs/LAB_SETUP_CN.md)

## Diagnostic policy overlay

Pass `--policy-config /path/to/policy.yaml` to append task, artifact status,
input validity, inference time, calibration, robot state source and the four
actions to the same live renderer. A failed gate or prediction displays
`Action unavailable`. The image, pose and policy record all describe the same
source frame. `live_results.jsonl` keeps its video frame index and gains a
nested `policy` field. `live_metrics.json` includes the validated input settings,
model digest and contract, and valid action count.
[Lab inference commands](LAB_DEPLOYMENT_QUICKSTART.md#policy-inference)
· [Policy contract](POLICY_INFERENCE.md)

L515 uses `l515_color_optical_frame` and a separate diagnostic policy YAML.
Its temporary transform is marked `uncalibrated`. Physical use requires an
independently validated camera-to-robot transform for the L515 installation.

`--backend MODULE:FACTORY` loads a camera factory accepting the `live.camera`
mapping and optional overrides. A backend implements bounded
`start/read/stop` and supplies aligned `RGBDFrame` objects. This interface is
also used by the CPU camera mocks.

## Shadow position diagnostics

Add `--state-estimation-config configs/legacy/state_estimation_shadow.yaml` to a live
command to record camera-frame position and velocity in `state_estimation.jsonl`.
It uses the host monotonic acquisition timestamp and records one row per
processed frame, including frames rejected by perception. Entire intervals with
no camera input have no new records. Prediction age advances on the next
timestamped input. For offline evaluation of a live run with device-local
timestamps, use the shadow JSONL, which carries the filter clock.
[Model and validity rules](../../docs/architecture/current_perception_architecture.md#position-estimation)
