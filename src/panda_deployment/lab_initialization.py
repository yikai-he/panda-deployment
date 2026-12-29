"""Disarmed Lab-v3 setup. All geometric estimates are in metres in Robot Base."""
from collections import deque
import json
import select
import sys

import numpy as np

from .experiment_log import write_json
from .lab_tasks import DYNAMIC_TCP_BOUNDS, DYNAMIC_TCP_TARGET_MARGIN_M, xy_placement
from .perception.cube_symmetry import upright_button_rotation, upright_cuboid_rotation
from .perception.hammer_pose import MAX_INITIAL_ANGLE_DEG, draw_hammer, initial_angle
from .perception.task_observation import vector3
from .perception.transforms import invert, transform_point

SAMPLES = 10
MIN_SPAN_NS = 1_000_000_000
TIMEOUT_NS = 15_000_000_000
REACH_INITIAL_NS = 120_000_000_000
MAX_STD = np.array([.002, .002, .003])
MAX_DRIFT = .002
REPEAT_TOLERANCE = .005


def stable_center(points, stamps):
    """Use one joint inlier mask for all coordinates of a tracked object."""
    xyz = np.asarray(points, float)
    if len(xyz) != SAMPLES or not np.isfinite(xyz).all():
        return None
    deviations = np.abs(xyz - np.median(xyz, axis=0))
    sigma = 1.4826 * np.median(deviations, axis=0)
    mask = (deviations <= np.maximum(3.5 * sigma, .001)).all(axis=1)
    if mask.sum() < .9 * SAMPLES or not mask[-2:].all():
        return None
    valid = xyz[mask]
    times = np.asarray(stamps)[mask]
    if times[-1] - times[0] < MIN_SPAN_NS:
        return None
    std = valid.std(axis=0)
    first, last = np.array_split(valid, 2)
    drift = np.linalg.norm(first.mean(axis=0) - last.mean(axis=0))
    if (std > MAX_STD).any() or drift > MAX_DRIFT:
        return None
    return dict(position_base_m=valid.mean(axis=0).tolist(), std_mm=(std * 1000).tolist(),
                inliers=len(valid), samples=SAMPLES, drift_mm=float(drift * 1000),
                span_s=float(times[-1] - times[0]) / 1e9)


def geometry(builder, nail=None):
    extra = {}
    if builder.window_handle_offset_z_m:
        extra["window_handle_offset_z_m"] = builder.window_handle_offset_z_m
    return dict(**extra, camera=builder.camera, nail_zero_camera=None if nail is None or nail.zero is None else nail.zero.tolist(), T_world_camera=builder.world_camera.tolist(),
                offsets={k: v.tolist() for k, v in builder.offsets.items()})


def load_reference(path, builder, nail=None):
    ref = json.loads(path.read_text())
    if (ref.get("setup_valid") is not True or ref.get("task") != builder.task
            or ref.get("geometry") != geometry(builder, nail)
            or set(ref.get("initial", {})) != set(builder.targets)):
        raise ValueError("Reference setup has a different task, camera or calibration")
    world = transform_point(builder.world_base, ref["goal_base_m"])
    if not np.allclose(world, vector3(ref["goal_world_m"]), atol=1e-7, rtol=0):
        raise ValueError("Inconsistent reference goal coordinates")
    for item in ref["initial"].values():
        vector3(item["position_base_m"])
    return ref


def push_placement(primary):
    """Advisory only. Use the Push expert's initial distribution in Base."""
    x, y = np.asarray(primary["position_base_m"])[:2] * 1000
    rotation = upright_cuboid_rotation(np.asarray(primary["rotation_base"]), np.eye(3))
    yaw = float(np.degrees(np.arctan2(-rotation[0, 1], rotation[1, 1])))
    dx, dy = 530 - x, -38 - y
    inside = bool(abs(dx) <= 5 and abs(dy) <= 20 and abs(yaw) <= 5)
    label = "In training range" if inside else "WARNING outside training range"
    message = (f"{label}. Base XY ({x:.1f}, {y:.1f}) mm, yaw {yaw:+.1f} deg. "
               "Training X 525..535, Y -58..-18 mm, long edge along Base Y (+/-5 deg).")
    if not inside:
        message += (f" To center, shift object by Base X {dx:+.1f}, Y {dy:+.1f} mm. "
                    "Restart policy after repositioning.")
    return dict(in_training_range=inside, base_xy_mm=[x, y], yaw_deg=yaw,
                shift_to_center_mm=[dx, dy], message=message)


def button_placement(primary, goal, layout=None):
    """Report the Lab-v3 training distribution separately from TCP target limits."""
    point = vector3(primary["position_base_m"])
    x, y = point[:2] * 1000
    rotation = upright_button_rotation(np.asarray(primary["rotation_base"]), np.eye(3))
    yaw = float(np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0])))
    # Without a checkpoint (setup-only), use the deployed front-v3 reference.
    layout = layout or {}
    cx, cy = np.asarray(layout.get("xy", [.610, -.038])) * 1000
    sx, sy = np.asarray(layout.get("spread", [.020, .120])) * 1000
    angle = layout.get("yaw_half_range_deg", 8)
    dx, dy = cx - x, cy - y
    inside = bool(abs(dx) <= sx + 1e-8 and abs(dy) <= sy + 1e-8 and abs(yaw) <= angle + 1e-8)
    low, high = np.asarray(DYNAMIC_TCP_BOUNDS)
    margin = DYNAMIC_TCP_TARGET_MARGIN_M
    gaps = np.minimum(goal - low, high - goal) * 1000
    usable = bool(np.all(gaps >= margin * 1000 - 1e-8))
    label = "In training range" if inside else "WARNING outside training range"
    message = (f"{label}. Button Base XYZ ({x:.1f}, {y:.1f}, {point[2]*1000:.1f}) mm, yaw {yaw:+.1f} deg. "
               f"Training X {cx-sx:g}..{cx+sx:g}, Y {cy-sy:g}..{cy+sy:g} mm, yaw +/-{angle:g} deg. "
               f"Goal TCP margins XYZ (mm) {gaps.round(1).tolist()}.")
    if not usable:
        message += f" Goal outside usable TCP workspace (required margin {margin*1000:g} mm)."
    if not inside or not usable:
        message += (f" To center, shift button by Base X {dx:+.1f}, Y {dy:+.1f} mm. "
                    "Check height and goal, align edges with Base axes, then restart policy.")
    return dict(in_training_range=inside, base_xy_mm=[x, y], yaw_deg=yaw, shift_to_center_mm=[dx, dy],
                goal_tcp_margins_mm=gaps.tolist(), goal_in_target_workspace=usable, message=message)


def overlay(path, frame, base_camera, positions, *, hammer_pose=None):
    """Save an RGB preview without needing a display on the GPU host."""
    import cv2
    image = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    if hammer_pose is not None:
        draw_hammer(image, hammer_pose, frame.K)
    camera_base = invert(base_camera)
    for i, (name, xyz) in enumerate(positions.items()):
        color = (0, 255, 0) if name == "goal" else (0, 180, 255)
        x, y, z = frame.K @ transform_point(camera_base, xyz)
        visible = z > 0 and 0 <= x/z < image.shape[1] and 0 <= y/z < image.shape[0]
        if visible:
            cv2.drawMarker(image, (int(x/z), int(y/z)), color, cv2.MARKER_CROSS, 22, 2)
        label = name + " mm: " + " ".join(f"{v*1000:.1f}" for v in xyz)
        cv2.putText(image, label if visible else label + " (offscreen)", (8, 24 + i*22),
                    cv2.FONT_HERSHEY_SIMPLEX, .5, color, 1, cv2.LINE_AA)
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Could not save {path}")


class Initialization:
    def __init__(self, decisions, output, *, setup_only=False):
        self.setup_only = setup_only
        actor = getattr(getattr(decisions, "preview", None), "actor", None)
        self.button_layout = getattr(actor, "button_layout", None)
        self.builder = decisions.builder
        self.nail = decisions.nail
        self.geometry = geometry(self.builder, self.nail)
        self.auto_disk = self.nail is not None and self.nail.zero is None
        if self.auto_disk:
            print("HAMMER: fully extend the unloaded disk, face Base +X and hold the fixture fixed.", flush=True)
        self.episode = decisions.episode
        self.reference = decisions.reference
        self.output = output
        self.base_world = invert(self.builder.world_base)
        self.base_camera = self.base_world @ self.builder.world_camera
        self.phase = "goal" if self.episode.mode == "capture" else "initial"
        self.samples = deque(maxlen=SAMPLES)
        self.deadline = self.generation = self.initial = self.captured = None
        self.ready_stream = None
        self.after = -1
        if self.episode.task == "window_open":
            print("WINDOW OPEN: start FULLY CLOSED. Rail must follow Base +X. Hold still.", flush=True)
        elif self.episode.task == "window_close":
            print("WINDOW CLOSE: start 80 mm OPEN. Closing must follow Base +X. Hold still.", flush=True)
        print(f"Setup: hold {self.phase} placement still. Keep controller disarmed.", flush=True)

    @property
    def timeout_ns(self):
        if self.episode.task == "reach" and self.phase == "initial":
            return REACH_INITIAL_NS
        return TIMEOUT_NS

    def guard(self, history, packet, now):
        with history.lock:
            status, grants = history.status, history.authorization
        if status in ("fault", "stopped", "closed"):
            raise RuntimeError(f"Controller {status} during initialization")
        if self.phase != "ready" and (grants or status in ("armed", "moving")):
            raise RuntimeError("Authorization before setup completion")
        if self.phase == "ready":
            if grants > 1 or status == "moving":
                raise RuntimeError("Unexpected controller state before first action")
            return
        if self.phase == "placement":
            # Never block the ROS reader or the camera while the operator resets the scene.
            marker = self.output / "initial.ready"
            if marker.is_file() or (sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]
                                     and sys.stdin.readline()):
                self.phase = "initial"
                self.after = now
                self.deadline = now + self.timeout_ns
                print("Sampling initial placement", flush=True)
            return
        if self.deadline is None and packet is not None:
            self.deadline = now + self.timeout_ns
        if self.deadline is not None and now >= self.deadline:
            raise TimeoutError(f"No stable aligned {self.phase} within {self.timeout_ns // 1_000_000_000} s")

    def sample(self, packet, row, generation, history, now):
        """Return True only for a matching, newly armed first decision."""
        if self.phase == "placement":
            return False
        frame = packet.frame
        stamp = frame.acquisition_monotonic_ns
        if stamp <= self.after:
            return False
        state = row.get("robot_state", {})
        status = state.get("controller_status")
        if status not in ("disarmed", "armed"):
            self.samples.clear()
            return False
        poses = {key: self.base_world @ self.builder.object_world(frame, packet.poses, key)
                 for key in self.builder.targets}
        positions = {key: pose[:3, 3] for key, pose in poses.items()}
        hammer_pose = None
        if self.episode.task == "hammer":
            hammer_pose = packet.poses["hammer_body"].T_frame_object
            rotation = poses["hammer_body"][:3, :3]
            angle = initial_angle(rotation)
            if not angle <= MAX_INITIAL_ANGLE_DEG:
                overlay(self.output / "setup.png", frame, self.base_camera, positions, hammer_pose=hammer_pose)
                message = (f"Hammer orientation error {angle:.1f} deg exceeds {MAX_INITIAL_ANGLE_DEG:g} deg. "
                           "Check HEAD along Base +Y and striking face along -X in setup.png.")
                write_json(self.output / "setup.json", dict(task="hammer", setup_valid=False, error=message))
                raise ValueError(message)
        if self.phase in ("ready", "rechecking"):
            if generation[1] != self.generation[1] or self.ready_stream != (frame.frame_id, frame.stream_epoch):
                raise RuntimeError("Tracking or robot session changed after setup")
            if self.auto_disk and np.linalg.norm(
                    positions["nail_disk"] - self.initial["nail_disk"]["position_base_m"]) > .003:
                raise RuntimeError("Nail moved after setup, repeat initialization")
            if any(np.linalg.norm(p - self.initial[k]["position_base_m"]) > .010
                   for k, p in positions.items()):
                raise RuntimeError("Object moved after setup, repeat initialization")
            if generation != self.generation:
                if self.episode.task != "reach" or status != "disarmed" or history.authorization:
                    raise RuntimeError("Tracking or robot session changed after setup")
                if self.phase == "ready":
                    self.phase = "rechecking"
                    self.deadline = now + self.timeout_ns
                    print("Reach tracking resumed. Rechecking original placement.", flush=True)
                self.samples.clear()
            if self.phase == "ready":
                if status == "armed" and state.get("task_steps") != 0:
                    raise RuntimeError("Expected a fresh authorization at step zero")
                return status == "armed"
        if status != "disarmed":
            raise RuntimeError("Setup requires a disarmed controller")
        if self.samples:
            last = self.samples[-1][0]
            if stamp <= last:
                return False
            if generation != self.generation or stamp - last > 500_000_000:
                self.samples.clear()
        self.generation = generation
        self.samples.append((stamp, positions))
        if len(self.samples) < SAMPLES:
            return False
        stamps, samples = zip(*self.samples)
        estimates = {}
        for key in positions:
            item = stable_center([sample[key] for sample in samples], stamps)
            if item is None:
                return False
            item["rotation_base"] = poses[key][:3, :3].tolist()
            estimates[key] = item
        if self.phase == "rechecking":
            # Never move the original reference or refreeze the goal during recovery.
            self.guard(history, packet, now)
            self.phase = "ready"
            return False
        primary = estimates[self.builder.targets[0]]
        point = transform_point(self.builder.world_base, primary["position_base_m"])
        if self.phase == "goal":
            if (self.output / "initial.ready").exists():
                raise ValueError("Confirm placement only after goal capture")
            self.captured = primary
            self.episode.goal = point
            self.phase = "placement"
            self.samples.clear()
            overlay(self.output / "goal.png", frame, self.base_camera, {"goal": primary["position_base_m"]})
            print("Captured reference Base [m]:", primary["position_base_m"],
                  "\nRestore the initial scene, then press Enter or create", self.output / "initial.ready", flush=True)
            return False

        if self.auto_disk:
            center = vector3(estimates["nail_disk"]["position_base_m"])
            if np.linalg.norm(positions["nail_disk"] - center) > .003:
                return False
            self.guard(history, packet, now)
            self.nail.freeze(center)
            self.geometry = geometry(self.builder, self.nail)
            self.episode.goal = (transform_point(self.builder.world_base, center)
                                 + self.episode.spec["nail_target_m"] * self.episode.axis)
        self.episode.freeze_goal(point)
        goal = transform_point(self.base_world, self.episode.goal)
        window_report = None
        if self.geometry.get("window_handle_offset_z_m") and self.episode.mode == "auto":
            from .window_fixture import placement
            window_report = placement(self.episode.task, primary["position_base_m"], goal,
                                      self.builder.window_handle_offset_z_m)
        if self.episode.task == "reach" and self.episode.mode == "auto":
            from .franky_motion import Limits
            low, high = Limits.lab_task("reach").tcp_workspace
            if not (np.all(goal >= low) and np.all(goal <= high)):
                raise ValueError(f"Reach goal {goal.tolist()} outside Base TCP workspace {low} to {high}. "
                                 "Reposition the cube and restart Policy.")
        if self.captured and np.linalg.norm(point - self.episode.goal) <= self.episode.radius:
            raise ValueError("Initial object already at captured goal")
        if self.reference:
            for k, item in estimates.items():
                previous = vector3(self.reference["initial"][k]["position_base_m"])
                if np.linalg.norm(previous - item["position_base_m"]) > REPEAT_TOLERANCE:
                    raise ValueError(f"{k} differs from reference setup by more than 5 mm")
        if self.episode.task == "hammer" and self.geometry["nail_zero_camera"] is not None:
            zero = (self.builder.world_camera @ self.geometry["nail_zero_camera"])[:3, 3]
            disk = transform_point(self.builder.world_base, estimates["nail_disk"]["position_base_m"])
            if np.linalg.norm(zero - disk) > .003:
                raise ValueError("Restore the nail disk to its calibrated zero")
        overlay(self.output / "setup.png", frame, self.base_camera,
                dict(goal=goal, **{k: v["position_base_m"] for k, v in estimates.items()}),
                hammer_pose=hammer_pose)
        data = dict(task=self.episode.task, geometry=self.geometry, initial=estimates,
                    goal_base_m=goal.tolist(), goal_world_m=self.episode.goal.tolist(),
                    goal_source="reference" if self.reference else self.episode.mode,
                    captured_goal=self.captured, frame_number=frame.frame_number, timestamp_ns=frame.timestamp_ns,
                    tcp_base_m=vector3(row["tcp_base_m"]).tolist(), width_m=row["width_m"], setup_valid=True)
        if hammer_pose is not None:
            data["hammer_orientation"] = dict(initial_angle_deg=angle, head_axis_base=rotation[:, 1].tolist(),
                                              striking_axis_base=(-rotation[:, 0]).tolist())
        if self.episode.task in ("reach", "hammer"):
            data["placement"] = xy_placement(self.episode.task, primary["position_base_m"])
            print(data["placement"]["message"], flush=True)
        if self.episode.task == "push_cuboid":
            if self.episode.mode == "auto":
                distance = round(self.episode.push_delta[0] * 1000)
                training = round(self.episode.spec["delta_base_m"][0] * 1000)
                data.update(push_distance_mm=distance, training_push_distance_mm=training)
                print(f"Push goal Base +X {distance} mm (training {training} mm)", flush=True)
            data["placement"] = push_placement(primary)
            print(data["placement"]["message"], flush=True)
        if window_report is not None:
            report = data["placement"] = window_report
            print(report["message"], flush=True)
            if report["issues"]:
                data["setup_valid"] = False
                if not self.setup_only:
                    write_json(self.output / "setup.json", data)
                    raise ValueError(report["message"])
        if self.auto_disk:
            data["nail_initialization"] = dict(mode="auto", zero_base_m=center.tolist(),
                                               insertion_axis_base=[-1, 0, 0], face_offset_m=.005)
            print("HAMMER unloaded center Base [m]", center.tolist(), flush=True)
        if self.episode.task == "button":
            placement = data["placement"] = button_placement(primary, goal, self.button_layout)
            print(placement["message"], flush=True)
            if not placement["goal_in_target_workspace"]:
                write_json(self.output / "setup.json", dict(data, setup_valid=False))
                raise ValueError(placement["message"])
        self.guard(history, packet, now)
        write_json(self.output / "setup.json", data)
        try:
            self.guard(history, packet, now)
        except RuntimeError:
            write_json(self.output / "setup.json", dict(data, setup_valid=False))
            raise
        self.ready_stream = (frame.frame_id, frame.stream_epoch)
        self.initial = estimates
        self.phase = "ready"
        if self.setup_only:
            print("Read-only capture complete. Check", self.output / "setup.json", flush=True)
            return False
        print("SETUP READY. Goal Base [m]:", data["goal_base_m"], "Policy World [m]:", data["goal_world_m"],
              "\nCheck", self.output / "setup.png", "before authorization.", flush=True)
        return False
