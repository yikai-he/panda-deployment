"""Optional read-only Lab-v3 display. Only the spawned viewer opens a GUI."""
import multiprocessing
import os
from queue import Empty, Full
import sys
import time

import numpy as np

from .lab_episode import PUSH_HEIGHT_M
from .lab_initialization import SAMPLES
from .lab_tasks import CONTROL, ROOT
from .perception.transforms import invert, transform_point
from .perception.visualization import box_corners, draw_cad_overlay, project_object_points

GREEN, ORANGE, BLUE, YELLOW, RED = (60, 240, 90), (0, 155, 255), (255, 170, 30), (0, 230, 255), (60, 75, 255)
WINDOW = "Panda | live observation"


def cad_corners(targets):
    """Read the bounds once from the same metric OBJ files as the Lab pipeline."""
    result = {}
    for key in targets:
        lines = (ROOT / "configs/lab_cad" / f"{key}.obj").read_text().splitlines()
        xyz = np.array([line.split()[1:4] for line in lines if line.startswith("v ")], float)
        result[key] = box_corners([xyz.min(axis=0), xyz.max(axis=0)])
    return result


def render(builder, episode, rgb, K, objects, tcp, goal, status, progress, samples, rates,
           poses, *, corners, debug=False, boxes=True, show_goal=True):
    """CAD uses camera poses directly. TCP and goal use calibrated Policy World."""
    import cv2
    if boxes or debug:
        for key, pose in poses.items():
            rgb = draw_cad_overlay(rgb, pose, K, corners[key], box_color=ORANGE[::-1] if boxes else None,
                                   show_axes=debug)
    image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if boxes and "hammer_body" in poses:
        from .perception.hammer_pose import draw_hammer
        draw_hammer(image, poses["hammer_body"], K)
    camera_world = invert(builder.world_camera)
    task = episode.task

    def pixels(points):
        uv = project_object_points(points, camera_world, K)
        return None if uv is None else np.rint(uv).clip(-100000, 100000).astype(np.int32)

    def marker(point, color, name):
        uv = pixels([point])
        if uv is None:
            return False
        x, y = uv[0]
        if not (0 <= x < image.shape[1] and 0 <= y < image.shape[0]):
            return False
        if name == "TCP":
            cv2.circle(image, (x, y), 5, color, -1, cv2.LINE_AA)
        else:
            cv2.drawMarker(image, (x, y), color, cv2.MARKER_CROSS, 16, 2)
        return True

    step = progress.get("completed_intervals", "-")
    lines = [f"{task}   {status.upper()}   {step}/{progress.get('step_limit', CONTROL['horizon'])}"]
    if debug and rates:
        lines.append(rates)
    if status in ("setup_initial", "setup_goal"):
        lines.append(f"Hold still   {len(samples)}/{SAMPLES} samples")
        if len(samples) > 1:
            std = np.std(samples, axis=0).max(axis=0) * 1000
            lines.append("Raw max std XYZ (mm)   " + "   ".join(f"{v:.1f}" for v in std))
    elif status == "setup_placement":
        lines.append("Restore initial placement, then press Enter in terminal")
    if show_goal and goal is not None:
        if episode.radius:
            a = np.linspace(0, 2*np.pi, 64, endpoint=False)
            circle = episode.radius * np.column_stack((np.cos(a), np.sin(a), np.zeros_like(a)))
            for i in range(1 if task.startswith("push_") else 3):
                uv = pixels(goal + np.roll(circle, i, axis=1))
                if uv is not None:
                    cv2.polylines(image, [uv], True, GREEN, 2, cv2.LINE_AA)
        else:
            axis = episode.axis if task == "hammer" else np.array([0, 0, -1])
            if axis is not None:
                length = episode.spec["nail_target_m" if task == "hammer" else "activation_depth_m"]
                uv = pixels([goal - length * axis, goal])
                if uv is not None:
                    cv2.arrowedLine(image, *uv, GREEN, 3, tipLength=.3)
    if goal is not None:
        current = tcp if task == "reach" else objects.get("nail_disk" if task == "hammer" else builder.targets[0])
        if current is not None:
            if debug and show_goal:
                uv = pixels([current, goal])
                if uv is not None:
                    cv2.line(image, *uv, YELLOW, 1, cv2.LINE_AA)
            diff = current - goal
            if task == "hammer" and episode.axis is not None:
                lines.append(f"Axial remaining {-1000 * (diff @ episode.axis):+.1f} mm")
            elif task == "button":
                lines.append(f"Press remaining {1000 * diff[2]:+.1f} mm")
            else:
                lines.append(f"Distance {1000*np.linalg.norm(diff):.1f} mm")
                if debug:
                    limit = f"  |dZ| < {1000 * PUSH_HEIGHT_M:g}" if task.startswith("push_") else ""
                    lines[-1] += f"   dZ {1000*diff[2]:+.1f}{limit} mm"
        if show_goal and (debug or status == "setup_ready"):
            base = transform_point(invert(builder.world_base), goal)
            lines.append("Goal Base (mm)   " + "   ".join(f"{1000*v:.1f}" for v in base))
    if tcp is not None:
        marker(tcp, BLUE, "TCP")
    if show_goal and goal is not None and not marker(goal, GREEN, "Goal"):
        lines.append("Goal outside camera view")
    if "geometry_reached" in progress:
        lines[0] += f"   Episode success {progress['episode_success']}"
        if debug:
            lines.append(f"In goal {progress['geometry_reached']}   Confirmed {progress['success_confirmed']}")
    warning = status != "tracking" and not status.startswith("setup_")
    for i, line in enumerate(lines):
        origin = (10, 23 + i*23)
        cv2.putText(image, line, origin, 0, .55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(image, line, origin, 0, .55, RED if warning else (255, 255, 255), 1, cv2.LINE_AA)
    return image


def _display(queue, builder, episode, videos=()):
    import cv2
    corners = cad_corners(builder.targets)
    options = dict(debug=False, boxes=True, show_goal=True)
    toggles = {"d": "debug", "b": "boxes", "g": "show_goal"}
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 1280, 720)
    fullscreen = False
    writers = {}
    try:
        while True:
            try:
                item = queue.get(timeout=.05)
                if item is None:
                    break
                image = render(builder, episode, *item, corners=corners, **options)
                cv2.imshow(WINDOW, image)
                # Record only the task, never an indefinite wait at SETUP READY.
                if videos and item[5] == "tracking":
                    for path in videos:
                        try:
                            writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"),
                                                     CONTROL["control_freq"], image.shape[1::-1])
                            if not writer.isOpened():
                                writer.release()
                                raise RuntimeError("mp4v encoder unavailable")
                            writers[path] = writer
                        except (cv2.error, RuntimeError) as exc:
                            print(f"Recording disabled for {path.name}: {exc}", file=sys.stderr)
                    videos = ()
                for path, writer in tuple(writers.items()):
                    try:
                        writer.write(cv2.cvtColor(item[0], cv2.COLOR_RGB2BGR) if path.stem == "raw" else image)
                    except (cv2.error, RuntimeError) as exc:
                        print(f"Recording stopped for {path.name}: {exc}", file=sys.stderr)
                        writers.pop(path).release()
            except Empty:
                pass
            key = chr(cv2.waitKey(1) & 255).lower()
            if key in ("\x1b", "q") or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == "f":
                fullscreen = not fullscreen
                cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
            if key in toggles:
                name = toggles[key]
                options[name] = not options[name]
    finally:
        for writer in writers.values():
            writer.release()
        cv2.destroyAllWindows()


class Viewer:
    def __init__(self, decisions, videos=()):
        self.decisions = decisions
        ctx = multiprocessing.get_context("spawn")
        self.queue = ctx.Queue(maxsize=1)
        self.queue.cancel_join_thread()
        self.process = ctx.Process(target=_display, args=(self.queue, decisions.builder, decisions.episode, videos), daemon=True)
        self.process.start()
        self.start = time.monotonic()
        self.frames = self.actions = 0
        self.rates = ""
        self.disabled = False

    def send(self, packet, tcp_base, record, setup, count):
        if self.disabled:
            return
        try:
            if not self.process.is_alive():
                self.disabled = True
                print("Live display closed. Controller state unchanged.", file=sys.stderr)
                return
            now = time.monotonic()
            self.actions += int("policy" in record or "preview" in record)
            elapsed = now - self.start
            if elapsed >= 1:
                self.rates = f"Vision {(count-self.frames)/elapsed:.1f} Hz   Policy {self.actions/elapsed:.1f} Hz"
                self.start, self.frames, self.actions = now, count, 0
            f, b = packet.frame, self.decisions.builder
            tcp, objects = None, {}
            if record["scheduler"] == "tracking":
                obs = np.asarray(record["observation"])
                tcp = obs[:3]
                objects = {k: obs[4+7*i:7+7*i] for i, k in enumerate(b.targets)}
            elif tcp_base is not None and record["scheduler"].startswith("setup_"):
                tcp = transform_point(b.world_base, tcp_base)
                objects = {k: b.object_world(f, packet.poses, k)[:3, 3] for k in b.targets}
            samples = []
            if setup and record["scheduler"] in ("setup_initial", "setup_goal"):
                samples = [list(points.values()) for _, points in setup.samples]
            poses = {k: packet.poses[k].T_frame_object for k in objects}
            self.queue.put_nowait((f.rgb, f.K, objects, tcp, self.decisions.episode.goal,
                                   record["scheduler"], record.get("episode", {}),
                                   samples, self.rates, poses))
        except Full:
            pass
        except Exception as exc:
            self.disabled = True
            print(f"Live display disabled: {exc}", file=sys.stderr)

    def close(self):
        try:
            self.queue.put(None, timeout=.2)
        except Full:
            pass
        self.process.join(timeout=2)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=.5)
        self.queue.close()


def start_view(decisions, output=None):
    if sys.platform.startswith("linux") and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        print("No display available. Continuing without visualization.", file=sys.stderr)
        return None
    try:
        mode = os.getenv("PANDA_VIDEO", "off")
        modes = {"off": (), "raw": ("raw",), "overlay": ("overlay",), "both": ("raw", "overlay")}
        if mode not in modes:
            print("Unknown PANDA_VIDEO mode, recording disabled", file=sys.stderr)
        videos = tuple(output / f"{name}.mp4" for name in modes.get(mode, ())) if output else ()
        if videos:
            print("Recording viewer frames during task:", *videos, flush=True)
        return Viewer(decisions, videos)
    except Exception as exc:
        print(f"Cannot start live display: {exc}", file=sys.stderr)
        return None
