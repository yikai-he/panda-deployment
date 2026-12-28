"""Shared Lab-v3 observation, policy and fixed-horizon evaluation."""
import json
import os
import time

import numpy as np

from .action_adapter import PadCalibration
from .control_protocol import HARDWARE_STATE_TOPIC
from .lab_site import episode_settings, ipc_directory, read
from .policy_state import RosPolicyState
from .perception.interfaces import TrackingStatus

from .lab_tasks import CONTROL, DYNAMIC_TASKS, GoalStreak, HorizonMetrics, load_task, task_path
from .perception.task_observation import TaskObservationBuilder, vector3
from .perception.transforms import transform_point
from .policy import LAB_WORLD_FROM_BASE, checked_action, checked_observation


PUSH_HEIGHT_M = .005


class Episode:
    """Freeze the goal once. Evaluate the observed state before issuing a preview."""

    def __init__(self, task, data, world_camera, nail=None):
        self.task = task
        self.spec = load_task(task)["training_goal"]
        self.radius = .008 if task == "window_open" else self.spec.get("success_opening_m", self.spec.get("radius_m"))
        self.push_delta = self.spec.get("delta_base_m")
        self.goal = None
        self.axis = None
        self.metrics = HorizonMetrics()
        self.steps = 0
        self.terminal = None
        self.streak = GoalStreak(data.get("success_frames", 3))
        self.world_base = np.asarray(LAB_WORLD_FROM_BASE)
        goal = data.get("goal_world_m")
        self.mode = data.get("goal_mode", "auto" if isinstance(goal, str) and goal == "auto" else "fixed")
        if self.mode not in ("auto", "fixed", "capture"):
            raise ValueError("Expected goal_mode auto, fixed or capture")
        # Older generated Open episodes requested two-endpoint capture.
        if task == "window_open" and self.mode == "capture":
            self.mode = "auto"
        auto = self.mode == "auto"
        if self.mode == "capture" and not task.startswith(("push_", "window_")):
            raise ValueError("Capture requires a push or window task")
        if self.mode == "fixed":
            self.goal = vector3(goal).copy()
        if task == "reach" and auto:
            height = float(data.get("reach_height_m", .15))
            if not .08 <= height <= .25:
                raise ValueError("Reach height outside [0.08, 0.25] m")
            if data.get("table_z_base_m") is None:
                raise ValueError("Missing measured table height")
            self.z = float(data["table_z_base_m"]) + height
            if not np.isfinite(self.z):
                raise ValueError("Missing measured table height")
        if task == "window_open" and auto:
            self.axis = self.world_base[:3, 0].copy()
        elif task == "window_close" and auto:
            closed = vector3(data["closed_marker_base_m"])
            direction = vector3(data["opening_axis_base"])
            if not np.isclose(np.linalg.norm(direction), 1):
                raise ValueError("Expected unit opening axis")
            self.goal = transform_point(self.world_base, closed + self.spec["endpoint_m"] * direction)
        if task == "hammer" and nail is not None and nail.zero is None:
            self.axis = -self.world_base[:3, 0].copy()
        if task == "hammer" and nail is not None and nail.zero is not None:
            zero = world_camera @ nail.zero
            self.axis = -zero[:3, 0]
            if auto:
                self.goal = zero[:3, 3] + self.spec["nail_target_m"] * self.axis
        if task == "hammer" and auto and nail is None:
            raise ValueError("Automatic Hammer goal requires the calibrated nail axis")

    def select_push_distance(self, mm):
        if self.task != "push_cuboid" or self.mode != "auto" or self.goal is not None:
            raise ValueError("PANDA_PUSH_DISTANCE_MM requires an unfrozen automatic push_cuboid goal")
        if mm not in ("150", "200"):
            raise ValueError("PANDA_PUSH_DISTANCE_MM must be 150 or 200")
        self.push_delta = [int(mm) / 1000, 0., 0.]

    def freeze_goal(self, p):
        if self.goal is None:
            if self.mode == "capture":
                raise ValueError("Capture the goal before inference")
            if self.task == "reach":
                self.goal = np.r_[p[:2], self.z]
            elif self.task == "hammer":
                raise ValueError("Hammer needs a frozen unloaded disk before inference")
            elif self.task == "window_open":
                self.goal = p + self.spec["endpoint_m"] * self.axis
            elif self.task.startswith("push_"):
                self.goal = p + self.world_base[:3, :3] @ self.push_delta
            else:
                self.goal = p - [0, 0, self.spec["activation_depth_m"]]

    def initialize(self, obs):
        self.freeze_goal(obs[4:7].astype(float))
        obs[36:39] = self.goal

    @staticmethod
    def check_evidence(evidence):
        flags = {} if evidence is None else evidence
        allowed = {"blocked", "object_lost", "axial_contact", "valid_drive", "invalid_contact"}
        if (not isinstance(flags, dict) or set(flags) - allowed
                or any(type(v) is not bool for v in flags.values())):
            raise ValueError("Expected boolean episode evidence")
        return flags

    def fault(self, evidence):
        flags = self.check_evidence(evidence)
        return next((k for k in ("blocked", "object_lost", "invalid_contact") if flags.get(k)), None)

    def advance(self, obs, preview=None, evidence=None, *, executed_steps=None):
        if preview is not None and preview.task != self.task:
            raise ValueError("Episode and policy task mismatch")
        if executed_steps is not None:
            if type(executed_steps) is not int or not self.steps <= executed_steps <= self.metrics.step_limit:
                raise ValueError("Invalid controller step count")
            self.steps = executed_steps
        progress = self.evaluate(obs, evidence)
        if executed_steps == 0:
            # Armed observations may be repeated before the first accepted action.
            self.streak.reset()
            progress.update(success_streak=0, success_confirmed=False)
        progress["execution_disabled"] = executed_steps is None
        result = {"observation": obs.tolist(), "episode": progress}
        if not self.terminal:
            if preview is not None:
                if executed_steps is None:
                    result["preview"] = preview.predict(obs)
                else:
                    started = time.perf_counter_ns()
                    result["action"] = preview.act(obs).tolist()
                    result["policy_ms"] = (time.perf_counter_ns() - started) / 1e6
            if executed_steps is None:
                self.steps += 1
        return result

    def evaluate(self, obs, evidence=None):
        if self.terminal:
            raise ValueError("Episode already terminated")
        checked_observation(obs)
        self.initialize(obs)
        fault = self.fault(evidence)
        t = self.task
        p = obs[:3] if t == "reach" else obs[11:14] if t == "hammer" else obs[4:7]
        diff = p - self.goal
        distance = float(np.linalg.norm(diff))
        # Float32 observations can round a point exactly on a boundary.
        eps = 1e-7
        if t == "reach":
            inside = distance <= self.radius + eps
        elif t.startswith("push_"):
            inside = distance <= self.radius + eps and abs(diff[2]) < PUSH_HEIGHT_M
        elif t == "button":
            inside = diff[2] <= eps
        elif t == "window_open" and self.axis is not None:
            opening = self.spec["endpoint_m"] + float(diff @ self.axis)
            inside = opening + eps >= self.spec["success_opening_m"]
        elif t.startswith("window_"):
            inside = distance <= self.radius + eps
        else:
            inside = None if self.axis is None else diff @ self.axis >= -eps
        confirmed = self.streak.update(not fault and inside)
        if fault:
            self.terminal = fault
        else:
            self.metrics.record(self.steps, inside)
            if self.steps == self.metrics.step_limit:
                self.terminal = "horizon"
        return dict(completed_intervals=self.steps, goal_world_m=self.goal.tolist(), distance_m=distance,
                    geometry_reached=None if inside is None else bool(inside),
                    success_streak=self.streak.count, success_frames=self.streak.required,
                    success_confirmed=confirmed, **self.metrics.report(),
                    task_success=self.metrics.first is not None if self.terminal == "horizon" else None,
                    status=self.terminal or "running", execution_disabled=True)


class MockExecutor:
    """Ideal TCP following on a virtual 8 Hz clock. Objects remain externally supplied."""

    def __init__(self, task, tcp_base_m, width_m):
        self.task = task
        self.tcp = vector3(tcp_base_m)
        self.width = width_m
        self.tick = 0

    @property
    def time_ns(self):
        return self.tick * (1_000_000_000 // CONTROL["control_freq"])

    def step(self, preview):
        if (preview.get("task") != self.task or preview.get("execution_disabled") is not True
                or self.tick >= CONTROL["horizon"]):
            raise ValueError("Invalid preview or exhausted horizon")
        action = checked_action(np.asarray(preview["masked_action"], float))
        if self.task not in DYNAMIC_TASKS and action[3] != 1:
            raise ValueError("Fixed gripper required")
        self.tcp = vector3(preview["target_tcp_base_m"]).copy()
        self.width = float(.085 * (1 - action[3]) / 2)
        self.tick += 1


class Decisions:
    def __init__(self, task, episode, calibration, replay, *, preview=None, nail=None, task_stream=False):
        self.preview = preview
        data = episode_settings(task, episode, task_stream=task_stream)
        if task == "hammer" and (data.get("nail_rotation_base") is not None
                                 or "nail_disk" in (data.get("T_cad_task_object") or {})):
            raise ValueError("Nail pose already uses the calibrated disk frame. Remove nail overrides.")
        self.builder = TaskObservationBuilder(
            task, read(calibration), [0., 0., 0.],
            cad_from_task=data.get("T_cad_task_object"),
            window_handle_offset_z_m=data.get("window_handle_offset_z_m", 0.),
            stabilize_yaw=data.get("stabilize_yaw", False))
        if task == "hammer" and task_stream and episode == task_path(task) and nail is None:
            from .perception.nail_axis import AutoNailAxis
            nail = AutoNailAxis(self.builder)
        if nail is not None and nail.camera != self.builder.camera:
            raise ValueError("Nail and episode camera mismatch")
        from .lab_initialization import load_reference
        self.nail = nail
        self.reference = None
        if data.get("setup_from"):
            self.reference = load_reference(episode.parent / data["setup_from"], self.builder, nail)
            data.update(goal_mode="fixed", goal_world_m=self.reference["goal_world_m"])
        self.episode = Episode(task, data, self.builder.world_camera, nail)
        if task == "window_open" and self.reference:
            axis = vector3(self.reference["placement"]["opening_axis_base"])
            if not np.isclose(np.linalg.norm(axis), 1):
                raise ValueError("Invalid reference opening axis")
            self.episode.axis = self.builder.world_base[:3, :3] @ axis
        if task_stream and not replay:
            distance = os.getenv("PANDA_PUSH_DISTANCE_MM")
            if distance is not None:
                self.episode.select_push_distance(distance)
            elif task == "push_cuboid" and self.episode.mode == "auto":
                self.episode.select_push_distance("150")
        if self.episode.mode == "capture" and not task_stream:
            raise ValueError("Use --setup-only or formal inference for capture, or supply setup_from")
        self.pads = None
        self.last_ns = None
        self.reader = None
        self.states = {}
        if replay:
            for line in (episode.parent / data["decisions"]).read_text().splitlines():
                row = json.loads(line)
                number = row["frame_number"]
                if type(number) is not int or number in self.states:
                    raise ValueError("Expected unique integer decision frame numbers")
                self.states[number] = row
            if not self.states:
                raise ValueError("Empty decision log")
        else:
            if task in DYNAMIC_TASKS:
                self.pads = PadCalibration(data.get("pad_offsets_by_width_m"))
                self.pads.offset(0.)
                self.pads.offset(.08)
                if data.get("tcp_offset_ee_m") is not None:
                    raise ValueError("Dynamic gripper cannot use a fixed TCP offset")
            state = dict(frame="robot_base", frame_validation_status="unverified",
                         tcp_reference="ee_proxy", ipc_directory=ipc_directory(data, episode, calibration.parent),
                         topic=HARDWARE_STATE_TOPIC, tcp_offset_ee_m=data.get("tcp_offset_ee_m"),
                         max_age_s=0.2, max_receive_skew_s=0.2)
            self.reader = RosPolicyState(state, episode.parent, self.builder.world_base)
            if not self.pads and self.reader.tcp_offset_ee_m is None:
                raise ValueError("Measured closed-pad TCP offset required")

    def reset_history(self):
        self.builder.reset_history()
        self.episode.streak.reset()

    def sample(self, frame, poses):
        if (set(poses) != set(self.builder.targets)
                or any(not p.valid or p.status != TrackingStatus.TRACKED for p in poses.values())
                or (self.builder.last_frame and self.builder.last_frame[0] != frame.stream_epoch)):
            self.reset_history()
        if self.reader is None:
            row = self.states.pop(frame.frame_number, None)
            if row is None:
                return {}
        else:
            now = time.monotonic_ns()
            if self.last_ns is not None and now - self.last_ns < 1e9 / CONTROL["control_freq"]:
                return {}
            self.last_ns = now
            stamp = frame.acquisition_monotonic_ns
            if stamp is None or not 0 <= now - stamp <= 200_000_000:
                self.reset_history()
                return {"observation_error": "missing or stale camera acquisition"}
            row, reset = self.reader.sample(stamp)
            if reset:
                self.reset_history()
            if row["failure_code"] or (not self.pads and row["gripper_opening_ratio"] != 0):
                self.reset_history()
                return {"observation_error": row["failure_code"] or "gripper not closed"}
            try:
                tcp = self.pads.tcp(row) if self.pads else row["tcp_position_base_m"]
            except ValueError as exc:
                self.reset_history()
                return {"observation_error": str(exc)}
            row = dict(tcp_base_m=tcp, width_m=row["gripper_width_m"])
        return self.observe(frame, poses, row)

    def observe(self, frame, poses, row):
        try:
            obs = self.builder.observe(frame, poses, row["tcp_base_m"], row["width_m"])
        except ValueError as exc:
            self.reset_history()
            fault = self.episode.fault(row.get("evidence"))
            if fault:
                self.episode.terminal = fault
                return {"observation_error": str(exc), "episode": dict(
                    status=fault, task_success=False, geometry_reached=None, execution_disabled=True)}
            return {"observation_error": str(exc)}
        result = self.episode.advance(obs, self.preview, row.get("evidence"),
                                      executed_steps=row.get("executed_steps") if self.reader else None)
        if self.builder.reach_orientation is not None:
            result["reach_orientation"] = self.builder.reach_orientation
        if getattr(self.builder, "cuboid_orientation", None) is not None:
            result["cuboid_orientation"] = self.builder.cuboid_orientation
        if getattr(self.builder, "button_orientation", None) is not None:
            result["button_orientation"] = self.builder.button_orientation
        return result
