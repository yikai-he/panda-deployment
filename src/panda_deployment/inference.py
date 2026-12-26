"""Legacy single-cube diagnostics. Lab-v3 deployment uses lab_async and lab_episode."""

from __future__ import annotations

import time
from dataclasses import dataclass
from itertools import permutations, product
from pathlib import Path

import numpy as np
import yaml

from .control_protocol import PUSH_TASK, LAB_REACH_TASK, REACH_TASKS
from .lab_tasks import CONTROL, LAB_REACH_RADIUS_M, GoalStreak, HorizonMetrics
from .perception.interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from .perception.transforms import compose, rotation_xyzw, validate_transform
from .lab_policy import LabPolicy
from .policy import CubePolicy, check_lab_reach_frames, checked_action, checked_observation, task_control
from .policy_state import RosPolicyState, _position, _positive_seconds


def _cube_rotations() -> np.ndarray:
    axes = np.eye(3)
    signed_permutations = (
        axes[:, permutation] * signs
        for permutation in permutations(range(3))
        for signs in product((-1, 1), repeat=3)
    )
    return np.stack([rotation for rotation in signed_permutations if np.linalg.det(rotation) > 0])


CUBE_ROTATIONS = _cube_rotations()


def canonical_reach_cube_quaternion(rotation: np.ndarray) -> np.ndarray:
    """Choose the cube orientation nearest the training reset, in XYZW."""
    # Right-multiply in the cube frame. The training cube resets to identity.
    orientations = rotation @ CUBE_ROTATIONS
    traces = np.trace(orientations, axis1=1, axis2=2)
    nearest = np.flatnonzero(traces >= traces.max() - 1e-12)
    # At a symmetry boundary, resolve ties by orientation instead of by the
    # enumeration order, which depends on the tracker's choice of cube face.
    return max((rotation_xyzw(orientations[i]) for i in nearest),
               key=lambda quaternion: tuple(np.round(quaternion, 12)))


@dataclass(frozen=True)
class PolicyInputs:
    camera_frame: str
    calibration_status: str
    calibration_reference: str
    world_from_base: np.ndarray
    base_from_camera: np.ndarray
    cad_from_object: np.ndarray
    manual_state: tuple[np.ndarray, float] | None
    goal_m: np.ndarray
    max_frame_age_s: float
    canonicalize_cube_orientation: bool = False

    @classmethod
    def from_config(cls, config: dict) -> PolicyInputs:
        if config.get("task") == LAB_REACH_TASK:
            check_lab_reach_frames(config)
        calibration = config["calibration"]
        state, goal = config["robot_state"], config["goal"]
        status = calibration["status"]
        reference, camera_frame = calibration["reference"], calibration["camera_frame"]
        if status not in ("uncalibrated", "calibrated") or not all(
            isinstance(s, str) and s.strip() for s in (reference, camera_frame)
        ):
            raise ValueError("provide explicit calibration status, reference and camera_frame")
        if goal["frame"] != "policy_world":
            raise ValueError("goal must use policy_world")
        manual_state = None
        if state["source"] == "manual":
            if state["frame"] != "policy_world":
                raise ValueError("manual robot state must use policy_world")
            opening = state["gripper_opening_ratio"]
            if isinstance(opening, bool) or not isinstance(opening, (int, float)) or not 0 <= opening <= 1:
                raise ValueError("gripper_opening_ratio must be in [0, 1]")
            manual_state = _position(state["tcp_m"], "tcp_m"), float(opening)
        elif state["source"] != "ros1":
            raise ValueError("robot_state.source must be manual or ros1")
        age = _positive_seconds(config["max_frame_age_s"], "max_frame_age_s")
        world_from_base, base_from_camera, cad_from_object = (
            validate_transform(np.asarray(calibration[key], dtype=np.float64))
            for key in ("T_policy_world_base", "T_base_camera", "T_cad_task_object")
        )
        if status == "calibrated" and np.allclose(base_from_camera, np.eye(4)):
            raise ValueError("identity T_base_camera requires explicit uncalibrated mode")
        canonicalize = config.get("canonicalize_cube_orientation", False) if config.get("task") in REACH_TASKS else False
        if not isinstance(canonicalize, bool):
            raise ValueError("canonicalize_cube_orientation must be a boolean")
        return cls(camera_frame, status, reference, world_from_base, base_from_camera,
                   cad_from_object, manual_state, _position(goal["position_m"], "goal.position_m"), age, canonicalize)

    def object_pose(self, camera_pose: np.ndarray) -> np.ndarray:
        return compose(compose(self.world_from_base, self.base_from_camera),
                       compose(camera_pose, self.cad_from_object))

    def current(self, world_pose: np.ndarray, tcp_m: np.ndarray | list[float], opening: float) -> np.ndarray:
        current = np.zeros(18, dtype=np.float32)
        current[:3] = tcp_m
        current[3] = opening
        current[4:7] = world_pose[:3, 3]
        orientation = canonical_reach_cube_quaternion if self.canonicalize_cube_orientation else rotation_xyzw
        current[7:11] = orientation(world_pose[:3, :3])
        return current


class PolicySession:
    """One observation history, with inference-only outputs and no actuation."""

    def __init__(self, path: Path, *, live: bool) -> None:
        self.live = live
        self.inputs: PolicyInputs | None = None
        self.policy: CubePolicy | LabPolicy | None = None
        self.ros_state: RosPolicyState | None = None
        self.processed_frames = 0
        self.setup_error: str | None = None
        self.artifact: Path | None = None
        self.valid_actions = 0
        self.goal_streak = GoalStreak()
        self.evaluation = HorizonMetrics()
        self.evaluation_id = self.stop_sample = None
        self.offline_steps = 0
        self.previous: np.ndarray | None = None
        self.reset_reason: str | None = "first_policy_step"
        self.stream: tuple[str, int] | None = None
        self.last_inference_ns: int | None = None
        self.task = PUSH_TASK
        self.last_decision_ns: int | None = None
        try:
            config = yaml.safe_load(path.read_text(encoding="utf-8"))
            if not isinstance(config, dict):
                raise ValueError("policy config must be a YAML mapping")
            task_control(config["task"])
            self.task = config["task"]
            if config.get("task_id") is not None:
                raise ValueError("task_id is selected from the policy checkpoint")
            inputs = PolicyInputs.from_config(config)
            if inputs.manual_state is None:
                if not live:
                    raise ValueError("ROS1 robot state is live only; use manual inputs for recorded RGB-D")
                self.ros_state = RosPolicyState(config["robot_state"], path.resolve().parent, inputs.world_from_base)
                if self.task == LAB_REACH_TASK:
                    self.ros_state.tcp_offset_source = "lab_v3_closed_pad_midpoint_estimate"
                if self.task in REACH_TASKS and self.ros_state.tcp_offset_ee_m is None:
                    raise ValueError("Reach ROS requires hardware state with an explicit EE-to-TCP offset")
            self.inputs = inputs
            self.artifact = (path.resolve().parent / Path(config["artifact"]).expanduser()).resolve()
            if self.task == LAB_REACH_TASK and self.artifact.is_file():
                if live and inputs.calibration_status != "calibrated":
                    raise ValueError("Live Lab-v3 checkpoint requires calibrated camera")
                self.policy = LabPolicy("reach", checkpoint=self.artifact)
            else:
                self.policy = CubePolicy(self.artifact, expected_task=self.task)
        except Exception as exc:
            self.setup_error = f"{type(exc).__name__}: {exc}"

    def metadata(self) -> dict:
        inputs = self.inputs
        state_settings = None
        if self.ros_state is not None:
            state_settings = self.ros_state.settings()
        elif inputs is not None:
            tcp_m, opening = inputs.manual_state
            state_settings = {"source": "manual", "frame": "policy_world",
                              "tcp_m": tcp_m.tolist(), "gripper_opening_ratio": opening}
        return {
            "execution_mode": "inference_only", "task": self.task,
            "task_id": getattr(self.policy, "task_id", None),
            "policy_loaded": self.policy is not None, "setup_error": self.setup_error,
            "valid_actions": self.valid_actions,
            **({"evaluation": self.evaluation.report()} if self.task == LAB_REACH_TASK else {}),
            "valid_action_ratio": self.valid_actions / self.processed_frames if self.processed_frames else None,
            **({"ros_state": self.ros_state.metrics()} if self.ros_state is not None else {}),
            "artifact_path": str(self.artifact) if self.artifact else None,
            "artifact_manifest": self.policy.metadata if self.policy is not None else None,
            "inputs": None if inputs is None else {
                "calibration": {
                    "status": inputs.calibration_status, "reference": inputs.calibration_reference,
                    "camera_frame": inputs.camera_frame, "T_policy_world_base": inputs.world_from_base.tolist(),
                    "T_base_camera": inputs.base_from_camera.tolist(),
                    "T_cad_task_object": inputs.cad_from_object.tolist(),
                },
                "robot_state": state_settings,
                "goal": {"frame": "policy_world", "position_m": inputs.goal_m.tolist()},
                "max_frame_age_s": inputs.max_frame_age_s,
                **({"canonicalize_cube_orientation": inputs.canonicalize_cube_orientation}
                   if self.task in REACH_TASKS else {}),
            },
        }

    def reset(self, reason: str) -> None:
        self.previous = None
        self.goal_streak.reset()
        self.reset_reason = reason

    def process(self, frame: RGBDFrame, pose: ObjectPoseEstimate) -> dict:
        self.processed_frames += 1
        data = {"execution_mode": "inference_only", "task": self.task,
                "task_id": getattr(self.policy, "task_id", None),
                "policy_loaded": self.policy is not None,
                "calibration_status": self.inputs.calibration_status if self.inputs else "unavailable",
                "robot_state_source": "ros1" if self.ros_state else "manual" if self.inputs else "unavailable",
                "T_policy_world_object": None, "observation": None, "action": None,
                "observation_valid": False, "action_valid": False,
                "failure_code": None, "failure_reason": None,
                "history_reset_reason": None, "policy_inference_ms": None,
                "inference_interval_ms": None, "policy_frame_age_ms": None,
                "action_ready_monotonic_ns": None}
        failure_stage = "policy_setup"
        try:
            state = state_reset = None
            if self.ros_state is not None:
                state, state_reset = self.ros_state.sample(frame.acquisition_monotonic_ns)
                data["robot_state"] = state
                if self.task == LAB_REACH_TASK and frame.acquisition_monotonic_ns is not None:
                    stamp = state.get("robot_state_receive_monotonic_ns")
                    if stamp is not None:
                        data["sample_ns"] = min(stamp, frame.acquisition_monotonic_ns)
                        data["source"] = getattr(self.policy, "source", "native_sac")
                if state_reset:
                    self.reset(state_reset)
            if self.inputs is None or self.policy is None:
                raise ValueError(self.setup_error)
            inputs = self.inputs
            stream = frame.frame_id, frame.stream_epoch
            stream_changed = self.stream is not None and stream != self.stream
            history_reset = state_reset is not None or stream_changed
            if stream_changed:
                self.reset("stream_changed")
                if not self.live:
                    self.last_decision_ns = None
            elif pose.status == TrackingStatus.REREGISTERED:
                self.reset("reregistered")
                history_reset = True
            elif pose.status == TrackingStatus.REGISTERED and self.previous is not None:
                self.reset("new_registration")
                history_reset = True
            self.stream = stream
            failure_stage = "invalid_pose"
            if not pose.valid or pose.T_frame_object is None:
                raise ValueError(f"{pose.status.value}: {pose.failure_reason or 'pose unavailable'}")
            failure_stage = "object_mismatch"
            if pose.object_id != "red_cube":
                raise ValueError(f"expected red_cube, received {pose.object_id}")
            failure_stage = "frame_mismatch"
            if (frame.frame_id != inputs.camera_frame or pose.frame_id != frame.frame_id
                    or pose.source_frame_number != frame.frame_number or pose.timestamp_ns != frame.timestamp_ns):
                raise ValueError("pose, frame and calibration camera frame must agree")
            if self.live:
                failure_stage = "stale_frame"
                if frame.acquisition_monotonic_ns is None:
                    raise ValueError("missing live acquisition monotonic timestamp")
                age_ns = time.monotonic_ns() - frame.acquisition_monotonic_ns
                data["policy_frame_age_ms"] = age_ns / 1e6
                if not 0 <= age_ns <= inputs.max_frame_age_s * 1e9:
                    raise ValueError("live pose age is outside the configured limit")
            if state is None:
                tcp_m, opening = inputs.manual_state
            else:
                if state["failure_code"] is not None:
                    failure_stage = state["failure_code"]
                    if failure_stage == "robot_state_stale":
                        self.ros_state.stale_rejections += 1
                    raise ValueError(state["failure_reason"])
                tcp_m, opening = state["tcp_world_m"], state["gripper_opening_ratio"]
            if self.task == LAB_REACH_TASK and opening != 0:
                failure_stage = "lab_reach_gripper_not_closed"
                raise ValueError("lab-v3 Reach requires a closed gripper width")
            failure_stage = "invalid_observation"
            world_pose = inputs.object_pose(pose.T_frame_object)
            with np.errstate(over="ignore"):
                current = inputs.current(world_pose, tcp_m, opening)
            previous = current if self.previous is None else self.previous
            observation = checked_observation(np.concatenate((current, previous, inputs.goal_m)))
            data.update(T_policy_world_object=world_pose.tolist(), observation=observation.tolist(),
                        observation_valid=True, history_reset_reason=self.reset_reason)
            if inputs.canonicalize_cube_orientation:
                data["raw_cube_quaternion_xyzw"] = rotation_xyzw(world_pose[:3, :3]).tolist()
            started = time.monotonic_ns()
            if self.task in REACH_TASKS:
                failure_stage = "invalid_policy_timestamp"
                decision_ns = started if self.live else frame.timestamp_ns
                if decision_ns is None and not self.live:
                    decision_ns = frame.presentation_timestamp_ns
                last = self.last_decision_ns
                if decision_ns is None or (last is not None and decision_ns < last):
                    raise ValueError("Reach decisions require nondecreasing frame timestamps")
                if last is not None and decision_ns - last < task_control(self.task).period_ns:
                    if history_reset:
                        data.update(failure_code="policy_history_reset", failure_reason=self.reset_reason)
                    else:
                        data["decision_skipped"] = True
                    return data
                self.last_decision_ns = decision_ns
                distance = np.linalg.norm(observation[:3] - observation[36:39])
                data["tcp_goal_distance_m"] = float(distance)
                if self.task == LAB_REACH_TASK:
                    inside = bool(distance <= LAB_REACH_RADIUS_M + 1e-7)
                    step = self.offline_steps if not self.live else None
                    if state and state.get("task_steps") is not None:
                        identity = (state["controller_session_id"], state["task_start_sequence"])
                        if identity != self.evaluation_id:
                            self.evaluation = HorizonMetrics()
                            self.evaluation_id = identity
                            self.stop_sample = None
                            self.goal_streak.reset()
                        step = state["task_steps"]
                        if state["controller_status"] == "disarmed":
                            if step != CONTROL["horizon"]:
                                data.update(status="short_authorization", **self.evaluation.report())
                                return data
                            # Require a camera exposure after the first post-stop state.
                            if self.stop_sample is None:
                                self.stop_sample = state["robot_state_receive_monotonic_ns"]
                            if frame.acquisition_monotonic_ns < self.stop_sample:
                                data.update(decision_skipped=True)
                                return data
                        elif step == CONTROL["horizon"]:
                            data.update(decision_skipped=True)
                            return data
                    if step == CONTROL["horizon"] and self.evaluation.final is not None:
                        data.update(decision_skipped=True)
                        return data
                    if step is not None:
                        self.evaluation.record(step, inside)
                        data.update(completed_intervals=step, **self.evaluation.report())
                    confirmed = self.goal_streak.update(inside)
                    data.update(inside_goal_radius=inside, geometry_reached=inside,
                                success_confirmed=confirmed, task_success=confirmed,
                                success_streak=self.goal_streak.count, success_frames=self.goal_streak.required)
                    if step == CONTROL["horizon"]:
                        data.update(status="horizon", task_success=self.evaluation.first is not None)
                        return data
                else:
                    data["task_success"] = bool(distance <= np.float32(0.05))
            failure_stage = "policy_inference_failed"
            if self.last_inference_ns is not None:
                data["inference_interval_ms"] = (started - self.last_inference_ns) / 1e6
            self.last_inference_ns = started
            try:
                action = checked_action(self.policy.act(observation))
            finally:
                ready_ns = time.monotonic_ns()
                data["policy_inference_ms"] = (ready_ns - started) / 1e6
            data.update(action=action.tolist(), action_valid=True, action_ready_monotonic_ns=ready_ns)
            if self.task == LAB_REACH_TASK and not self.live:
                self.offline_steps += 1
            self.valid_actions += 1
            self.previous = current
            self.reset_reason = None
        except Exception as exc:
            self.reset(failure_stage)
            data.update(failure_code=failure_stage, failure_reason=str(exc), history_reset_reason=failure_stage)
        return data
