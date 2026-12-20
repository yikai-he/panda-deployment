"""Perception-to-policy observation assembly and per-session validity checks."""

from __future__ import annotations

import time
from dataclasses import dataclass
from itertools import permutations, product
from pathlib import Path

import numpy as np
import yaml

from .control_protocol import PUSH_TASK, LAB_REACH_TASK, REACH_TASKS, finite_vector
from .perception.interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from .perception.transforms import compose, rotation_matrix_xyzw, rotation_xyzw, transform_point, validate_transform
from .policy import CubePolicy, check_lab_reach_frames, checked_action, checked_observation, task_control
from .robot_state import HARDWARE_STATE_TOPIC, TOPIC, gripper_ratio, read_snapshot


def _position(value, name: str) -> np.ndarray:
    if np.asarray(value).dtype.kind not in "iuf":
        raise ValueError(f"{name} must be a finite XYZ vector in metres")
    with np.errstate(over="ignore"):
        xyz = np.asarray(value, dtype=np.float32)
    if xyz.shape != (3,) or not np.isfinite(xyz).all():
        raise ValueError(f"{name} must be a finite XYZ vector in metres")
    return xyz


def _positive_seconds(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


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


class RosPolicyState:
    """Sample the latest local ROS snapshot and evaluate its diagnostic assumptions."""

    def __init__(self, config: dict, config_dir: Path, world_from_base: np.ndarray) -> None:
        if config["frame"] != "robot_base" or config["frame_validation_status"] != "unverified":
            raise ValueError("ROS1 requires an explicit unverified robot_base frame assumption")
        self.tcp_reference = config.get("tcp_reference", "unavailable")
        if self.tcp_reference not in ("unavailable", "ee_proxy"):
            raise ValueError("ROS1 tcp_reference must be unavailable or ee_proxy")
        if not isinstance(config["ipc_directory"], str) or not config["ipc_directory"].strip():
            raise ValueError("robot_state.ipc_directory must name a private local directory")
        self.directory = (config_dir / Path(config["ipc_directory"]).expanduser()).resolve()
        self.topic = config.get("topic", TOPIC)
        if self.topic not in (TOPIC, HARDWARE_STATE_TOPIC):
            raise ValueError(f"unsupported robot state topic: {self.topic}")
        self.tcp_offset_ee_m = None
        if self.topic == HARDWARE_STATE_TOPIC and self.tcp_reference == "ee_proxy":
            offset = config.get("tcp_offset_ee_m")
            if offset is not None:
                self.tcp_offset_ee_m = finite_vector(offset, 3, "robot_state.tcp_offset_ee_m")
                self.tcp_reference = "ee_offset"
        self.tcp_offset_source = "historical_estimate" if self.tcp_offset_ee_m is not None else None
        self.gripper_source = "robotiq_encoder_estimate" if self.topic == HARDWARE_STATE_TOPIC else "controller_reported_estimate"
        self.max_age_s = _positive_seconds(config["max_age_s"], "robot_state.max_age_s")
        self.max_skew_s = _positive_seconds(config["max_receive_skew_s"], "robot_state.max_receive_skew_s")
        self.world_from_base = world_from_base
        self.sessions: dict[str, dict] = {}
        self.last_identity: tuple[str, int] | None = None
        self.was_receiving = False
        self.ever_received = False
        self.disconnects = self.reconnects = 0
        self.valid_frames = self.invalid_frames = self.stale_rejections = 0
        self.age_count = 0
        self.age_total_ms = self.age_max_ms = 0.0

    def settings(self) -> dict:
        return {"source": "ros1", "topic": self.topic, "ipc_directory": str(self.directory),
                "frame": "robot_base", "frame_validation_status": "unverified",
                "tcp_reference": self.tcp_reference, "tcp_validation_status": "unverified",
                "tcp_offset_ee_m": self.tcp_offset_ee_m, "tcp_offset_source": self.tcp_offset_source,
                "gripper_width_source": self.gripper_source,
                "max_age_s": self.max_age_s, "max_receive_skew_s": self.max_skew_s}

    def metrics(self) -> dict:
        return {
            "received_messages": sum(row["sequence"] for row in self.sessions.values()),
            "valid_messages": sum(row["valid_messages"] for row in self.sessions.values()),
            "invalid_messages": sum(row["invalid_messages"] for row in self.sessions.values()),
            "valid_state_frames": self.valid_frames, "invalid_state_frames": self.invalid_frames,
            "policy_stale_rejections": self.stale_rejections, "reader_disconnects": self.disconnects,
            "reader_reconnects": self.reconnects,
            "state_age_ms": {"samples": self.age_count,
                             "mean": self.age_total_ms / self.age_count if self.age_count else None,
                             "max": self.age_max_ms if self.age_count else None},
            "reader_sessions": self.sessions,
        }

    def sample(self, perception_ns: int | None) -> tuple[dict, str | None]:
        row = {"frame": "robot_base", "frame_validation_status": "unverified",
               "tcp_reference": self.tcp_reference, "tcp_validation_status": "unverified",
               "tcp_offset_ee_m": self.tcp_offset_ee_m, "tcp_offset_source": self.tcp_offset_source,
               "gripper_width_source": self.gripper_source,
               "status": "unavailable", "connection": "unavailable", "reader_session_id": None,
               "robot_state_sequence": None, "robot_state_receive_monotonic_ns": None,
               "perception_receive_monotonic_ns": perception_ns, "robot_state_age_ms": None,
               "state_perception_receive_skew_ms": None, "raw_pose7": None,
               "ee_position_base_m": None, "tcp_position_base_m": None, "tcp_world_m": None,
               "gripper_width_m": None, "gripper_opening_ratio": None,
               "failure_code": None, "failure_reason": None}
        reset = None
        receiving = False
        try:
            snapshot = read_snapshot(self.directory)
            if snapshot["topic"] != self.topic:
                raise ValueError(f"Reader topic mismatch: expected {self.topic}, received {snapshot['topic']}")
        except FileNotFoundError:
            row.update(failure_code="robot_state_unavailable", failure_reason="waiting for the first IPC snapshot")
        except (OSError, ValueError, OverflowError) as exc:
            row.update(status="invalid", failure_code="robot_state_invalid", failure_reason=str(exc))
        else:
            session = snapshot["session_id"]
            identity = session, snapshot["continuity"]
            if self.last_identity is not None and identity != self.last_identity:
                reset = ("robot_state_reader_restarted" if session != self.last_identity[0]
                         else "robot_state_continuity_changed")
            self.last_identity = identity
            self.sessions[session] = {key: snapshot[key] for key in (
                "sequence", "valid_messages", "invalid_messages", "receive_hz", "mean_interval_ms",
                "min_interval_ms", "max_interval_ms",
            )}
            receiving = self._evaluate(row, snapshot, perception_ns)
        restarted = reset == "robot_state_reader_restarted"
        self.disconnects += int(self.was_receiving and (not receiving or restarted))
        self.reconnects += int(receiving and self.ever_received and (not self.was_receiving or restarted))
        self.was_receiving = receiving
        self.ever_received |= receiving
        if row["failure_code"] is None:
            self.valid_frames += 1
        else:
            self.invalid_frames += 1
        return row, reset

    def _evaluate(self, row: dict, snapshot: dict, perception_ns: int | None) -> bool:
        raw, stamp = snapshot["raw_pose7"], snapshot["received_monotonic_ns"]
        controller = snapshot.get("controller_state")
        measurement = controller["measurement"] if controller is not None else None
        xyz = raw[:3] if raw is not None else None
        width = raw[6] if raw is not None else None
        ee_quaternion = None
        if self.topic == HARDWARE_STATE_TOPIC:
            if measurement is not None:
                xyz, width = measurement["ee_position_base_m"], measurement["gripper_width_m"]
                ee_quaternion = measurement["ee_quaternion_base_xyzw"]
            row.update(ee_quaternion_base_xyzw=ee_quaternion,
                       controller_status=None if controller is None else controller["controller_status"],
                       controller_session_id=None if controller is None else controller["session_id"],
                       controller_sequence=None if controller is None else controller["sequence"])
        status = snapshot["reader_status"]
        age_ns = None if stamp is None else time.monotonic_ns() - stamp
        age_ms = None if age_ns is None else age_ns / 1e6
        if age_ns is not None and age_ns >= 0:
            self.age_count += 1
            self.age_total_ms += age_ms
            self.age_max_ms = max(self.age_max_ms, age_ms)
        skew_ns = None if stamp is None or perception_ns is None else stamp - perception_ns
        row.update(connection=status, reader_session_id=snapshot["session_id"],
                   robot_state_sequence=snapshot["sequence"], raw_pose7=raw, ee_position_base_m=xyz,
                   robot_state_receive_monotonic_ns=stamp, robot_state_age_ms=age_ms,
                   state_perception_receive_skew_ms=None if skew_ns is None else skew_ns / 1e6,
                   gripper_width_m=width)
        code, reason = None, None
        if status != "receiving":
            code, reason = "robot_state_unavailable", f"reader status is {status}"
        elif not 0 <= age_ns <= self.max_age_s * 1e9:
            status = "stale"
            row["connection"] = status
            code, reason = "robot_state_stale", "ROS receive age is outside the configured limit"
        else:
            try:
                if snapshot["message_error"] is not None:
                    raise ValueError(snapshot["message_error"])
                if width is not None:
                    row["gripper_opening_ratio"] = gripper_ratio(width)
                if controller is not None and controller["controller_status"] in ("fault", "stopped", "closed"):
                    raise ValueError(f"hardware controller is {controller['controller_status']}")
                if skew_ns is None or abs(skew_ns) > self.max_skew_s * 1e9:
                    status = "skew"
                    code, reason = "robot_state_skew", "missing or excessive local state/camera receive skew"
                elif self.tcp_reference == "unavailable":
                    status = "tcp_unverified"
                    code, reason = "robot_tcp_unverified", "enable the explicit EE proxy for diagnostic inference"
                else:
                    tcp_base = np.asarray(xyz, dtype=np.float64)
                    if self.tcp_offset_ee_m is not None:
                        if ee_quaternion is None:
                            raise ValueError("measured EE XYZW quaternion is required for the TCP offset")
                        tcp_base = tcp_base + rotation_matrix_xyzw(ee_quaternion) @ self.tcp_offset_ee_m
                    point = transform_point(self.world_from_base, tcp_base)
                    row["tcp_position_base_m"] = tcp_base.tolist()
                    row["tcp_world_m"] = _position(point, "policy world TCP").tolist()
                    if width is None:
                        status = "gripper_unavailable"
                        code, reason = "robot_gripper_unavailable", "hardware controller does not report gripper width"
                    else:
                        status = "ok"
            except ValueError as exc:
                status = "invalid"
                code, reason = "robot_state_invalid", str(exc)
        row.update(status=status, failure_code=code, failure_reason=reason)
        return row["connection"] == "receiving"


class PolicySession:
    """One observation history, with inference-only outputs and no actuation."""

    def __init__(self, path: Path, *, live: bool) -> None:
        self.live = live
        self.inputs: PolicyInputs | None = None
        self.policy: CubePolicy | None = None
        self.ros_state: RosPolicyState | None = None
        self.processed_frames = 0
        self.setup_error: str | None = None
        self.artifact: Path | None = None
        self.valid_actions = 0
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
                raise ValueError("the single-task SAC actor has no task_id")
            inputs = PolicyInputs.from_config(config)
            if inputs.manual_state is None:
                if not live:
                    raise ValueError("ROS1 robot state is live only; use manual inputs for recorded RGB-D")
                self.ros_state = RosPolicyState(config["robot_state"], path.resolve().parent, inputs.world_from_base)
                if self.task == LAB_REACH_TASK:
                    self.ros_state.tcp_offset_source = "lab_v3_ma_virtual_tcp"
                if self.task in REACH_TASKS and self.ros_state.tcp_offset_ee_m is None:
                    raise ValueError("Reach ROS requires hardware state with an explicit EE-to-TCP offset")
            self.inputs = inputs
            self.artifact = (path.resolve().parent / Path(config["artifact"]).expanduser()).resolve()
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
            "execution_mode": "inference_only", "task": self.task, "task_id": None,
            "policy_loaded": self.policy is not None, "setup_error": self.setup_error,
            "valid_actions": self.valid_actions,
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
        self.reset_reason = reason

    def process(self, frame: RGBDFrame, pose: ObjectPoseEstimate) -> dict:
        self.processed_frames += 1
        data = {"execution_mode": "inference_only", "task": self.task, "task_id": None,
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
                    # Physical success also requires contact evidence unavailable here.
                    data["inside_goal_radius"] = bool(distance <= np.float32(.035))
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
            self.valid_actions += 1
            self.previous = current
            self.reset_reason = None
        except Exception as exc:
            self.reset(failure_stage)
            data.update(failure_code=failure_stage, failure_reason=str(exc), history_reset_reason=failure_stage)
        return data
