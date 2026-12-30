"""Deterministic ROS controller replay with a per-test clock and log capture."""
import hashlib
import json
import logging
import threading
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

from panda_deployment import controller as motion_controller, gripper
from panda_deployment import franky_motion as fm, franky_readonly
from scripts import panda_hardware_controller as hc
from .limits import equal_positions
from .hardware import Clock, FakeRobot, FakeRos


class Robot(FakeRobot):
    def __init__(self, trace, case):
        super().__init__()
        self.trace, self.case = trace, case
        self.stream = self.hold = True
        self.joint_speed, self.command_velocity = 0.006, 1e-5

    @property
    def state(self):
        raw = super().state
        self.trace.append(("state", self.ms, self.x))
        if self.moves:
            if self.case == "collision":
                raw.joint_collision[2] = 1
            if self.case == "errors":
                raw.current_errors = ["joint_reflex"]
            if self.case == "regress":
                self.ms -= 100
        return raw

    def move(self, motion, **kwargs):
        self.trace.append(("move", motion, kwargs))
        super().move(motion, **kwargs)

    def poll_motion(self):
        self.trace.append("poll")
        if self.target and self.case == "poll":
            self.target = None
            raise RuntimeError("fake poll")
        if self.target and (self.case == "early" or
                            self.finish_flags[-1] and self.case != "final_timeout"):
            self.target = None
        return self.target is None

    def stop(self):
        self.trace.append("stop")
        super().stop()

    def join_motion(self, *, timeout):
        self.trace.append(("join", timeout))
        return self.case != "join"


def replay(tmp_path, monkeypatch, task, bias, case):
    clock, trace, ros = Clock(), [], FakeRos()
    robot = Robot(trace, case)
    robot.commanded_offset = -bias / 1000
    if case == "submit":
        robot.move_error = RuntimeError("fake submit")
    if case == "confirmation":
        robot.stop_settle_speed = 0.01
    for module in (hc, hc.ipc, fm, franky_readonly, motion_controller, gripper):
        monkeypatch.setattr(module, "time", clock)

    class Event(threading.Event):
        def wait(self, timeout):
            clock.sleep(timeout)

    monkeypatch.setattr(hc, "threading", NS(Event=Event, Lock=threading.Lock))
    monkeypatch.setattr(motion_controller, "uuid", NS(uuid4=lambda: NS(hex="a" * 32)))
    monkeypatch.setattr(hc.ipc, "XYZ_SOCKET", tmp_path / "fake.sock")
    socket = Mock()
    monkeypatch.setattr(hc.ipc, "socket", socket)
    grants = deque()

    def receive(_):
        if not grants:
            raise BlockingIOError
        return grants.popleft(), None

    socket.socket.return_value.recvfrom.side_effect = receive
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(dict(
        workspace_min_base_m=[0, 0, 0], workspace_max_base_m=[.27 if case == "workspace" else 1, 1, 1],
        position_limits=equal_positions(0.02), existing_uniform_torque_threshold_nm=1, existing_uniform_force_threshold_n=1,
        motion_timeout_s=0.3 if case == "deadline" else 60,
        approved_dynamics=dict(max_speed_m_s=0.010, max_acceleration_m_s2=0.025, max_jerk_m_s3=0.25),
    )))
    limits = fm.Limits.load(path)
    config = "policy_reach_cube_ros_smoke.yaml" if task == hc.REACH_TASK else "policy_push_cube_ros_smoke.yaml"
    adapter = hc.load_preview_adapter(Path(hc.__file__).resolve().parents[1] / "configs" / config)

    def motion(affine, ref, **kwargs):
        trace.append(("motion", affine, ref, kwargs))
        robot.finish_flags.append(kwargs["return_when_finished"])
        return affine[0]

    sdk = NS(Affine=lambda translation, quaternion: (translation, quaternion),
             ReferenceType=NS(Absolute="absolute"), RelativeDynamicsFactor=lambda *args: args,
             CartesianMotion=motion, CartesianPoseStopMotion=lambda: "controlled_stop")
    ros.get_name = lambda: "/fake"
    ros.get_master = lambda: NS(getSystemState=lambda: (1, "", [[], [], []]))
    ros.Publisher(hc.ACTION_PREVIEW_TOPIC, str, 1)
    ros.Publisher(hc.ROBOTIQ_INPUT, NS, 1)
    ros.Subscriber(hc.ROBOTIQ_OUTPUT, NS, lambda m: trace.append(("grip", vars(m.data))), 1)
    steps = 200 if case in ("forward", "reverse", "zero", "correct", "blocked", "lag", "alternate") else 6
    receipts, results, states = [], [], []

    def receipt(msg):
        row = json.loads(msg.data)
        trace.append(("receipt", row))
        receipts.append(row)
        if not row["accepted"]:
            return
        if case in ("forward", "reverse", "alternate", "lag"):
            delta = row["target_ee_position_base_m"][0] - robot.x
            limit = 0.00005 if case == "lag" else 0.0002
            robot.x += max(-limit, min(limit, delta))
        robot.contact = case in ("contact", "join", "confirmation")
        robot.reflex = case == "reflex"
        if case == "disconnect":
            ros.publishers.remove(hc.ACTION_PREVIEW_TOPIC)
        if case == "gap":
            robot.commanded_offset = 0.021
        if case == "stale":
            clock.sleep(0.101)
        if case == "stop":
            grants.append(b"stop")

    old_action = None
    retry_at = None
    replayed_old = False

    def state(msg):
        nonlocal old_action, retry_at, replayed_old
        sample = hc.decode(msg.data)
        status = sample.controller_status
        states.append(status)
        trace.append(("status", status, sample.sequence, sample.fault_reason))
        assert sample.sequence < 2000, case
        if len(states) == 2:
            grants.append(f"{clock.ns} {steps} 20 5".encode())
        if receipts and status in ("fault", "disarmed", "stopped"):
            if case in ("two_episodes", "fault_retry") and retry_at is None:
                retry_at = sample.sequence
                grants.append(f"{clock.ns} 1 20 5".encode())
                ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=old_action))
            elif case == "fault_retry" and sample.sequence < retry_at + 4:
                assert status == "fault"
            else:
                ros.closed = True
                return
        if not (receipts and case == "grip_loss"):
            fault = 14 if receipts and case == "grip_fault" else 0
            ros.subscribers[hc.ROBOTIQ_INPUT](NS(gACT=1, gGTO=1, gSTA=3, gOBJ=3,
                                                 gFLT=fault, gPR=30, gPO=30, gCU=0))
        if status not in ("armed", "moving") or (receipts and case == "watchdog"):
            return
        if retry_at is not None and case == "two_episodes" and not replayed_old:
            assert status == "armed" and len(results) == 1
            replayed_old = True
            ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=old_action))
            return
        value = 0.12 if task == hc.REACH_TASK else 0.04
        if case == "reverse" or case == "alternate" and len(receipts) % 2:
            value = -value
        if case == "zero":
            value = 0
        if case == "correct":
            value = max(-1, -bias / (100 if task == hc.REACH_TASK else 5))
        if case == "first_invalid":
            value = 2
        if case == "fault_retry" and receipts:
            value = 1
        if case in ("blocked", "lag"):
            value = 1
        if case in ("reject", "workspace") and receipts:
            value = 1
        for a in ((-1, value) if case == "overwrite" else (value,)):
            request = hc.ActionPreview(sample.session_id, sample.sequence, "b" * 32,
                                       [0, a, 0, (-1) ** len(receipts)], True, True, task)
            if old_action is None:
                old_action = hc.encode(request)
            ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=hc.encode(request)))

    ros.Subscriber(hc.STATE, str, state, 1)
    ros.Subscriber(hc.ACTION_PREVIEW_RESULT_TOPIC, str, receipt, 1)
    ros.Subscriber(hc.RESULT, str, lambda m: results.append(json.loads(m.data)), 1)
    hc.run_controller(ros, str, object, object, sdk, robot, limits, robotiq_message_type=NS,
                      preview_adapter=adapter, execute_xyz=True, robotiq_output_type=NS)
    rejected = [r for r in receipts if not r["accepted"]]
    accepted = len(receipts) - len(rejected)
    reason = results[-1]["payload"]["reason"] if results else None
    trace.append(results)
    digest = hashlib.sha256(json.dumps(trace, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return [accepted, len(rejected), len(robot.moves), accepted + 1 if rejected else None,
            rejected[0]["rejection_reason"] if rejected else None, states[-1], reason, digest]


def summaries(monkeypatch):
    rows = []
    logger = logging.getLogger("rosout.panda_hardware")
    original = logger.log

    def capture(level, fmt, *args, **kwargs):
        if fmt == "Panda episode %s":
            rows.append(json.loads(args[0]))
        else:
            original(level, fmt, *args, **kwargs)

    monkeypatch.setattr(logger, "log", capture)
    return rows
