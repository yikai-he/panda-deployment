"""Fake Franky and ROS objects, plus synthetic Reach measurements."""
import math
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from panda_deployment.control_protocol import RobotMeasurement
from scripts import panda_hardware_controller as hardware


def reach_submission_fixture(*, pitch=0.0):
    config = Path(hardware.__file__).resolve().parents[1] / "legacy/configs/policy_reach_cube_ros_smoke.yaml"
    adapter = hardware.load_preview_adapter(config)
    associated = RobotMeasurement(time.time_ns(), (0.42378154, -0.03720713, 0.20778079), (0, 0, 0, 1),
                                           (0,) * 7, (0,) * 7, (0,) * 6, 0.04)
    current = replace(associated, timestamp_ns=associated.timestamp_ns + 80_000_000,
                      ee_position_base_m=(0.42438154, -0.03720713, 0.20838079),
                      commanded_ee_quaternion_base_xyzw=(0, math.sin(pitch / 2), 0, math.cos(pitch / 2)))
    c, s = math.cos(pitch), math.sin(pitch)
    raw = SimpleNamespace(O_T_EE_c=[c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0.4245, -0.0373, 0.2085, 1])
    controller = SimpleNamespace(session_id="test-controller", status="disarmed", measurement=current, raw=raw,
                                 submitted_target_ee_base_m=None,
                                 submit=Mock(return_value=SimpleNamespace(accepted=True, reason=None,
                                             motion_completion="not_reported", tracking_error_m=0.005)))
    return adapter, controller, associated


class FakeRobot:
    def __init__(self):
        self.x = 0.25
        self.ms = 0
        self.target = None
        self.moves = []
        self.stops = 0
        self.controlled_stops = 0
        self.online_updates = 0
        self.finish_flags = []
        self.stream = False
        self.contact = False
        self.hold = False
        self.next_state_error = None
        self.move_error = None
        self.finish_error = None
        self.reflex = False
        self.finishing_step = 0.00015
        self.joint_speed = 0.0
        self.joint_position = 0.0
        self.commanded_offset = 0.0
        self.command_velocity = 0.0
        self.settle_speed = 0.0
        self.stop_settle_speed = 0.0
        self.stale_clock = False
        self.state_threads = set()

    @property
    def state(self):
        self.state_threads.add(threading.get_ident())
        if self.next_state_error is not None:
            error, self.next_state_error = self.next_state_error, None
            raise error
        if not self.stale_clock:
            self.ms += 50
        pose = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, self.x, 0.125, 0.5, 1]
        commanded = pose.copy()
        commanded[12] += self.commanded_offset
        return SimpleNamespace(
            O_T_EE=pose, O_T_EE_c=commanded, O_dP_EE_c=[self.command_velocity, 0, 0, 0, 0, 0],
            O_ddP_EE_c=[0] * 6,
            q=[self.joint_position] + [0] * 6, dq=[0, 0, self.joint_speed, 0, 0, 0, 0],
            robot_mode=SimpleNamespace(name="Reflex" if self.reflex else "Move" if self.target else "Idle"),
            time=SimpleNamespace(to_msec=lambda: self.ms), current_errors=[],
            last_motion_errors=["cartesian_motion_generator_joint_acceleration_discontinuity"] if self.reflex else [],
            joint_contact=[0] * 7, cartesian_contact=[int(self.contact), 0, 0, 0, 0, 0],
            joint_collision=[0] * 7, cartesian_collision=[0] * 6,
        )

    def move(self, motion, *, asynchronous):
        assert asynchronous
        if motion == "controlled_stop":
            self.controlled_stops += 1
            self.target = None
            self.joint_speed = self.stop_settle_speed
            self.command_velocity = 0
            return
        if self.target is not None:
            assert self.stream
            self.online_updates += 1
        self.target = motion
        self.moves.append(motion)
        if self.move_error is not None:
            raise self.move_error

    def poll_motion(self):
        if self.target is None:
            return True
        finite_stream = self.stream and self.finish_flags and self.finish_flags[-1]
        if finite_stream and self.finish_error is not None:
            self.reflex = True
            self.target = None
            raise self.finish_error
        if self.hold and not finite_stream:
            return False
        step = self.finishing_step if finite_stream else 0.00015
        if abs(self.target[0] - self.x) <= step:
            self.x, self.target = self.target[0], None
            self.joint_speed = self.settle_speed
            if finite_stream:
                self.command_velocity = self.commanded_offset = 0.0
            return True
        self.x += step if self.target[0] > self.x else -step
        return False

    def stop(self):
        self.stops += 1
        self.target = None
        self.joint_speed = self.stop_settle_speed
        self.command_velocity = 0.0

    def join_motion(self, *, timeout):
        return self.target is None


class FakeRos:
    def __init__(self):
        self.messages = []
        self.subscribers = {}
        self.services = {}
        self.closed = False
        self.warnings = []
        self.subscriptions = []
        self.publishers = []
        self.nodelay = set()

    def resolve_name(self, name):
        return name

    def Publisher(self, name, typ, queue_size, tcp_nodelay=False):
        if tcp_nodelay:
            self.nodelay.add(name)
        self.publishers.append(name)
        def publish(data):
            if name in self.subscribers:
                self.subscribers[name](SimpleNamespace(data=data))
            self.messages.append((name, data))
        return SimpleNamespace(
            publish=publish, get_num_connections=lambda: int(name in self.subscribers), unregister=lambda: None,
        )

    def Subscriber(self, name, typ, callback, queue_size, tcp_nodelay=False):
        if tcp_nodelay:
            self.nodelay.add(name)
        self.subscriptions.append(name)
        self.subscribers[name] = callback
        return SimpleNamespace(get_num_connections=lambda: int(name in self.publishers),
                               unregister=lambda: self.subscribers.pop(name))

    def Service(self, name, typ, callback):
        self.services[name] = callback
        return SimpleNamespace(shutdown=lambda: self.services.pop(name))

    def on_shutdown(self, callback):
        self.shutdown = callback

    def is_shutdown(self):
        return self.closed

    def logwarn(self, message):
        self.warnings.append(message)


class Clock:
    ns = 10**10

    def monotonic_ns(self):
        return self.ns

    def time_ns(self):
        return self.ns + 10**18

    def monotonic(self):
        return self.ns / 1e9

    def sleep(self, seconds):
        self.ns += round(seconds * 1e9)
