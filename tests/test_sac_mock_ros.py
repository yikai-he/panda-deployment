import ast
import sys
import threading
import time
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from panda_deployment.control_protocol import RobotCommand, RobotState, decode, encode
from panda_deployment.robot_state import LatestStateWriter, read_snapshot
from panda_deployment.sac_mock_bridge import forward_candidate, run_bridge
from panda_deployment.sac_mock_ros import MOCK_LIMITS, MOCK_XYZ, mock_measurement, mock_topics, run_controller
from scripts import deploy_sac_mock_catkin, ros_state_reader, sac_mock_probe

ROOT = Path(__file__).resolve().parents[1]
NS = "/panda_sac_mock/test"


class MockGraph:
    def __init__(self):
        self.lock = threading.Lock()
        self.subscribers = {}
        self.publishers = {}
        self.topics = set()

    def node(self):
        graph = self
        stopped = threading.Event()
        hooks = []

        def publisher(topic, _message_type, **_kwargs):
            with graph.lock:
                graph.topics.add(topic)
                graph.publishers[topic] = graph.publishers.get(topic, 0) + 1

            def publish(data):
                with graph.lock:
                    callbacks = list(graph.subscribers.get(topic, ()))
                for callback in callbacks:
                    callback(SimpleNamespace(data=data))

            def connections():
                with graph.lock:
                    return len(graph.subscribers.get(topic, ()))

            def unregister():
                with graph.lock:
                    graph.publishers[topic] -= 1

            return SimpleNamespace(publish=publish, get_num_connections=connections, unregister=unregister)

        def subscriber(topic, _type, callback, **_kwargs):
            with graph.lock:
                graph.topics.add(topic)
                graph.subscribers.setdefault(topic, []).append(callback)

            def unregister():
                with graph.lock:
                    graph.subscribers[topic].remove(callback)

            def connections():
                with graph.lock:
                    return graph.publishers.get(topic, 0)

            return SimpleNamespace(unregister=unregister, get_num_connections=connections)

        def shutdown():
            stopped.set()
            for callback in hooks:
                callback()

        return SimpleNamespace(Publisher=publisher, Subscriber=subscriber, resolve_name=lambda name: name,
                               init_node=lambda *_args, **_kwargs: None, on_shutdown=hooks.append,
                               is_shutdown=stopped.is_set, shutdown=shutdown, logwarn=lambda *_args: None)


@contextmanager
def worker(node, target, *args, **kwargs):
    exceptions = []

    def run():
        try:
            target(*args, **kwargs)
        except Exception as exc:
            exceptions.append(exc)

    thread = threading.Thread(target=run)
    thread.start()
    try:
        yield
    finally:
        node.shutdown()
        thread.join(3)
        assert not thread.is_alive()
        assert not exceptions


def test_full_duplex_ipc_reader_bridge_and_closed_loop_mock(tmp_path, monkeypatch):
    tmp_path.chmod(0o700)
    graph = MockGraph()
    controller, reader, bridge = (graph.node() for _ in range(3))
    std_msgs = ModuleType("std_msgs")
    messages = ModuleType("std_msgs.msg")
    messages.String = messages.Float32MultiArray = object
    monkeypatch.setitem(sys.modules, "rospy", reader)
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", messages)
    with worker(controller, run_controller, controller, object, NS, True):
        with worker(reader, ros_state_reader.run_reader, tmp_path, NS):
            with worker(bridge, run_bridge, bridge, object, tmp_path, NS):
                def ready():
                    try:
                        return decode(read_snapshot(tmp_path, topic=mock_topics(NS)[0])["controller_state"])
                    except (FileNotFoundError, ValueError):
                        return None

                initial = sac_mock_probe.wait_for(ready, 2, "initial state")
                assert initial.controller_status == "disarmed"
                report = sac_mock_probe.run_probe(tmp_path, NS)
    assert report["receipt"]["accepted"] is True
    assert report["receipt"]["motion_completion"] == "not_reported"
    assert report["candidate"]["execution_disabled"] is True
    assert report["synthetic_feedback"]["measurement"]["ee_position_base_m"] == pytest.approx((0.002, 0.6, 0.2))
    assert report["safety_status"]["fault_reason"] == "command_watchdog_timeout"
    assert graph.topics == set(mock_topics(NS))


def test_mock_rejects_bad_session_expiry_and_latches_error_under_lag():
    graph = MockGraph()
    controller, client = graph.node(), graph.node()
    state_topic, command_topic, receipt_topic = mock_topics(NS)
    states, receipts = [], []
    client.Subscriber(state_topic, object, lambda msg: states.append(decode(msg.data)))
    client.Subscriber(receipt_topic, object, lambda msg: receipts.append(decode(msg.data)))
    publisher = client.Publisher(command_topic, object)
    with worker(controller, run_controller, controller, object, NS, True, follow_targets=False):
        initial = sac_mock_probe.wait_for(lambda: states[-1] if states else None, 2, "initial state")

        def send(sequence, x=0.008, session=initial.session_id, offset=0):
            sent = RobotCommand(session, sequence, time.time_ns() - offset, MOCK_LIMITS.max_command_validity_ns,
                                (x, 0.6, 0.2), (0, 0, 0, 1))
            count = len(receipts)
            publisher.publish(encode(sent))
            return sac_mock_probe.wait_for(lambda: receipts[-1] if len(receipts) > count else None, 2, "receipt")

        assert send(1, session="different-session").reason == "session_mismatch"
        expired = send(1, offset=1_000_000_000)
        assert expired.reason == "expired_or_future_command" and expired.controller_status == "disarmed"
        for i in range(1, 7):
            assert send(i + 1, x=i * 0.008).accepted
            time.sleep(0.055)
        assert send(7, x=0.048).reason == "duplicate_or_out_of_order_command"
        fault = send(8, x=0.056)
        assert fault.reason == "tracking_error_limit" and fault.controller_status == "fault"
        retry = send(9)
        assert not retry.accepted and retry.reason == "tracking_error_limit"
        assert states[-1].measurement.ee_position_base_m == pytest.approx(MOCK_XYZ)


def test_read_only_default_and_no_remap():
    graph = MockGraph()
    controller, client = graph.node(), graph.node()
    state_topic, command_topic, receipt_topic = mock_topics(NS)
    states, receipts = [], []
    client.Subscriber(state_topic, object, lambda msg: states.append(decode(msg.data)))
    client.Subscriber(receipt_topic, object, lambda msg: receipts.append(decode(msg.data)))
    out = client.Publisher(command_topic, object)
    with worker(controller, run_controller, controller, object, NS, False):
        state = sac_mock_probe.wait_for(lambda: states[-1] if states else None, 2, "state")
        out.publish(encode(RobotCommand(state.session_id, 1, time.time_ns(), 200_000_000, MOCK_XYZ, (0, 0, 0, 1))))
        receipt = sac_mock_probe.wait_for(lambda: receipts[-1] if receipts else None, 2, "receipt")
        assert not receipt.accepted and receipt.reason == "controller_disarmed"
    bad_node = graph.node()
    bad_node.resolve_name = lambda _name: "/unexpected_topic"
    with pytest.raises(ValueError, match="cannot be remapped"):
        run_controller(bad_node, object, NS, False)
    for bad in ("/robot_cur_pose", "/panda_sac_mock/../old", "/panda_sac_mock_extra", ""):
        with pytest.raises(ValueError, match="namespace"):
            mock_topics(bad)


def test_bridge_rejects_stale_and_wrong_session_without_publishing(tmp_path):
    tmp_path.chmod(0o700)
    state_topic = mock_topics(NS)[0]
    stamp = time.time_ns()
    writes = []
    with LatestStateWriter(tmp_path, topic=state_topic) as reader:
        reader.receive(encode(RobotState("current", 1, stamp, "disarmed", True, mock_measurement(stamp))))
        for session, timestamp, reason in (("old", stamp, "different"), ("current", stamp - 10**9, "expired")):
            command = RobotCommand(session, 1, timestamp, 100_000_000, MOCK_XYZ, (0, 0, 0, 1))
            with pytest.raises(ValueError, match=reason):
                forward_candidate(tmp_path, state_topic, encode(command), writes.append)
    assert not writes


def test_extreme_finite_target_still_produces_a_serializable_fault_receipt():
    from panda_deployment.panda_controller import MockRobotBackend, PandaController
    from panda_deployment.sac_mock_ros import command_receipt

    now, mono = time.time_ns(), time.monotonic_ns()
    with PandaController(MockRobotBackend(mock_measurement(now)), MOCK_LIMITS) as controller:
        command = RobotCommand(controller.session_id, 1, now, 100_000_000, (1.7e308,) * 3, (0, 0, 0, 1))
        receipt = command_receipt(controller, encode(command), now_ns=now, monotonic_ns=mono, enable_mock=True)
        assert decode(encode(receipt)) == receipt
        assert receipt.controller_status == "fault" and receipt.reason == "target_outside_workspace"


def test_mock_and_legacy_snapshots_can_coexist(tmp_path):
    tmp_path.chmod(0o700)
    topic = mock_topics(NS)[0]
    stamp = time.time_ns()
    with LatestStateWriter(tmp_path) as legacy, LatestStateWriter(tmp_path, topic=topic) as mock:
        legacy.receive([0, 0, 0, 0, 0, 0, 0.04])
        one = RobotState("one", 1, stamp, "disarmed", True, mock_measurement(stamp))
        mock.receive(encode(one))
        snap = read_snapshot(tmp_path, topic=topic)
        assert snap["raw_pose7"] is None and decode(snap["controller_state"]) == one
        assert read_snapshot(tmp_path)["raw_pose7"][-1] == 0.04
        mock.receive(encode(one))
        assert "out-of-order" in read_snapshot(tmp_path, topic=topic)["message_error"]
        two = RobotState("two", 1, stamp, "disarmed", True, mock_measurement(stamp))
        mock.receive(encode(two))
        mock.receive(encode(one))
        assert "retired" in read_snapshot(tmp_path, topic=topic)["message_error"]


@pytest.mark.parametrize("filename", [
    "src/panda_deployment/control_protocol.py", "src/panda_deployment/panda_controller.py",
    "src/panda_deployment/robot_state.py", "src/panda_deployment/sac_mock_ros.py",
    "src/panda_deployment/sac_mock_bridge.py", "scripts/panda_sac_controller_yikai.py",
    "scripts/ros_sac_command_bridge.py", "scripts/ros_state_reader.py", "scripts/deploy_sac_mock_catkin.py",
])
def test_system_noetic_python38_grammar(filename):
    ast.parse((ROOT / filename).read_bytes(), filename=filename, feature_version=(3, 8))


@pytest.fixture
def workspace(tmp_path, monkeypatch):
    pkg = tmp_path / "src" / "teng_arduino"
    for directory in ("scripts", "launch"):
        (pkg / directory).mkdir(parents=True)
    (pkg / "package.xml").write_text("<package />")
    monkeypatch.setattr(deploy_sac_mock_catkin, "check_noetic", lambda p: None)
    return tmp_path, pkg


def test_catkin_preview_apply_backup_and_only_owned_files(workspace):
    root, pkg = workspace
    args = ["--workspace", str(root)]
    script = pkg / "scripts" / "panda_sac_controller_yikai.py"
    launch = pkg / "launch" / "panda_sac_controller_yikai.launch"
    neighbor = pkg / "scripts" / "other_controller.py"
    neighbor.write_text("# existing\n")
    assert deploy_sac_mock_catkin.main(args) == 0 and not script.exists() and not launch.exists()
    assert deploy_sac_mock_catkin.main(args + ["--apply"]) == 0
    assert script.stat().st_mode & 0o111 and not launch.stat().st_mode & 0o111
    data = ET.parse(launch).getroot()
    assert data.find("./arg[@name='enable_mock']").attrib["default"] == "false"
    old = script.read_bytes() + b"# earlier owned version\n"
    script.write_bytes(old)
    assert deploy_sac_mock_catkin.main(args + ["--apply"]) == 0
    backup, = script.parent.glob("." + script.name + ".backup-*")
    assert backup.read_bytes() == old
    assert neighbor.read_text() == "# existing\n"


def test_catkin_refuses_unknown_target_before_any_write(workspace):
    root, pkg = workspace
    launch = pkg / "launch" / "panda_sac_controller_yikai.launch"
    launch.write_text("<launch />")
    assert deploy_sac_mock_catkin.main(["--workspace", str(root), "--apply"]) == 1
    assert not list((pkg / "scripts").iterdir()) and launch.read_text() == "<launch />"
