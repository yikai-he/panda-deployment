"""One Lab-v3 session with manual or single-use local authorization."""
from collections import deque
from contextlib import ExitStack, suppress
import fcntl
from itertools import chain
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import ros_state_reader as reader
from panda_deployment.controller_ipc import grant_message
from panda_deployment.control_protocol import ACTION_PREVIEW_TOPIC, HARDWARE_STATE_TOPIC, THRESHOLD_TOPIC
from panda_deployment.experiment_log import log_execution, matching_report, print_summary
from panda_deployment.robot_state import STATE_FILE, XYZ_SOCKET, private_directory
from panda_deployment.lab_tasks import (
    CONTROL, DYNAMIC_TASKS, HOME_TASKS, LAB_POLICY_IDS, WINDOW_TASKS, bundled_checkpoint, session_grip,
)


def ready_topic(task):
    return f"/panda_hardware/{task}_ready"


def command(task):
    return "./scripts/reach" if task == "reach" else f"./scripts/lab {task}"


READY = ready_topic("reach")
CONTROLLER = "/panda_hardware_controller"
STEPS = CONTROL["horizon"]


def idle(state, task="reach"):
    m = state["measurement"]
    return (state["controller_status"] == "disarmed" and state["valid"] and not state["fault_reason"]
            and m["valid"] and m["robot_mode"] == "Idle"
            and state.get("start_policy") == LAB_POLICY_IDS[task]
            and m["gripper_width_m"] == (.08 if task in DYNAMIC_TASKS else 0.))


def require_node(nodes, topic, expected, role="publisher"):
    actual = nodes.get(topic, [])
    if actual != [expected]:
        raise RuntimeError(f"{topic} expected {role} {expected}, got {len(actual)} {actual}")


def check_policy_topics(pubs, subs, sender, task):
    require_node(pubs, ready_topic(task), sender)
    require_node(pubs, ACTION_PREVIEW_TOPIC, sender)
    require_node(subs, ACTION_PREVIEW_TOPIC, CONTROLLER, "subscriber")


def check_start(graph, state, sender, session, age, task="reach"):
    """Manual start has no preceding controller-state polling loop."""
    pubs, subs = map(dict, graph[:2])
    if not sender or not sender.startswith(f"/{task}_policy_"):
        raise RuntimeError(f"Unexpected {task} READY sender {sender!r}")
    require_node(pubs, HARDWARE_STATE_TOPIC, CONTROLLER)
    check_policy_topics(pubs, subs, sender, task)
    if not idle(state, task) or session != state["session_id"] or not 0 <= age <= .1:
        raise RuntimeError("Expected fresh disarmed/Idle state from the current session")


def graph(ros):
    code, message, result = ros.get_master().getSystemState()
    if code != 1:
        raise RuntimeError(message)
    return result


def run(ros, string, task="reach"):
    speed, force = session_grip(task)
    topic = ready_topic(task)
    # No queued start: refuse immediately if the live sender has not registered.
    if not dict(graph(ros)[0]).get(topic):
        raise RuntimeError(f"Wait for {task.upper()} READY on the GPU")
    msg = ros.wait_for_message(topic, string, timeout=2.)
    sender = msg._connection_header.get("callerid")
    wire = ros.wait_for_message(HARDWARE_STATE_TOPIC, string, timeout=2.)
    state = json.loads(wire.data)["payload"]
    check_start(graph(ros), state, sender, msg.data, (time.time_ns()-state["timestamp_ns"])/1e9, task)
    print(f"Starting one {task} episode (up to {STEPS} steps). Software stop: {command(task)} stop", flush=True)
    subprocess.run([sys.executable, "-B", "scripts/panda_hardware_controller.py",
                    "xyz-access", "--authorize-task", str(STEPS), str(speed), str(force)], check=True)


def wait_ready(ros, string, task, *, grant=None, controller=None):
    """Pin one controller and one new policy. Never reuse a recovered READY."""
    states, signals = deque(maxlen=32), deque(maxlen=1)
    session = sender = None
    waiting = False
    latest = first = previous = None
    state_sub = ros.Subscriber(HARDWARE_STATE_TOPIC, string, states.append, queue_size=8)
    signal_sub = ros.Subscriber(ready_topic(task) + "_once", string, lambda m: signals.append((time.monotonic(), m)),
                                queue_size=1)
    try:
        startup = time.monotonic() + (15 if controller is not None else 2)
        while not ros.is_shutdown():
            if controller is not None and controller.poll() is not None:
                raise RuntimeError("Controller exited before READY")
            if not states and latest is None:
                if time.monotonic() >= startup:
                    raise RuntimeError(f"No {task} controller state")
                time.sleep(.01)
                continue
            current = graph(ros)
            pubs = dict(current[0])
            owners = pubs.get(ready_topic(task) + "_once", [])
            require_node(pubs, HARDWARE_STATE_TOPIC, CONTROLLER)
            if not waiting:
                if owners or pubs.get(ACTION_PREVIEW_TOPIC) or pubs.get(ready_topic(task)):
                    raise RuntimeError(f"Start this waiter before a new {task} policy")
            while states:
                wire = states.popleft()
                latest = json.loads(wire.data)["payload"]
                if session is None:
                    session = latest["session_id"]
                if (wire._connection_header.get("callerid") != CONTROLLER
                        or not session or latest["session_id"] != session):
                    raise RuntimeError("Controller session changed")
                # The controller advertises start_policy only after initial gripper feedback.
                if (controller is not None and not waiting and not latest.get("start_policy")
                        and latest["controller_status"] == "disarmed" and latest["valid"]
                        and not latest["fault_reason"] and latest["measurement"]["robot_mode"] == "Idle"
                        and time.monotonic() < startup):
                    latest = None
                    continue
                if not idle(latest, task):
                    raise RuntimeError(f"{task} controller changed or no longer ready")
            if latest is None:
                continue
            age = (time.time_ns() - latest["timestamp_ns"]) / 1e9
            if not 0 <= age <= .1:
                raise RuntimeError(f"Stale {task} controller")
            if not waiting:
                waiting = True
                mode = "PREVIEW ONLY" if grant is None else "LIVE: one automatic start on READY"
                if grant is not None:
                    print(f"WARNING: {task} can start automatically outside training placement ranges.", flush=True)
                print(f"Waiting for a new {task} policy. {mode}. No wait timeout. Ctrl+C cancels.", flush=True)
            if sender is None and owners:
                sender = owners[0]
            if sender and (owners != [sender] or not sender.startswith(f"/{task}_policy_")):
                raise RuntimeError(f"{ready_topic(task)}_once expected one /{task}_policy_ publisher "
                                   f"({sender}), got {len(owners)} {owners}")
            # Measure continuity at receipt, not after graph polling and scheduling.
            signal = signals.popleft() if signals else None
            now = time.monotonic()
            received = signal[0] if signal else now
            if first is not None:
                if not signal:
                    require_node(pubs, ready_topic(task), sender)
                if not 0 <= received - previous <= .15:
                    raise RuntimeError(f"{task} READY lost (gap {(received - previous)*1000:.1f} ms)")
            if signal:
                msg = signal[1]
                if not 0 <= now - received <= .1:
                    raise RuntimeError(f"Stale {task} READY")
                header = msg._connection_header
                # Echo the controller clock to reject delayed GPU messages without
                # comparing the clocks of the two PCs.
                echoed, _, stamp = msg.data.partition(" ")
                if (not sender or header.get("callerid") != sender or header.get("latching") == "1"
                        or echoed != session or not stamp.isdecimal()
                        or not 0 <= time.time_ns() - int(stamp) <= 200_000_000):
                    raise RuntimeError(f"Invalid, stale or cancelled {task} READY")
                previous = received
                # Every state in this poll was validated above, including the latest.
                check_policy_topics(pubs, dict(current[1]), sender, task)
                if first is None:
                    first = received
                elif received - first >= .1 and not ros.is_shutdown():
                    if grant is not None:
                        grant()
                    return
            time.sleep(.05)
        raise RuntimeError(f"ROS stopped while waiting for {task} READY")
    finally:
        signal_sub.unregister()
        state_sub.unregister()


def run_once(ros, string, task, *, preview, controller=None):
    speed, force = session_grip(task)
    private_directory(XYZ_SOCKET.parent)
    with (XYZ_SOCKET.parent / "panda-task-once.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if preview:
            wait_ready(ros, string, task, controller=controller)
            print(f"{task} READY preview passed. No authorization sent.")
            return
        if not sys.stdin.isatty() or os.tcgetpgrp(0) != os.getpgrp():
            raise RuntimeError("Use a foreground Opti terminal")
        # A connected datagram cannot deliver this grant to a replacement controller.
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
            channel.setblocking(False)
            if controller is not None:
                deadline = time.monotonic() + 15
                while not XYZ_SOCKET.exists():
                    if controller.poll() is not None or ros.is_shutdown() or time.monotonic() >= deadline:
                        raise RuntimeError("Controller socket unavailable")
                    time.sleep(.05)
            channel.connect(str(XYZ_SOCKET))
            print(f"LIVE: first {task} READY will start one episode automatically.", flush=True)

            def grant():
                if controller is not None and controller.poll() is not None:
                    raise RuntimeError("Controller exited before grant")
                if ros.is_shutdown() or os.tcgetpgrp(0) != os.getpgrp():
                    raise RuntimeError("Lost foreground terminal or ROS")
                channel.send(grant_message(time.monotonic_ns(), (STEPS, speed, force)))
                print(f"One {task} authorization sent. Software stop: ./scripts/lab {task} stop", flush=True)

            wait_ready(ros, string, task, grant=grant, controller=controller)


def launch_when_ready(launch, task, *, preview):
    """Own roslaunch in the foreground. Never leave a detached waiter or re-arm."""
    import rospy
    from std_msgs.msg import String

    rospy.init_node(task + "_controller_once", anonymous=True, disable_rostime=True, disable_signals=True)
    controller = None
    try:
        pubs = dict(graph(rospy)[0])
        if XYZ_SOCKET.exists() or any(pubs.get(topic) for topic in (
                HARDWARE_STATE_TOPIC, ACTION_PREVIEW_TOPIC, ready_topic(task), ready_topic(task) + "_once")):
            raise RuntimeError("Exit the previous controller and policy before automatic startup")
        controller = subprocess.Popen(launch, cwd=ROOT)
        run_once(rospy, String, task, preview=preview, controller=controller)
        if not preview:
            print("Automatic grant sent. This controller will not automatically re-arm.", flush=True)
        return controller.wait()
    finally:
        if controller is not None and controller.poll() is None:
            controller.send_signal(signal.SIGINT)
            controller.wait()
        rospy.signal_shutdown("Controller session ended")


def stop_child(proc):
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)


def auto_eligible(task, data):
    goal = data.get("goal_base_m")
    if (data.get("task") != task or data.get("setup_valid") is not True or data.get("goal_source") != "auto"
            or not isinstance(goal, list) or len(goal) != 3
            or not all(type(v) in (int, float) and math.isfinite(v) for v in goal)):
        return False
    placement = data.get("placement", {})
    if task == "button":
        # A measured out-of-distribution pose is reportable. Missing checks still block startup.
        return (type(placement.get("in_training_range")) is bool
                and placement.get("goal_in_target_workspace") is True)
    if task == "push_cuboid":
        return type(placement.get("in_training_range")) is bool
    if task in WINDOW_TASKS:
        return type(placement.get("in_training_range")) is bool and placement.get("issues") == []
    return task in ("reach", "hammer")


def policy_output(task, trial=None, *, review=False):
    parent = ROOT / "outputs"
    if review:
        if task not in WINDOW_TASKS or trial is not None:
            raise ValueError("Review requires a window task without --trial")
        return parent / ("window_review_" + uuid.uuid4().hex)
    if trial is not None:
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,79}", trial):
            raise ValueError("--trial requires a name of 1-80 characters starting with a letter or digit")
        parent = parent / "trials" / task / trial
        if parent.resolve() != (ROOT / "outputs").resolve() / "trials" / task / trial:
            raise ValueError("Trial directories cannot be symlinks")
    return parent / (task + "_real_" + uuid.uuid4().hex)


def _wait_for_idle(ros, task, directory, owned):
    endpoint = "open" if task in DYNAMIC_TASKS else "closed"
    deadline = time.monotonic() + 15
    while True:
        if owned and owned.poll() is not None:
            raise RuntimeError("Reader startup failed, check existing Reader")
        if (directory / STATE_FILE).exists():
            initial = reader.fresh_controller_snapshot(directory, "disarmed")
            if initial and idle(initial["controller_state"], task):
                return initial
        if time.monotonic() > deadline or ros.is_shutdown():
            raise RuntimeError(f"No fresh disarmed/Idle {task} controller with confirmed {endpoint} gripper")
        time.sleep(.05)


def _wait_for_setup(ros, task, directory, initial, model, output):
    session = initial["controller_state"]["session_id"]
    setup = output / "setup.json"
    deadline = time.monotonic() + 300
    while not setup.is_file():
        if time.monotonic() >= deadline:
            raise RuntimeError("Policy setup timed out")
        code = model.poll()
        if code is not None:
            raise RuntimeError(f"Policy exited before setup (code {code}). Inspect {output}/frames.jsonl")
        if ros.is_shutdown():
            raise RuntimeError("ROS shut down during policy setup")
        snap = reader.fresh_controller_snapshot(directory, "disarmed")
        if (not snap or snap["session_id"] != initial["session_id"]
                or snap["controller_state"]["session_id"] != session
                or not idle(snap["controller_state"], task)):
            raise RuntimeError("Robot session lost or no longer disarmed/Idle during setup")
        time.sleep(.1)
    data = json.loads(setup.read_text())
    if data.get("setup_valid") is not True or data["task"] != task:
        raise RuntimeError(f"Invalid {task} setup")
    if dict(graph(ros)[0]).get(ACTION_PREVIEW_TOPIC):
        raise RuntimeError("Another action sender is running")
    return data


class _PolicyReady:
    """One automatic offer per session. Manual READY may return after tracking recovers."""

    def __init__(self, ros, string, task, directory, output):
        self.directory, self.output = directory, output
        self.ros, self.string, self.task = ros, string, task
        self.label = task.upper()
        self.once = ros.Publisher(ready_topic(task) + "_once", string, queue_size=1)
        self.manual = self.last_ready = self.boundary = None
        self.auto_pending = self.withdrawn = False

    def close_once(self):
        if self.once is not None:
            self.once.unregister()
            self.once = None

    def cancel_once(self, reason):
        if self.once is None:
            return
        self.close_once()
        message = f"{self.label} automatic start cancelled ({reason})."
        if self.auto_pending:
            raise RuntimeError(message + " Start a new session.")
        print(message, flush=True)

    def observe(self, row):
        scheduler = row.get("scheduler")
        if self.manual is not None and scheduler == "arm_transition":
            # Never refresh READY or send an action from a mixed-state frame.
            self.boundary = row["task_start_sequence"]
            if (type(self.boundary) is not int or self.last_ready is None
                    or not 0 <= time.monotonic_ns() - self.last_ready <= 200_000_000):
                raise RuntimeError("Authorization transition without fresh READY")
            return
        self.last_ready = row.get("acquisition_monotonic_ns") if scheduler == "setup_ready" else None
        # A later valid row in the same read must not hide a loss.
        if self.manual is not None and self.last_ready is None and not row.get("policy"):
            self.withdrawn = True
            self.cancel_once(scheduler)

    def publish(self, state, eligible, data):
        if self.manual is None:
            self.manual = self.ros.Publisher(ready_topic(self.task), self.string, queue_size=1)
            if "placement" in data:
                print(data["placement"]["message"], flush=True)
            if self.once is not None and eligible:
                print(f"{self.label} READY. The default Opti controller can start motion now.", flush=True)
            else:
                print(f"{self.label} manual mode only. Automatic start unavailable.", flush=True)
            print("Setup image:", self.output / "setup.png", flush=True)
        self.manual.publish(state["session_id"])
        if self.once is not None:
            # A connected one-shot waiter may already have sent its grant.
            self.auto_pending = self.auto_pending or (eligible and bool(self.once.get_num_connections()))
            self.once.publish(f"{state['session_id']} {state['timestamp_ns']}" if eligible else "cancel")

    def wait(self, endpoints, initial, model, data, eligible):
        session = initial["controller_state"]["session_id"]
        # Drain idle records continuously. Never replay a backlog after a long wait.
        rows = reader.live_policy_rows(self.output / "frames.jsonl", latest=True, on_record=self.observe)
        next(rows)
        try:
            while not self.ros.is_shutdown():
                code = model.poll()
                if code is not None:
                    raise RuntimeError(f"Policy exited before start (code {code})")
                issue = reader.connection_issue(endpoints)
                if issue:
                    raise RuntimeError(f"{issue} before start")
                snap = reader.fresh_controller_snapshot(self.directory, "disarmed", "armed")
                if not snap or snap["session_id"] != initial["session_id"]:
                    raise RuntimeError("Stale or changed Reader")
                state = snap["controller_state"]
                if state["session_id"] != session:
                    raise RuntimeError("Controller session changed")
                armed = state["controller_status"] == "armed"
                if not armed and not idle(state, self.task):
                    raise RuntimeError("Unexpected state before start")
                # Drain invalidations even when armed arrives before this poll.
                self.withdrawn = False
                decision = next(rows)
                age = time.monotonic_ns() - self.last_ready if self.last_ready is not None else None
                fresh = age is not None and 0 <= age <= 200_000_000
                if armed or decision or self.boundary is not None:
                    if self.manual is None or self.withdrawn or (not decision and not fresh):
                        raise RuntimeError("Authorization arrived without READY or after READY was withdrawn")
                    if not armed or self.boundary is not None:
                        snap = reader.fresh_controller_snapshot(self.directory, "armed")
                        if (not snap or snap["session_id"] != initial["session_id"]
                                or snap["controller_state"]["session_id"] != session):
                            raise RuntimeError("Unexpected decision before start")
                        state = snap["controller_state"]
                        if self.boundary is not None and (
                                state.get("task_start_sequence") != self.boundary or state.get("task_steps") != 0):
                            raise RuntimeError("Controller grant changed during authorization transition")
                    return snap, chain([decision], rows) if decision else rows
                if fresh:
                    self.publish(state, eligible, data)
                elif self.manual is not None:
                    self.cancel_once("no READY" if age is None else f"frame age {age / 1e6:.1f} ms")
                    self.manual.unregister()
                    self.manual = None
                    print(f"{self.label} paused. Waiting for fresh aligned tracking.", flush=True)
                time.sleep(.02)
            raise RuntimeError("ROS shut down before start")
        finally:
            if self.manual is not None:
                self.manual.unregister()
                self.manual = None


def policy(ros, string, task="reach", *, review=False, trial=None):
    output = policy_output(task, trial, review=review)
    session_grip(task)
    directory = Path(os.environ["ROS_STATE_DIR"])
    owned = model = ready = reports = None
    messages = deque(maxlen=4)
    result = {}
    try:
        if not review:
            print(f"LIVE: {task} policy can trigger motion on READY. Check the Opti startup mode.", flush=True)
            ready = _PolicyReady(ros, string, task, directory, output)
        with suppress(Exception):
            reports = ros.Subscriber(THRESHOLD_TOPIC, string, lambda msg: messages.append(msg.data), queue_size=4)
        # A running external Reader owns its own lifetime and IPC lock.
        if not (directory / STATE_FILE).exists() or reader.read_snapshot(directory)["reader_status"] in ("stopped", "exited"):
            owned = subprocess.Popen(["bash", "scripts/start_ros_reader.sh"])
        initial = _wait_for_idle(ros, task, directory, owned)
        print(f"{task.upper()} output", output, flush=True)
        env = os.environ.copy()
        env["PANDA_PARENT_SUMMARY"] = "1"
        env.pop("PYTHONPATH", None)
        python = [env["REACH_POLICY_PYTHON"], "-B"]
        if review:
            # No action publisher, authorization, or ready topic in diagnostic mode.
            subprocess.run([*python, "scripts/window_review.py",
                            str(output), "--task", task], env=env, check=True)
            return
        model = subprocess.Popen([*python, "scripts/lab_task.py", "policy",
                                  "--task", task, "--inference-only",
                                  "--visualize", "--checkpoint", str(bundled_checkpoint(task)),
                                  "--output", str(output)], env=env)
        data = _wait_for_setup(ros, task, directory, initial, model, output)
        eligible = auto_eligible(task, data)
        log = output / "frames.jsonl"

        def wait_task(endpoints):
            return ready.wait(endpoints, initial, model, data, eligible)

        def send(record):
            return reader.send_action_preview(ros, string, directory, execute_task_log=log,
                                              record=record, wait_task=wait_task)
        result = log_execution(log, send)
        print(json.dumps(result, indent=2), flush=True)
        exit_code = model.wait(timeout=15)
        if exit_code or result.get("episode_outcome") not in ("horizon", "success"):
            raise SystemExit(1)  # The final summary below reports the actual stop reason.
    finally:
        # Cleanup must still reach the owned Reader if publisher or model shutdown fails.
        try:
            with ExitStack() as children:
                children.callback(stop_child, owned)
                children.callback(stop_child, model)
                if ready is not None:
                    ready.close_once()
        finally:
            report = None
            if reports is not None:
                with suppress(Exception):
                    report = matching_report(messages, result.get("motion_result") or {})
                with suppress(Exception):
                    reports.unregister()
            if model is not None:
                print_summary(output, result, report)


if __name__ == "__main__":
    import rospy
    from std_msgs.msg import String
    mode, *tasks = sys.argv[1:]
    trial = None
    if mode == "policy" and len(tasks) == 3 and tasks[1] == "--trial":
        trial = tasks[2]
        tasks = tasks[:1]
    task = tasks[0] if tasks else "reach"
    if len(tasks) > 1 or task not in HOME_TASKS:
        raise SystemExit("Unknown expert task")
    rospy.init_node(task + "_" + mode, anonymous=True, disable_rostime=True, disable_signals=True)
    try:
        if mode in ("preview_ready", "run_when_ready"):
            run_once(rospy, String, task, preview=mode == "preview_ready")
        elif mode in ("policy", "review"):
            policy(rospy, String, task, review=mode == "review", trial=trial)
        elif mode == "run":
            run(rospy, String, task)
        else:
            raise SystemExit("Unknown session mode")
    finally:
        rospy.signal_shutdown(f"{task} session ended")
