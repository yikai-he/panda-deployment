"""One Lab-v3 expert session. Only an explicit local run command can arm the controller."""
from itertools import chain
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import ros_state_reader as reader
from panda_deployment.control_protocol import ACTION_PREVIEW_TOPIC, HARDWARE_STATE_TOPIC
from panda_deployment.experiment_log import log_execution, print_summary
from panda_deployment.robot_state import STATE_FILE
from panda_deployment.lab_tasks import CONTROL, DYNAMIC_TASKS, LAB_POLICY_IDS, session_grip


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
            and m["gripper_width_m"] == (0. if task == "reach" else .08))


def check_start(graph, state, sender, session, age, task="reach"):
    pubs, subs = map(dict, graph[:2])
    if (not sender or not sender.startswith(f"/{task}_policy_") or pubs.get(ready_topic(task)) != [sender]
            or pubs.get(ACTION_PREVIEW_TOPIC) != [sender] or subs.get(ACTION_PREVIEW_TOPIC) != [CONTROLLER]
            or pubs.get(HARDWARE_STATE_TOPIC) != [CONTROLLER]):
        raise RuntimeError(f"Expected one {task} sender and one controller")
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


def stop_child(proc):
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)


def policy(ros, string, task="reach", *, review=False):
    if review and task != "window_close":
        raise ValueError("Review requires window_close")
    session_grip(task)
    endpoint = "closed" if task == "reach" else "open"
    label = task.upper()
    directory = Path(os.environ["ROS_STATE_DIR"])
    output = ROOT / "outputs" / (task + "_real_" + uuid.uuid4().hex)
    if review:
        output = ROOT / "outputs" / ("window_review_" + uuid.uuid4().hex)
    owned = model = None
    result = {}
    try:
        # A running external Reader owns its own lifetime and IPC lock.
        if not (directory / STATE_FILE).exists() or reader.read_snapshot(directory)["reader_status"] in ("stopped", "exited"):
            owned = subprocess.Popen(["bash", "scripts/start_ros_reader.sh"])
        deadline = time.monotonic() + 15
        while True:
            if owned and owned.poll() is not None:
                raise RuntimeError("Reader startup failed, check existing Reader")
            if (directory / STATE_FILE).exists():
                initial = reader.fresh_controller_snapshot(directory, "disarmed")
                if initial and idle(initial["controller_state"], task):
                    break
            if time.monotonic() > deadline or ros.is_shutdown():
                raise RuntimeError(f"No fresh disarmed/Idle {task} controller with confirmed {endpoint} gripper")
            time.sleep(.05)
        session = initial["controller_state"]["session_id"]
        print(f"{label} output", output, flush=True)
        env = os.environ.copy()
        env["PANDA_PARENT_SUMMARY"] = "1"
        env.pop("PYTHONPATH", None)
        if review:
            # No action publisher, authorization, or ready topic in diagnostic mode.
            subprocess.run([os.environ["REACH_POLICY_PYTHON"], "-B", "scripts/window_review.py",
                            str(output)], env=env, check=True)
            return
        model = subprocess.Popen([os.environ["REACH_POLICY_PYTHON"], "-B", "scripts/lab_task.py", "policy",
                                  "--task", task, "--inference-only",
                                  "--visualize", "--checkpoint", f"experts/{task}/best.pt",
                                  "--output", str(output)], env=env)
        setup = output / "setup.json"
        deadline = time.monotonic() + 300
        while not setup.is_file():
            if time.monotonic() >= deadline:
                raise RuntimeError("Policy setup timed out")
            if model.poll() is not None or ros.is_shutdown():
                raise RuntimeError(f"Policy exited before setup. Inspect {output}/frames.jsonl")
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

        log = output / "frames.jsonl"

        def wait_task(endpoints):
            # Drain idle records continuously. Never replay a backlog after a long wait.
            last_ready = None

            def observe(row):
                nonlocal last_ready
                last_ready = row.get("acquisition_monotonic_ns") if row.get("scheduler") == "setup_ready" else None

            rows = reader.live_policy_rows(log, latest=True, on_record=observe)
            next(rows)
            ready = None
            try:
                while not ros.is_shutdown():
                    if model.poll() is not None or any(e.get_num_connections() != 1 for e in endpoints):
                        raise RuntimeError("Policy or ROS connection lost")
                    snap = reader.fresh_controller_snapshot(directory, "disarmed", "armed")
                    if not snap or snap["session_id"] != initial["session_id"]:
                        raise RuntimeError("Stale or changed Reader")
                    state = snap["controller_state"]
                    if state["session_id"] != session:
                        raise RuntimeError("Controller session changed")
                    if ready is not None and state["controller_status"] == "armed":
                        return snap, rows
                    if not idle(state, task):
                        raise RuntimeError("Unexpected state before start")
                    decision = next(rows)
                    if decision:
                        # The controller may have armed between the state and log reads.
                        snap = reader.fresh_controller_snapshot(directory, "armed")
                        if (ready is None or not snap or snap["session_id"] != initial["session_id"]
                                or snap["controller_state"]["session_id"] != session):
                            raise RuntimeError("Unexpected decision before start")
                        return snap, chain([decision], rows)
                    if last_ready is None or not 0 <= time.monotonic_ns() - last_ready <= 200_000_000:
                        if ready is not None:
                            ready.unregister()
                            ready = None
                            print(f"{label} paused. Waiting for fresh aligned tracking.", flush=True)
                    else:
                        if ready is None:
                            ready = ros.Publisher(ready_topic(task), string, queue_size=1)
                            if "placement" in data:
                                print(data["placement"]["message"], flush=True)
                            print(f"{label} READY. Check", output / "setup.png",
                                  f"then on Opti: {command(task)} run --reviewed-home", flush=True)
                        ready.publish(session)
                    time.sleep(.02)
                raise RuntimeError("ROS shut down before start")
            finally:
                if ready is not None:
                    ready.unregister()

        def send(record):
            return reader.send_action_preview(ros, string, directory, live_log=log, execute_xyz=True,
                                              task=True, record=record, wait_task=wait_task)
        result = log_execution(log, send)
        print(json.dumps(result, indent=2), flush=True)
        exit_code = model.wait(timeout=15)
        if exit_code or result.get("episode_outcome") not in ("horizon", "success"):
            raise SystemExit(1)  # The final summary below reports the actual stop reason.
    finally:
        try:
            stop_child(model)
        finally:
            stop_child(owned)
            if model is not None:
                print_summary(output, result)


if __name__ == "__main__":
    import rospy
    from std_msgs.msg import String
    mode, *tasks = sys.argv[1:]
    task = tasks[0] if tasks else "reach"
    if len(tasks) > 1 or task not in ("reach", *DYNAMIC_TASKS):
        raise SystemExit("Unknown expert task")
    rospy.init_node(task + "_" + mode, anonymous=True, disable_rostime=True, disable_signals=True)
    try:
        if mode == "review":
            policy(rospy, String, task, review=True)
        else:
            {"policy": policy, "run": run}[mode](rospy, String, task)
    finally:
        rospy.signal_shutdown(f"{task} session ended")
