"""One Reach session. Only an explicit local run command can arm the controller."""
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

READY = "/panda_hardware/reach_ready"
CONTROLLER = "/panda_hardware_controller"
STEPS = 200


def idle(state):
    m = state["measurement"]
    return (state["controller_status"] == "disarmed" and state["valid"] and not state["fault_reason"]
            and m["valid"] and m["robot_mode"] == "Idle" and m["gripper_width_m"] == 0.)


def check_start(graph, state, sender, session, age):
    pubs, subs = map(dict, graph[:2])
    if (not sender or not sender.startswith("/reach_policy_") or pubs.get(READY) != [sender]
            or pubs.get(ACTION_PREVIEW_TOPIC) != [sender] or subs.get(ACTION_PREVIEW_TOPIC) != [CONTROLLER]
            or pubs.get(HARDWARE_STATE_TOPIC) != [CONTROLLER]):
        raise RuntimeError("Expected one Reach sender and one controller")
    if not idle(state) or session != state["session_id"] or not 0 <= age <= .1:
        raise RuntimeError("Expected fresh disarmed/Idle state from the current session")


def graph(ros):
    code, message, result = ros.get_master().getSystemState()
    if code != 1:
        raise RuntimeError(message)
    return result


def run(ros, string):
    # No queued start: refuse immediately if the live sender has not registered.
    if not dict(graph(ros)[0]).get(READY):
        raise RuntimeError("Wait for REACH READY on the GPU")
    msg = ros.wait_for_message(READY, string, timeout=2.)
    sender = msg._connection_header.get("callerid")
    wire = ros.wait_for_message(HARDWARE_STATE_TOPIC, string, timeout=2.)
    state = json.loads(wire.data)["payload"]
    check_start(graph(ros), state, sender, msg.data, (time.time_ns()-state["timestamp_ns"])/1e9)
    print("Starting one 200-step Reach episode. Software stop: ./scripts/reach stop", flush=True)
    subprocess.run([sys.executable, "-B", "scripts/panda_hardware_controller.py",
                    "xyz-access", "--authorize-task", str(STEPS), "255", "5"], check=True)


def stop_child(proc):
    if proc is not None and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)


def policy(ros, string):
    directory = Path(os.environ["ROS_STATE_DIR"])
    output = ROOT / "outputs" / ("reach_real_" + uuid.uuid4().hex)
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
                if initial and idle(initial["controller_state"]):
                    break
            if time.monotonic() > deadline or ros.is_shutdown():
                raise RuntimeError("No fresh disarmed/Idle state with closed gripper")
            time.sleep(.05)
        session = initial["controller_state"]["session_id"]
        print("Reach output", output, flush=True)
        env = os.environ.copy()
        env["PANDA_PARENT_SUMMARY"] = "1"
        env.pop("PYTHONPATH", None)
        model = subprocess.Popen([os.environ["REACH_POLICY_PYTHON"], "-B", "scripts/lab_task.py", "policy",
                                  "--task", "reach", "--inference-only",
                                  "--visualize", "--checkpoint", "experts/reach/best.pt",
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
                    or not idle(snap["controller_state"])):
                raise RuntimeError("Robot session lost or no longer disarmed/Idle during setup")
            time.sleep(.1)
        data = json.loads(setup.read_text())
        if data.get("setup_valid") is not True or data["task"] != "reach":
            raise RuntimeError("Invalid Reach setup")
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
                    if not idle(state):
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
                            print("Reach paused. Waiting for fresh aligned tracking.", flush=True)
                    else:
                        if ready is None:
                            ready = ros.Publisher(READY, string, queue_size=1)
                            print("REACH READY. Check", output / "setup.png",
                                  "then on Opti: ./scripts/reach run", flush=True)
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
    mode, = sys.argv[1:]
    rospy.init_node("reach_" + mode, anonymous=True, disable_rostime=True, disable_signals=True)
    try:
        {"policy": policy, "run": run}[mode](rospy, String)
    finally:
        rospy.signal_shutdown("Reach session ended")
