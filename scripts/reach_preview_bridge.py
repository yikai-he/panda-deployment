"""Private pipe for one bounded run of live Reach diagnostics. No execution channel."""
from collections import deque
from contextlib import contextmanager
from itertools import islice
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from panda_deployment.control_protocol import (ActionPreview, LAB_REACH_TASK, encode,
    ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_RESULT_TOPIC)
from scripts.ros_state_reader import fresh_controller_snapshot, wait_for_action_receipt


def request_for(packet, snapshot, now):
    if not snapshot:
        raise ValueError("No fresh disarmed state")
    c = snapshot["controller_state"]
    m = c["measurement"]
    if (snapshot["session_id"] != packet["reader"] or c["session_id"] != packet["session"]
            or c["sequence"] < packet["sequence"] or c["controller_status"] != "disarmed"
            or c["fault_reason"] is not None or not c["valid"] or not m["valid"]
            or m["robot_mode"] != "Idle" or m["gripper_width_m"] != 0):
        raise ValueError("Session changed or invalid Idle/closed state")
    for t in (packet["camera_ns"], packet["state_ns"], snapshot["received_monotonic_ns"]):
        if not 0 <= now - t <= 100_000_000:
            raise ValueError("Stale camera or state before preview")
    action = packet["action"]
    if len(action) != 4 or action[3] != 1 or not all(-1 <= v <= 1 for v in action):
        raise ValueError("Invalid closed Reach action")
    return ActionPreview(c["session_id"], packet["sequence"], uuid.uuid4().hex,
                         action, execute_xyz=False, task=False, policy_task=LAB_REACH_TASK)


def exchange(stream, packet):
    stream.write(json.dumps(packet, allow_nan=False).encode() + b"\n")
    stream.flush()
    line = stream.readline()
    if not line:
        raise RuntimeError("ROS preview process exited")
    return json.loads(line)


def bridge(fd, directory):
    import rospy
    from std_msgs.msg import String
    rospy.init_node("reach_diagnostic_preview", argv=[sys.argv[0]], anonymous=True, disable_rostime=True)
    replies = deque(maxlen=8)
    sub = rospy.Subscriber(ACTION_PREVIEW_RESULT_TOPIC, String, lambda msg: replies.append(msg.data), queue_size=1)
    pub = rospy.Publisher(ACTION_PREVIEW_TOPIC, String, queue_size=1)

    def connected():
        return not rospy.is_shutdown() and pub.get_num_connections() == sub.get_num_connections() == 1

    with os.fdopen(fd, "r+b", buffering=0) as stream:
        deadline = time.monotonic() + 5
        while not connected():
            if time.monotonic() > deadline:
                raise RuntimeError("Expected one Reach preview controller")
            time.sleep(.02)
        stream.write(b"ready\n")
        stream.flush()
        last = 0
        for line in islice(stream, 20):
            packet = json.loads(line)
            snapshot = fresh_controller_snapshot(directory, "disarmed")
            req = request_for(packet, snapshot, time.monotonic_ns())
            if req.state_sequence <= last or not connected():
                raise RuntimeError("Repeated state or changed connection")
            last = req.state_sequence
            pub.publish(encode(req))
            reply = wait_for_action_receipt(rospy, replies, req)
            stream.write(json.dumps(reply, allow_nan=False).encode() + b"\n")
            stream.flush()
            if not reply["preview_accepted"]:
                return


@contextmanager
def ros_channel(directory):
    command = """
        PROJECT=$PWD
        source scripts/lab_startup_common.sh
        load_lab_config
        require_absolute ROS_SETUP "$ROS_SETUP"
        [[ -n "$ROS_MASTER_URI" && -n "$ROS_IP" ]] || lab_error "Missing ROS_MASTER_URI or ROS_IP"
        script=$1 fd=$2 directory=$3
        set --
        source "$ROS_SETUP"
        export ROS_MASTER_URI ROS_IP
        unset ROS_HOSTNAME ROS_IPV6
        exec /usr/bin/python3 -B "$script" "$fd" "$directory"
    """
    parent, child = socket.socketpair()
    with parent, child:
        env = dict(HOME=os.environ["HOME"], PATH="/usr/bin:/bin", LANG="C.UTF-8", PYTHONNOUSERSITE="1")
        proc = subprocess.Popen(["/bin/bash", "-e", "-c", command, "reach-preview",
                                 str(Path(__file__).resolve()), str(child.fileno()), str(directory)],
                                pass_fds=(child.fileno(),), cwd=ROOT, env=env)
        child.close()
        try:
            parent.settimeout(12)
            with parent.makefile("rwb") as stream:
                if stream.readline() != b"ready\n":
                    raise RuntimeError("ROS preview process failed to start")
                parent.settimeout(5)
                yield stream
        finally:
            parent.close()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def submit(stream, log, row, result, frame, stamp):
    packet = dict(reader=row["reader_session_id"], session=row["controller_session_id"],
                  sequence=row["controller_sequence"], state_ns=row["robot_state_receive_monotonic_ns"],
                  camera_ns=stamp, action=result["upright_action"].tolist())
    start = time.monotonic_ns()
    reply = exchange(stream, packet)
    elapsed = (time.monotonic_ns()-start)/1e6
    print(json.dumps(dict(packet=packet, frame=int(frame), goal_mm=result["goal_mm"].tolist(),
                          cube_mm=result["cube_mm"].tolist(), reply=reply, round_trip_ms=elapsed,
                          calibration_verified=False, tcp_estimated=True), allow_nan=False), file=log, flush=True)
    if (reply.get("execution_disabled") is not True or reply.get("preview_accepted") is not True
            or reply.get("controller_session_id") != packet["session"] or reply.get("session_id") != packet["session"]
            or reply.get("state_sequence") != packet["sequence"] or reply.get("policy_task") != LAB_REACH_TASK
            or reply.get("candidate_robotiq_rpr") != 255 or reply.get("raw_action") != packet["action"]
            or reply.get("rejection_reason") is not None):
        raise RuntimeError(f"Rejected or inconsistent preview: {reply}")
    return elapsed, reply["training_target_clipped"]


if __name__ == "__main__":
    bridge(int(sys.argv[1]), Path(sys.argv[2]))
