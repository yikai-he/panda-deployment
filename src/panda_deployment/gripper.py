"""Robotiq feedback validation, ownership and supervised single moves."""
import time

from .franky_motion import POLL_S
from .franky_readonly import read_robotiq_registers

ROBOTIQ_INPUT = "/Robotiq2FGripperRobotInput"
ROBOTIQ_OUTPUT = "/Robotiq2FGripperRobotOutput"
ROBOTIQ_MAX_AGE_NS = 300_000_000
ROBOTIQ_MAX_WIDTH_M = 0.08
ROBOTIQ_MOVE_TIMEOUT_S = 5.0
ROBOTIQ_POSITION_TOLERANCE = 3  # Encoder counts, including the observed open endpoint offset.
SEND_WAIT_S = 3.0


def robotiq_ready(registers):
    return registers["gACT"] == 1 and registers["gSTA"] == 3 and registers["gFLT"] == 0


def lab_closed(sample, now):
    """Require an already closed, empty gripper. Contact is not endpoint confirmation."""
    if not gripper_fresh(sample, now):
        return False
    r = sample["registers"]
    return (robotiq_ready(r) and r["gGTO"] == 1 and r["gOBJ"] == 3
            and r["gPR"] == 255 and abs(r["gPO"] - 255) <= ROBOTIQ_POSITION_TOLERANCE)


def lab_open(sample, now):
    if not gripper_fresh(sample, now):
        return False
    r = sample["registers"]
    return (robotiq_ready(r) and r["gGTO"] == 1 and r["gOBJ"] == 3
            and r["gPR"] == 0 and r["gPO"] <= ROBOTIQ_POSITION_TOLERANCE)


def grip_outcome(sample, grip_sent, grip_sent_ns):
    if not gripper_fresh(sample, time.monotonic_ns()):
        return None, None
    registers = sample["registers"]
    actual = registers["gPO"]
    if (sample["host_observed_monotonic_ns"] < grip_sent_ns or registers["gGTO"] != 1
            or registers["gPR"] != grip_sent):
        return None, actual
    if registers["gOBJ"] == 2 and actual <= grip_sent:
        return "closing_contact", actual
    if registers["gOBJ"] == 3 and abs(actual - grip_sent) <= ROBOTIQ_POSITION_TOLERANCE:
        return "at_target", actual
    return ("opening_contact" if registers["gOBJ"] == 1 else None), actual


def gripper_feedback(message):
    try:
        if (getattr(message, "_connection_header", None) or {}).get("latching") == "1":
            raise ValueError("live Robotiq feedback is required")
        sample = read_robotiq_registers(message)
        registers = sample["registers"]
        if not robotiq_ready(registers):
            sample["problem"] = (f"Robotiq is not active and fault-free (gACT={registers['gACT']}, "
                                 f"gSTA={registers['gSTA']}, gFLT={registers['gFLT']})")
        elif registers["gGTO"] not in (0, 1) or registers["gOBJ"] not in (0, 1, 2, 3):
            sample["problem"] = "invalid Robotiq action or object status"
        return sample
    except ValueError as exc:
        return str(exc)


def gripper_problem(sample):
    return sample.get("problem") if isinstance(sample, dict) else sample


def gripper_fresh(sample, now):
    return isinstance(sample, dict) and not sample.get("problem") and (
        0 <= now - sample["host_observed_monotonic_ns"] <= ROBOTIQ_MAX_AGE_NS
    )


def check_gripper_topics(ros):
    if any(ros.resolve_name(name) != name for name in (ROBOTIQ_INPUT, ROBOTIQ_OUTPUT)):
        raise ValueError("Robotiq topics cannot be remapped")


def check_gripper_owner(ros):
    code, _, graph = ros.get_master().getSystemState()
    if code != 1:
        raise RuntimeError("could not check Robotiq command publishers")
    if set(dict(graph[0]).get(ROBOTIQ_OUTPUT, ())) - {ros.get_name()}:
        raise RuntimeError("another publisher owns the Robotiq command topic")


def stop_robotiq(pub, output_type, position, speed, force):
    pub.publish(output_type(rACT=1, rGTO=0, rATR=0, rPR=position, rSP=speed, rFR=force))


def gripper_move(ros, sub, pub, feedback, output_type, position, speed, force, *, monitor=None, on_submit=None):
    """Submit and confirm one gripper position request."""
    command = output_type(rACT=1, rGTO=1, rATR=0, rPR=position, rSP=speed, rFR=force)
    deadline = time.monotonic() + SEND_WAIT_S
    submitted_ns = None
    checked_publishers = acknowledged = False
    while time.monotonic() < deadline and not ros.is_shutdown():
        if monitor is not None:
            monitor()
        sample = feedback()
        problem = gripper_problem(sample)
        if problem is not None:
            raise RuntimeError(problem)
        connections = (sub.get_num_connections(), pub.get_num_connections())
        if max(connections) > 1:
            raise RuntimeError("expected one Robotiq feedback publisher and one command subscriber")
        now = time.monotonic_ns()
        if not gripper_fresh(sample, now) or connections != (1, 1):
            if submitted_ns is not None:
                raise RuntimeError("Robotiq feedback became stale or disconnected after submission")
            time.sleep(POLL_S)
            continue

        registers = sample["registers"]
        actual = registers["gPO"]
        at_target = registers["gOBJ"] == 3 and abs(actual - position) <= ROBOTIQ_POSITION_TOLERANCE
        echo = registers["gGTO"] == 1 and registers["gPR"] == position
        if submitted_ns is None:
            if registers["gGTO"] == 1 and registers["gOBJ"] == 0:
                raise RuntimeError("Robotiq is already moving")
            if not checked_publishers:
                check_gripper_owner(ros)
                checked_publishers = True
                continue  # Recheck feedback freshness after the Master call.
            if registers["gPR"] == position and at_target:
                return "already_at_target", actual
            if ros.is_shutdown() or gripper_problem(feedback()) is not None:
                raise RuntimeError("Robotiq submission interrupted")
            submitted_ns = now
            if on_submit is not None:
                on_submit()
            pub.publish(command)
            deadline = time.monotonic() + ROBOTIQ_MOVE_TIMEOUT_S
        elif sample["host_observed_monotonic_ns"] > submitted_ns:
            if echo:
                acknowledged = True
                if at_target:
                    return "completed", actual
                if registers["gOBJ"] in (1, 2):
                    raise RuntimeError(f"Robotiq reported contact at gPO={actual}; target unconfirmed")
            elif acknowledged:
                raise RuntimeError("Robotiq stopped echoing the submitted position")
        time.sleep(POLL_S)
    if submitted_ns is not None:
        raise RuntimeError(f"Robotiq target unconfirmed after submission (last gPO={actual})")
    raise RuntimeError("no fresh Robotiq feedback and unique command connection before timeout")


def send_gripper(ros, input_type, output_type, position, speed, force):
    check_gripper_topics(ros)
    latest = None

    def receive(message):
        nonlocal latest
        if gripper_problem(latest) is None:
            latest = gripper_feedback(message)

    sub = ros.Subscriber(ROBOTIQ_INPUT, input_type, receive, queue_size=1)
    pub = None
    try:
        pub = ros.Publisher(ROBOTIQ_OUTPUT, output_type, queue_size=1)
        return gripper_move(ros, sub, pub, lambda: latest, output_type, position, speed, force)
    finally:
        sub.unregister()
        if pub is not None:
            pub.unregister()
