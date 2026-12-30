"""Robotiq feedback validation, ownership, single moves and task execution."""
from pathlib import Path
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
PROFILE_PATH = Path(__file__).resolve().parents[2] / "configs/local/robotiq.profile"
_closed_gpo = None


def load_gripper_profile(path=PROFILE_PATH):
    """Load once before ROS startup. Never learn an endpoint from live feedback."""
    global _closed_gpo
    try:
        profile = path.read_text(encoding="utf-8").strip()
    except FileNotFoundError:
        _closed_gpo = None
        return
    if profile != "opti-2f85-228":
        raise ValueError(f"Unknown Robotiq profile in {path}")
    _closed_gpo = 228


def intermediate_position(actual):
    return ROBOTIQ_POSITION_TOLERANCE < actual < (_closed_gpo or 255) - ROBOTIQ_POSITION_TOLERANCE


def _at_target(r, position):
    if (not robotiq_ready(r) or r["gGTO"] != 1 or r["gOBJ"] != 3
            or r["gPR"] != position):
        return False
    if position == 255 and _closed_gpo is not None:
        return r["gPO"] == _closed_gpo
    return abs(r["gPO"] - position) <= ROBOTIQ_POSITION_TOLERANCE


def gripper_width(sample, now, *, dynamic=False, policy=None):
    """Estimate pad spacing from fresh feedback, never acknowledge a command."""
    if not gripper_fresh(sample, now):
        return None
    r = sample["registers"]
    if _closed_gpo is not None and r["gPO"] >= _closed_gpo:
        if dynamic:
            if r["gPO"] in (_closed_gpo, _closed_gpo + 1):
                return 0.0
            return None
        return 0.0 if _at_target(r, 255) else None
    # Preserve the existing conversion for intermediate positions and other drivers.
    width = (229 - r["gPO"]) / 226 * ROBOTIQ_MAX_WIDTH_M
    return min(ROBOTIQ_MAX_WIDTH_M, max(0.0, width))


def robotiq_ready(registers):
    return registers["gACT"] == 1 and registers["gSTA"] == 3 and registers["gFLT"] == 0


def lab_closed(sample, now):
    """Require an already closed, empty gripper. Contact is not endpoint confirmation."""
    return gripper_fresh(sample, now) and _at_target(sample["registers"], 255)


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
    if _at_target(registers, grip_sent):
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


def gripper_move(ros, sub, pub, feedback, output_type, position, speed, force, *, monitor=None, on_submit=None, precondition=None):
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
        at_target = _at_target(registers, position)
        echo = registers["gGTO"] == 1 and registers["gPR"] == position
        if submitted_ns is None:
            if registers["gGTO"] == 1 and registers["gOBJ"] == 0:
                raise RuntimeError("Robotiq is already moving")
            if not checked_publishers:
                check_gripper_owner(ros)
                checked_publishers = True
                continue  # Recheck feedback freshness after the Master call.
            if precondition is not None:
                precondition(sample)
            if at_target:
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


def send_gripper(ros, input_type, output_type, position, speed, force, *, precondition=None):
    check_gripper_topics(ros)
    latest = None

    def receive(message):
        nonlocal latest
        if gripper_problem(latest) is None:
            latest = gripper_feedback(message)
            if (precondition is not None and isinstance(latest, dict)
                    and latest["registers"]["gOBJ"] in (1, 2)):
                latest["problem"] = "Robotiq contact during preparation"

    submitted = False

    def mark_submitted():
        nonlocal submitted
        submitted = True

    sub = ros.Subscriber(ROBOTIQ_INPUT, input_type, receive, queue_size=1)
    pub = None
    try:
        pub = ros.Publisher(ROBOTIQ_OUTPUT, output_type, queue_size=1)
        return gripper_move(ros, sub, pub, lambda: latest, output_type, position, speed, force,
                            precondition=precondition, on_submit=mark_submitted)
    except BaseException:
        if submitted and precondition is not None:
            check_gripper_owner(ros)
            if pub.get_num_connections() != 1:
                raise RuntimeError("Robotiq preparation stop connection unavailable")
            stop_robotiq(pub, output_type, position, speed, force)
        raise
    finally:
        sub.unregister()
        if pub is not None:
            pub.unregister()


ROBOTIQ_ACK_TIMEOUT_NS = 500_000_000
FINAL_GRIP_WAIT_NS = 500_000_000
GRIPPER_PERIOD_NS = 125_000_000


class TargetEcho:
    """Track one dynamic rPR echo independently of the policy period and arrival at gPO."""

    def __init__(self, target, sent_ns):
        self.target = target
        self.sent_ns = sent_ns
        self.ack_ns = None
        self.delayed = False

    def hold_reason(self, stamp):
        if self.ack_ns is None:
            return "awaiting_echo"
        if self.delayed and stamp < self.ack_ns:
            return "pre_echo_state"
        return None

    def observe(self, sample, now, next_tick, event):
        # Caller checks connection, fault byte and sample freshness every poll.
        stamp = sample["host_observed_monotonic_ns"]
        r = sample["registers"]
        echo = stamp > self.sent_ns and r["gGTO"] == 1 and r["gPR"] == self.target

        def log(level, name):
            event(level, name, rPR=self.target, sent_ns=self.sent_ns, feedback_ns=stamp,
                  elapsed_ms=(now - self.sent_ns) / 1e6,
                  ack_ms=None if self.ack_ns is None else (self.ack_ns - self.sent_ns) / 1e6,
                  **r)

        if self.ack_ns is not None:
            if not echo:
                log("ERROR", "robotiq_echo_lost")
                return "robotiq_target_not_acknowledged"
        elif echo and stamp - self.sent_ns <= ROBOTIQ_ACK_TIMEOUT_NS:
            self.ack_ns = stamp
            self.delayed = self.delayed or stamp > next_tick
            log("INFO", "robotiq_ack")
        elif now - self.sent_ns >= ROBOTIQ_ACK_TIMEOUT_NS:
            log("ERROR", "robotiq_ack_timeout")
            return "robotiq_target_not_acknowledged"
        elif now >= next_tick and not self.delayed:
            self.delayed = True
            log("WARNING", "robotiq_waiting_for_echo")
        return None


class RegistrationGrip:
    """Observe a stopped Robotiq without opening, resetting or re-squeezing."""
    def __init__(self, sample, target, sent_ns, now):
        r = sample["registers"]
        if (target is None or sample["host_observed_monotonic_ns"] < sent_ns
                or r["gGTO"] != 1 or r["gPR"] != target):
            raise RuntimeError("unconfirmed gripper command at pause")
        if r["gOBJ"] == 3 and not _at_target(r, target):
            raise RuntimeError("unconfirmed endpoint at pause")
        self.target = target
        self.start = now
        self.moving = r["gOBJ"] == 0
        self.contact = r["gOBJ"]
        self.position = None if self.moving else r["gPO"]
        self.last = sample["host_observed_monotonic_ns"]
        self.count = 0

    def observe(self, sample, now):
        if not gripper_fresh(sample, now):
            raise RuntimeError("gripper feedback unavailable during pause")
        r = sample["registers"]
        stamp = sample["host_observed_monotonic_ns"]
        if r["gPR"] != self.target:
            raise RuntimeError("gripper target changed during pause")
        if self.moving:
            # gOBJ is meaningful only with gGTO set. Require stop echo and
            # independent position samples after our single rGTO=0 command.
            if r["gGTO"] != 0 or stamp <= self.start:
                if self.count or now - self.start >= ROBOTIQ_MAX_AGE_NS:
                    raise RuntimeError("gripper stop unconfirmed")
                return False
        elif r["gGTO"] != 1 or r["gOBJ"] != self.contact:
            raise RuntimeError("gripper contact changed during pause")
        if self.position is None:
            self.position = r["gPO"]
        if abs(r["gPO"] - self.position) > ROBOTIQ_POSITION_TOLERANCE:
            raise RuntimeError("gripper position changed during pause")
        if stamp > self.last:
            self.count += 1
            self.last = stamp
        # An opening obstruction must not trigger automatic motion.
        return self.count >= 3 and self.contact != 1


class TaskGripper:
    """One task grant. Only the controller thread advances this state."""

    def __init__(self, controller, publisher, output_type, settings, progress, *,
                 dynamic, fixed, healthy, interrupted):
        self.controller = controller
        self.publisher = publisher
        self.output_type = output_type
        self.settings = settings
        self.progress = progress
        self.fixed = fixed
        self.dynamic = dynamic
        self.healthy = healthy
        self.interrupted = interrupted
        self.sent = self.pending = self.echo = self.paused = None
        self.sent_ns = 0
        self.final_arrived = False

    def _send(self, position, sequence=None):
        if position == self.sent:
            return True
        try:
            if self.dynamic and (self.interrupted() or
                                 not self.healthy(self.controller.gripper_sample, time.monotonic_ns())):
                raise RuntimeError("Dynamic gripper feedback or authorization lost")
            output = self.output_type(rACT=1, rGTO=1, rATR=0, rPR=position,
                                      rSP=self.settings[0], rFR=self.settings[1])
            self.sent, self.sent_ns = position, time.monotonic_ns()
            self.publisher.publish(output)
            if self.dynamic:
                self.echo = TargetEcho(position, self.sent_ns)
                self.controller.diagnostics.event("INFO", "robotiq_sent", rPR=position, sent_ns=self.sent_ns,
                                                  command_sequence=sequence)
            return True
        except Exception:
            self.controller.log.exception("Robotiq task target submission failed")
            self.controller.stop("robotiq_step_failed")
            return False

    def dispatch(self, requested, reply, submitted_ns, hold):
        """Called only after XYZ acceptance. Never queue a skipped dynamic target."""
        if self.fixed:
            return  # Monitor the pre-positioned tool without commanding a squeeze.
        if not self.dynamic:
            self.pending = requested
            return
        if hold:
            self.controller.diagnostics.action_events[hold] += 1
        else:
            unchanged = requested == self.sent
            if not self._send(requested, reply["command_sequence"]):
                reply.update(accepted=False, rejection_reason="robotiq_step_failed")
                hold = "failed"
            else:
                hold = "unchanged" if unchanged else "sent"
        reply.update(gripper_dispatch=hold, active_robotiq_rpr=self.sent,
                     xyz_submit_return_ns=submitted_ns, active_gripper_sent_ns=self.sent_ns)
        if not self.progress.remaining and hold != "failed":
            self.record_final(self.controller.gripper_sample, time.monotonic_ns(), "submitted")

    def send_pending(self, now):
        """Only legacy non-windowed tasks use a rate-limited pending slot."""
        if self.pending is not None and now - self.sent_ns >= GRIPPER_PERIOD_NS and not self.interrupted():
            self._send(self.pending)
            self.pending = None

    def _observe_echo(self, sample, now):
        return self.echo.observe(sample, now, self.sent_ns + self.progress.period_ns,
                                 self.controller.diagnostics.event)

    def poll_echo(self, sample, now):
        if not self.dynamic or self.sent is None or self.paused is not None:
            return False
        if not self.progress.remaining:
            self.record_final(sample, now, "braking_pending")
        if not gripper_fresh(sample, now):
            self.controller.stop("robotiq_feedback_unavailable")
            return False
        fault = self._observe_echo(sample, now)
        if fault:
            self.controller.stop(fault)
        return self.echo.ack_ns is None

    def begin_pause(self):
        self.controller.pause_grip_ready = False
        self.paused = None
        if self.echo is not None and self.echo.ack_ns is None:
            self.controller.diagnostics.event("INFO", "pause_waiting_for_echo", rPR=self.sent,
                                              sent_ns=self.sent_ns)

    def _pause_ready(self, now):
        # The arm is already braking. Keep the original rPR deadline and
        # never treat the previous target's feedback as a stop confirmation.
        if self.paused is None:
            if self.echo is None:
                raise RuntimeError("Missing gripper command at pause")
            if self.echo.ack_ns is None:
                return False
            grip = RegistrationGrip(self.controller.gripper_sample, self.sent, self.sent_ns, now)
            if grip.moving:
                stop_robotiq(self.publisher, self.output_type, self.sent, *self.settings)
            self.paused = grip
        return self.paused.observe(self.controller.gripper_sample, now)

    def resume(self):
        if self.paused is not None and self.paused.moving:
            self.sent = None  # force a new command even for an unchanged rPR
        self.paused = None

    def supervise(self, now):
        controller = self.controller
        if not self.healthy(controller.gripper_sample, now):
            controller.stop("robotiq_feedback_unavailable")
        elif self.fixed and not lab_closed(controller.gripper_sample, now):
            controller.stop("lab_reach_gripper_not_closed")
        elif self.dynamic and controller.pause_started is not None:
            try:
                controller.pause_grip_ready = self._pause_ready(now)
            except Exception as exc:
                controller.log.error("Registration pause: %s", exc)
                controller.stop("perception_pause_gripper_unsafe")
        elif (self.sent is not None and
              grip_outcome(controller.gripper_sample, self.sent, self.sent_ns)[0] == "opening_contact"):
            controller.stop("robotiq_opening_contact")

    def record_final(self, sample, now, phase, issue=None):
        self.controller.diagnostics.record_final_grip(
            sample, now, phase, issue, self.sent, self.sent_ns, self.settings, self.progress.last_message_ns,
        )

    def final_check(self, sample, now, last_grip, issue):
        if not issue and not self.healthy(sample, now):
            issue = "robotiq_stop_unconfirmed"
        elif not issue and self.dynamic:
            issue = self._observe_echo(sample, now)
            outcome, _ = grip_outcome(sample, last_grip, self.sent_ns)
            final_deadline = self.progress.last_message_ns + FINAL_GRIP_WAIT_NS
            if not issue:
                if outcome == "opening_contact":
                    issue = "robotiq_opening_contact"
                elif now >= self.controller.deadline_ns:
                    issue = "motion_completion_timeout"
                else:
                    # Braking may outlast the grip deadline. Require timely arrival
                    # and continued fresh endpoint feedback throughout the stop.
                    at_endpoint = self.echo.ack_ns is not None and outcome in ("at_target", "closing_contact")
                    self.final_arrived = at_endpoint and (
                        self.final_arrived or sample["host_observed_monotonic_ns"] <= final_deadline)
                    if not self.final_arrived:
                        issue = "gripper_pending" if now < final_deadline else "robotiq_stop_unconfirmed"
        elif not issue and not lab_closed(sample, now):
            issue = "lab_reach_gripper_not_closed"
        if self.dynamic:
            phase = "after_arm_stop" if self.controller.joined else "braking"
            self.record_final(sample, now, phase, issue)
        return issue

    def stop(self):
        self.pending = None
        if self.sent is None:
            return None, None
        position, sample = self.sent, self.controller.gripper_sample
        status, actual = grip_outcome(sample, self.sent, self.sent_ns)
        self.sent = None
        if status in ("at_target", "closing_contact"):
            return status, actual
        if (self.paused is not None and self.paused.moving and gripper_fresh(sample, time.monotonic_ns())
                and sample["registers"]["gPR"] == position and sample["registers"]["gGTO"] == 0
                and sample["host_observed_monotonic_ns"] > self.paused.start):
            return "stop_requested", actual
        if (self.publisher.get_num_connections() == 1 and isinstance(sample, dict)
                and sample["registers"]["gACT"] == 1):
            try:
                stop_robotiq(self.publisher, self.output_type, position, *self.settings)
                return "stop_requested", actual
            except Exception:
                self.controller.log.exception("Robotiq task stop submission failed")
        return "stop_unconfirmed", actual


def restore_reset_gripper(ros, sub, pub, controller, output_type, target, interrupted, monitor):
    """Stop the gripper on failed reset only if submission already began."""
    submitted = False

    def mark_submitted():
        nonlocal submitted
        if interrupted():
            raise RuntimeError("Robotiq reset submission interrupted")
        submitted = True

    try:
        return gripper_move(ros, sub, pub, lambda: controller.gripper_sample,
                            output_type, *target, monitor=lambda: monitor(submitted),
                            on_submit=mark_submitted)
    except BaseException:
        if submitted:
            try:
                check_gripper_owner(ros)
                if pub.get_num_connections() != 1:
                    raise RuntimeError("Robotiq stop connection unavailable")
                stop_robotiq(pub, output_type, *target)
            except Exception:
                controller.log.exception("Robotiq reset stop could not be submitted")
            controller.stop("reset_gripper_unconfirmed")
        raise
