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


def _at_target(r, position, *, require_echo=True):
    if (not robotiq_ready(r) or r["gGTO"] != 1 or r["gOBJ"] != 3
            or (require_echo and r["gPR"] != position)):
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


def grip_outcome(sample, grip_sent, grip_sent_ns, *, require_echo=True):
    if not gripper_fresh(sample, time.monotonic_ns()):
        return None, None
    registers = sample["registers"]
    actual = registers["gPO"]
    if (sample["host_observed_monotonic_ns"] < grip_sent_ns or registers["gGTO"] != 1
            or (require_echo and registers["gPR"] != grip_sent)
            or (not require_echo and sample["host_observed_monotonic_ns"] == grip_sent_ns)):
        return None, actual
    if registers["gOBJ"] == 2 and actual <= grip_sent:
        return "closing_contact", actual
    if _at_target(registers, grip_sent, require_echo=require_echo):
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


class TargetEcho:
    """Track one dynamic rPR echo independently of the policy period and arrival at gPO."""

    def __init__(self, target, sent_ns):
        self.target = target
        self.sent_ns = sent_ns
        self.ack_ns = None
        self.delayed = self.timed_out = self.lost = False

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

        if echo and self.ack_ns is None:
            self.ack_ns = stamp
            self.delayed = self.delayed or stamp > next_tick
            log("INFO", "robotiq_ack")
        elif self.ack_ns is not None:
            if not echo and not self.lost:
                log("WARNING", "robotiq_echo_lost")
            self.lost = not echo
        elif now - self.sent_ns >= ROBOTIQ_ACK_TIMEOUT_NS and not self.timed_out:
            self.timed_out = self.delayed = True
            log("WARNING", "robotiq_ack_timeout")
        elif now >= next_tick and not self.delayed:
            self.delayed = True
            log("INFO", "robotiq_waiting_for_echo")


class RegistrationGrip:
    """Observe a stopped Robotiq without opening, resetting or re-squeezing."""
    def __init__(self, sample, target, sent_ns, now):
        r = sample["registers"]
        if target is None:
            raise RuntimeError("Missing gripper command at pause")
        self.target = target
        self.start = now
        # A previous goal may still be in flight. Stop explicitly in that case
        # and verify gGTO plus independent gPO samples before allowing resume.
        self.moving = (sample["host_observed_monotonic_ns"] <= sent_ns or r["gGTO"] != 1
                       or r["gOBJ"] == 0 or r["gPR"] != target)
        if not self.moving and r["gOBJ"] == 3 and not _at_target(r, target):
            raise RuntimeError("unconfirmed endpoint at pause")
        self.contact = r["gOBJ"]
        self.position = None if self.moving else r["gPO"]
        self.last = sample["host_observed_monotonic_ns"]
        self.count = 0

    def observe(self, sample, now):
        if not gripper_fresh(sample, now):
            raise RuntimeError("gripper feedback unavailable during pause")
        r = sample["registers"]
        stamp = sample["host_observed_monotonic_ns"]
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
        if fixed == dynamic:
            raise ValueError("Select exactly one Lab gripper mode")
        self.fixed = fixed
        self.dynamic = dynamic
        self.healthy = healthy
        self.interrupted = interrupted
        self.sent = self.echo = self.paused = None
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

    def dispatch(self, requested, reply, submitted_ns):
        """Submit the latest accepted target without queuing behind register echoes."""
        if self.fixed:
            return
        unchanged = requested == self.sent
        sent = self._send(requested, reply["command_sequence"])
        if not sent:
            reply.update(accepted=False, rejection_reason="robotiq_step_failed")
        reply.update(gripper_dispatch=("unchanged" if unchanged else "sent") if sent else "failed",
                     active_robotiq_rpr=self.sent, xyz_submit_return_ns=submitted_ns,
                     active_gripper_sent_ns=self.sent_ns)
        if not self.progress.remaining and sent:
            self.record_final(self.controller.gripper_sample, time.monotonic_ns(), "submitted")

    def _observe_echo(self, sample, now):
        return self.echo.observe(sample, now, self.sent_ns + self.progress.period_ns,
                                 self.controller.diagnostics.event)

    def poll_echo(self, sample, now):
        if not self.dynamic or self.sent is None or self.paused is not None:
            return
        if not self.progress.remaining:
            self.record_final(sample, now, "braking_pending")
        if not gripper_fresh(sample, now):
            self.controller.stop("robotiq_feedback_unavailable")
            return
        self._observe_echo(sample, now)

    def begin_pause(self):
        self.controller.pause_grip_ready = False
        self.paused = None

    def _pause_ready(self, now):
        if self.paused is None:
            if self.echo is None:
                raise RuntimeError("Missing gripper command at pause")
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
              grip_outcome(controller.gripper_sample, self.sent, self.sent_ns, require_echo=False)[0] == "opening_contact"):
            controller.stop("robotiq_opening_contact")

    def record_final(self, sample, now, phase, issue=None):
        self.controller.diagnostics.record_final_grip(
            sample, now, phase, issue, self.sent, self.sent_ns, self.settings, self.progress.last_message_ns,
        )

    def final_check(self, sample, now, last_grip, issue):
        if not issue and not self.healthy(sample, now):
            issue = "robotiq_stop_unconfirmed"
        elif not issue and self.dynamic:
            self._observe_echo(sample, now)
            outcome, _ = grip_outcome(sample, last_grip, self.sent_ns, require_echo=False)
            final_deadline = self.progress.last_message_ns + FINAL_GRIP_WAIT_NS
            if outcome == "opening_contact":
                issue = "robotiq_opening_contact"
            else:
                # Final physical confirmation remains independent of gPR timing.
                self.final_arrived = outcome in ("at_target", "closing_contact") and (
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
        if self.sent is None:
            return None, None
        position, sample = self.sent, self.controller.gripper_sample
        status, actual = grip_outcome(sample, self.sent, self.sent_ns, require_echo=False)
        self.sent = None
        if status in ("at_target", "closing_contact"):
            return status, actual
        if (self.paused is not None and self.paused.moving and gripper_fresh(sample, time.monotonic_ns())
                and sample["registers"]["gGTO"] == 0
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
