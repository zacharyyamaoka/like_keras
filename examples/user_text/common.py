"""What the three user-text variants share: the ONE skills table, who may do what, the pendulum twin, its skills, the
behaviour-tree-style supervisor, and the driver every front-end (scripted session, chat, SDK, CLI) goes through.

The variants differ only at the robot's boundary: which streams come in, what a message on them looks like, and what
goes back out. Inside, all three turn whatever arrived into the same `UserIntent` and hand it to the same `Supervisor`.
WHY shared: so the comparison is of the boundary contract alone, not of three supervisors written three ways.

STAND-IN: the pendulum twin (a rigid pendulum under a PD servo, gravity and viscous friction), its gravity model in
the skills, and the free-text parser (keywords from the skills table, not a language model). Each is labelled.
"""

from __future__ import annotations

import dataclasses
import math
import re
from collections.abc import Mapping
from typing import Any, NamedTuple

from robot_msgs.control import BackendUnavailable, ServoCommand, ServoState
from robot_msgs import Msg
from robot_msgs import from_dict as msg_from_dict
from robot_msgs.std import Header

import like_keras as lk
from like_keras.system import snapshot

DT = 0.02  # s per robot tick: 50 Hz
JOINT = ("pendulum",)


# ---------------------------------------------------------------- the ONE skills table


@dataclasses.dataclass(frozen=True)
class Skill:
    verb: str
    needs: str  # the permission a source must hold: motion | stop | estop | query | operator
    help: str
    phrases: tuple[str, ...]  # free-text keywords (STAND-IN parser), checked in table order
    takes: str = ""  # what its one argument is, e.g. "deg/s"; "" = none
    ends: bool = True  # False for a skill that runs until replaced (swing): a caller waits for "running" only


# WHY one table: the chat's slash commands, the CLI's verbs, the SDK's methods and the free-text parser are all made
# from it, so they can't drift. WHY e-stop first: free text "e-stop" also contains "stop".
SKILLS: dict[str, Skill] = {skill.verb: skill for skill in (
    Skill("estop", "estop", "torque off now; latched until /reset (anyone may press it)",
          ("e-stop", "estop", "emergency", "kill")),
    Skill("stop", "stop", "decelerate to rest, then hold (a car pulling over, not pulling the plug)",
          ("stop", "halt", "freeze")),
    Skill("home", "motion", "go to 0°", ("home",)),
    Skill("swing", "motion", "swing ±30° about 0° (a 2 s sine) until told otherwise", ("swing", "wave"), ends=False),
    Skill("hold", "motion", "hold where it is", ("hold", "stay")),
    Skill("jog", "motion", "move at this speed while you keep sending it (teleop); rests 0.25 s after the last",
          ("jog",), takes="deg/s"),
    Skill("reset", "operator", "clear a latched e-stop and hold", ("reset",)),
    Skill("status", "query", "where it is and what it is doing", ("status", "where are you", "where")),
    Skill("help", "query", "list the commands", ("help", "commands")),
)}


def parse_text(text: str) -> tuple[str, tuple[float, ...]]:
    """Text -> (verb, args). `/verb [arg]` exactly, else the first skill whose phrase is in the text; "unknown" if
    nothing matches. STAND-IN for a real intent parser: the robot-side end of "text is generic IO"."""
    said = text.strip()
    if said.startswith("/"):
        words = said[1:].split()
        verb = words[0].lower() if words else ""
        skill = SKILLS.get(verb)
        try:
            args = tuple(float(word) for word in words[1:])
        except ValueError:
            return "unknown", ()
        if skill is None or len(args) != (1 if skill.takes else 0):
            return "unknown", ()
        return verb, args
    lowered = said.lower()
    for skill in SKILLS.values():
        if any(re.search(rf"(?<![\w-]){re.escape(phrase)}(?![\w-])", lowered) for phrase in skill.phrases):
            numbers = tuple(float(number) for number in re.findall(r"-?\d+(?:\.\d+)?", lowered))
            if skill.takes and len(numbers) != 1:
                return "unknown", ()
            return skill.verb, numbers[:1] if skill.takes else ()
    return "unknown", ()


def text_key(source: str, stamp: float) -> str:
    """The key a text-only stream ties a reply to: who said it and when (a text message carries no id of its own)."""
    return f"{source}@{stamp:.2f}"


# ---------------------------------------------------------------- who may do what


@dataclasses.dataclass(frozen=True)
class UserRole:
    source: str
    priority: int  # a higher priority may take the robot from a lower one; equal never preempts another source
    may: tuple[str, ...]  # permissions, Skill.needs


USERS = (
    UserRole("zach", 100, ("motion", "stop", "estop", "query", "operator")),
    UserRole("goal_owner_agent", 50, ("motion", "stop", "estop", "query")),
    UserRole("guest", 10, ("query", "estop")),
    UserRole("estop_button", 1000, ("estop",)),  # V3's physical button: a sensor with one permission
)
UNKNOWN_USER = UserRole("unknown", 0, ("query", "estop"))  # WHY estop for anyone: it is the red button on the wall


# ---------------------------------------------------------------- the messages inside the robot


@dataclasses.dataclass(frozen=True)
class UserIntent:
    """Whatever came in, parsed: what every variant's boundary turns its input into."""

    stamp: float
    source: str
    request_id: str
    verb: str  # a SKILLS verb, or "unknown"
    args: tuple[float, ...] = ()
    said: str = ""  # the original text, for the reply
    wants_receipt: bool = True  # False for a sensor sample (V3 teleop): a stream sample is not a request


@dataclasses.dataclass(frozen=True)
class Reply:
    """One thing the robot says about one request: received | accepted | refused | running | done | answer."""

    stamp: float
    request_id: str
    source: str
    verb: str
    status: str
    text: str


@dataclasses.dataclass(frozen=True)
class Replies:
    """Everything the robot said this tick. WHY a batch: an output port sends one message per step, and one tick may
    answer several requests (a like_keras gap: see the README). `seq` counts batches, so a reader that is handed the
    newest held value again (update() does that) can tell it has seen it."""

    seq: int
    items: tuple[Reply, ...]


@dataclasses.dataclass(frozen=True)
class SkillCommand:
    stamp: float
    request_id: str
    skill: str
    args: tuple[float, ...] = ()


@dataclasses.dataclass(frozen=True)
class SkillStatus:
    stamp: float
    request_id: str
    skill: str
    phase: str  # running | done
    angle_rad: float
    velocity_rad_s: float
    torque_on: bool


# ---------------------------------------------------------------- the pendulum's interface: twin or real


GRAVITY_TORQUE_NM = 0.15 * 9.81  # mass x length x g of the STAND-IN pendulum: the twin's truth, the skills' model


class TwinPendulumHwi(lk.Component):
    """STAND-IN pendulum: angle from hanging straight down, a PD servo on the commanded setpoint plus feedforward,
    gravity and viscous friction, integrated in substeps. `mode="stop"` is torque off: it swings down freely."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        inertia_kg_m2: float = 0.05
        gravity_torque_nm: float = GRAVITY_TORQUE_NM
        friction_nm_s: float = 0.02
        stiffness_nm_rad: float = 20.0
        damping_nm_s: float = 2.0  # critically damped with stiffness 20 and inertia 0.05
        max_effort_nm: float = 4.0
        start_angle_rad: float = math.radians(40.0)
        substeps: int = 5

    @dataclasses.dataclass
    class State:
        angle_rad: float | None = None  # None until the first tick: then Config.start_angle_rad
        velocity_rad_s: float = 0.0
        effort_nm: float = 0.0
        setpoint_rad: float | None = None
        setpoint_velocity_rad_s: float = 0.0
        feedforward_nm: float = 0.0
        torque_on: bool = True
        last_stamp: float | None = None

    def on_servo_command(self, servo_command: ServoCommand) -> None:
        self.state.setpoint_rad = float(servo_command.position[0])
        self.state.setpoint_velocity_rad_s = float(servo_command.velocity[0]) if servo_command.velocity is not None else 0.0
        self.state.feedforward_nm = (float(servo_command.feedforward_effort[0])
                                     if servo_command.feedforward_effort is not None else 0.0)
        self.state.torque_on = not (servo_command.mode and servo_command.mode[0] == "stop")

    class JointOut(NamedTuple):
        joint_state: ServoState

    def on_tick(self, tick: Header) -> JointOut:
        config, state = self.config, self.state
        if state.angle_rad is None:
            state.angle_rad = config.start_angle_rad
            state.setpoint_rad = config.start_angle_rad if state.setpoint_rad is None else state.setpoint_rad
            state.feedforward_nm = config.gravity_torque_nm * math.sin(config.start_angle_rad)
        step_s = (DT if state.last_stamp is None else tick.stamp - state.last_stamp) / config.substeps
        state.last_stamp = tick.stamp
        for _ in range(config.substeps if step_s > 0 else 0):
            effort = 0.0
            if state.torque_on:
                effort = (config.stiffness_nm_rad * (state.setpoint_rad - state.angle_rad)
                          + config.damping_nm_s * (state.setpoint_velocity_rad_s - state.velocity_rad_s)
                          + state.feedforward_nm)
                effort = max(-config.max_effort_nm, min(config.max_effort_nm, effort))
            acceleration = (effort - config.gravity_torque_nm * math.sin(state.angle_rad)
                            - config.friction_nm_s * state.velocity_rad_s) / config.inertia_kg_m2
            state.velocity_rad_s += acceleration * step_s
            state.angle_rad += state.velocity_rad_s * step_s
            state.effort_nm = effort
        return self.JointOut(joint_state=ServoState(
            name=JOINT, position=[state.angle_rad], velocity=[state.velocity_rad_s], effort=[state.effort_nm],
            header=Header(stamp=tick.stamp)))


class RealPendulumHwi(lk.Component):
    """The pendulum's moteus over CAN. Refuses: this example opens no device."""

    def activate(self) -> None:
        raise BackendUnavailable("the pendulum is real (moteus over CAN): this example opens no device. "
                                 "Fix: hardware='twin'")

    def on_servo_command(self, servo_command: ServoCommand) -> None:
        raise BackendUnavailable("never reached: activate refused")

    class JointOut(NamedTuple):
        joint_state: ServoState

    def on_tick(self, tick: Header) -> JointOut:
        raise BackendUnavailable("never reached: activate refused")


HARDWARE = {"twin": TwinPendulumHwi, "real": RealPendulumHwi}


# ---------------------------------------------------------------- the skills: which setpoint, each tick


def approach(position: float, velocity: float, target: float, max_speed: float, max_accel: float) -> tuple[float, float]:
    """One tick of a trapezoidal move: accelerate, cruise, and brake so as to arrive at rest."""
    error = target - position
    wanted = math.copysign(min(max_speed, math.sqrt(2.0 * max_accel * abs(error))), error)
    change = max(-max_accel * DT, min(max_accel * DT, wanted - velocity))
    velocity += change
    return position + velocity * DT, velocity


class PendulumSkills(lk.Component):
    """The skill the supervisor chose -> a servo setpoint each tick, and the skill's phase back to the supervisor.
    Every motion skill starts from where the joint is and how fast it moves, so a switch never jumps."""

    joint_state = lk.In(ServoState, lagged=True)  # WHY lagged: skills -> pendulum -> skills on one thread

    @dataclasses.dataclass(frozen=True)
    class Config:
        max_speed_rad_s: float = math.radians(90.0)
        max_accel_rad_s2: float = math.radians(400.0)
        stop_decel_rad_s2: float = math.radians(300.0)  # WHY gentler than max_accel: a stop is a pull-over
        swing_amplitude_rad: float = math.radians(30.0)
        swing_period_s: float = 2.0
        swing_ramp_s: float = 1.0
        jog_deadman_s: float = 0.25
        limit_rad: float = math.radians(120.0)
        arrive_rad: float = math.radians(0.3)
        gravity_torque_nm: float = GRAVITY_TORQUE_NM  # STAND-IN model of the twin's gravity
        inertia_kg_m2: float = 0.05  # STAND-IN model of the twin's inertia: J x acceleration feedforward

    @dataclasses.dataclass
    class State:
        skill: str = "idle"  # idle until the first joint reading, then hold
        request_id: str = ""
        phase: str = "done"
        entering: bool = False
        args: tuple[float, ...] = ()
        setpoint_rad: float = 0.0
        setpoint_velocity_rad_s: float = 0.0
        measured: tuple[float, float] | None = None
        started_s: float = 0.0
        from_rad: float = 0.0
        jog_heard_s: float = 0.0

    def on_skill_command(self, skill_command: SkillCommand) -> None:
        state = self.state
        if skill_command.skill == "jog" and state.skill == "jog" and skill_command.request_id == state.request_id:
            state.args, state.jog_heard_s = skill_command.args, skill_command.stamp  # one more teleop sample
            return
        state.skill, state.request_id, state.args = skill_command.skill, skill_command.request_id, skill_command.args
        state.entering, state.phase, state.jog_heard_s = True, "running", skill_command.stamp

    def on_joint_state(self, joint_state: ServoState) -> None:
        self.state.measured = (float(joint_state.position[0]), float(joint_state.velocity[0]))

    class SkillOut(NamedTuple):
        servo_command: ServoCommand
        skill_status: SkillStatus

    def on_tick(self, tick: Header) -> SkillOut:  # None until the first reading
        config, state, now = self.config, self.state, tick.stamp
        if state.measured is None:
            return None  # no reading yet: the twin holds where it starts
        angle, velocity = state.measured
        if state.skill == "idle":
            state.skill, state.entering = "hold", True
        if state.entering:
            state.entering, state.started_s, state.from_rad = False, now, angle
            state.setpoint_rad, state.setpoint_velocity_rad_s = angle, 0.0 if state.skill == "hold" else velocity
        position, speed = state.setpoint_rad, state.setpoint_velocity_rad_s
        if state.skill == "hold":
            speed, state.phase = 0.0, "done"
        elif state.skill == "home":
            position, speed = approach(position, speed, 0.0, config.max_speed_rad_s, config.max_accel_rad_s2)
            if abs(position) < config.arrive_rad and abs(speed) < config.max_accel_rad_s2 * DT:
                self.finish(0.0)
        elif state.skill == "stop":
            speed = math.copysign(max(0.0, abs(speed) - config.stop_decel_rad_s2 * DT), speed)
            position += speed * DT
            if speed == 0.0:
                self.finish(position)
        elif state.skill == "swing":
            elapsed = now - state.started_s
            omega = 2.0 * math.pi / config.swing_period_s
            ramp, ramp_rate = min(1.0, elapsed / config.swing_ramp_s), (1.0 / config.swing_ramp_s
                                                                       if elapsed < config.swing_ramp_s else 0.0)
            wave = config.swing_amplitude_rad * math.sin(omega * elapsed)
            position = (1.0 - ramp) * state.from_rad + ramp * wave
            speed = ramp_rate * (wave - state.from_rad) + ramp * config.swing_amplitude_rad * omega * math.cos(
                omega * elapsed)
        elif state.skill == "jog":
            heard = now - state.jog_heard_s <= config.jog_deadman_s
            wanted = math.radians(state.args[0]) if heard else 0.0
            change = config.max_accel_rad_s2 * DT
            speed += max(-change, min(change, wanted - speed))
            position = max(-config.limit_rad, min(config.limit_rad, position + speed * DT))
            if not heard and speed == 0.0:
                self.finish(position)
        elif state.skill == "estop":
            position, speed, state.phase = angle, 0.0, "done"
        acceleration = (speed - state.setpoint_velocity_rad_s) / DT
        state.setpoint_rad, state.setpoint_velocity_rad_s = position, speed
        torque_on = state.skill != "estop"
        # WHY inertia feedforward: without it the servo lags a deceleration and the joint bounces back after rest
        feedforward = config.gravity_torque_nm * math.sin(position) + config.inertia_kg_m2 * acceleration
        return self.SkillOut(
            servo_command=ServoCommand(
                name=JOINT, position=[position], velocity=[speed],
                feedforward_effort=[feedforward],
                mode=("position",) if torque_on else ("stop",), header=Header(stamp=now)),
            skill_status=SkillStatus(stamp=now, request_id=state.request_id, skill=state.skill, phase=state.phase,
                                     angle_rad=angle, velocity_rad_s=velocity, torque_on=torque_on))

    def finish(self, at_rad: float) -> None:
        """A finite skill reached its end: say done, and hold there (the request id stays, so done is attributed)."""
        state = self.state
        state.skill, state.phase, state.setpoint_rad, state.setpoint_velocity_rad_s = "hold", "done", at_rad, 0.0


# ---------------------------------------------------------------- the supervisor: who gets the robot, each tick


class Supervisor(lk.Component):
    """Behaviour-tree style, one pass per tick over everything that arrived since the last tick (the inbox):

    1. e-stop first: any permitted e-stop latches torque off this tick; nothing below can delay it;
    2. refuse what the source may not do (or what nobody understood);
    3. answer queries from the state it has;
    4. reset a latched e-stop (operator only); while latched, refuse motion;
    5. a stop is a request, but always granted: decelerate to rest, then hold;
    6. motion: the highest-priority request wins this tick; it may take the robot from a lower-priority owner.

    Receipts are said on the tick after arrival, with the arrival's stamp. WHY on the tick: one output batch per step,
    and a stream answers at its own rate, as a sensor publishes."""

    skill_status = lk.In(SkillStatus, lagged=True)  # WHY lagged: the skills run after the supervisor each tick

    @dataclasses.dataclass(frozen=True)
    class Config:
        users: tuple[UserRole, ...] = USERS
        unknown_user: UserRole = UNKNOWN_USER

    @dataclasses.dataclass
    class State:
        inbox: list = dataclasses.field(default_factory=list)  # UserIntents since the last tick, in arrival order
        said: list = dataclasses.field(default_factory=list)  # Replies waiting for the tick
        owner: str = ""  # the source that holds the robot; "" = free
        owner_priority: int = -1
        active_request: str = ""
        active_skill: str = "hold"
        running_said: bool = False
        estop_latched: bool = False
        status: SkillStatus | None = None
        seq: int = 0
        command: SkillCommand | None = None

    def on_user_intent(self, user_intent: UserIntent) -> None:
        self.state.inbox.append(user_intent)
        if user_intent.wants_receipt:
            what = user_intent.verb if user_intent.verb != "unknown" else repr(user_intent.said)
            self.say(user_intent, "received", what, stamp=user_intent.stamp)

    def on_skill_status(self, skill_status: SkillStatus) -> None:
        self.state.status = skill_status

    class TickOut(NamedTuple):
        skill_command: SkillCommand
        robot_replies: Replies

    def on_tick(self, tick: Header) -> TickOut:  # None on a quiet tick
        state, now = self.state, tick.stamp
        inbox, state.inbox, state.command = state.inbox, [], None
        self.follow_active_skill(now)
        pending = self.estop_first(inbox, now)  # 1: first, every tick
        pending = self.refuse_unpermitted(pending, now)  # 2
        pending = self.answer_queries(pending, now)  # 3
        pending = self.reset_or_refuse_while_latched(pending, now)  # 4
        pending = self.grant_stops(pending, now)  # 5
        self.arbitrate_motion(pending, now)  # 6
        said, state.said = tuple(state.said), []
        if said:
            state.seq += 1
        if state.command is None and not said:
            return None
        return self.TickOut(skill_command=state.command, robot_replies=Replies(seq=state.seq, items=said) if said else None)

    # ---- the tree's children, in order

    def estop_first(self, inbox: list, now: float) -> list:
        estops = [intent for intent in inbox if intent.verb == "estop" and self.may(intent)]
        if not estops:
            return inbox
        state = self.state
        state.estop_latched = True
        self.take(estops[0], now, "e-stop")
        for intent in estops:
            self.say(intent, "done", f"e-stop: torque OFF{self.at()}; latched until /reset", stamp=now)
        return [intent for intent in inbox if intent not in estops]

    def refuse_unpermitted(self, pending: list, now: float) -> list:
        kept = []
        for intent in pending:
            if intent.verb == "unknown":
                self.say(intent, "refused", f"didn't understand {intent.said!r}; try /help", stamp=now)
            elif not self.may(intent):
                self.say(intent, "refused", f"{intent.source} has no {SKILLS[intent.verb].needs!r} permission for "
                         f"{intent.verb}", stamp=now)
            else:
                kept.append(intent)
        return kept

    def answer_queries(self, pending: list, now: float) -> list:
        kept = []
        for intent in pending:
            if intent.verb == "status":
                self.say(intent, "answer", self.describe(), stamp=now)
            elif intent.verb == "help":
                self.say(intent, "answer", "; ".join(f"/{verb}{' <' + skill.takes + '>' if skill.takes else ''}: "
                                                     f"{skill.help}" for verb, skill in SKILLS.items()), stamp=now)
            else:
                kept.append(intent)
        return kept

    def reset_or_refuse_while_latched(self, pending: list, now: float) -> list:
        state, kept = self.state, []
        for intent in pending:
            if intent.verb == "reset":
                if state.estop_latched:
                    state.estop_latched = False
                    self.take(intent, now, "", skill="hold", becomes_owner=False)
                    self.say(intent, "done", f"e-stop cleared, holding{self.at()}", stamp=now)
                else:
                    self.say(intent, "done", "nothing to reset: e-stop is clear", stamp=now)
            elif state.estop_latched:
                self.say(intent, "refused", "e-stop is latched; an operator must /reset first", stamp=now)
            else:
                kept.append(intent)
        return kept

    def grant_stops(self, pending: list, now: float) -> list:
        stops = [intent for intent in pending if intent.verb == "stop"]
        if stops:  # WHY anyone permitted, whatever their priority: coming to rest is always the safe direction
            self.take(stops[0], now, f"stopped by {stops[0].source}")
            self.say(stops[0], "accepted", f"stopping{self.at()}: decelerating to rest, then hold", stamp=now)
            for intent in stops[1:]:
                self.say(intent, "done", f"already stopping (asked by {stops[0].source})", stamp=now)
            loser_reason = f"lost to a stop from {stops[0].source}"
        else:
            loser_reason = ""
        motion = [intent for intent in pending if intent.verb != "stop"]
        if loser_reason:
            for intent in motion:
                self.say(intent, "refused", loser_reason, stamp=now)
            return []
        return motion

    def arbitrate_motion(self, pending: list, now: float) -> None:
        state = self.state
        if not pending:
            return
        # several samples of one teleop source this tick: the newest speaks for them
        winner = max(pending, key=lambda intent: (self.role(intent).priority, -pending.index(intent)))
        for intent in pending:
            if intent is winner:
                continue
            if intent.verb == "jog" and winner.verb == "jog" and intent.source == winner.source:
                continue
            self.say(intent, "refused", f"lost to {winner.verb} from {winner.source} (priority "
                     f"{self.role(winner).priority} > {self.role(intent).priority})", stamp=now)
        if winner.verb == "jog" and state.active_skill == "jog" and state.owner == winner.source:
            newest = [intent for intent in pending if intent.verb == "jog" and intent.source == winner.source][-1]
            state.command = SkillCommand(stamp=now, request_id=state.active_request, skill="jog", args=newest.args)
            return
        priority = self.role(winner).priority
        if state.owner and state.owner != winner.source and priority <= state.owner_priority:
            self.say(winner, "refused", f"busy: {state.owner} (priority {state.owner_priority}) holds the robot for "
                     f"{state.active_skill}", stamp=now)
            return
        self.take(winner, now, f"preempted by {winner.verb} from {winner.source}")
        self.say(winner, "accepted", f"{winner.verb}{self.at()}", stamp=now)

    def follow_active_skill(self, now: float) -> None:
        """The lifecycle of the request that owns the robot: running once, then done, which frees the robot."""
        state, status = self.state, self.state.status
        if status is None or not state.active_request or status.request_id != state.active_request:
            return
        request = UserIntent(stamp=now, source=state.owner, request_id=state.active_request, verb=state.active_skill)
        if status.phase == "running" and not state.running_said:
            state.running_said = True
            self.say(request, "running", f"{state.active_skill}{self.at()}", stamp=now)
        elif status.phase == "done":
            self.say(request, "done", f"{state.active_skill}{self.at()}", stamp=now)
            state.owner, state.owner_priority, state.active_request, state.active_skill = "", -1, "", "hold"

    # ---- helpers

    def take(self, intent: UserIntent, now: float, why_old_ends: str, skill: str | None = None,
             becomes_owner: bool = True) -> None:
        """`intent` gets the robot: the request that had it ends (and is told why), the skill command goes out."""
        state = self.state
        if state.active_request and why_old_ends:
            ended = UserIntent(stamp=now, source=state.owner, request_id=state.active_request, verb=state.active_skill)
            self.say(ended, "done", f"{state.active_skill} ended: {why_old_ends}", stamp=now)
        skill = skill or intent.verb
        state.command = SkillCommand(stamp=now, request_id=intent.request_id, skill=skill, args=intent.args)
        owns = becomes_owner and skill != "estop"
        state.owner = intent.source if owns else ""
        state.owner_priority = self.role(intent).priority if owns else -1
        state.active_request = intent.request_id if owns else ""
        state.active_skill, state.running_said = skill if owns else "hold", False

    def role(self, intent: UserIntent) -> UserRole:
        return next((role for role in self.config.users if role.source == intent.source), self.config.unknown_user)

    def may(self, intent: UserIntent) -> bool:
        return SKILLS[intent.verb].needs in self.role(intent).may

    def at(self) -> str:
        status = self.state.status
        return "" if status is None else f" at {math.degrees(status.angle_rad):.1f}°"

    def describe(self) -> str:
        state, status = self.state, self.state.status
        if status is None:
            return "no joint reading yet"
        return (f"{status.skill} at {math.degrees(status.angle_rad):.1f}°, "
                f"{math.degrees(status.velocity_rad_s):+.1f}°/s, torque {'on' if status.torque_on else 'OFF'}, "
                f"owner {state.owner or 'none'}, e-stop {'LATCHED' if state.estop_latched else 'clear'}")

    def say(self, intent: UserIntent, status: str, text: str, stamp: float) -> None:
        self.state.said.append(Reply(stamp=stamp, request_id=intent.request_id, source=intent.source,
                                     verb=intent.verb, status=status, text=text))


@dataclasses.dataclass(frozen=True)
class UserText:
    """One line of text from one user: V1's whole input, and V3's text modality. Slash command or free text alike."""

    stamp: float
    source: str
    text: str


class TextParser(lk.Component):
    """Text in -> UserIntent out (V1 and V3's text stream). The robot parses; the front-end only types."""

    # WHY a queue: every line is a request and must be read, never overwritten by the next one
    user_text = lk.In(UserText, queue=64)

    class IntentOut(NamedTuple):
        user_intent: UserIntent

    def on_user_text(self, user_text: UserText) -> IntentOut:
        verb, args = parse_text(user_text.text)
        return self.IntentOut(user_intent=UserIntent(
            stamp=user_text.stamp, source=user_text.source, request_id=text_key(user_text.source, user_text.stamp),
            verb=verb, args=args, said=user_text.text))


# ---------------------------------------------------------------- the driver: every front-end goes through it


@dataclasses.dataclass(frozen=True)
class UserEvent:
    at_s: float
    source: str
    text: str  # slash command or free text, as typed; teleop as "/jog <deg/s>"


# The scripted session, the same for every variant (README: what each line exercises).
SESSION: tuple[UserEvent, ...] = (
    UserEvent(0.10, "zach", "/status"),
    UserEvent(0.20, "guest", "/swing"),  # no motion permission: refused
    UserEvent(0.30, "zach", "please go home"),  # free text
    UserEvent(1.60, "goal_owner_agent", "/home"),  # same tick as zach's, and first: priority, not order, wins
    UserEvent(1.60, "zach", "/swing"),
    UserEvent(3.00, "goal_owner_agent", "/home"),  # zach holds the robot: refused
    UserEvent(3.60, "zach", "stop"),  # mid-swing: decelerate to rest, then hold
    UserEvent(4.10, "goal_owner_agent", "/home"),  # the robot is free again: accepted
    *(UserEvent(round(4.40 + 0.1 * sample, 2), "zach", "/jog 40") for sample in range(5)),  # teleop at 10 Hz
    UserEvent(5.40, "zach", "/swing"),
    UserEvent(6.20, "zach", "/home"),  # queued, priority 100 ...
    UserEvent(6.20, "goal_owner_agent", "/estop"),  # ... and the e-stop still wins, this tick
    UserEvent(6.60, "guest", "where are you"),  # a query: anyone may ask
    UserEvent(7.00, "zach", "/reset"),
)
SESSION_END_S = 7.60


class ReplyLine(NamedTuple):
    stamp: float
    about: str  # the key of the input it answers (V1/V3 text: source@stamp; V2: the request id)
    text: str  # "<status>: <text>"


class TickRecord(NamedTuple):
    stamp: float
    angle_deg: float
    speed_deg_s: float
    torque_on: bool
    skill: str
    owner: str


class Sent(NamedTuple):
    event: UserEvent
    key: str


class Frontend:
    """How one variant's boundary is spoken: what to send for a typed line, how to read the replies. Subclassed in
    each variant file; `system` is that variant's lk.System."""

    system: type
    messages: tuple[type, ...] = ()

    def encode(self, source: str, stamp: float, text: str, request_id: str) -> tuple[list[dict], str]:
        """A typed line -> the updates that carry it (one or more `{input: message}`), and the reply key."""
        raise NotImplementedError

    def replies(self, out: Any) -> tuple[int, list[ReplyLine]]:
        raise NotImplementedError

    def describe(self, inputs: dict) -> str | None:
        """One transcript line for what came in, or None for a tick."""
        raise NotImplementedError


class Driver:
    """Owns one robot System and its transcript. say() appends to the user stream; tick() advances the robot."""

    def __init__(self, frontend: Frontend, hardware: str = "twin", angle_every_s: float = 0.5) -> None:
        self.frontend, self.system = frontend, frontend.system(hardware=hardware)
        self.tick_index, self.seen_seq, self.requests = 0, 0, 0
        self.lines: list[str] = []
        self.replies: list[ReplyLine] = []
        self.ticks: list[TickRecord] = []
        self.stream: list[dict] = []  # every update, in order: the recorded user stream plus the clock
        self.angle_deg, self.angle_every = 0.0, max(1, round(angle_every_s / DT))

    @property
    def next_stamp(self) -> float:
        return round((self.tick_index + 1) * DT, 6)

    def say(self, source: str, text: str) -> str:
        """Append one typed line to the stream; it is read on the next tick. Returns the key its replies carry."""
        self.requests += 1
        updates, key = self.frontend.encode(source, self.next_stamp, text, f"{source}-{self.requests}")
        for inputs in updates:
            self.apply(inputs)
        return key

    def tick(self) -> TickRecord:
        return self.apply({"tick": Header(stamp=self.next_stamp)})

    def apply(self, inputs: dict) -> TickRecord | None:
        """The one door into the robot (live and replayed alike), so a replay must give the same transcript."""
        self.stream.append(inputs)
        if "tick" not in inputs:
            described = self.frontend.describe(inputs)
            if described:
                self.lines.append(f"{self.next_stamp:5.2f} s  in   {described}")
        out = self.system.update(**inputs)
        if "tick" not in inputs:
            return None
        self.tick_index += 1
        stamp = inputs["tick"].stamp
        joint = out.joint_state
        angle, speed = (math.degrees(float(joint.position[0])), math.degrees(float(joint.velocity[0]))) if joint else (0.0, 0.0)
        self.angle_deg = angle
        seq, lines = self.frontend.replies(out)
        if seq > self.seen_seq:
            self.seen_seq = seq
            for line in lines:
                self.replies.append(line)
                self.lines.append(f"{stamp:5.2f} s  out  -> {line.about:<22} {line.text}")
        carried = snapshot(self.system)
        record = TickRecord(stamp=stamp, angle_deg=angle, speed_deg_s=abs(speed),
                            torque_on=carried["pendulum_hwi"].torque_on, skill=carried["skills"].skill,
                            owner=carried["supervisor"].owner)
        self.ticks.append(record)
        if self.tick_index % self.angle_every == 0:
            self.lines.append(f"{stamp:5.2f} s  ..   angle {angle:6.1f}°  speed {speed:+7.1f}°/s  skill "
                              f"{record.skill:<5} owner {record.owner or '-':<16} torque "
                              f"{'on' if record.torque_on else 'OFF'}")
        return record

    def run_for(self, seconds: float) -> None:
        for _ in range(max(0, round(seconds / DT))):
            self.tick()


class SessionResult(NamedTuple):
    lines: list[str]
    sent: list[Sent]
    replies: list[ReplyLine]
    ticks: list[TickRecord]
    stream: list[dict]


def run_session(frontend: Frontend, events: tuple[UserEvent, ...] = SESSION, end_s: float = SESSION_END_S,
                hardware: str = "twin") -> SessionResult:
    """The scripted session: each event goes on the stream just before the tick whose stamp is its time."""
    driver, sent = Driver(frontend, hardware=hardware), []
    by_tick: dict[int, list[UserEvent]] = {}
    for event in events:
        by_tick.setdefault(round(event.at_s / DT), []).append(event)
    for tick_index in range(1, round(end_s / DT) + 1):
        for event in by_tick.get(tick_index, ()):
            sent.append(Sent(event, driver.say(event.source, event.text)))
        driver.tick()
    return SessionResult(driver.lines, sent, driver.replies, driver.ticks, driver.stream)


def replay(frontend: Frontend, stream: list[dict]) -> SessionResult:
    """Feed a recorded stream into a fresh robot, through the same door."""
    driver = Driver(frontend)
    for inputs in stream:
        driver.apply(inputs)
    return SessionResult(driver.lines, [], driver.replies, driver.ticks, driver.stream)


def dump_stream(stream: list[dict]) -> list[dict]:
    """The recorded stream as plain JSON-able dicts: {input: {"_type": Name, field: value}}. A robot_msgs message
    with a nested message (V2's requests carry a Header) is written by its own lossless `to_dict()`."""
    def plain(value: Any) -> Any:
        return dict(value) if isinstance(value, Mapping) else value  # Header.meta is a frozen mapping

    def dump(message: Any) -> dict:
        if isinstance(message, Msg) and any(isinstance(getattr(message, field.name), Msg)
                                            for field in dataclasses.fields(message)):
            return message.to_dict()  # "_type": "interaction/TextRequest"
        return {"_type": type(message).__name__, **{field.name: plain(getattr(message, field.name))
                                                     for field in dataclasses.fields(message)}}

    return [{name: dump(message) for name, message in inputs.items()} for inputs in stream]


def load_stream(dumped: list[dict], frontend: Frontend) -> list[dict]:
    types = {kind.__name__: kind for kind in (*frontend.messages, Header)}

    def rebuild(fields: dict) -> Any:
        if "/" in fields["_type"]:  # a robot_msgs type_name: its own decoder
            return msg_from_dict(fields)
        kind = types[fields["_type"]]
        hints = {field.name: field.type for field in dataclasses.fields(kind)}
        values = {key: tuple(value) if isinstance(value, list) and "tuple" in str(hints[key]) else value
                  for key, value in fields.items() if key != "_type"}
        return kind(**values)

    return [{name: rebuild(fields) for name, fields in inputs.items()} for inputs in dumped]


def print_session(frontend: Frontend, title: str) -> None:
    """Every variant's main(): the scripted session as a transcript, then the real interface's refusal."""
    print(f"== {title}")
    print("   time    dir  what (angles in degrees; 'in' = the user stream, 'out' = the robot's replies)")
    for line in run_session(frontend).lines:
        print(f"  {line}")
    print("== the real pendulum interface, same wiring")
    try:
        frontend.system(hardware="real").update(tick=Header(stamp=DT))
    except BackendUnavailable as error:
        print(f"  refused: {error}")
