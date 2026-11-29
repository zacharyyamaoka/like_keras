"""V3, one sensor per modality: text, teleop and the e-stop button each come in on their own input.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v3_sensor_per_modality

`ModalityPendulum(lk.System)` takes three user inputs and the clock:
- `user_text`: `UserText(stamp, source, text)` from chat, CLI or voice, parsed inside the robot as in V1;
- `teleop`: `TeleopVelocity(stamp, source, velocity_deg_s)`, a stick sampled at its own rate: a sensor stream, so
  no receipt per sample (the robot says when teleop takes the robot and when it lets go);
- `estop`: `EstopButton(stamp, pressed)`, a level, like the physical button: a press latches torque off.
Replies come back on `user_reply` as V1's text. Each modality's reader turns its input into the same `UserIntent`, and
the three are fanned into the supervisor's one input (a list of writers). WHY show it: Zach, 2026-11-29: "it could
possibly be like a Teleop input stream as well... thats almost like another sensor. UserTextStream is for this
particular input modality from the user." This variant takes that literally, to show what it costs and buys.

STAND-IN: the pendulum twin and the keyword parser (common.py).
"""

from __future__ import annotations

import dataclasses
from typing import Any, NamedTuple

from robot_msgs.control import ServoState
from robot_msgs.std import Header

import like_keras as lk

from examples.user_text.common import (HARDWARE, Frontend, PendulumSkills, ReplyLine, Supervisor, TextParser,
                                       UserIntent, UserText, parse_text, print_session, text_key)
from examples.user_text.v1_text_stream import ReplyWriter, RobotTexts

__all__ = ["UserText", "TeleopVelocity", "EstopButton", "ModalityPendulum", "FRONTEND"]


@dataclasses.dataclass(frozen=True)
class TeleopVelocity:
    stamp: float
    source: str
    velocity_deg_s: float


@dataclasses.dataclass(frozen=True)
class EstopButton:
    """The button's level. It carries no user: whoever pressed it, the robot only knows the button did."""

    stamp: float
    pressed: bool


class TeleopReader(lk.Component):
    """A teleop sample -> a jog intent. No receipt: a sample is a sensor reading, not a request."""

    class IntentOut(NamedTuple):
        user_intent: UserIntent

    def on_teleop(self, teleop: TeleopVelocity) -> IntentOut:
        return self.IntentOut(user_intent=UserIntent(
            stamp=teleop.stamp, source=teleop.source, request_id=f"teleop:{text_key(teleop.source, teleop.stamp)}",
            verb="jog", args=(teleop.velocity_deg_s,), said=f"teleop {teleop.velocity_deg_s:+.0f}°/s",
            wants_receipt=False))


class EstopButtonReader(lk.Component):
    """The button's level -> an e-stop intent on each press (released -> pressed)."""

    @dataclasses.dataclass
    class State:
        pressed: bool = False

    class IntentOut(NamedTuple):
        user_intent: UserIntent

    def on_estop(self, estop: EstopButton) -> IntentOut:
        pressed_now = estop.pressed and not self.state.pressed
        self.state.pressed = estop.pressed
        if not pressed_now:
            return None
        return self.IntentOut(user_intent=UserIntent(stamp=estop.stamp, source="estop_button",
                                                     request_id=text_key("estop_button", estop.stamp), verb="estop",
                                                     said="button"))


class ModalityPendulum(lk.System):
    """A pendulum with a text input, a teleop input and an e-stop button; gives replies as text, and the joint."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"
        supervisor: Supervisor.Config = Supervisor.Config()  # who may do what: the permission table

    class ModalityPendulumOut(NamedTuple):
        user_reply: RobotTexts
        joint_state: ServoState

    def __call__(self, user_text: UserText, teleop: TeleopVelocity, estop: EstopButton,
                 tick: Header) -> ModalityPendulumOut:
        parser, teleop_reader, button_reader = TextParser(), TeleopReader(), EstopButtonReader()
        supervisor, skills = Supervisor(config=self.config.supervisor), PendulumSkills()
        pendulum_hw, reply_writer = HARDWARE[self.config.hardware](), ReplyWriter()
        parser_out = parser(user_text=user_text)
        teleop_out = teleop_reader(teleop=teleop)
        button_out = button_reader(estop=estop)
        pendulum_hw_out = pendulum_hw(servo_command=skills.o.servo_command, tick=tick)
        skills_out = skills(skill_command=supervisor.o.skill_command, joint_state=pendulum_hw_out.joint_state, tick=tick)
        supervisor_out = supervisor(
            user_intent=[parser_out.user_intent, teleop_out.user_intent, button_out.user_intent],  # fan-in (A53)
            skill_status=skills_out.skill_status, tick=tick)
        writer_out = reply_writer(robot_replies=supervisor_out.robot_replies)
        return self.ModalityPendulumOut(user_reply=writer_out.user_reply, joint_state=pendulum_hw_out.joint_state)


class ModalityFrontend(Frontend):
    """A typed line goes to the input of its modality: /jog to teleop, /estop presses the button (and /reset lets
    it go first), everything else is text."""

    system = ModalityPendulum
    messages = (UserText, TeleopVelocity, EstopButton)

    def encode(self, source: str, stamp: float, text: str, request_id: str) -> tuple[list[dict], str]:
        verb, args = parse_text(text) if text.strip().startswith("/") else ("text", ())
        if verb == "jog":
            return ([{"teleop": TeleopVelocity(stamp=stamp, source=source, velocity_deg_s=args[0])}],
                    f"teleop:{text_key(source, stamp)}")
        if verb == "estop":
            return [{"estop": EstopButton(stamp=stamp, pressed=True)}], text_key("estop_button", stamp)
        updates = [{"user_text": UserText(stamp=stamp, source=source, text=text)}]
        if verb == "reset":
            updates.insert(0, {"estop": EstopButton(stamp=stamp, pressed=False)})
        return updates, text_key(source, stamp)

    def replies(self, out: Any) -> tuple[int, list[ReplyLine]]:
        if out.user_reply is None:
            return 0, []
        return out.user_reply.seq, [ReplyLine(text.stamp, text.in_reply_to, text.text) for text in out.user_reply.texts]

    def describe(self, inputs: dict) -> str | None:
        if "user_text" in inputs:
            line = inputs["user_text"]
            return f"{line.source:<22} text   {line.text!r}"
        if "teleop" in inputs:
            sample = inputs["teleop"]
            return f"{sample.source:<22} teleop {sample.velocity_deg_s:+.0f}°/s"
        return f"{'(button)':<22} estop  {'PRESSED' if inputs['estop'].pressed else 'released'}"


FRONTEND = ModalityFrontend()


def main() -> None:
    print_session(FRONTEND, "V3 one sensor per modality: text, teleop and an e-stop button in, text out (50 Hz twin)")


if __name__ == "__main__":
    main()
