"""V1, `UserTextStream`: text in, text out. The user is one more sensor of the robot, and text is generic IO.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v1_text_stream

`TextStreamPendulum(lk.System)` takes ONE user input, `user_text` (a `UserText(stamp, source, text)` per line,
from any user, any front-end), and the clock. It gives ONE reply stream, `user_reply` (`RobotText(stamp, in_reply_to,
text)`), and the joint. Slash commands ("/home") and free text ("please go home") arrive the same way; parsing is
inside the robot (`TextParser`). WHY (Zach, 2026-11-29): "TextStream is really the thing no? text is generic IO, the
robot inside can parse it... all user requests of any type can always go through there."

Inside: TextParser -> Supervisor (BT: e-stop first, then permission and priority, then the intent) -> PendulumSkills
-> the pendulum's interface (`hardware="twin" | "real"`, swapped whole). A reply ties to its request by who said it
and when (`in_reply_to = "zach@1.60"`): text has no id of its own.

STAND-IN: the pendulum twin and the keyword parser (common.py).
"""

from __future__ import annotations

import dataclasses
from typing import Any, NamedTuple

from robot_msgs.control import ServoState
from robot_msgs.std import Header

import like_keras as lk

from examples.user_text.common import (HARDWARE, Frontend, PendulumSkills, Replies, ReplyLine, Supervisor, TextParser,
                                       UserText, print_session, text_key)

__all__ = ["UserText", "RobotText", "RobotTexts", "TextStreamPendulum", "FRONTEND"]


@dataclasses.dataclass(frozen=True)
class RobotText:
    """One line the robot says back: `in_reply_to` is the `source@stamp` of the line it answers."""

    stamp: float
    in_reply_to: str
    text: str


@dataclasses.dataclass(frozen=True)
class RobotTexts:
    """Every line the robot said this tick (one output message per step), counted by `seq`."""

    seq: int
    texts: tuple[RobotText, ...]


class ReplyWriter(lk.Component):
    """The supervisor's replies, as text: '<status>: <what>'."""

    class TextOut(NamedTuple):
        user_reply: RobotTexts

    def on_robot_replies(self, robot_replies: Replies) -> TextOut:
        return self.TextOut(user_reply=RobotTexts(seq=robot_replies.seq, texts=tuple(
            RobotText(stamp=reply.stamp, in_reply_to=reply.request_id, text=f"{reply.status}: {reply.text}")
            for reply in robot_replies.items)))


class TextStreamPendulum(lk.System):
    """A pendulum that takes the user's text and the clock; gives its replies as text, and the joint."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"
        supervisor: Supervisor.Config = Supervisor.Config()  # who may do what: the permission table

    class TextStreamPendulumOut(NamedTuple):
        user_reply: RobotTexts
        joint_state: ServoState

    def __call__(self, user_text: UserText, tick: Header) -> TextStreamPendulumOut:
        parser, supervisor, skills = TextParser(), Supervisor(config=self.config.supervisor), PendulumSkills()
        pendulum_hw, reply_writer = HARDWARE[self.config.hardware](), ReplyWriter()
        parser_out = parser(user_text=user_text)
        pendulum_hw_out = pendulum_hw(servo_command=skills.o.servo_command, tick=tick)
        skills_out = skills(skill_command=supervisor.o.skill_command, joint_state=pendulum_hw_out.joint_state, tick=tick)
        supervisor_out = supervisor(user_intent=parser_out.user_intent, skill_status=skills_out.skill_status, tick=tick)
        writer_out = reply_writer(robot_replies=supervisor_out.robot_replies)
        return self.TextStreamPendulumOut(user_reply=writer_out.user_reply, joint_state=pendulum_hw_out.joint_state)


class TextFrontend(Frontend):
    """Every front-end just types: the line goes on the stream as is."""

    system = TextStreamPendulum
    messages = (UserText,)

    def encode(self, source: str, stamp: float, text: str, request_id: str) -> tuple[list[dict], str]:
        return [{"user_text": UserText(stamp=stamp, source=source, text=text)}], text_key(source, stamp)

    def replies(self, out: Any) -> tuple[int, list[ReplyLine]]:
        if out.user_reply is None:
            return 0, []
        return out.user_reply.seq, [ReplyLine(text.stamp, text.in_reply_to, text.text) for text in out.user_reply.texts]

    def describe(self, inputs: dict) -> str | None:
        line = inputs["user_text"]
        return f"{line.source:<22} text {line.text!r}"


FRONTEND = TextFrontend()


def main() -> None:
    print_session(FRONTEND, "V1 UserTextStream: one text stream in, one text stream out (50 Hz pendulum twin)")


if __name__ == "__main__":
    main()
