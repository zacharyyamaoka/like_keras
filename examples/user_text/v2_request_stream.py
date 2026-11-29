"""V2, `UserRequest` stream: typed requests on one stream, text one modality among them; a lifecycle per request.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v2_request_stream

`RequestStreamPendulum(lk.System)` takes ONE user input, `user_requests`, carrying any `UserRequest`:
- `TextRequest(text)`: chat or voice, parsed inside the robot as in V1;
- `CommandRequest(verb, args)`: what the CLI and the SDK emit, already parsed at the edge;
- `TeleopRequest(velocity_deg_s)`: a teleop sample.
Each carries `request_id` and `source`. Back out comes `user_response`: `UserResponse(request_id, status, text)` with
status received -> accepted | refused -> running -> done, so a caller follows its own request by id. WHY (Zach,
2026-11-29): "UserRequest Stream and UserResponse Actuator basically" and "every request gets an answer, at least a
confirmed receipt" — still streams, never a blocking call.

Inside: the same Supervisor, skills and pendulum interface as V1; only `RequestReader` differs from V1's parser.

STAND-IN: the pendulum twin and the keyword parser (common.py).
"""

from __future__ import annotations

import dataclasses
from typing import Any, NamedTuple

from robot_msgs.control import ServoState
from robot_msgs.std import Header

import like_keras as lk

from examples.user_text.common import (HARDWARE, SKILLS, Frontend, PendulumSkills, Replies, Reply, ReplyLine,
                                       Supervisor, UserIntent, parse_text, print_session)

__all__ = ["UserRequest", "TextRequest", "CommandRequest", "TeleopRequest", "UserResponse", "RequestStreamPendulum",
           "FRONTEND"]


@dataclasses.dataclass(frozen=True)
class UserRequest:
    """Anything a user asks, on the one stream. The id is the sender's; the robot only echoes it."""

    stamp: float
    source: str
    request_id: str


@dataclasses.dataclass(frozen=True)
class TextRequest(UserRequest):
    text: str


@dataclasses.dataclass(frozen=True)
class CommandRequest(UserRequest):
    verb: str  # a SKILLS verb; anything else is refused as unknown
    args: tuple[float, ...] = ()


@dataclasses.dataclass(frozen=True)
class TeleopRequest(UserRequest):
    velocity_deg_s: float  # degrees at the user edge; the skills convert to SI


UserResponse = Reply  # WHY the supervisor's Reply as is: it already carries request_id, status and text
UserResponses = Replies  # everything said this tick, one output message per step


class RequestReader(lk.Component):
    """Any UserRequest -> the UserIntent the supervisor reads. Only text needs parsing here."""

    user_requests = lk.In(UserRequest, queue=64)  # WHY a queue: every request is read, never overwritten

    class IntentOut(NamedTuple):
        user_intent: UserIntent

    def on_user_requests(self, user_requests: UserRequest) -> IntentOut:
        request = user_requests
        said, args = "", ()
        if isinstance(request, TextRequest):
            (verb, args), said = parse_text(request.text), request.text
        elif isinstance(request, CommandRequest):
            verb, args, said = (request.verb if request.verb in SKILLS else "unknown"), request.args, request.verb
        elif isinstance(request, TeleopRequest):
            verb, args, said = "jog", (request.velocity_deg_s,), f"teleop {request.velocity_deg_s:+.0f}°/s"
        else:
            verb, said = "unknown", type(request).__name__
        return self.IntentOut(user_intent=UserIntent(stamp=request.stamp, source=request.source,
                                                     request_id=request.request_id, verb=verb, args=args, said=said))


class RequestStreamPendulum(lk.System):
    """A pendulum that takes the users' requests and the clock; gives a response per request, and the joint."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"
        supervisor: Supervisor.Config = Supervisor.Config()  # who may do what: the permission table

    class RequestStreamPendulumOut(NamedTuple):
        user_response: UserResponses
        joint_state: ServoState

    def __call__(self, user_requests: UserRequest, tick: Header) -> RequestStreamPendulumOut:
        reader, supervisor, skills = RequestReader(), Supervisor(config=self.config.supervisor), PendulumSkills()
        pendulum_hwi = HARDWARE[self.config.hardware]()
        reader_out = reader(user_requests=user_requests)
        pendulum_out = pendulum_hwi(servo_command=skills.o.servo_command, tick=tick)
        skills_out = skills(skill_command=supervisor.o.skill_command, joint_state=pendulum_out.joint_state, tick=tick)
        supervisor_out = supervisor(user_intent=reader_out.user_intent, skill_status=skills_out.skill_status, tick=tick)
        return self.RequestStreamPendulumOut(user_response=supervisor_out.robot_replies,
                                             joint_state=pendulum_out.joint_state)


class RequestFrontend(Frontend):
    """The edge parses a slash command into a CommandRequest (or a TeleopRequest for /jog); free text stays text."""

    system = RequestStreamPendulum
    messages = (TextRequest, CommandRequest, TeleopRequest)

    def encode(self, source: str, stamp: float, text: str, request_id: str) -> tuple[list[dict], str]:
        common = {"stamp": stamp, "source": source, "request_id": request_id}
        if not text.strip().startswith("/"):
            return [{"user_requests": TextRequest(**common, text=text)}], request_id
        verb, args = parse_text(text)
        if verb == "jog":
            return [{"user_requests": TeleopRequest(**common, velocity_deg_s=args[0])}], request_id
        verb = verb if verb != "unknown" else text.strip()[1:].split(" ")[0]  # the robot refuses it, by id
        return [{"user_requests": CommandRequest(**common, verb=verb, args=args)}], request_id

    def replies(self, out: Any) -> tuple[int, list[ReplyLine]]:
        if out.user_response is None:
            return 0, []
        return out.user_response.seq, [ReplyLine(response.stamp, response.request_id,
                                                 f"{response.status}: {response.text}")
                                       for response in out.user_response.items]

    def describe(self, inputs: dict) -> str | None:
        request = inputs["user_requests"]
        if isinstance(request, TextRequest):
            what = f"text {request.text!r}"
        elif isinstance(request, CommandRequest):
            what = f"command {request.verb}{''.join(f' {arg:g}' for arg in request.args)}"
        else:
            what = f"teleop {request.velocity_deg_s:+.0f}°/s"
        return f"{request.source:<22} {request.request_id:<20} {what}"


FRONTEND = RequestFrontend()


def main() -> None:
    print_session(FRONTEND, "V2 UserRequest stream: typed requests in, a lifecycle per request out (50 Hz twin)")


if __name__ == "__main__":
    main()
