"""V2, `UserRequest` stream: typed requests on one stream, text one modality among them; a lifecycle per request.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.v2_request_stream

`RequestStreamPendulum(lk.System)` takes ONE user input, `user_requests`, carrying any `UserRequest`:
- `TextRequest(text)`: chat or voice, parsed inside the robot as in V1;
- `CommandRequest(verb, args)`: what the CLI and the SDK emit, already parsed at the edge;
- `TeleopRequest(name, velocity)`: a teleop sample, rad/s (the edge converts the user's degrees).
Each carries `header`, `request_id`, `source` and the user's raw `text`. Back out comes `user_response`, a batch of
`UserResponse(header, request_id, status, text)` with status received -> accepted | refused -> running -> done, so a
caller follows its own request by id. WHY (Zach,
2026-11-29): "UserRequest Stream and UserResponse Actuator basically" and "every request gets an answer, at least a
confirmed receipt" — still streams, never a blocking call.

The message types are robot_msgs' (`robot_msgs.interaction`, since 2026-11-29: V2 is Zach's default pick, so every robot
can use them; undo = revert that commit here and in robot_msgs). Only the per-tick batch `UserResponses` stays here:
it is the like_keras one-message-per-step gap, not a robot message.

Inside: the same Supervisor, skills and pendulum interface as V1; only `RequestReader` differs from V1's parser.

STAND-IN: the pendulum twin and the keyword parser (common.py).
"""

from __future__ import annotations

import dataclasses
import math
from typing import Any, NamedTuple

from robot_msgs.control import ServoState
from robot_msgs.interaction import CommandRequest, TeleopRequest, TextRequest, UserRequest, UserResponse
from robot_msgs.std import Header

import like_keras as lk

from examples.user_text.common import (HARDWARE, JOINT, SKILLS, Frontend, PendulumSkills, Replies, ReplyLine,
                                       Supervisor, UserIntent, parse_text, print_session)

__all__ = ["UserRequest", "TextRequest", "CommandRequest", "TeleopRequest", "UserResponse", "UserResponses",
           "RequestStreamPendulum", "FRONTEND"]


@dataclasses.dataclass(frozen=True)
class UserResponses:
    """Everything the robot said this tick, as robot_msgs `UserResponse`s (one output message per step), counted by
    `seq`. WHY a batch here, not in robot_msgs: it is the like_keras one-message-per-step gap (README), not a
    message the robot domain needs."""

    seq: int
    items: tuple[UserResponse, ...]


class ResponseWriter(lk.Component):
    """The supervisor's replies, as robot_msgs `UserResponse`s: the request id echoed, the status, the text."""

    class ResponseOut(NamedTuple):
        user_response: UserResponses

    def on_robot_replies(self, robot_replies: Replies) -> ResponseOut:
        return self.ResponseOut(user_response=UserResponses(seq=robot_replies.seq, items=tuple(
            UserResponse(header=Header(stamp=reply.stamp), request_id=reply.request_id, status=reply.status,
                         text=reply.text)
            for reply in robot_replies.items)))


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
        elif isinstance(request, TeleopRequest) and JOINT[0] in request.name:
            # WHY degrees here: the message is SI (rad/s); the shared skills table's jog argument is deg/s
            velocity_deg_s = math.degrees(request.velocity_of(JOINT[0]))
            verb, args, said = "jog", (velocity_deg_s,), f"teleop {velocity_deg_s:+.0f}°/s"
        else:
            verb, said = "unknown", type(request).__name__
        return self.IntentOut(user_intent=UserIntent(stamp=request.header.stamp, source=request.source,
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
        pendulum_hw, response_writer = HARDWARE[self.config.hardware](), ResponseWriter()
        reader_out = reader(user_requests=user_requests)
        pendulum_hw_out = pendulum_hw(servo_command=skills.o.servo_command, tick=tick)
        skills_out = skills(skill_command=supervisor.o.skill_command, joint_state=pendulum_hw_out.joint_state, tick=tick)
        supervisor_out = supervisor(user_intent=reader_out.user_intent, skill_status=skills_out.skill_status, tick=tick)
        writer_out = response_writer(robot_replies=supervisor_out.robot_replies)
        return self.RequestStreamPendulumOut(user_response=writer_out.user_response,
                                             joint_state=pendulum_hw_out.joint_state)


class RequestFrontend(Frontend):
    """The edge parses a slash command into a CommandRequest (or a TeleopRequest for /jog); free text stays text."""

    system = RequestStreamPendulum
    messages = (TextRequest, CommandRequest, TeleopRequest)

    def encode(self, source: str, stamp: float, text: str, request_id: str) -> tuple[list[dict], str]:
        # WHY text on every kind: robot_msgs keeps the user's raw words, so a replay after a parser change is unambiguous
        common = {"header": Header(stamp=stamp), "source": source, "request_id": request_id, "text": text}
        if not text.strip().startswith("/"):
            return [{"user_requests": TextRequest(**common)}], request_id
        verb, args = parse_text(text)
        if verb == "jog":  # degrees at the user's edge -> rad/s in the message (robot_msgs is SI)
            return [{"user_requests": TeleopRequest(**common, name=JOINT, velocity=[math.radians(args[0])])}], request_id
        verb = verb if verb != "unknown" else text.strip()[1:].split(" ")[0]  # the robot refuses it, by id
        return [{"user_requests": CommandRequest(**common, verb=verb, args=args)}], request_id

    def replies(self, out: Any) -> tuple[int, list[ReplyLine]]:
        if out.user_response is None:
            return 0, []
        return out.user_response.seq, [ReplyLine(response.header.stamp, response.request_id,
                                                 f"{response.status}: {response.text}")
                                       for response in out.user_response.items]

    def describe(self, inputs: dict) -> str | None:
        request = inputs["user_requests"]
        if isinstance(request, TextRequest):
            what = f"text {request.text!r}"
        elif isinstance(request, CommandRequest):
            what = f"command {request.verb}{''.join(f' {arg:g}' for arg in request.args)}"
        else:
            what = f"teleop {math.degrees(request.velocity_of(JOINT[0])):+.0f}°/s"
        return f"{request.source:<22} {request.request_id:<20} {what}"


FRONTEND = RequestFrontend()


def main() -> None:
    print_session(FRONTEND, "V2 UserRequest stream: typed requests in, a lifecycle per request out (50 Hz twin)")


if __name__ == "__main__":
    main()
