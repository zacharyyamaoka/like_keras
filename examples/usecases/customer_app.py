"""The Customer App as the outside of a deployment: requests in on `user_request`, status out on `user_response`.

Stands for the Customer App's one command seam (`customer_app_agent/contract/README.md`, "The like_keras mapping";
`like_keras_agent/feedback/2026-11-30-customer-app-command-seam.md`): every button, the assistant and WhatsApp send
intent on the Deployment's `user_request` port and read `user_response`, never a private path. A long-running request
streams received → accepted → running → done (robot_msgs.interaction), as in examples/user_text: the user is a sensor.

    app 10 Hz, chance 0.2 ──user_request──▶ ┌ robot ───────────────────────────────────────────────┐
     (its own process)                       │ ops (per request) ──job──▶ worker (per job, 100 ms)   │
                                             │   └─received/accepted─┐        └─running/done─┐      │
    inbox (per line) ◀──user_response────────│──────────── status (per line) ◀──────────────┘      │
                                             └──────────────────────────────────────────────────────┘

The robot exposes `user_request` and `user_response`; the app sits outside it. Wanted (A58): the app is the
Deployment's child, wired to `dep.user_request` / `dep.user_response` with `dep.live` (`place_outside` below; it runs
on both backends when the robot is the Deployment's top System). The harness deploys a wrapper System holding the use
case and its taps, which exposes nothing, so its `dep.user_request` has nothing behind it: `system()` therefore wires
the app as the robot's sibling, the form that runs under the harness today.
"""

from __future__ import annotations

import dataclasses

from robot_msgs.interaction import CommandRequest, UserRequest, UserResponse
from robot_msgs.std import Header

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("customer_app_msgs", version="0.1"))
VERBS = ("pause", "resume", "stop", "start")
CHANNELS = ("app", "panel", "whatsapp", "assistant")


@msgs.message("customer_app/JobStep")
@dataclasses.dataclass(frozen=True)
class JobStep:
    stamp: float
    request_id: str
    verb: str
    step: int


def random_request(box: Mock) -> CommandRequest:
    """A `command.v1` as the Ops API maps it: verb = the command verb, request_id = the command id, source = channel."""
    verb = box.rng.choice(VERBS)
    return CommandRequest(header=Header(stamp=box.now()), request_id=f"cmd-{box.steps}",
                          source=box.rng.choice(CHANNELS), text=f"/{verb}", verb=verb)


def random_response(status: str):
    def make(box: Mock) -> UserResponse:
        return UserResponse(header=Header(stamp=box.now()), request_id=f"cmd-{box.rng.randrange(1000)}", status=status)
    return make


# ---------------------------------------------------------------- the boxes: ports only


class App(Mock):
    """The Customer App: a person taps a button now and then."""

    user_request = lk.Out(UserRequest)
    make = {"user_request": random_request}


class AppInbox(Mock):
    """The app's side of the response stream: every status line, each once."""

    user_response = lk.In(UserResponse, queue=64)


class Ops(Mock):
    """Turns a request into job steps; says received and accepted at once."""

    user_request = lk.In(UserRequest, queue=16)  # every request is read, never overwritten
    job = lk.Out(JobStep)
    received = lk.Out(UserResponse)
    make = {"received": random_response("accepted")}


class Worker(Mock):
    job = lk.In(JobStep, queue=8)
    progress = lk.Out(UserResponse)
    make = {"progress": random_response("done")}


class Status(Mock):
    """The one writer of the response stream: what ops and the worker said, in the order they said it."""

    lifecycle = lk.In(UserResponse, queue=64)  # (`update` is taken: Component.update)
    user_response = lk.Out(UserResponse)
    make = {"user_response": random_response("running")}


# ---------------------------------------------------------------- the wiring


def robot_system() -> lk.System:
    """The robot as the app sees it: `user_request` in, `user_response` out, nothing else."""
    with lk.System("robot") as s:
        ops, worker, status = Ops(), Worker(work_s=0.100), Status()
        worker_out = worker(ops.o.job)
        status_out = status(lifecycle=[ops.o.received, worker_out.progress])  # two writers, one stream (A53)
        s.expose(ops.i.user_request, status_out.user_response)
    return s


def system() -> lk.System:
    with lk.System("customer_app") as s:
        app, robot, inbox = App(chance=0.2, seed=7), robot_system(), AppInbox()
        robot_out = robot(app.o.user_request)
        inbox(robot_out.user_response)
    return s


# ---------------------------------------------------------------- the placement: who runs where, how fast


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.app, process="app", hz=10)  # a person taps now and then
    dep.place(cell.inbox, process="app")  # rate-less: one step per status line
    dep.place(cell.robot.ops, process="robot")  # one step per request
    dep.place(cell.robot.worker, process="robot")  # one step per job step
    dep.place(cell.robot.status, process="robot")  # one step per status line


def place_outside(dep: lk.Deployment, robot: lk.System) -> None:
    """The form the seam wants, for `lk.Deployment(robot_system())`: the app outside the robot, on the declared ports.
    WHY not used by the harness: see the module docstring. And `live.add` takes no `process=`, so the app runs in
    process `main`, not a process of its own."""
    dep.place(robot.ops, process="robot")
    dep.place(robot.worker, process="robot")
    dep.place(robot.status, process="robot")
    with dep.live as live:  # one change, checked once: the app's wire binds the robot's exposed input
        app = live.add(App(chance=0.2, seed=7), "app", into=dep, hz=10)
        live.connect(app.o.user_request, dep.user_request)
        live.add(AppInbox(), "inbox", user_response=dep.user_response)
