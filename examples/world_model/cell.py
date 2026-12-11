"""The inside view (I1) and the outside rule (Zach, 2026-11-28), on one component: a world model that fuses what the
sensors saw, what the actor commanded and what the actuators measured into one state.

1. Inside: `WorldModel` writes only Params, activate and one `on_<input>` callback per input. Each callback's return
   annotation is a NamedTuple declared beside it: the outputs it sends (`-> None` sends nothing). The state lives on
   `self`. `__init__` and `__call__` are generated from them (`help(WorldModel)` shows `gain`, the inputs, the outputs).
2. Outside: `world_model_out = world_model(sensors.obs, actor.action, actuators.feedback)`. Each positional port binds
   to the input of its own name; keywords and one input at a time work too. The call returns ONE object holding every
   output port: `world_model_out.state`. Read it by attribute:
   unpacking works, but a new output port would shift it.
3. Ports on the component: `world_model.o.state` (`.outputs`) and `world_model.i.obs` (`.inputs`).
4. `log_sink.batch_wire(".log", [sensors, actor, actuators])`: one output of many, into one input.
5. Inline: `WorldModel().update(obs=..., action=..., feedback=...)`, no graph, backend or thread.
6. A System is a component: `estimator()` wires a world model inside, exposes its ports, and is then called, updated
   and nested exactly as the world model is.

Its peers are scripted stand-ins (they replay SCRIPT), written with `forward`: the one-callback case, unchanged.
The proposal: ~/like_keras_agent/proposals/inside-view/I1-callback-class.md.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -m examples.world_model.cell
"""

from __future__ import annotations

import dataclasses
from typing import Any, NamedTuple

from robot_msgs.std import LogRecord

import like_keras as lk

from examples.log_port import LOG, LogPort

# ---------------------------------------------------------------- the messages (robot_msgs stand-ins, in-process only)


@dataclasses.dataclass(frozen=True)
class Obs:
    """What the sensors saw: the object's position from the camera."""

    position: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class Action:
    """What the actor commanded: a velocity."""

    velocity: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class Feedback:
    """What the actuators measured: the encoder position."""

    position: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class State:
    """The world model's estimate."""

    position: float
    velocity: float
    stamp: float


def fuse(observation: Obs, encoder_position: float | None, velocity: float, gain: float) -> State:
    """The functional core, which never imports lk: blend the camera with the encoder (camera weight = gain) and carry
    the last commanded velocity."""
    if encoder_position is None:
        position = observation.position
    else:
        position = (1 - gain) * encoder_position + gain * observation.position
    return State(position=round(position, 4), velocity=velocity, stamp=observation.stamp)


# ---------------------------------------------------------------- the component (I1)


class WorldModel(lk.Component):
    """Fuses what the sensors saw, what the actor commanded and what the actuators measured into one state."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        gain: float = 0.3  # the camera's weight against the encoder

    def activate(self) -> None:
        self.velocity = 0.0  # the state sits right next to the callbacks that change it
        self.encoder_position: float | None = None

    def on_action(self, action: Action) -> None:  # an input that only updates state: sends nothing
        self.velocity = action.velocity

    def on_feedback(self, feedback: Feedback) -> None:
        self.encoder_position = feedback.position

    class StateOut(NamedTuple):  # the outputs, declared beside the callback that sends them
        state: State

    def on_obs(self, obs: Obs) -> StateOut:  # an observation is what produces a new state
        return self.StateOut(state=fuse(obs, self.encoder_position, self.velocity, self.params.gain))


# ---------------------------------------------------------------- scripted peers (forward: the one-callback case)

SCRIPT: list[dict[str, Any]] = [  # per tick, what each peer publishes (absent: nothing that tick)
    {"action": Action(0.5, 0.00), "feedback": Feedback(0.00, 0.00), "obs": Obs(0.10, 0.00)},
    {"feedback": Feedback(0.05, 0.01), "obs": Obs(0.12, 0.01)},
    {"action": Action(-0.2, 0.02), "feedback": Feedback(0.10, 0.02), "obs": Obs(0.14, 0.02)},
]


class Scripted(LogPort, lk.Component):
    """Replays one SCRIPT column, one row per step (logging what it sent); None once the script ends."""

    def activate(self) -> None:
        self.tick = 0

    def replay(self, column: str) -> Any:
        row = SCRIPT[self.tick] if self.tick < len(SCRIPT) else {}
        self.tick += 1
        if column in row:
            self.log.info("sent %s", column)
        return row.get(column)


class Sensors(Scripted):
    obs = lk.Out(Obs)
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    def forward(self):
        return self.replay("obs")


class Actor(Scripted):
    state = lk.In(State, lagged=True)  # WHY lagged: the loop through the world model closes on one thread
    action = lk.Out(Action)
    log = lk.Out(LOG, monitor=True)

    def forward(self, state):
        return self.replay("action")


class Actuators(Scripted):
    action = lk.In(Action)
    feedback = lk.Out(Feedback)
    log = lk.Out(LOG, monitor=True)

    def forward(self, action):
        return self.replay("feedback")


class Probe(lk.Component):
    """Keeps every state it is sent: what the wired run produced."""

    def activate(self) -> None:
        self.seen: list[State] = []

    def on_state(self, state: State) -> None:
        self.seen.append(state)


class LogSink(lk.Component):
    """Keeps (path, message) of every log record fanned into it."""

    record = lk.In(LogRecord, queue=64)  # WHY a queue: several writers per tick, and each record counts

    def activate(self) -> None:
        self.records: list[tuple[str, str]] = []

    def on_record(self, record: LogRecord) -> None:
        self.records.append((record.path, record.message))


# ---------------------------------------------------------------- outside: flat, and nested (a System is a component)


def cell(gain: float = 0.3) -> lk.System:
    with lk.System("cell") as s:
        sensors, actor, actuators = Sensors(), Actor(), Actuators()
        world_model, probe, log_sink = WorldModel(gain=gain), Probe(), LogSink()
        world_model_out = world_model(sensors.obs, actor.action, actuators.feedback)  # the call is the wiring
        actor_out = actor(world_model_out.state)
        actuators(actor_out.action)  # closes the loop
        probe(state=world_model.o.state)  # a port read off the component: the same port the call returned
        log_sink.batch_wire(".log", [sensors, actor, actuators])
    return s


def estimator(gain: float = 0.3) -> lk.System:
    """A world model boxed as a System: its inside is call-style wiring, its ports are the ones it exposes."""
    with lk.System("estimator") as s:
        world_model = WorldModel(gain=gain)
        s.expose(world_model.i.obs, world_model.i.action, world_model.i.feedback, world_model.o.state)
    return s


def nested_cell(gain: float = 0.3) -> lk.System:
    with lk.System("cell") as s:
        sensors, actor, actuators = Sensors(), Actor(), Actuators()
        box, probe, log_sink = estimator(gain), Probe(), LogSink()
        box_out = box(sensors.obs, actor.action, actuators.feedback)  # called exactly as the world model is
        actor_out = actor(box_out.state)
        actuators(actor_out.action)
        probe(box_out.state)
        # the other order. WHY no `box` (CONTRACT §15 A75): a log port is a component's own, and the world model in the
        # box declares none, so the box has no log to bring; a System brings only its members' ports of that name
        log_sink.batch_wire([sensors, actor, actuators], ".log")
    return s


# ---------------------------------------------------------------- inline and wired


def inline(gain: float = 0.3) -> list[State | None]:
    """Plain Python: no graph, no backend, no thread. One update(**tick) per SCRIPT row."""
    model = WorldModel(gain=gain)
    return [model.update(**tick).state for tick in SCRIPT]


def inline_system(gain: float = 0.3) -> list[State | None]:
    """The boxed world model, inline: a System updates as a component does."""
    box = estimator(gain)
    return [box.update(**tick).state for tick in SCRIPT]


def inline_logs() -> list[tuple[str, str]]:
    """What the three peers log over SCRIPT, run inline: each peer's own records, as the cell names them."""
    records = []
    for name, peer, column in (("sensors", Sensors(), "obs"), ("actor", Actor(), "action"),
                               ("actuators", Actuators(), "feedback")):
        peer.activate()
        for _ in SCRIPT:
            if peer.replay(column) is not None:
                records.append((f"cell.{name}", f"sent {column}"))
    return records


def wired(build=cell, gain: float = 0.3) -> dict[str, list]:
    """The cell on inproc in lockstep, one group at 100 Hz for as many steps as SCRIPT has rows; the log sink
    rate-less (one step per record)."""
    s = build(gain)
    leaves = [child for name, child in s._children.items() if name != "log_sink"]
    dep = lk.Deployment(s, realtime=False)
    dep.place(*leaves, hz=100)
    dep.place(s.log_sink)
    try:
        dep.start(until=(len(SCRIPT) - 0.5) / 100)
    finally:
        dep.stop()
    return {"states": list(s.probe.seen), "logs": list(s.log_sink.records)}


def main() -> None:
    cell().summary()
    nested_cell().summary()
    flat, nested = wired(cell), wired(nested_cell)
    print("inline:", *inline(), sep="\n  ")
    print("wired: ", *flat["states"], sep="\n  ")
    print("wired == inline:", flat["states"] == inline())
    print("nested wired == system inline == inline:", nested["states"] == inline_system() == inline())
    print("batch_wire logs == inline logs:", sorted(flat["logs"]) == sorted(inline_logs()))


if __name__ == "__main__":
    main()
