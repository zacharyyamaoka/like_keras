"""The inside view (I1) and the outside rule, on one component: a world model that fuses what the sensors saw, what
the actor commanded and what the actuators measured into one state.

- I1, the inside: `WorldModel` has one `on_<input>` callback per input. Each callback's parameter is its input and
  type; its return annotation is a NamedTuple declared beside it, the outputs it sends (`-> None` sends nothing). The
  state lives on `self`, next to the callbacks that change it.
- The outside rule: `state = world_model(sensors.obs, actor.action, actuators.feedback)`. Each positional port binds
  to the input of the same name, and the call returns the output port.
- Inline: the same class runs as plain Python, `WorldModel().step(obs=..., action=..., feedback=...)`, with no graph,
  backend or thread; and wired, on inproc in lockstep, it sends the same states.

Its peers are scripted stand-ins (they replay SCRIPT), written with `forward`: the one-callback case, unchanged.
The proposal: ~/like_keras_agent/proposals/inside-view/I1-callback-class.md.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -m examples.world_model.cell
"""

from __future__ import annotations

import dataclasses
from typing import Any, NamedTuple

import like_keras as lk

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


class Scripted(lk.Component):
    """Replays one SCRIPT column, one row per step; None (nothing sent) once the script ends."""

    def activate(self) -> None:
        self.tick = 0

    def replay(self, column: str) -> Any:
        row = SCRIPT[self.tick] if self.tick < len(SCRIPT) else {}
        self.tick += 1
        return row.get(column)


class Sensors(Scripted):
    obs = lk.Out(Obs)

    def forward(self):
        return self.replay("obs")


class Actor(Scripted):
    state = lk.In(State, lagged=True)  # WHY lagged: the loop through the world model closes on one thread
    action = lk.Out(Action)

    def forward(self, state):
        return self.replay("action")


class Actuators(Scripted):
    action = lk.In(Action)
    feedback = lk.Out(Feedback)

    def forward(self, action):
        return self.replay("feedback")


class Probe(lk.Component):
    """Keeps every state it is sent: what the wired run produced."""

    def activate(self) -> None:
        self.seen: list[State] = []

    def on_state(self, state: State) -> None:
        self.seen.append(state)


# ---------------------------------------------------------------- outside, inline, wired


def cell(gain: float = 0.3) -> lk.System:
    with lk.System("cell") as s:
        sensors, actor, actuators = Sensors(), Actor(), Actuators()
        world_model, probe = WorldModel(gain=gain), Probe()
        state = world_model(sensors.obs, actor.action, actuators.feedback)  # the call is the wiring
        action = actor(state)
        feedback = actuators(action)  # closes the loop
        probe(state)
    assert feedback == s.actuators.feedback  # the call returned the output port
    return s


def inline(gain: float = 0.3) -> list[State | None]:
    """Plain Python: no graph, no backend, no thread. One step(**tick) per SCRIPT row."""
    model = WorldModel(gain=gain)
    return [model.step(**tick).state for tick in SCRIPT]


def wired(gain: float = 0.3) -> list[State]:
    """The cell on inproc in lockstep, one group at 100 Hz, for as many steps as SCRIPT has rows."""
    s = cell(gain)
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.sensors, s.actor, s.actuators, s.world_model, s.probe, hz=100)
    try:
        dep.start(until=(len(SCRIPT) - 0.5) / 100)
    finally:
        dep.stop()
    return list(s.probe.seen)


def main() -> None:
    cell().summary()
    print("inline:", *inline(), sep="\n  ")
    print("wired: ", *wired(), sep="\n  ")
    print("wired == inline:", wired() == inline())


if __name__ == "__main__":
    main()
