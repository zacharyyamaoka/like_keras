"""I1, the inside view (~/like_keras_agent/proposals/inside-view/I1-callback-class.md), and the outside call rule
(README §2 there). Additive: a `forward` component is unchanged, and is the one-callback case.

- Inside: `on_<input>(self, <input>: T) -> SomeOut` callbacks; the return NamedTuple's fields are the outputs it sends,
  `-> None` sends nothing; ports are read from the class; `update(**tick)` runs it inline.
- Outside (Zach, 2026-11-28): a positional port binds to the input of the same name; keyword and one-at-a-time wiring
  stay; the call returns ONE object holding every output port (`world_model_out.state`; since A75 there are no
  facility ports, only the ones the class declares).
- Ports on the component: `.outputs`/`.o`, `.inputs`/`.i`; `batch_wire` fans one output of many into one input;
  `update(**tick)` runs it inline; a System is called, updated and nested like a component.

    env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_inside_view.py
"""

from __future__ import annotations

import dataclasses
from typing import NamedTuple

import pytest

import like_keras as lk
from kpi.support.reporting import LOG, Reporting
from like_keras.component import PortRef
from robot_msgs.std import Header, LogRecord


@dataclasses.dataclass(frozen=True)
class Obs:
    position: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class Action:
    velocity: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class Feedback:
    position: float
    stamp: float


@dataclasses.dataclass(frozen=True)
class State:
    position: float
    velocity: float
    stamp: float


class WorldModel(lk.Component):
    @dataclasses.dataclass(frozen=True)
    class Params:
        gain: float = 0.3

    def activate(self) -> None:
        self.velocity = 0.0
        self.encoder_position: float | None = None
        self.activations = getattr(self, "activations", 0) + 1

    def on_action(self, action: Action) -> None:
        self.velocity = action.velocity

    def on_feedback(self, feedback: Feedback) -> None:
        self.encoder_position = feedback.position

    class StateOut(NamedTuple):
        state: State

    def on_obs(self, obs: Obs) -> StateOut:
        if self.encoder_position is None:
            position = obs.position
        else:
            position = (1 - self.params.gain) * self.encoder_position + self.params.gain * obs.position
        return self.StateOut(state=State(round(position, 4), self.velocity, obs.stamp))


TICKS = [
    {"action": Action(0.5, 0.00), "feedback": Feedback(0.00, 0.00), "obs": Obs(0.10, 0.00)},
    {"feedback": Feedback(0.05, 0.01), "obs": Obs(0.12, 0.01)},
    {"action": Action(-0.2, 0.02), "feedback": Feedback(0.10, 0.02), "obs": Obs(0.14, 0.02)},
]
EXPECTED = [State(0.03, 0.5, 0.0), State(0.071, 0.5, 0.01), State(0.112, -0.2, 0.02)]  # the sketch's real output


class Source(lk.Component):
    obs = lk.Out(Obs)

    def forward(self):
        return Obs(self.now(), self.now())


class Echo(lk.Component):
    value = lk.In(Header)
    out = lk.Out(Header)

    def forward(self, value):
        return value


class Clock(lk.Component):
    value = lk.Out(Header)

    def forward(self):
        return Header(stamp=self.now())


# ---------------------------------------------------------------- inside: ports from the class


def test_ports_are_read_from_the_callbacks():
    assert WorldModel._lk_ins == ("action", "feedback", "obs")  # callback definition order = delivery order
    assert WorldModel._lk_outs == ("state",)
    ports = WorldModel._lk_ports
    assert ports["obs"].type is Obs and ports["state"].type is State and ports["state"].output
    assert all(ports[name].fresh for name in WorldModel._lk_ins), "a callback runs once per arrival, not per tick"
    assert WorldModel.Outputs._fields == ("state",)


def test_step_runs_inline_in_callback_order_and_none_sends_nothing():
    model = WorldModel(gain=0.3)
    assert [model.update(**tick).state for tick in TICKS] == EXPECTED
    assert model.activations == 1, "update() activates once, at its first call"
    assert model.update(action=Action(1.0, 0.03)) == WorldModel.Outputs(state=None), "-> None sends nothing"


def test_one_callback_is_a_plain_method_call():
    model = WorldModel()
    model.activate()
    model.on_feedback(Feedback(0.0, 0.0))
    assert model.on_obs(Obs(0.1, 0.0)) == WorldModel.StateOut(state=State(0.03, 0.0, 0.0))


def test_the_eager_call_runs_one_step_and_returns_the_value_as_forward_does():
    model = WorldModel()
    assert [model(**tick) for tick in TICKS] == EXPECTED


def test_a_forward_component_steps_inline_too():
    assert Echo().update(value=Header(stamp=2.0)) == Echo.Outputs(out=Header(stamp=2.0))
    with pytest.raises(TypeError, match=r"echo.update\(valu=...\): no such input; its inputs: value"):
        Echo().update(valu=Header(stamp=2.0))


def test_several_callbacks_share_one_output_port_and_several_outputs_come_back_in_order():
    class Fuse(lk.Component):
        class Both(NamedTuple):
            state: State
            confidence: float

        class Only(NamedTuple):
            state: State

        def on_obs(self, obs: Obs) -> Both:
            return self.Both(State(obs.position, 0.0, obs.stamp), 1.0)

        def on_feedback(self, feedback: Feedback) -> Only:
            return self.Only(State(feedback.position, 0.0, feedback.stamp))

    assert Fuse._lk_outs == ("state", "confidence")
    assert Fuse().update(feedback=Feedback(2.0, 1.0)) == Fuse.Outputs(state=State(2.0, 0.0, 1.0), confidence=None)
    assert Fuse()(obs=Obs(1.0, 0.0)) == (State(1.0, 0.0, 0.0), 1.0)


def test_explicit_in_keeps_its_timing_and_becomes_fresh():
    class Lagged(lk.Component):
        action = lk.In(Action, lagged=True)

        def on_action(self, action: Action) -> None:
            pass

    port = Lagged._lk_ports["action"]
    assert port.lagged and port.fresh


def test_an_on_component_is_no_role():
    from like_keras.system import is_role

    class Sink(lk.Component):
        def on_obs(self, obs: Obs) -> None:
            pass

    class SinkRole(lk.Component):
        obs = lk.In(Obs)

    assert not is_role(Sink()) and is_role(SinkRole())


# ---------------------------------------------------------------- inside: every refusal names the fix


def refused(match: str):
    return pytest.raises(TypeError, match=match)


def test_forward_and_callbacks_together_are_refused():
    with refused(r"Both defines forward and on_obs.*Fix: one or the other"):

        class Both(lk.Component):
            obs = lk.In(Obs)

            def forward(self, obs):
                return None

            def on_obs(self, obs: Obs) -> None:
                pass


def test_a_callback_takes_exactly_its_input():
    with refused(r"Wrong.on_obs takes \(x\); it must take exactly \(obs\).*def on_obs\(self, obs: <type>\)"):

        class Wrong(lk.Component):
            def on_obs(self, x: Obs) -> None:
                pass


def test_a_callback_input_needs_a_type():
    with refused(r"Untyped.on_obs: annotate its input.*def on_obs\(self, obs: <type>\)"):

        class Untyped(lk.Component):
            def on_obs(self, obs) -> None:
                pass


def test_a_callback_returns_a_named_tuple_or_none():
    with refused(r"Bare.on_obs returns State.*Fix: declare class .*\(NamedTuple\).*or -> None"):

        class Bare(lk.Component):
            def on_obs(self, obs: Obs) -> State:
                return State(0.0, 0.0, 0.0)


def test_an_output_type_clash_between_callbacks_is_refused():
    with refused(r"Clash: output 'state' is State in one callback and float in on_feedback"):

        class Clash(lk.Component):
            class AsState(NamedTuple):
                state: State

            class AsFloat(NamedTuple):
                state: float

            def on_obs(self, obs: Obs) -> AsState:
                return self.AsState(State(0.0, 0.0, 0.0))

            def on_feedback(self, feedback: Feedback) -> AsFloat:
                return self.AsFloat(0.0)


def test_an_explicit_port_that_disagrees_with_the_callback_is_refused():
    with refused(r"Mismatch.obs is In\(.*Action\) but on_obs takes .*Obs"):

        class Mismatch(lk.Component):
            obs = lk.In(Action)

            def on_obs(self, obs: Obs) -> None:
                pass


def test_an_input_without_a_callback_is_refused():
    with refused(r"Orphan.feedback has no on_feedback callback.*Fix: add def on_feedback"):

        class Orphan(lk.Component):
            feedback = lk.In(Feedback)

            def on_obs(self, obs: Obs) -> None:
                pass


def test_returning_something_else_at_run_time_names_the_tuple():
    class Liar(lk.Component):
        class Out1(NamedTuple):
            state: State

        def on_obs(self, obs: Obs) -> Out1:
            return State(0.0, 0.0, 0.0)  # forgot the NamedTuple

    with refused(r"liar.on_obs returned State, not its Out1.*Fix: return self.Out1\(state=...\)"):
        Liar().update(obs=Obs(0.0, 0.0))


# ---------------------------------------------------------------- outside: name-matched positional ports


def build(order: str) -> lk.System:
    with lk.System("cell") as s:
        sensors, actor, actuators = Source(), ActorStub(), ActuatorsStub()
        world_model = WorldModel()
        if order == "named":
            world_model(obs=sensors.obs, action=actor.action, feedback=actuators.feedback)
        elif order == "positional":
            world_model(sensors.obs, actor.action, actuators.feedback)
        else:
            world_model(actuators.feedback, sensors.obs, actor.action)
        actor(world_model.state)
        actuators(actor.action)
    return s


class ActorStub(lk.Component):
    state = lk.In(State, lagged=True)
    action = lk.Out(Action)

    def forward(self, state):
        return Action(0.0, self.now())


class ActuatorsStub(lk.Component):
    action = lk.In(Action)
    feedback = lk.Out(Feedback)

    def forward(self, action):
        return Feedback(0.0, self.now())


def sheet(s: lk.System) -> dict:
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.sensors, s.actor, s.actuators, s.world_model, hz=10)
    found = dep.describe()
    for edge in found["edges"]:
        edge.pop("at")
    found.pop("hash")
    return found


def test_a_positional_port_binds_to_the_same_named_input_and_order_never_matters():
    named, positional, shuffled = (sheet(build(order)) for order in ("named", "positional", "shuffled"))
    assert named == positional == shuffled


def test_a_positional_port_matching_no_input_is_refused_naming_the_fix():
    with refused(r"world_model\(clock.value\): world_model has no input 'value'; its inputs are action, feedback, obs "
                 r"\(at test_inside_view.py:\d+\). Fix: name it, world_model\(<input>=clock.value\)"):
        with lk.System("cell"):
            clock, world_model = Clock(), WorldModel()
            world_model(clock.value)


def test_an_input_bound_twice_in_one_call_is_refused():
    with refused(r"echo\(.*\) binds input 'value' twice \(at test_inside_view.py:\d+\)"):
        with lk.System("cell"):
            clock, echo = Clock(), Echo()
            echo(clock.value, value=clock.value)


def test_positional_values_and_ports_keep_main_s_refusals():
    with refused(r"positional argument.*Fix: name each input, e.g. echo\(value=...\)"):
        Echo()(Header(stamp=0.0))
    with refused(r"passes a port outside a System .*with lk.System"):
        Echo()(Clock().value)
    with refused(r"echo\(Header.*\) passes a value inside `with lk.System\(...\)`.*Fix: pass a port"):
        with lk.System("cell"):
            Echo()(Header(stamp=0.0))


def test_the_call_returns_one_object_holding_every_output_port():
    with lk.System("cell") as s:
        clock, echo = Clock(), Echo()
        echo_out = echo(clock.value)
        s.expose(echo_out.out)
    assert echo_out.out == PortRef(echo, "out") and s._exposed["out"][0] == echo_out.out
    assert echo_out._fields == ("out",), "only the ports the class declares (A75: no facility ports)"
    assert echo_out == echo.outputs == echo.o


def test_unpacking_works_but_attribute_access_is_the_stable_form():
    class Split(lk.Component):
        value = lk.In(Header)
        first = lk.Out(Header)
        second = lk.Out(Header)

        def forward(self, value):
            return value, value

    with lk.System("cell"):
        clock, split = Clock(), Split()
        split_out = split(clock.value)
        first, second = split_out  # shifts if Split gains an output: read by attribute
    assert (first, second) == (split_out.first, split_out.second) == (PortRef(split, "first"), PortRef(split, "second"))


def test_inputs_and_outputs_on_the_component_and_their_short_forms():
    model = WorldModel()
    assert model.inputs == model.i and model.i._fields == ("action", "feedback", "obs")
    assert model.i.obs == PortRef(model, "obs") and model.o.state == model.outputs.state == PortRef(model, "state")


def test_wiring_one_input_at_a_time_and_by_keyword_build_the_same_graph():
    def one_at_a_time() -> lk.System:
        with lk.System("cell") as s:
            sensors, actor, actuators = Source(), ActorStub(), ActuatorsStub()
            world_model = WorldModel()
            world_model(obs=sensors.o.obs)
            world_model(actuators.o.feedback)
            world_model.i  # noqa: B018  (reading ports wires nothing)
            world_model(action=actor.o.action)
            actor(world_model.o.state)
            actuators(actor.o.action)
        return s

    assert sheet(one_at_a_time()) == sheet(build("named"))


def test_a_chained_call_names_the_component_after_the_variable_holding_its_out():
    with lk.System("cell") as s:
        clock = Clock()
        last = Echo()(value=Echo()(clock.value).out)  # echo.out feeds value: the names differ, so it is named
        s.expose(last.out)
    assert sorted(s._children) == ["clock", "echo", "last"] and s._exposed["out"][0].owner is s.last


def test_a_system_binds_positional_ports_by_exposed_name_and_returns_its_out():
    def box() -> lk.System:
        with lk.System("box") as b:
            echo = Echo()
            b.expose(echo.i.value, echo.o.out)
        return b

    with lk.System("cell") as s:
        clock, inner = Clock(), box()
        inner_out = inner(clock.value)
    assert inner_out.out == PortRef(inner, "out") and inner_out._fields == ("out",)
    assert inner.i.value == PortRef(inner, "value")
    assert [(b.dst.name, b.src.name) for b in s._bindings] == [("value", "value")]


def test_a_system_updates_inline_like_a_component():
    with lk.System("box") as box:
        model = WorldModel(gain=0.3)
        box.expose(model.i.obs, model.i.action, model.i.feedback, model.o.state)
    assert [box.update(**tick).state for tick in TICKS] == EXPECTED


# ---------------------------------------------------------------- generated __init__ and __call__


def test_init_and_call_are_generated_from_params_and_callbacks():
    import inspect

    init, call = inspect.signature(WorldModel), inspect.signature(WorldModel.__call__)
    assert str(init) == "(*, gain: 'float' = 0.3)"
    assert list(call.parameters) == ["self", "action", "feedback", "obs"] and call.return_annotation == "WorldModelOut"
    assert "WorldModelOut(state)" in WorldModel.__call__.__doc__
    with pytest.raises(TypeError, match="gian"):
        WorldModel(gian=0.1)


# ---------------------------------------------------------------- batch_wire


class Logger(lk.Component):
    record = lk.In(LogRecord, queue=64)  # its only input: batch_wire(".log", ...) feeds it

    def activate(self) -> None:
        self.paths: list[str] = []

    def on_record(self, record: LogRecord) -> None:
        self.paths.append(record.path)


class Talker(Reporting, lk.Component):
    value = lk.Out(Header)
    log = lk.Out(LOG, monitor=True)  # A75: a log port is the component's own (the ruler's reference domain)

    def forward(self):
        self.log.info("tick")
        return Header(stamp=self.now()), None


def test_batch_wire_fans_one_output_of_many_into_one_input_either_order(tmp_path):
    def talkers() -> lk.System:
        with lk.System("talkers") as t:
            first, second = Talker(), Talker()
            t.expose(first.value)
        return t

    with lk.System("cell") as s:
        alone, group, logger, other = Talker(), talkers(), Logger(), Logger()
        logger.batch_wire(".log", [alone, group])
        other.batch_wire([alone], ".log")
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.alone, s.group, hz=10)
    dep.place(s.logger)
    dep.place(s.other)
    try:
        dep.start(until=0.25)
    finally:
        dep.stop()
    assert sorted(set(s.logger.paths)) == ["cell.alone", "cell.group.first", "cell.group.second"]
    assert s.logger.paths.count("cell.alone") == s.other.paths.count("cell.alone") >= 3


def test_batch_wire_refuses_a_member_without_the_output_naming_it():
    with refused(r"logger.batch_wire\('.state', ...\): echo has no output 'state'; its outputs: out .*Fix: drop it"):
        with lk.System("cell"):
            echo, logger = Echo(), Logger()
            logger.batch_wire(".state", [echo])
    with refused(r"it takes one port name and one list of components"):
        with lk.System("cell"):
            Logger().batch_wire(".log")


# ---------------------------------------------------------------- wired: per arrival, on a backend


def test_a_callback_runs_once_per_arrival_not_once_per_tick():
    class Counter(lk.Component):
        def activate(self) -> None:
            self.calls = 0

        def on_obs(self, obs: Obs) -> None:
            self.calls += 1

    with lk.System("cell") as s:
        source, counter = Source(), Counter()
        counter(source.obs)
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.source, hz=10)
    dep.place(s.counter, hz=100)
    try:
        dep.start(until=0.95)
    finally:
        dep.stop()
    assert s.counter.calls == 10, "10 arrivals at 10 Hz in 0.95 s, though the counter stepped ~95 times"
