"""S1, the typed system class (~/like_keras_agent/proposals/system/S1-typed-class.md): `class Robot(lk.System)` whose
`__call__(self, goal: Goal) -> RobotOut` signature is the boundary and whose body is the inside wiring, traced once on
placeholder ports when the system is made. Additive: `lk.System("name")` with add/wire/expose and the live `with`
block are unchanged (tests/test_inside_view.py, tests/test_p1_call.py).

    env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_system_class.py
"""

from __future__ import annotations

import inspect
from typing import NamedTuple

import pytest

import like_keras as lk
from examples.robot_cell import cell as example
from examples.robot_cell.cell import (
    Action,
    Actor,
    Actuators,
    Cell,
    Conveyor,
    Feedback,
    Goal,
    Logger,
    Obs,
    Planner,
    Robot,
    Sensors,
    State,
    WorldModel,
)
from like_keras.component import PortRef, as_ref
from like_keras.system import graph


def refused(match: str):
    return pytest.raises(TypeError, match=match)


def edges(top: lk.System) -> list[tuple[str, str, str, str]]:
    """The flattened leaf graph, by leaf name (the leaf names are unique in the example)."""
    return sorted((e.src._lk.name, e.src_port, e.dst._lk.name, e.dst_port) for e in graph(top).edges)


def own_edges(system: lk.System) -> list[str]:
    """One level: what a block view draws when it steps into this system."""
    lines = [f"{b.src.owner._lk.name}.{b.src.name} -> {b.dst.owner._lk.name}.{b.dst.name}" for b in system._bindings]
    for name, (ref, _) in system._exposed.items():
        lines.append(f"[{name}] {'<-' if ref.name in ref.owner._lk_output_names() else '->'} "
                     f"{ref.owner._lk.name}.{ref.name}")
    return sorted(lines)


# ---------------------------------------------------------------- 1. the signature is the boundary


def test_the_signature_is_the_boundary_and_the_ports_come_from_it():
    robot = Robot()
    assert robot.inputs._fields == robot.i._fields == ("goal",)
    assert robot.outputs._fields == robot.o._fields == ("state",)  # A75: no port like_keras adds
    assert robot.i.goal == PortRef(robot, "goal") and robot.o.state == PortRef(robot, "state")
    shown = inspect.signature(Robot.__call__)  # help(), the IDE and an agent read the author's def
    assert list(shown.parameters) == ["self", "goal"] and shown.return_annotation == "RobotOut"


def test_params_are_the_frozen_dataclass_and_name_defaults_to_the_class():
    robot = Robot(gain=0.5)
    assert robot.params.gain == 0.5 and robot.world_model.params.gain == 0.5
    assert robot._lk.name == "robot" and Robot(name="left")._lk.name == "left"
    assert "gain: 'float' = 0.3" in str(inspect.signature(Robot))
    with pytest.raises(TypeError, match="gian"):
        Robot(gian=0.1)


def test_step_in_shows_the_body_s_wiring_and_only_the_returned_outputs_are_exposed():
    robot = Robot()
    assert sorted(robot._children) == ["actor", "actuators", "sensors", "world_model"]  # named after the body's locals
    assert own_edges(robot) == sorted([
        "sensors.obs -> world_model.obs",
        "actor.action -> world_model.action",
        "actuators.feedback -> world_model.feedback",
        "world_model.state -> actor.state",
        "actor.action -> actuators.action",
        "actuators.feedback -> sensors.feedback",
        "[goal] -> actor.goal",
        "[state] <- world_model.state",
    ])
    assert list(Conveyor()._exposed) == ["speed", "item", "belt"]


def test_an_output_nobody_reads_is_not_exposed_unless_returned():
    class Tap(lk.System):
        class TapOut(NamedTuple):
            obs: Obs

        def __call__(self, feedback: Feedback) -> TapOut:
            sensors, world_model = Sensors(), WorldModel()
            sensors_out = sensors(feedback)
            world_model(sensors_out.obs)  # world_model.state is read by nobody, and is not an output
            return self.TapOut(obs=sensors_out.obs)

    tap = Tap()
    assert tap._lk_output_names() == ("obs",) and tap._lk_input_names() == ("feedback",)


def test_the_body_runs_once_when_the_system_is_made_never_on_a_parent_s_call():
    runs = []

    class Counted(lk.System):
        class CountedOut(NamedTuple):
            obs: Obs

        def __call__(self, feedback: Feedback) -> CountedOut:
            runs.append(self)
            sensors = Sensors()
            return self.CountedOut(obs=sensors(feedback).obs)

    with lk.System("cell") as s:
        actuators, box = Actuators(), Counted()
        box(actuators.o.feedback)
    assert runs == [box] and s._children["box"] is box


# ---------------------------------------------------------------- 2. refusals, each naming the fix


def test_a_callback_on_a_system_is_refused_with_the_fix():
    with refused(r"Broken.on_goal: a System has no callbacks of its own.*Fix: put it in a Component"):

        class Broken(lk.System):
            def on_goal(self, goal: Goal) -> None: ...

            def __call__(self, goal: Goal) -> Robot.RobotOut: ...


def test_a_forward_on_a_system_is_refused_with_the_fix():
    with refused(r"Busy.forward: a System has no callbacks of its own.*Fix: put it in a Component"):

        class Busy(lk.System):
            def forward(self, goal): ...


def test_an_unannotated_input_and_a_non_namedtuple_return_are_refused_at_the_class():
    with refused(r"Loose.__call__: annotate input 'goal' with its message type.*Fix: def __call__\(self, goal: <type>"):

        class Loose(lk.System):
            def __call__(self, goal) -> Robot.RobotOut: ...

    with refused(r"Flat.__call__ returns State: .*Fix: declare class FlatOut\(NamedTuple\)"):

        class Flat(lk.System):
            def __call__(self, goal: Goal) -> State: ...


def test_returning_something_else_is_refused_naming_the_out():
    class Empty(lk.System):
        class EmptyOut(NamedTuple):
            obs: Obs

        def __call__(self, feedback: Feedback) -> EmptyOut:
            Sensors()(feedback)

    with refused(r"Empty.__call__ returned None, not its EmptyOut.*Fix: return self.EmptyOut\(obs=<a child's output>\)"):
        Empty()


def test_an_input_the_body_never_wires_is_refused():
    class Deaf(lk.System):
        class DeafOut(NamedTuple):
            obs: Obs

        def __call__(self, feedback: Feedback, goal: Goal) -> DeafOut:
            return self.DeafOut(obs=Sensors()(feedback).obs)

    with refused(r"Deaf.__call__ never wires its input 'goal' into a child.*Fix: pass goal to the child that reads "
                 "it, or drop the parameter"):
        Deaf()


def test_an_input_into_a_child_of_another_type_is_refused():
    class Crossed(lk.System):
        class CrossedOut(NamedTuple):
            obs: Obs

        def __call__(self, feedback: Action) -> CrossedOut:
            return self.CrossedOut(obs=Sensors()(feedback=feedback).obs)

    with pytest.raises(ValueError, match=r"sensors.feedback takes .*Feedback but crossed.feedback sends .*Action"):
        Crossed()


def test_expose_inside_a_typed_body_is_refused_the_signature_is_the_boundary():
    class Leaky(lk.System):
        class LeakyOut(NamedTuple):
            obs: Obs

        def __call__(self, feedback: Feedback) -> LeakyOut:
            sensors = Sensors()
            sensors(feedback)
            self.expose(sensors.o.obs)
            return self.LeakyOut(obs=sensors.o.obs)

    with refused(r"Leaky.__call__ calls expose\(\.\.\.\) .*: a typed System's boundary is its __call__ signature. "
                 r"Fix: take an input as a parameter, return an output in LeakyOut"):
        Leaky()


def test_an_input_returned_as_an_output_is_refused():
    class Through(lk.System):
        class ThroughOut(NamedTuple):
            feedback: Feedback

        def __call__(self, feedback: Feedback) -> ThroughOut:
            Sensors()(feedback)
            return self.ThroughOut(feedback=feedback)

    with refused(r"Through.__call__ returns its input 'feedback' as output 'feedback'.*Fix: return a child's output"):
        Through()


def test_an_output_of_another_type_than_declared_is_refused():
    class Liar(lk.System):
        class LiarOut(NamedTuple):
            obs: State

        def __call__(self, feedback: Feedback) -> LiarOut:
            return self.LiarOut(obs=Sensors()(feedback).obs)

    with refused(r"Liar.__call__ returns output 'obs' as .*Obs, but LiarOut declares .*State"):
        Liar()


# ---------------------------------------------------------------- 3. one input into two children


def test_one_input_into_two_children_exposes_both_under_one_name_and_feeds_both_inline():
    class Twins(lk.System):
        class TwinsOut(NamedTuple):
            left: Feedback
            right: Feedback

        def __call__(self, action: Action) -> TwinsOut:
            left_motor, right_motor = Actuators(), Actuators()
            return self.TwinsOut(left=left_motor(action).feedback, right=right_motor(action).feedback)

    twins = Twins()
    assert twins._lk_input_names() == ("action",)
    assert sorted(ref.owner._lk.name for ref in graph(twins).exposed_in["action"]) == ["left_motor", "right_motor"]
    out = twins.update(action=Action(1.0))
    assert type(out) is Twins.TwinsOut and out == Twins.TwinsOut(Feedback(0.1), Feedback(0.1))


# ---------------------------------------------------------------- 4. it nests and wires exactly like a component


def test_a_system_is_called_like_a_component_and_returns_its_out():
    with lk.System("cell") as s:
        planner, robot = Planner(), Robot()
        robot_out = robot(planner.o.goal)
    assert robot_out.state == PortRef(robot, "state") and robot_out._fields == ("state",)
    assert as_ref(robot.log) == PortRef(robot, "log")  # A21 by name (A75): every inside component's own log port
    assert [(b.dst.owner._lk.name, b.dst.name, b.src.owner._lk.name, b.src.name) for b in s._bindings] == [
        ("robot", "goal", "planner", "goal")]


def test_the_cell_steps_out_to_one_block_per_system():
    cell = Cell()
    assert sorted(cell._children) == ["conveyor", "logger", "planner", "robot"]
    assert isinstance(cell.robot, Robot) and isinstance(cell.conveyor, Conveyor)
    assert own_edges(cell) == sorted([
        "planner.goal -> robot.goal",
        "planner.speed -> conveyor.speed",
        "conveyor.item -> planner.item",
        "robot.state -> planner.state",
        "robot.log -> logger.record",
        "conveyor.log -> logger.record",
        "planner.log -> logger.record",
        "[order] -> planner.order",
        "[state] <- robot.state",
        "[item] <- conveyor.item",
    ])


def test_nested_is_the_flat_graph():
    nested, flat = Cell(), example.flat_cell()
    assert edges(nested) == edges(flat)
    assert len(graph(nested).leaves) == 8 and not graph(nested).failures
    assert example.inline(nested)["seen"] == example.inline(flat)["seen"]


def test_two_instances_keep_their_own_insides_and_params():
    with lk.System("cell") as s:
        planner = Planner()
        left, right = Robot(gain=0.1), Robot(gain=0.9)
        left(planner.o.goal)
        right(planner.o.goal)
    assert s.left.world_model is not s.right.world_model
    assert (s.left.world_model.params.gain, s.right.world_model.params.gain) == (0.1, 0.9)
    assert {leaf.split(".")[1] for leaf in (lk.system.path(x) for x in graph(s).leaves)} == {"planner", "left", "right"}


def test_a_live_builder_nests_inside_a_typed_body():
    def motor() -> lk.System:
        with lk.System("motor") as b:
            actuators = Actuators()
            b.expose(actuators.i.action, actuators.o.feedback)
        return b

    class Seeing(lk.System):
        class SeeingOut(NamedTuple):
            obs: Obs

        def __call__(self, action: Action) -> SeeingOut:
            box, sensors = motor(), Sensors()
            sensors_out = sensors(box(action).feedback)
            return self.SeeingOut(obs=sensors_out.obs)

    seeing = Seeing()
    assert sorted(seeing._children) == ["box", "sensors"] and isinstance(seeing.box, lk.System)
    assert seeing.update(action=Action(1.0)).obs == Obs(0.11)


# ---------------------------------------------------------------- 5. inline, and wired == inline


def test_update_runs_the_system_inline_and_returns_its_declared_out():
    robot = Robot(gain=0.3)
    first = robot.update(goal=Goal(0.3))
    assert type(first) is Robot.RobotOut and first.state == State(0.063, 0.6)  # one step runs the whole loop once
    states = [robot.update().state.position for _ in range(4)]
    assert states == [0.1104, 0.1483, 0.1786, 0.2029]  # the proposal sketch's numbers (its run lags one tick)


def test_the_cell_inline_moves_the_belt_then_the_robot():
    run = example.inline()
    items = [row.item.position if row.item else None for row in run["rows"]]
    states = [row.state.position if row.state else None for row in run["rows"]]
    assert items == [-0.15, -0.1, -0.05, 0.0, 0.05, 0.1, 0.15] + [0.2] * 9  # update() gives the latest value
    assert states == [None] * 8 + [0.043, 0.0744, 0.0995, 0.1196, 0.1357, 0.1486, 0.1589, 0.1671]


@pytest.fixture(scope="module")
def wired():
    return example.wired()


def test_wired_equals_inline(wired):
    assert wired["seen"] == example.inline()["seen"] and len(wired["seen"]) > 10


def test_batch_wire_through_systems_takes_every_component_s_log(wired):
    sources = sorted({path.split(".", 2)[2] for path, _ in wired["logs"]})  # relative to bench.cell
    assert sources == ["conveyor.belt_drive", "conveyor.item_tracker", "planner", "robot.actor", "robot.actuators",
                       "robot.sensors", "robot.world_model"]


# ---------------------------------------------------------------- 6. the live block stays; lk.stub bridges to S1


def test_the_live_with_block_is_unchanged_and_needs_a_name():
    with lk.System("box") as box:
        model = WorldModel()
        box.expose(model.i.obs, model.o.state)
    assert box._lk_input_names() == ("obs",) and type(box).__name__ == "System"
    with refused(r"lk.System\(\) needs a name"):
        lk.System()


def live_robot() -> lk.System:
    with lk.System("robot") as s:
        sensors, world_model = Sensors(), WorldModel(gain=0.4)
        actor, actuators = Actor(), Actuators()
        world_model(sensors.o.obs, actor.o.action, actuators.o.feedback)
        actor(state=world_model.o.state)
        actuators(actor.o.action)
        sensors(actuators.o.feedback)
        s.expose(actor.i.goal, world_model.o.state)
    return s


def test_stub_turns_a_live_system_into_the_typed_class():
    source = lk.stub(live_robot())
    assert "class Robot(lk.System):" in source and "class RobotOut(NamedTuple):" in source
    assert "def __call__(self, goal: Goal) -> RobotOut:" in source
    assert "world_model = WorldModel(gain=0.4)" in source and "return self.RobotOut(state=world_model.o.state)" in source
    namespace = {"lk": lk, "NamedTuple": NamedTuple, **{kind.__name__: kind for kind in (
        Goal, State, Sensors, WorldModel, Actor, Actuators)}}
    exec(source, namespace)  # noqa: S102 - the stub is code to paste: it must run as printed
    typed = namespace["Robot"]()
    assert edges(typed) == edges(live_robot()) and own_edges(typed) == own_edges(live_robot())
    live = live_robot()
    assert [typed.update(goal=Goal(0.3)).state for _ in range(3)] == [live.update(goal=Goal(0.3)).state for _ in range(3)]


def test_stub_names_the_live_systems_it_cannot_type_and_fans():
    with lk.System("cell") as s:
        planner, logger, robot = Planner(), Logger(), live_robot()
        robot(planner.o.goal)
        logger.batch_wire(".log", [robot, planner])
        s.expose(planner.i.order, robot.o.state)
    source = lk.stub(s)
    assert "robot = live_robot()" not in source and "robot = ...  # a live System: lk.stub(it) too" in source
    assert "logger.batch_wire('.log', [robot, planner])" in source
    assert "def __call__(self, order: Order) -> CellOut:" in source
