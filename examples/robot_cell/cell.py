"""S1, the typed system class (Zach, 2026-11-28): a reusable system is `class Robot(lk.System)` whose
`__call__(self, goal: Goal) -> RobotOut` signature IS its boundary and whose body IS its inside wiring.

1. The signature is the datasheet: each parameter is an input port with its type, and the return annotation is a
   `*Out` NamedTuple of output ports. `robot.inputs` / `.i` and `robot.outputs` / `.o` come from it.
2. The body runs ONCE, when the system is made, on placeholder ports (Keras functional's `Input`, torch.fx's
   proxies): children made there join the box, a placeholder wired into a child's input exposes that input under the
   parameter's name, and the returned fields are the system's outputs. Nothing else is exposed: the return statement
   names the outputs on purpose.
3. A System has no callbacks of its own: an `on_*` (or `forward`) on a System class is refused, naming the fix.
4. From outside it is a component: `robot_out = robot(planner.o.goal)` wires it, `logger.batch_wire(".log", [robot,
   conveyor, planner])` takes every log inside it, `robot.update(goal=...)` runs it inline as plain Python.

The cell: a `Robot` (sensors, world model, actor, actuators in a loop) and a `Conveyor` (belt drive, item tracker),
both systems, wired with a `Planner` component that runs the belt until the vial is in reach, stops it and sends the
robot there; a `Logger` gets every log line. `Cell` is a system too ("the entire white board is a system").
The proposal: ~/like_keras_agent/proposals/system/S1-typed-class.md.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -m examples.robot_cell.cell
"""

from __future__ import annotations

import dataclasses
from typing import NamedTuple

from robot_msgs.std import LogRecord

import like_keras as lk

from examples.log_port import LOG, LogPort
from like_keras.system import leaves_of

DT = 0.1  # seconds per tick: the robot and the belt integrate their commands over it

# ---------------------------------------------------------------- the messages (robot_msgs stand-ins, in-process only)


@dataclasses.dataclass(frozen=True)
class Order:
    """A task for the cell: pick this item."""

    item: str


@dataclasses.dataclass(frozen=True)
class Goal:
    """Where the robot should go (one axis, metres)."""

    position: float


@dataclasses.dataclass(frozen=True)
class Obs:
    """What the camera saw: the tool position."""

    position: float


@dataclasses.dataclass(frozen=True)
class Action:
    """The commanded velocity, m/s."""

    velocity: float


@dataclasses.dataclass(frozen=True)
class Feedback:
    """The measured encoder position."""

    position: float


@dataclasses.dataclass(frozen=True)
class State:
    """The world model's estimate of the robot."""

    position: float
    velocity: float


@dataclasses.dataclass(frozen=True)
class Speed:
    """The belt speed command, m/s."""

    value: float


@dataclasses.dataclass(frozen=True)
class Belt:
    """How far the belt has run."""

    position: float


@dataclasses.dataclass(frozen=True)
class Item:
    """The item on the belt and where it is, in the robot's frame."""

    name: str
    position: float


# ---------------------------------------------------------------- the components (I1: on_<input> callbacks)


class Sensors(LogPort, lk.Component):
    """A camera on the tool: sees where the encoder says, plus a small bias."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Params:
        bias: float = 0.01

    class ObsOut(NamedTuple):
        obs: Obs

    def on_feedback(self, feedback: Feedback) -> ObsOut:
        self.log.info("saw %.4f", feedback.position)
        return self.ObsOut(obs=Obs(round(feedback.position + self.params.bias, 4)))


class WorldModel(LogPort, lk.Component):
    """Fuses what the sensors saw, what the actor commanded and what the actuators measured into one state."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Params:
        gain: float = 0.3  # the camera's weight against the encoder

    def activate(self) -> None:
        self.velocity, self.encoder = 0.0, None

    def on_action(self, action: Action) -> None:
        self.velocity = action.velocity

    def on_feedback(self, feedback: Feedback) -> None:
        self.encoder = feedback.position

    class StateOut(NamedTuple):
        state: State

    def on_obs(self, obs: Obs) -> StateOut:
        encoder = obs.position if self.encoder is None else self.encoder
        position = (1 - self.params.gain) * encoder + self.params.gain * obs.position
        self.log.info("state %.4f", position)
        return self.StateOut(state=State(round(position, 4), self.velocity))


class Actor(LogPort, lk.Component):
    """Drives toward the goal: velocity = gain x (goal - estimated position)."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    state = lk.In(State, lagged=True)  # WHY lagged: the loop through the world model closes on one thread

    @dataclasses.dataclass(frozen=True)
    class Params:
        gain: float = 2.0

    def activate(self) -> None:
        self.goal, self.position = None, 0.0

    class ActionOut(NamedTuple):
        action: Action

    def command(self) -> ActionOut | None:
        if self.goal is None:
            return None
        self.log.info("toward %.4f", self.goal)
        return self.ActionOut(action=Action(round(self.params.gain * (self.goal - self.position), 4)))

    def on_goal(self, goal: Goal) -> ActionOut:
        self.goal = goal.position
        return self.command()

    def on_state(self, state: State) -> ActionOut:
        self.position = state.position
        return self.command()


class Actuators(LogPort, lk.Component):
    """The motor: integrates the commanded velocity, reports the encoder."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    def activate(self) -> None:
        self.position = 0.0

    class FeedbackOut(NamedTuple):
        feedback: Feedback

    def on_action(self, action: Action) -> FeedbackOut:
        self.position = round(self.position + action.velocity * DT, 4)
        self.log.info("at %.4f", self.position)
        return self.FeedbackOut(feedback=Feedback(self.position))


class BeltDrive(LogPort, lk.Component):
    """The conveyor motor: runs the belt one tick at the commanded speed."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    def activate(self) -> None:
        self.position = 0.0

    class BeltOut(NamedTuple):
        belt: Belt

    def on_speed(self, speed: Speed) -> BeltOut:
        self.position = round(self.position + speed.value * DT, 4)
        self.log.info("belt %.4f", self.position)
        return self.BeltOut(belt=Belt(self.position))


class ItemTracker(LogPort, lk.Component):
    """Where the one item on the belt is, in the robot's frame (it was placed 0.2 m upstream)."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    class ItemOut(NamedTuple):
        item: Item

    def on_belt(self, belt: Belt) -> ItemOut:
        self.log.info("item %.4f", belt.position - 0.2)
        return self.ItemOut(item=Item("vial", round(belt.position - 0.2, 4)))


class Planner(LogPort, lk.Component):
    """The cell's task planner: run the belt until the item is in reach, then stop it and send the robot there."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    item = lk.In(Item, lagged=True)  # WHY lagged: both loops (belt, robot) close on the planner
    state = lk.In(State, lagged=True)
    REACH = 0.2  # the item is in reach from here on (m)

    def activate(self) -> None:
        self.sent_goal, self.seen = False, []

    class PlanOut(NamedTuple):
        goal: Goal
        speed: Speed

    def on_order(self, order: Order) -> PlanOut:
        self.log.info("order %s", order.item)
        return self.PlanOut(goal=None, speed=Speed(0.5))

    def on_item(self, item: Item) -> PlanOut:
        self.seen.append(("item", item.position))
        if self.sent_goal:
            return None
        if item.position < self.REACH:
            return self.PlanOut(goal=None, speed=Speed(0.5))
        self.sent_goal = True
        self.log.info("goal %.4f", item.position)
        return self.PlanOut(goal=Goal(item.position), speed=Speed(0.0))

    def on_state(self, state: State) -> None:
        self.seen.append(("state", state.position))


class Logger(lk.Component):
    """Keeps (path, message) of every log record fanned into it."""

    record = lk.In(LogRecord, queue=64)  # WHY a queue: several writers per tick, and each record counts

    def activate(self) -> None:
        self.lines: list[tuple[str, str]] = []

    def on_record(self, record: LogRecord) -> None:
        self.lines.append((record.path, record.message))


class OrderOnce(lk.Component):
    """Sends one order on its first step: what writes the cell's `order` when the cell runs on a backend."""

    def activate(self) -> None:
        self.sent = False

    order = lk.Out(Order)

    def forward(self):
        if self.sent:
            return None
        self.sent = True
        return Order("vial")


# ---------------------------------------------------------------- the systems (S1: the signature is the boundary)


class Robot(lk.System):
    """A robot as one box: sensors, world model, actor and actuators in a loop. Takes a goal, gives its state."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        gain: float = 0.3  # the world model's camera weight

    class RobotOut(NamedTuple):
        state: State

    def __call__(self, goal: Goal) -> RobotOut:
        sensors, world_model = Sensors(), WorldModel(gain=self.params.gain)
        actor, actuators = Actor(), Actuators()
        world_model_out = world_model(sensors.o.obs, actor.o.action, actuators.o.feedback)
        actor_out = actor(goal, world_model_out.state)
        actuators_out = actuators(actor_out.action)
        sensors(actuators_out.feedback)
        return self.RobotOut(state=world_model_out.state)


class Conveyor(lk.System):
    """A belt and the tracker that sees the item on it. Takes a speed, gives the item and the belt."""

    class ConveyorOut(NamedTuple):
        item: Item
        belt: Belt

    def __call__(self, speed: Speed) -> ConveyorOut:
        belt_drive, item_tracker = BeltDrive(), ItemTracker()
        belt_drive_out = belt_drive(speed)
        item_tracker_out = item_tracker(belt_drive_out.belt)
        return self.ConveyorOut(item=item_tracker_out.item, belt=belt_drive_out.belt)


class Cell(lk.System):
    """The whole cell is a system too: a planner (a component) wired with a robot and a conveyor (systems)."""

    class CellOut(NamedTuple):
        state: State
        item: Item

    def __call__(self, order: Order) -> CellOut:
        planner, logger = Planner(), Logger()
        robot, conveyor = Robot(gain=0.3), Conveyor()
        robot_out = robot(planner.o.goal)  # a system is called exactly like a component
        conveyor_out = conveyor(planner.o.speed)
        planner(order, conveyor_out.item, robot_out.state)
        logger.batch_wire(".log", [robot, conveyor, planner])  # a system brings the log of every component inside it
        return self.CellOut(state=robot_out.state, item=conveyor_out.item)


def flat_cell() -> lk.System:
    """The same eight components in one live `with` block, no systems inside: what the nested cell flattens to."""
    with lk.System("cell") as s:
        planner, logger = Planner(), Logger()
        sensors, world_model, actor, actuators = Sensors(), WorldModel(gain=0.3), Actor(), Actuators()
        belt_drive, item_tracker = BeltDrive(), ItemTracker()
        world_model(sensors.o.obs, actor.o.action, actuators.o.feedback)
        actor(goal=planner.o.goal, state=world_model.o.state)
        actuators(actor.o.action)
        sensors(actuators.o.feedback)
        belt_drive(planner.o.speed)
        item_tracker(belt_drive.o.belt)
        planner(item=item_tracker.o.item, state=world_model.o.state)
        logger.batch_wire(".log", [sensors, world_model, actor, actuators, belt_drive, item_tracker, planner])
        s.expose(planner.i.order, world_model.o.state, item_tracker.o.item)
    return s


# ---------------------------------------------------------------- inline and wired

TICKS = 16


def inline(cell: lk.System | None = None, ticks: int = TICKS) -> dict[str, list]:
    """Plain Python: one order, then ticks with no new input; what the cell gave and what its planner saw."""
    cell = cell or Cell()
    rows = [cell.update(order=Order("vial"))] + [cell.update() for _ in range(ticks - 1)]
    return {"rows": rows, "seen": list(cell.planner.seen)}


def wired(cell: lk.System | None = None, ticks: int = TICKS) -> dict[str, list]:
    """The cell on inproc in lockstep, under a live bench that sends the order: every leaf in one group at 10 Hz
    for `ticks` steps, the logger rate-less (one step per record)."""
    with lk.System("bench") as bench:
        source, cell = OrderOnce(), cell or Cell()
        cell(source.o.order)  # an S1 system nests in a live block exactly as a component does
    logger = cell.logger
    dep = lk.Deployment(bench, realtime=False)
    dep.place(*(leaf for leaf in leaves_of(bench) if leaf is not logger), hz=10)
    dep.place(logger)
    try:
        dep.start(until=(ticks - 0.5) / 10)
    finally:
        dep.stop()
    return {"seen": list(cell.planner.seen), "logs": list(logger.lines)}


def main() -> None:
    cell = Cell()
    cell.summary()
    cell.robot.summary()
    print("Robot.__call__ the IDE reads:", Robot.__call__.__wrapped__.__annotations__)
    robot = Robot(gain=0.3)
    first = robot.update(goal=Goal(0.3))
    print("robot inline, first step:", first)
    print("robot inline, states:", [robot.update().state for _ in range(5)])
    alone, run = inline(), wired()
    print("cell inline, items:", [row.item.position if row.item else None for row in alone["rows"]])
    print("cell inline, states:", [row.state.position if row.state else None for row in alone["rows"]])
    print("wired == inline (what the planner saw):", run["seen"] == alone["seen"])
    print("logger got lines from:", sorted({path for path, _ in run["logs"]}))
    print("nested inline == flat inline:", inline(flat_cell())["seen"] == alone["seen"])


if __name__ == "__main__":
    main()
