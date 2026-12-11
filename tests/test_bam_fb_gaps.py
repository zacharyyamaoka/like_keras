"""The three gaps examples/bam_fb_arm found in the API, and the update() behaviour beside them:

1. A robot_msgs JointCommandSequence is a port type: a deployment builds its wire schema, it is placed on inproc as it
   is, and it crosses a process (the LKF frame, the native export, dora's Arrow) and comes back equal.
2. Inline `update()` routes log records to the components wired to read them, as a placed run does: the same records.
3. Several writers into one input on a plain call or add(): a list of ports, `recorder(image=[a.image, b.image])`,
   with batch_wire's semantics (a queue input gets every writer's messages in the order they were sent). Binding one
   input twice by accident is refused naming the list form.

    env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_bam_fb_gaps.py
"""

from __future__ import annotations

import math
import re
from typing import NamedTuple

import numpy as np
import pytest
from robot_msgs.control import JointCommandSequence
from robot_msgs.control import helpers as h
from robot_msgs.std import Header, LogRecord
from robot_msgs.trajectory import JointTrajectory

import like_keras as lk
from examples.log_port import LOG, LogPort
from like_keras import codec
from like_keras.system import leaves_of

JOINTS = ("j1", "j2")


def plan(name: str = "pick") -> JointCommandSequence:
    """A plan made of every kind of step the arm's skills send: a move, an at-once move, a follow of a trajectory."""
    t = np.linspace(0.0, 1.0, 5)
    trajectory = JointTrajectory(t=t, joint_names=JOINTS, positions=np.stack([t, -t], axis=1),
                                 header=Header(meta={"name": "approach"}))
    return JointCommandSequence(name=name, joint_names=JOINTS, steps=[
        h.move_to("j1", 0.5, 1.0, 2.0, tolerance=math.radians(0.5), timeout=2.0, name="j1 out"),
        h.at_once(h.move_to("j1", 0.0, 1.0, 2.0), h.move_to("j2", 0.1, 1.0, 2.0), timeout=3.0, name="both"),
        h.follow(trajectory, via="jtc", timeout=3.0),
    ])


# ---------------------------------------------------------------- 1. JointCommandSequence on a port


class Planner(lk.Component):
    jcs = lk.Out(JointCommandSequence)

    def activate(self) -> None:
        self.sent = 0

    def forward(self):
        self.sent += 1
        return plan(f"plan {self.sent}") if self.sent <= 3 else None


class Runner(lk.Component):
    jcs = lk.In(JointCommandSequence, queue=4)

    def activate(self) -> None:
        self.got: list[JointCommandSequence] = []

    def forward(self, jcs):
        self.got.append(jcs)


def test_a_joint_command_sequence_has_a_wire_schema():
    nodes = {node.name: node for node in codec.schema(JointCommandSequence)}
    assert list(nodes) == ["joint_names", "steps", "name", "max_speed", "guard_policy"]
    assert nodes["steps"].format == "+l" and nodes["steps"].children[0].format == "u"  # each step as its JSON
    assert codec.schema_hash(JointCommandSequence) != 0


def test_a_joint_command_sequence_is_placed_on_inproc_across_groups():
    with lk.System("cell") as s:
        planner, runner = Planner(), Runner()
        runner(jcs=planner.o.jcs)
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.planner, hz=10)
    dep.place(s.runner)
    sheet = dep.describe()
    assert sheet["components"]["cell.planner"]["ports"]["jcs"]["hash"] is not None
    try:
        dep.start(until=0.55)
    finally:
        dep.stop()
    assert [x.name for x in s.runner.got] == ["plan 1", "plan 2", "plan 3"]
    assert s.runner.got[0] == plan("plan 1")


def test_a_joint_command_sequence_round_trips_every_wire():
    sent = plan()
    assert codec.decode(codec.lkf(sent), JointCommandSequence) == sent  # LKF: attach, recordings
    from like_keras.backends import inproc

    assert inproc._import(inproc._export(sent), JointCommandSequence) == sent  # the native C ABI
    pytest.importorskip("pyarrow", reason="dora's Arrow path needs pyarrow (the dora extra)")
    from like_keras.backends.dora import host

    assert host.from_arrow(host.to_arrow(sent), JointCommandSequence) == sent  # dora's sample


@pytest.mark.parametrize("index", range(7))
def test_every_kind_of_step_round_trips_on_its_own(index):
    """The sibling types (a step, a Command, a Condition) on a port of their own: their unions and Any travel as JSON."""
    step = plan().steps[index]
    assert codec.decode(codec.lkf(step), type(step)) == step


# ---------------------------------------------------------------- 2. inline update() routes what a component sends


class Talker(LogPort, lk.Component):
    value = lk.Out(Header)
    log = lk.Out(LOG, monitor=True)  # A75: a component's log port is its own (examples/log_port.py)

    def activate(self) -> None:
        self.k = 0

    def forward(self):
        self.k += 1
        self.log.info("tick %d", self.k)
        if self.k % 3 == 0:
            self.log.warning("every third")
        return Header(stamp=float(self.k))


class Logger(lk.Component):
    record = lk.In(LogRecord, queue=64)

    def activate(self) -> None:
        self.records: list[tuple] = []

    def on_record(self, record: LogRecord) -> None:
        self.records.append((record.path.split(".", 1)[1], record.tick, record.level, record.message))


def talkers() -> lk.System:
    with lk.System("cell") as s:
        first, second, logger = Talker(), Talker(), Logger()
        logger.batch_wire(".log", [first, second])
        s.expose(first.o.value)
    return s


def test_inline_update_delivers_the_same_log_records_as_placed():
    ticks = 7
    inline = talkers()
    for _ in range(ticks):
        inline.update()
    placed = talkers()
    dep = lk.Deployment(placed, realtime=False)
    dep.place(placed.first, placed.second, hz=10)
    dep.place(placed.logger)
    try:
        dep.start(until=(ticks - 0.5) / 10)
    finally:
        dep.stop()
    assert len(inline.logger.records) == 2 * ticks + 2 * (ticks // 3)
    assert inline.logger.records == placed.logger.records


# ---------------------------------------------------------------- 3. several writers into one input, as a list


class Camera(lk.Component):
    image = lk.Out(Header)

    def activate(self) -> None:
        self.k = 0

    def forward(self):
        self.k += 1
        return Header(stamp=float(self.k), frame_id=self._lk.name)


class Recorder(lk.Component):
    image = lk.In(Header, queue=8)

    def activate(self) -> None:
        self.frames: list[tuple[str, float]] = []

    def on_image(self, image: Header) -> None:
        self.frames.append((image.frame_id, image.stamp))


def cameras(form: str) -> lk.System:
    if form == "add, no block":
        s = lk.System("cell")
        overhead, front = s.add(Camera(), "overhead"), s.add(Camera(), "front")
        s.add(Recorder(), "recorder", image=[overhead.o.image, front.o.image])
        return s
    with lk.System("cell") as s:
        overhead, front = Camera(), Camera()
        if form == "call":
            recorder = Recorder()
            recorder(image=[overhead.o.image, front.o.image])
        else:
            s.add(Recorder(), "recorder", image=[overhead.o.image, front.o.image])
    return s


@pytest.mark.parametrize("form", ["call", "add", "add, no block"])
def test_a_list_of_ports_fans_in_on_a_plain_call(form):
    ticks = 4
    placed = cameras(form)
    dep = lk.Deployment(placed, realtime=False)
    dep.place(placed.overhead, placed.front, hz=10)
    dep.place(placed.recorder)
    try:
        dep.start(until=(ticks - 0.5) / 10)
    finally:
        dep.stop()
    expected = [(name, float(k)) for k in range(1, ticks + 1) for name in ("overhead", "front")]
    assert placed.recorder.frames == expected  # every writer's frames, in the order they were sent
    inline = cameras(form)
    for _ in range(ticks):
        inline.update()
    assert inline.recorder.frames == expected


def test_a_list_fans_in_inside_a_typed_system():
    class Cell(lk.System):
        class CellOut(NamedTuple):
            image: Header

        def __call__(self) -> CellOut:
            overhead, front, recorder = Camera(), Camera(), Recorder()
            overhead_out, front_out = overhead(), front()
            recorder(image=[overhead_out.image, front_out.image])
            return self.CellOut(image=front_out.image)

    cell = Cell()
    for _ in range(2):
        cell.update()
    assert cell.recorder.frames == [("overhead", 1.0), ("front", 1.0), ("overhead", 2.0), ("front", 2.0)]


def test_binding_one_input_twice_is_refused_naming_the_list_form():
    with pytest.raises(ValueError, match=re.escape("recorder(image=[overhead.image, front.image])")), lk.System("cell"):
        overhead, front, recorder = Camera(), Camera(), Recorder()
        recorder(image=overhead.o.image)
        recorder(image=front.o.image)


def test_a_list_refuses_what_is_not_a_port():
    with pytest.raises(TypeError, match=r"recorder\(image=\[\.\.\.\]\) holds 3, not a port"), lk.System("cell"):
        overhead, recorder = Camera(), Recorder()
        recorder(image=[overhead.o.image, 3])


def test_leaves_are_unchanged_by_the_list_form():
    assert [leaf._lk.name for leaf in leaves_of(cameras("call"))] == ["overhead", "front", "recorder"]
