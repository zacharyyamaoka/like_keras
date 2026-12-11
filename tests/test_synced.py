"""Synced inputs: a step that is a pure function of inputs that belong together in time (CONTRACT §15 A65).

Zach, 2026-12-02: "I like your first proposal, a lead input with the rule written on the port ... I do like number 2,
where we do it using the sync thing decorator on the function ... once you basically have the decorator ... we can just
support different ways of matching things together". Each test here was written before the code it judges.

    joints = lk.In(JointState, at="frame", match="interpolate", within=0.020)    the rule on the port
    @synced(on="frame", joints="interpolate", belt="latest", within=0.020)       the same rule on the function
    @synced(within=0.010)                                                         no lead: all within a tolerance

The input named by `at=` leads: the function runs once per message on it, and each other input is given as it was at
that message's stamp. What these tests pin: the three rules and a rule of your own; the stamp that is used and a type
with none; no match (the lead is skipped and counted, never silently); what is remembered and that it is bounded; one
call per step; nothing missed between steps however slowly the component steps; the same pairs on every run.
The other backend: tests/test_synced_backends.py.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_synced.py
"""

from __future__ import annotations

import dataclasses
from typing import NamedTuple

import pytest

import like_keras as lk
from like_keras.live_io import live_io
from like_keras.synced import WAIT, synced, tally

HERE = __file__.rsplit("/", 1)[-1]


@dataclasses.dataclass(frozen=True)
class Reading:
    """A joint reading: stamped when it was sampled, and it says how to interpolate."""

    stamp: float
    position: float

    def interpolate(self, other: Reading, alpha: float) -> Reading:
        return dataclasses.replace(self, position=self.position + alpha * (other.position - self.position))


@dataclasses.dataclass(frozen=True)
class Frame:
    stamp: float
    number: int


@dataclasses.dataclass(frozen=True)
class Mode:
    """Stamped, but there is nothing between two modes."""

    stamp: float
    name: str


@dataclasses.dataclass(frozen=True)
class Unstamped:
    value: int


@dataclasses.dataclass(frozen=True)
class Header:
    stamp: float


@dataclasses.dataclass(frozen=True)
class WithHeader:
    """The robot_msgs convention: the stamp is header.stamp."""

    header: Header
    position: float


def reading(stamp: float) -> Reading:
    """The truth for these tests is a straight line, position = 100 x time, so an interpolated reading is exact."""
    return Reading(stamp, 100.0 * stamp)


def paired(frame, joints):
    return (frame.number, joints.stamp, joints.position)


def grasp_class(match="interpolate", within=0.020, frames=4, forward=None, **joints_options) -> type:
    """A component with the rule written on the port: `frame` leads, `joints` is given as it was at its stamp."""
    return type("Grasp", (lk.Component,), {
        "frame": lk.In(Frame, queue=frames),
        "joints": lk.In(Reading, at="frame", match=match, within=within, **joints_options),
        "pair": lk.Out(tuple), "__module__": __name__,
        "forward": forward or (lambda self, frame, joints: paired(frame, joints))})


# ------------------------------------------------------------------ the three rules, one component alone


def test_latest_is_the_last_reading_at_or_before_the_stamp_and_never_waits():
    grasp = grasp_class("latest")()
    assert grasp(joints=[reading(0.00), reading(0.01), reading(0.02)]) is None, "nothing leads yet"
    assert grasp(frame=Frame(0.015, 1)) == (1, 0.01, pytest.approx(1.0)), "the reading from 5 ms before the shutter"
    assert grasp(frame=Frame(0.02, 2)) == (2, 0.02, pytest.approx(2.0)), "a reading at the stamp counts"
    assert tally(grasp)["matched"] == 2 and tally(grasp)["skipped"] == {}


def test_nearest_waits_for_the_reading_after_the_stamp_and_takes_the_closer():
    grasp = grasp_class("nearest")()
    grasp(joints=[reading(0.00), reading(0.01)])
    assert grasp(frame=Frame(0.016, 1)) is None, "the reading after 0.016 may be closer: it waits for it"
    assert tally(grasp)["waiting"] == 1
    assert grasp(joints=reading(0.02)) == (1, 0.02, pytest.approx(2.0)), "0.020 is 4 ms away, 0.010 is 6 ms"
    assert grasp(frame=Frame(0.024, 2)) is None
    assert grasp(joints=reading(0.03)) == (2, 0.02, pytest.approx(2.0)), "this time the earlier one is closer"


def test_interpolate_gives_a_reading_for_exactly_the_stamp():
    grasp = grasp_class("interpolate")()
    grasp(joints=[reading(0.00), reading(0.01)])
    assert grasp(frame=Frame(0.015, 1)) is None, "it needs the readings either side: the later one is not here yet"
    assert grasp(joints=reading(0.02)) == (1, 0.015, pytest.approx(1.5)), "stamped with the frame's own stamp"
    assert grasp(frame=Frame(0.02, 2)) == (2, 0.02, pytest.approx(2.0)), "a reading at the stamp is that reading"


def test_the_stamp_is_header_stamp_when_the_message_has_a_header():
    Grasp = type("Grasp", (lk.Component,), {
        "frame": lk.In(Frame, queue=4), "joints": lk.In(WithHeader, at="frame", match="latest"),
        "pair": lk.Out(tuple), "__module__": __name__,
        "forward": lambda self, frame, joints: (frame.number, joints.header.stamp)})
    grasp = Grasp()
    grasp(joints=[WithHeader(Header(0.00), 0.0), WithHeader(Header(0.01), 1.0)])
    assert grasp(frame=Frame(0.015, 1)) == (1, 0.01)


# ------------------------------------------------------------------ no match: skipped and counted, never silently


def test_a_lead_with_no_match_is_skipped_and_counted():
    grasp = grasp_class("interpolate", within=0.020)()
    assert grasp(frame=Frame(0.005, 1), joints=reading(0.01)) is None, "no reading before the first frame"
    assert tally(grasp)["skipped"] == {"frame": 1}
    grasp(joints=reading(0.10))
    assert grasp(frame=Frame(0.05, 2)) is None, "the readings either side are 40 and 50 ms away: past within=0.020"
    assert tally(grasp)["skipped"] == {"frame": 2} and tally(grasp)["matched"] == 0
    assert grasp._lk.custom["skipped.frame"] == 2.0, "the count goes in the runtime's report with the standard ones"


def test_within_is_how_far_a_reading_may_be_from_the_stamp():
    for match, stamp, used in (("latest", 0.019, 0.01), ("nearest", 0.014, 0.01), ("nearest", 0.016, 0.02)):
        grasp = grasp_class(match, within=0.010)()
        grasp(joints=[reading(0.00), reading(0.01), reading(0.02)])
        assert grasp(frame=Frame(stamp, 1))[1] == used
    late = grasp_class("latest", within=0.010)()
    late(joints=reading(0.00))
    assert late(frame=Frame(0.011, 1)) is None and tally(late)["skipped"] == {"frame": 1}, "11 ms old: too old"
    forever = grasp_class("latest", within=None)()
    forever(joints=reading(0.00))
    assert forever(frame=Frame(9.0, 1)) == (1, 0.0, 0.0), "with no within, the last reading however old"


# ------------------------------------------------------------------ what is remembered, and that it is bounded


def test_what_is_remembered_is_bounded_by_queue():
    grasp = grasp_class("interpolate", queue=8)()
    for tick in range(1000):
        grasp(joints=reading(tick * 0.01))
    assert tally(grasp)["remembered"]["joints"] <= 8
    assert grasp(frame=Frame(9.995, 1)) is None
    assert grasp(joints=reading(10.0)) == (1, 9.995, pytest.approx(999.5)), "the newest readings are the ones kept"


def test_readings_no_later_frame_can_use_are_forgotten():
    grasp = grasp_class("interpolate", queue=64)()
    grasp(joints=[reading(tick * 0.01) for tick in range(40)])
    assert grasp(frame=Frame(0.355, 1)) == (1, 0.355, pytest.approx(35.5))
    assert tally(grasp)["remembered"]["joints"] <= 5, "only the reading before the frame, and those after it"


def test_a_lead_does_not_wait_for_ever():
    """A follower that has gone quiet must not hold frames back without limit: once more frames are waiting than the
    lead's queue holds, the oldest is skipped and counted."""
    grasp = grasp_class("nearest", frames=4)()
    grasp(joints=reading(0.00))
    for number in range(1, 7):
        assert grasp(frame=Frame(number * 0.1, number)) is None
    assert tally(grasp)["waiting"] == 4 and tally(grasp)["skipped"] == {"frame": 2}


# ------------------------------------------------------------------ one call per step


def test_the_function_runs_once_per_step_and_the_next_match_waits_for_the_next_step():
    """One frame per sender step (CONTRACT §5.5): a step sends what one call returned."""
    grasp = grasp_class("interpolate")()
    grasp(joints=[reading(0.00), reading(0.01)])
    assert grasp(frame=[Frame(0.002, 1), Frame(0.004, 2)]) == (1, 0.002, pytest.approx(0.2))
    assert tally(grasp)["ready"] is True, "a matched frame is waiting for a step: the backend steps the box again"
    assert grasp() == (2, 0.004, pytest.approx(0.4))
    assert tally(grasp)["ready"] is False and grasp() is None


# ------------------------------------------------------------------ the same rule on the function


def test_the_decorator_sets_the_same_rule_as_the_ports():
    class Grasp(lk.Component):
        frame = lk.In(Frame)
        joints = lk.In(Reading)
        pair = lk.Out(tuple)

        @synced(on="frame", joints="interpolate", within=0.020)
        def forward(self, frame, joints):
            return paired(frame, joints)

    ports = Grasp._lk_ports
    assert (ports["joints"].at, ports["joints"].match, ports["joints"].within) == ("frame", "interpolate", 0.020)
    assert ports["frame"].queue and ports["joints"].queue, "both are remembered, so both are queues underneath"
    grasp = Grasp()
    grasp(joints=[reading(0.00), reading(0.01)])
    assert grasp(frame=Frame(0.015, 1)) is None
    assert grasp(joints=reading(0.02)) == (1, 0.015, pytest.approx(1.5))


def test_an_input_the_rule_does_not_name_stays_a_plain_latest_input():
    class Grasp(lk.Component):
        frame = lk.In(Frame)
        joints = lk.In(Reading)
        mode = lk.In(Mode)
        pair = lk.Out(tuple)

        @synced(on="frame", joints="latest")
        def forward(self, frame, joints, mode):
            return (frame.number, joints.stamp, mode.name)

    grasp = Grasp()
    grasp(joints=reading(0.00), mode=Mode(5.0, "picking"))
    assert grasp(frame=Frame(0.01, 1), mode=Mode(6.0, "placing")) == (1, 0.0, "placing"), "mode: the newest, as today"


def test_no_lead_every_input_within_a_tolerance_of_the_others():
    """The ROS message_filters rule: the first set, one message from each input, whose stamps are within the
    tolerance of each other. A message that can no longer be in any set is skipped and counted."""
    class Both(lk.Component):
        left = lk.In(Reading)
        right = lk.In(Reading)
        pair = lk.Out(tuple)

        @synced(within=0.010)
        def forward(self, left, right):
            return (left.stamp, right.stamp)

    both = Both()
    assert both(left=reading(0.000)) is None, "right holds nothing yet"
    assert both(right=reading(0.004)) == (0.000, 0.004)
    assert both(left=[reading(0.100), reading(0.200)]) is None
    assert both(right=reading(0.205)) == (0.200, 0.205), "0.100 can match nothing at or after 0.205"
    assert tally(both)["skipped"] == {"left": 1} and tally(both)["matched"] == 2


# ------------------------------------------------------------------ different rules on different functions


class WithFrame(NamedTuple):
    with_frame: tuple


class WithScan(NamedTuple):
    with_scan: tuple


def test_each_callback_may_say_its_own_rule():
    """Zach: "That could be helpful in case maybe you want to do like different things on different functions"."""
    class Two(lk.Component):
        @synced(joints="interpolate", within=0.020)
        def on_frame(self, frame: Frame, joints: Reading) -> WithFrame:
            return WithFrame(paired(frame, joints))

        @synced(joints="latest")
        def on_scan(self, scan: Frame, joints: Reading) -> WithScan:
            return WithScan(paired(scan, joints))

    assert Two._lk_ins == ("frame", "joints", "scan") or set(Two._lk_ins) == {"frame", "joints", "scan"}
    two = Two()
    two(joints=[reading(0.00), reading(0.01), reading(0.02)])
    assert two(scan=Frame(0.015, 7)) == (None, (7, 0.01, pytest.approx(1.0)))
    assert two(frame=Frame(0.015, 1)) == ((1, 0.015, pytest.approx(1.5)), None)


# ------------------------------------------------------------------ a rule of your own


def same_number(lead, readings, within):
    """An exact match on an id, like a camera trigger's tag: no clock involved."""
    for candidate in readings:
        if candidate.number == lead.number:
            return candidate
    return WAIT


def test_a_rule_can_be_a_function_of_your_own():
    class Tagged(lk.Component):
        trigger = lk.In(Frame, queue=4)
        frame = lk.In(Frame, at="trigger", match=same_number)
        pair = lk.Out(tuple)

        def forward(self, trigger, frame):
            return (trigger.number, frame.stamp)

    tagged = Tagged()
    assert tagged(trigger=Frame(1.0, 41), frame=Frame(1.2, 40)) is None, "frame 40 answers an earlier trigger"
    assert tagged(frame=Frame(1.3, 41)) == (41, 1.3)


# ------------------------------------------------------------------ refused, with the fix


def test_interpolate_needs_a_type_that_says_how():
    with pytest.raises(TypeError, match="interpolate") as refused:
        type("Bad", (lk.Component,), {"frame": lk.In(Frame, queue=4),
                                      "mode": lk.In(Mode, at="frame", match="interpolate"),
                                      "forward": lambda self, frame, mode: None})
    assert "Mode" in str(refused.value) and "latest" in str(refused.value), "it names the type and another rule"


@pytest.mark.parametrize(("options", "says"), [
    ({"match": "nearest"}, "at="),
    ({"at": "frame", "lagged": True}, "lagged"),
    ({"at": "frame", "fresh": True}, "fresh"),
    ({"at": "frame", "stale": 0.1}, "within"),
    ({"at": "frame", "match": "closest"}, "latest, nearest, interpolate"),
    ({"at": "frame", "within": -1.0}, "within"),
])
def test_an_input_option_that_cannot_work_is_refused_when_the_port_is_made(options, says):
    with pytest.raises(ValueError, match=says):
        lk.In(Reading, **options)


def test_a_rule_that_names_no_input_is_refused_when_the_class_is_made():
    cases = {
        "an input that is not there": {"frame": lk.In(Frame), "joints": lk.In(Reading, at="camera"),
                                       "forward": lambda self, frame, joints: None},
        "itself": {"frame": lk.In(Frame, at="frame"), "forward": lambda self, frame: None},
        "two leads for one forward": {"frame": lk.In(Frame), "scan": lk.In(Frame), "joints": lk.In(Reading, at="frame"),
                                      "belt": lk.In(Reading, at="scan"),
                                      "forward": lambda self, frame, scan, joints, belt: None},
    }
    for body in cases.values():
        with pytest.raises(TypeError, match="at="):
            type("Bad", (lk.Component,), body)

    with pytest.raises(TypeError, match="wheels"):
        class NoSuchInput(lk.Component):
            frame = lk.In(Frame)
            joints = lk.In(Reading)

            @synced(on="frame", wheels="latest")
            def forward(self, frame, joints):
                return None

    with pytest.raises(TypeError, match="within"):
        class NoRule(lk.Component):
            frame = lk.In(Frame)
            joints = lk.In(Reading)

            @synced()
            def forward(self, frame, joints):
                return None


def test_a_recipe_and_a_synced_step_do_not_mix():
    """A recipe waits for its inputs itself; a synced step is called once per matched set. One or the other."""
    def recipe(self):
        self.sleep(1)

    with pytest.raises(TypeError, match="live_io") as refused:
        type("Mixed", (lk.Component,), {"frame": lk.In(Frame), "joints": lk.In(Reading, at="frame"),
                                        "forward": live_io(recipe)})
    assert "Fix" in str(refused.value)


# ------------------------------------------------------------------ placed: nothing missed, the same every run


class Arm(lk.Component):
    """Sends a reading every step, stamped with the step's time."""

    joints = lk.Out(Reading)

    def forward(self):
        return reading(self.now())


class Camera(lk.Component):
    """Sends a frame every step. Its shutter fired 13.7 ms before the frame is sent, and that is its stamp."""

    frame = lk.Out(Frame)

    def activate(self):
        self.number = 0

    def forward(self):
        self.number += 1
        return Frame(self.now() - 0.0137, self.number)


def cell(grasp, hz: float | None, tap=None, realtime: bool = False, until: float = 2.0):
    """An arm at 100 Hz and a camera at 5 Hz feeding `grasp`, placed at `hz` (None: rate-less)."""
    system = lk.System("cell")
    arm = system.add(Arm(), "arm")
    camera = system.add(Camera(), "camera")
    system.add(grasp, "grasp", frame=camera.frame, joints=arm.joints)
    if tap is not None:
        system.add(tap, "tap", record=system.grasp.metrics)
    dep = lk.Deployment(system, realtime=realtime)
    dep.place(system.arm, hz=100)
    dep.place(system.camera, hz=5)
    dep.place(system.grasp, hz=hz)
    if tap is not None:
        dep.place(system.tap)
    return dep


def run_cell(hz, match="interpolate", **options):
    pairs = []
    Grasp = grasp_class(match, forward=lambda self, frame, joints: pairs.append(paired(frame, joints)))
    if options.get("tap") is not None:  # A75: the metrics port is a domain's (the ruler's reference domain here)
        from kpi.support.reporting import METRICS, Reporting

        Grasp = type("Grasp", (Reporting, Grasp), {"metrics": lk.Out(METRICS, monitor=True), "__module__": __name__})
    grasp = Grasp()
    dep = cell(grasp, hz, **options)
    dep.start(until=options.get("until", 2.0))
    dep.stop()
    return pairs, grasp


@pytest.mark.parametrize("hz", [100, 10, None], ids=["100 Hz", "10 Hz", "rate-less"])
def test_no_reading_is_missed_however_slowly_the_component_steps(hz):
    """The arm sends ten readings in one step of a 10 Hz consumer. Every one of them is kept, so each frame is still
    interpolated between the two readings either side of its shutter time: exact on a straight line."""
    pairs, grasp = run_cell(hz)
    assert [number for number, _, _ in pairs] == list(range(2, 2 + len(pairs))), "every frame after the first, in order"
    assert len(pairs) >= 8
    for number, stamp, position in pairs:
        assert stamp == pytest.approx((number - 1) * 0.2 - 0.0137)
        assert position == pytest.approx(100.0 * stamp, abs=1e-9), "the reading for exactly the shutter time"
    assert tally(grasp)["skipped"] == {"frame": 1}, "the first frame's shutter fired before any reading"
    assert grasp._lk.error is None


def test_the_same_pairs_at_every_step_rate_and_on_every_run():
    """The pairs depend on the stamps alone, not on when the component happens to step."""
    runs = [run_cell(hz)[0] for hz in (100, 10, None)]
    shared = min(len(run) for run in runs)
    assert shared >= 8 and all(run[:shared] == runs[0][:shared] for run in runs)
    again = [run_cell(10)[0] for _ in range(10)]
    assert all(run == again[0] for run in again), "ten runs on the logical clock: identical"


class MetricsTap(lk.Component):
    record = lk.In("std/Metrics", queue=64)

    def activate(self):
        self.seen = []

    def forward(self, record):
        self.seen.append(dict(zip(record.names, (float(value) for value in record.values), strict=True)))


def test_skipped_leads_are_counted_on_the_metrics_port():
    tap = MetricsTap()
    run_cell(100, tap=tap)
    assert tap.seen and tap.seen[-1]["skipped.frame"] == 1.0
    assert "drops.joints" in tap.seen[-1] and tap.seen[-1]["drops.joints"] == 0.0


def test_describe_shows_each_inputs_rule():
    dep = cell(grasp_class("interpolate", within=0.020, queue=32)(), 100)
    ports = dep.describe()["components"]["cell.grasp"]["ports"]
    assert ports["joints"]["synced"] == {"at": "frame", "match": "interpolate", "within": 0.02}
    assert ports["joints"]["queue"] == 32 and ports["frame"]["synced"] == {"leads": ["joints"]}
    assert "synced" not in ports["pair"]
    plain = lk.System("plain")
    plain.add(Arm(), "arm")
    sheet = lk.Deployment(plain, realtime=False).place(plain.arm, hz=10).describe()
    assert all("synced" not in port for port in sheet["components"]["plain.arm"]["ports"].values()), \
        "a component with no synced input has the datasheet it had"


def test_a_type_with_no_stamp_is_refused_by_the_checks_saying_why():
    """CONTRACT §4.3: a synced input is matched on when its message happened, and this type does not say."""
    Bad = type("Bad", (lk.Component,), {"frame": lk.In(Frame, queue=4),
                                        "count": lk.In(Unstamped, at="frame", match="latest"),
                                        "forward": lambda self, frame, count: None, "__module__": __name__})

    class Counter(lk.Component):
        count = lk.Out(Unstamped)

        def forward(self):
            return Unstamped(1)

    system = lk.System("cell")
    camera = system.add(Camera(), "camera")
    counter = system.add(Counter(), "counter")
    system.add(Bad(), "bad", frame=camera.frame, count=counter.count)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.camera, system.counter, system.bad, hz=10)
    with pytest.raises(ValueError) as refused:
        dep.describe()
    message = str(refused.value)
    assert "cell.bad.count" in message and "stamp" in message and "Unstamped" in message
    assert "Fix" in message and HERE in message


def test_real_time_pairs_as_the_logical_clock_does():
    """Real threads: which step a frame is matched in belongs to the wall clock; the pair it gets does not."""
    pairs = []
    Grasp = grasp_class("interpolate", forward=lambda self, frame, joints: pairs.append(paired(frame, joints)))
    system = lk.System("cell")
    arm = system.add(Arm(), "arm")
    camera = system.add(Camera(), "camera")
    system.add(Grasp(), "grasp", frame=camera.frame, joints=arm.joints)
    dep = lk.Deployment(system, realtime=True)
    dep.place(system.arm, hz=100)
    dep.place(system.camera, hz=20)
    dep.place(system.grasp, hz=50)
    dep.start(until=1.0)
    dep.stop()
    assert len(pairs) >= 5
    for _, stamp, position in pairs:
        assert position == pytest.approx(100.0 * stamp, rel=1e-6), "exact on a straight line, whatever the timing"


def test_a_system_called_as_plain_python_matches_too():
    """CONTRACT §15 A52: calling the System steps every child once and delivers what a placed run delivers."""
    class Ticker(lk.Component):
        joints = lk.Out(Reading)
        frame = lk.Out(Frame)

        def activate(self):
            self.tick = 0

        def forward(self):
            self.tick += 1
            return reading(self.tick * 0.01), (Frame(self.tick * 0.01 - 0.005, self.tick) if self.tick % 2 == 0 else None)

    pairs = []
    system = lk.System("cell")
    ticker = system.add(Ticker(), "ticker")
    Grasp = grasp_class("interpolate", forward=lambda self, frame, joints: pairs.append(paired(frame, joints)))
    system.add(Grasp(), "grasp", frame=ticker.frame, joints=ticker.joints)
    for _ in range(8):
        system()
    assert [number for number, _, _ in pairs] == [2, 4, 6, 8]
    assert all(position == pytest.approx(100.0 * stamp) for _, stamp, position in pairs)
