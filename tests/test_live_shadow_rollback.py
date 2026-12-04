"""The update lifecycle's last steps on a running deployment (CONTRACT §15 A67): shadow a live component on the same
inputs (its outputs reach the data recorder, never the live readers), promote or drop it; keep a replaced component
warm so a rollback is one step boundary, refused once it is no longer warm.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras pytest -q tests/test_live_shadow_rollback.py

Written for gaps 2 and 4 of "One Way to Change a Running Robot" (Zach's vault, 2026-12-04): "keep the replaced
component activated but unwired for N minutes, so rolling back is one tick, not a reload"; "the new node's outputs
go to the data recorder, never to the arm, and are compared with the old node's on the same inputs".
"""

from __future__ import annotations

import collections
import dataclasses
import time

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoState

import like_keras as lk
from like_keras.data_recorder import DataRecorder
from like_keras.system import get_state

EVENTS: list[str] = []  # lifecycle order across components: no second activate() is read from here


def wait_for(predicate, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


# ---------------------------------------------------------------- warm rollback: Ticker -> Gain -> Sink


class Ticker(lk.Component):
    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return self.state.n


class Gain(lk.Component):
    count = lk.In(int)
    scaled = lk.Out(float)

    @dataclasses.dataclass
    class State:
        last: float = 0.0
        steps: int = 0

    def activate(self) -> None:
        EVENTS.append("Gain.activate")

    def deactivate(self) -> None:
        EVENTS.append("Gain.deactivate")

    def forward(self, count):
        if count is None:
            return None
        self.state.steps += 1
        self.state.last = float(count)
        return self.state.last


class GainV2(lk.Component):
    """Gain's ports; its State renames `last`. Its outputs are negative, so they are told from Gain's."""

    count = lk.In(int)
    scaled = lk.Out(float)

    @dataclasses.dataclass
    class State:
        previous_output: float = 0.0
        steps: int = 0

    def activate(self) -> None:
        EVENTS.append("GainV2.activate")

    def deactivate(self) -> None:
        EVENTS.append("GainV2.deactivate")

    def forward(self, count):
        if count is None:
            return None
        self.state.steps += 1
        self.state.previous_output = -10.0 * count
        return self.state.previous_output


class Sink(lk.Component):
    scaled = lk.In(float)

    @dataclasses.dataclass
    class State:
        values: list = dataclasses.field(default_factory=list)

    def forward(self, scaled):
        if scaled is not None:
            self.state.values.append(scaled)


def deployed() -> tuple[lk.Deployment, Gain, Sink]:
    system = lk.System("rig")
    ticker = system.add(Ticker())
    gain_node = system.add(Gain(), count=ticker.count)
    sink = system.add(Sink(), scaled=gain_node.scaled)
    deployment = lk.Deployment(system)
    deployment.place(ticker, gain_node, sink, hz=200.0)
    return deployment, gain_node, sink


def test_rollback_puts_the_warm_old_one_back_at_one_boundary_with_its_state_carried_back():
    EVENTS.clear()
    deployment, gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 10)
        new = GainV2()
        deployment.live.replace(gain_node, new, renames={"last": "previous_output"}, keep_warm_s=30.0)
        wait_for(lambda: sink.state.values[-1] < 0 and get_state(new).steps > 10)
        assert gain_node._lk.mode == "operational" and gain_node._lk.parent is None  # warm: activated, unwired
        steps_before = get_state(gain_node).steps
        time.sleep(0.05)
        assert get_state(gain_node).steps == steps_before  # warm is not stepped
        report = deployment.live.rollback(new)
        wait_for(lambda: sink.state.values[-1] > 0)
        wait_for(lambda: get_state(gain_node).steps > report.state.steps + 5)
        assert deployment._system.gain is gain_node and new._lk.mode == "offline"
        with pytest.raises(ValueError, match="it was rolled back.*Fix:"):
            deployment.live.rollback(new)  # once: it left
    finally:
        deployment.stop()
    assert EVENTS == ["Gain.activate", "GainV2.activate", "GainV2.deactivate", "Gain.deactivate"]  # no 2nd activate
    assert report.copied == {"last": "previous_output", "steps": "steps"}  # the renames, inverted
    assert report.state.steps > steps_before  # GainV2's steps came back: State carried back, not Gain's stale copy
    values = sink.state.values
    back = max(index for index, value in enumerate(values) if value < 0) + 1
    assert values[back] - (-values[back - 1] / 10.0) in (1.0, 2.0)  # one boundary: no gap, no repeat beyond a tick


def test_rollback_is_refused_after_keep_warm_s_and_after_release_and_without_it():
    EVENTS.clear()
    deployment, gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 3)
        new = GainV2()
        deployment.live.replace(gain_node, new, keep_warm_s=0.2)
        wait_for(lambda: gain_node._lk.mode == "offline")  # expired: deactivated as a plain replace does
        with pytest.raises(ValueError, match=r"keep_warm_s=0\.2 ran out.*Fix: live\.replace"):
            deployment.live.rollback(new)
        assert deployment._system.gain is new  # the refusal changed nothing
        newer = GainV2()
        deployment.live.replace(new, newer, keep_warm_s=30.0)
        deployment.live.release(newer)
        assert new._lk.mode == "offline"
        with pytest.raises(ValueError, match="released by live.release"):
            deployment.live.rollback(newer)
        newest = GainV2()
        deployment.live.replace(newer, newest)
        assert newer._lk.mode == "offline"  # default: deactivated at once, as before A67
        with pytest.raises(ValueError, match="not replaced with keep_warm_s"):
            deployment.live.rollback(newest)
        for bad in (-1.0, float("nan"), None):
            with pytest.raises(ValueError, match="keep_warm_s"):
                deployment.live.replace(newest, GainV2(), keep_warm_s=bad)  # every input missing must not pass
        assert deployment._system.gain is newest
    finally:
        deployment.stop()


def test_a_warm_component_is_deactivated_by_stop_and_a_second_replace_lets_it_go():
    EVENTS.clear()
    deployment, gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 3)
        new = GainV2()
        deployment.live.replace(gain_node, new, keep_warm_s=30.0)
        newer = GainV2()
        deployment.live.replace(new, newer, keep_warm_s=30.0)  # one warm predecessor per running slot
        assert gain_node._lk.mode == "offline" and new._lk.mode == "operational"
        with pytest.raises(ValueError, match="replaced or removed since"):
            deployment.live.rollback(new)
    finally:
        deployment.stop()
    assert new._lk.mode == "offline" and EVENTS.count("Gain.deactivate") == 1


# ---------------------------------------------------------------- shadow: Encoder -> Hold -> Motor, recorded


class Encoder(lk.Component):
    joint_feedback = lk.Out(ServoState)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return ServoState(name=("j",), position=np.array([float(self.state.n)]), velocity=np.array([0.0]))


class Hold(lk.Component):
    """The live controller: one count ahead of the encoder."""

    joint_feedback = lk.In(ServoState)
    command = lk.Out(ServoCommand)
    offset = 1.0

    def activate(self) -> None:
        EVENTS.append(f"{type(self).__name__}.activate")

    def deactivate(self) -> None:
        EVENTS.append(f"{type(self).__name__}.deactivate")

    def forward(self, joint_feedback):
        if joint_feedback is None:
            return None
        return ServoCommand(name=("j",), position=np.array([float(joint_feedback.position[0]) + self.offset]))


class HoldV2(Hold):
    """The candidate: a thousand ahead, so a command it sent is told from the live one's at a glance."""

    offset = 1000.0


class Motor(lk.Component):
    command = lk.In(ServoCommand)

    @dataclasses.dataclass
    class State:
        got: list = dataclasses.field(default_factory=list)

    def forward(self, command):
        if command is not None:
            self.state.got.append(float(command.position[0]))


class Memory:
    """A data recorder backend that keeps what it is given."""

    def __init__(self):
        self.messages: list = []

    def open(self, graph):
        pass

    def write(self, topic, value, t):
        self.messages.append((topic, float(value.position[0]) if hasattr(value, "position") else None, t))

    def frame(self, t, stats):
        pass

    def close(self):
        pass

    def topic(self, name: str) -> dict[float, float]:
        return {t: value for topic, value, t in list(self.messages) if topic == name}


def cell() -> tuple[lk.Deployment, Hold, Motor, Memory]:
    system = lk.System("cell")
    encoder = system.add(Encoder())
    hold = system.add(Hold(), joint_feedback=encoder.joint_feedback)
    motor = system.add(Motor(), command=hold.command)
    memory = Memory()
    deployment = lk.Deployment(system, recorder=DataRecorder(memory, hz=100.0))
    deployment.place(encoder, hold, motor, hz=200.0)
    return deployment, hold, motor, memory


def test_a_shadow_runs_on_the_same_inputs_its_outputs_reach_the_recorder_never_the_live_readers():
    EVENTS.clear()
    deployment, hold, motor, memory = cell()
    deployment.start()
    try:
        wait_for(lambda: len(motor.state.got) > 3)
        candidate = deployment.live.shadow(hold, HoldV2())
        assert candidate._lk.name == "hold_shadow"
        wait_for(lambda: len(memory.topic("cell.hold_shadow.command")) > 20)
        live, shadow = memory.topic("cell.hold.command"), memory.topic("cell.hold_shadow.command")
        pairs = [(live[t], shadow[t]) for t in shadow if t in live]  # one step, one time: paired by its stamp
        assert len(pairs) >= len(shadow) - 2 and all(new - old == 999.0 for old, new in pairs)  # same inputs
        assert all(value < 1000.0 for value in motor.state.got)  # nothing the shadow sent reached the motor
        assert deployment._system.hold is hold
    finally:
        deployment.stop()


def test_promote_makes_the_shadow_the_live_one_at_one_boundary_and_rollback_brings_the_old_one_back():
    EVENTS.clear()
    deployment, hold, motor, memory = cell()
    deployment.start()
    try:
        wait_for(lambda: len(motor.state.got) > 3)
        candidate = deployment.live.shadow(hold, HoldV2())
        wait_for(lambda: len(memory.topic("cell.hold_shadow.command")) > 5)
        deployment.live.promote(candidate, keep_warm_s=30.0)
        wait_for(lambda: motor.state.got[-1] > 1000.0)
        wait_for(lambda: max(memory.topic("cell.hold.command").values(), default=0.0) > 1000.0)
        assert deployment._system.hold is candidate and candidate._lk.name == "hold"
        assert hold._lk.mode == "operational"  # warm
        promoted = min(t for t, value in memory.topic("cell.hold.command").items() if value > 1000.0)
        assert max(memory.topic("cell.hold_shadow.command")) < promoted  # recorded under its new name only
        got = list(motor.state.got)
        switch = next(index for index, value in enumerate(got) if value > 1000.0)
        assert (got[switch] - 1000.0) - (got[switch - 1] - 1.0) in (1.0, 2.0)  # one boundary
        deployment.live.rollback(candidate)
        wait_for(lambda: motor.state.got[-1] < 1000.0)
        assert deployment._system.hold is hold and candidate._lk.mode == "offline"
        with pytest.raises(ValueError, match="not a running shadow"):
            deployment.live.promote(candidate)
    finally:
        deployment.stop()
    assert EVENTS.count("Hold.activate") == 1 and EVENTS.count("HoldV2.activate") == 1  # never activated twice
    assert EVENTS[-1] == "Hold.deactivate"


def test_drop_ends_a_shadow_and_a_shadow_with_other_ports_is_refused():
    EVENTS.clear()
    deployment, hold, motor, memory = cell()
    deployment.start()
    try:
        wait_for(lambda: len(motor.state.got) > 3)
        with pytest.raises(ValueError, match="command"):
            deployment.live.shadow(hold, Gain())  # other ports: refused by name
        with pytest.raises(TypeError, match="shadow"):
            deployment.live.shadow(hold, None)  # every input missing must not pass
        candidate = deployment.live.shadow(hold, HoldV2())
        wait_for(lambda: len(memory.topic("cell.hold_shadow.command")) > 3)
        deployment.live.drop(candidate)
        assert candidate._lk.mode == "offline" and "hold_shadow" not in deployment._system._children
        count = len(motor.state.got)
        wait_for(lambda: len(motor.state.got) > count + 5)
        with pytest.raises(ValueError, match="not a running shadow"):
            deployment.live.drop(candidate)
    finally:
        deployment.stop()
    topics = collections.Counter(topic for topic, _, _ in memory.messages)
    assert topics["cell.hold.command"] > topics["cell.hold_shadow.command"] > 3
    assert all(value < 1000.0 for value in motor.state.got)
