"""Live updates (CONTRACT §15 A56): get/set Config and State, state migration, and the live topology of a running
deployment (add, remove, replace, connect, disconnect), each applied atomically at a step boundary.

    cd ~/like_keras && unshare -rn .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_live_update.py

Written from the spec before the code (Zach, Daily Note 2026-11-29: "Get/set Config, Get/set State ... allows you to
basically completely rebuild the internals of the node just via sending in data!").
"""

from __future__ import annotations

import dataclasses
import threading
import time
import types

import pytest

import like_keras as lk
from like_keras.backends import LiveChangeUnsupported, inproc
from like_keras.component import Migration, migrate_state
from like_keras.system import get_config, get_state, restore, set_config, set_state, snapshot

EVENTS: list[str] = []  # lifecycle order across components: make-before-break is read from here


class Ticker(lk.Component):
    """A source: 1, 2, 3, ... (its count is its State, so a set_state restarts it from any number)."""

    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return self.state.n


class Gain(lk.Component):
    """count x gain. Reads its config twice per step, a moment apart, so a config changed mid-step would show."""

    count = lk.In(int)
    scaled = lk.Out(float)

    @dataclasses.dataclass(frozen=True)
    class Config:
        gain: float = 1.0
        pause_s: float = 0.0

    @dataclasses.dataclass
    class State:
        last: float = 0.0
        torn: int = 0  # steps that saw two different configs: must stay 0
        steps: int = 0

    def activate(self) -> None:
        EVENTS.append(f"{type(self).__name__}.activate")

    def deactivate(self) -> None:
        EVENTS.append(f"{type(self).__name__}.deactivate")

    def forward(self, count):
        if count is None:
            return None
        first = self.config
        if first.pause_s:
            time.sleep(first.pause_s)
        self.state.torn += self.config is not first
        self.state.steps += 1
        self.state.last = count * first.gain
        return self.state.last


class GainV2(lk.Component):
    """A different class with Gain's ports: its State renames `last` and adds a field Gain never had."""

    count = lk.In(int)
    scaled = lk.Out(float)

    @dataclasses.dataclass(frozen=True)
    class Config:
        gain: float = 10.0

    @dataclasses.dataclass
    class State:
        previous_output: float = 0.0
        steps: int = 0
        saturations: int = 0  # new: nothing maps to it, so it keeps its default and is reported

    def activate(self) -> None:
        EVENTS.append("GainV2.activate")

    def deactivate(self) -> None:
        EVENTS.append("GainV2.deactivate")

    def forward(self, count):
        if count is None:
            return None
        self.state.steps += 1
        self.state.previous_output = -count * self.config.gain  # negative: its outputs are told from Gain's
        return self.state.previous_output


class WrongPorts(lk.Component):
    count = lk.In(int)
    scaled = lk.Out(str)  # Gain's scaled is float

    def forward(self, count):
        return str(count)


class Sink(lk.Component):
    scaled = lk.In(float)

    @dataclasses.dataclass
    class State:
        values: list = dataclasses.field(default_factory=list)

    def forward(self, scaled):
        if scaled is not None:
            self.state.values.append(scaled)


class Monitor(lk.Component):
    count = lk.In(int)

    @dataclasses.dataclass
    class State:
        seen: list = dataclasses.field(default_factory=list)

    def forward(self, count):
        if count is not None:
            self.state.seen.append(count)


def chain(gain: float = 1.0, pause_s: float = 0.0) -> tuple[lk.System, Ticker, Gain, Sink]:
    system = lk.System("rig")
    ticker = system.add(Ticker())
    gain_node = system.add(Gain(gain=gain, pause_s=pause_s), count=ticker.count)
    sink = system.add(Sink(), scaled=gain_node.scaled)
    return system, ticker, gain_node, sink


def deployed(hz: float = 200.0, **chain_options) -> tuple[lk.Deployment, Ticker, Gain, Sink]:
    system, ticker, gain_node, sink = chain(**chain_options)
    deployment = lk.Deployment(system)
    deployment.place(ticker, gain_node, sink, hz=hz)
    return deployment, ticker, gain_node, sink


def wait_for(predicate, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


# ---------------------------------------------------------------- get/set Config and State, not deployed


def test_get_and_set_config_of_a_component_and_of_a_system_by_leaf_path():
    system, _ticker, gain_node, _sink = chain(gain=2.0)
    assert get_config(gain_node) == Gain.Config(gain=2.0)
    set_config(gain_node, Gain.Config(gain=3.0))
    assert gain_node.config == gain_node.params == Gain.Config(gain=3.0)
    by_path = get_config(system)
    assert by_path["gain"] == Gain.Config(gain=3.0) and set(by_path) == {"ticker", "gain", "sink"}
    set_config(system, {"gain": Gain.Config(gain=4.0)})
    assert gain_node.config.gain == 4.0


def test_set_config_refusals_name_the_fix():
    system, _, gain_node, _ = chain()
    with pytest.raises(TypeError, match=r"Gain\.Config"):
        set_config(gain_node, GainV2.Config())
    with pytest.raises(TypeError, match=r"Gain\.Config"):
        set_config(gain_node, None)  # every input missing must not pass
    with pytest.raises(TypeError, match=r"\{field: value\}"):  # A80: a mapping of fields is a change; a list is not
        set_config(gain_node, [("gain", 2.0)])
    with pytest.raises(KeyError, match="no leaf 'planner'"):
        set_config(system, {"planner": Gain.Config()})
    with pytest.raises(TypeError, match=r"\{leaf path: Config\}"):
        set_config(system, Gain.Config())
    assert gain_node.config == Gain.Config()  # nothing half-applied


def test_get_and_set_state_are_snapshot_and_restore():
    assert get_state is snapshot and set_state is restore
    ticker = Ticker()
    ticker()
    saved = get_state(ticker)
    ticker()
    assert saved.n == 1 and ticker.state.n == 2
    set_state(ticker, saved)
    assert ticker() == 2
    with pytest.raises(TypeError, match="carries Ticker.State"):
        set_state(ticker, None)  # every input missing must not pass
    with pytest.raises(TypeError, match="carries Ticker.State"):
        set_state(ticker, Gain.State())


# ---------------------------------------------------------------- state migration (Erlang's code_change)


def test_same_type_migration_is_a_copy():
    old = Gain.State(last=4.0, steps=7)
    report = migrate_state(old, Gain)
    assert report.how == "same type" and report.state == old and report.state is not old
    assert report.defaulted == () and report.dropped == ()


def test_a_different_class_copies_by_name_renames_and_reports_what_did_not_map():
    report = migrate_state(Gain.State(last=4.0, torn=0, steps=7), GainV2, renames={"last": "previous_output"})
    assert isinstance(report, Migration) and report.how == "by name"
    assert report.state == GainV2.State(previous_output=4.0, steps=7, saturations=0)
    assert report.copied == {"previous_output": "last", "steps": "steps"}
    assert report.defaulted == ("saturations",)  # kept its default: reported, never silent
    assert report.dropped == ("torn",)  # carried nowhere: reported, never silent
    assert "saturations" in str(report) and "torn" in str(report)


def test_without_renames_a_renamed_field_is_reported_both_ways():
    report = migrate_state(Gain.State(last=4.0), GainV2)
    assert report.state.previous_output == 0.0
    assert "previous_output" in report.defaulted and "last" in report.dropped


def test_migration_refusals_name_the_field():
    with pytest.raises(ValueError, match="'latest' is not a field of Gain.State"):
        migrate_state(Gain.State(), GainV2, renames={"latest": "previous_output"})
    with pytest.raises(ValueError, match="'previous' is not a field of GainV2.State"):
        migrate_state(Gain.State(), GainV2, renames={"last": "previous"})


def test_no_state_on_either_side_is_reported_not_silent():
    assert migrate_state(Gain.State(last=1.0), WrongPorts).dropped == ("last", "torn", "steps")
    from_nothing = migrate_state(None, GainV2)
    assert from_nothing.state == GainV2.State() and from_nothing.defaulted == ("previous_output", "steps", "saturations")


def test_a_component_may_override_the_migrate_hook():
    class Custom(GainV2):
        @classmethod
        def migrate(cls, old_state, renames=None):
            return cls.State(previous_output=old_state.last * 100)

    report = migrate_state(Gain.State(last=2.0), Custom)
    assert report.state.previous_output == 200.0 and report.how == "Custom.migrate"
    with pytest.raises(TypeError, match="returned"):
        class Bad(GainV2):
            @classmethod
            def migrate(cls, old_state, renames=None):
                return None

        migrate_state(Gain.State(), Bad)


# ---------------------------------------------------------------- tier 0/1: config and state of a running node


def test_set_config_on_a_running_component_lands_at_a_step_boundary_never_mid_callback():
    deployment, ticker, gain_node, sink = deployed(hz=200.0, pause_s=0.002)
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 5)
        for index in range(30):
            set_config(gain_node, Gain.Config(gain=float(index + 2), pause_s=0.002))
            time.sleep(0.003)
        wait_for(lambda: get_state(gain_node).steps > 80)
        last_count = get_state(ticker).n
    finally:
        deployment.stop()
    assert gain_node.state.torn == 0  # no step ever saw two configs
    assert gain_node.config.gain == 31.0
    assert sink.state.values[-1] == pytest.approx(31.0 * (last_count - 1), rel=0.2)


def test_a_component_setting_its_own_config_mid_step_sees_it_from_the_next_step_lockstep():
    class SelfTuning(Gain):
        def forward(self, count):
            if count == 3:
                set_config(self, Gain.Config(gain=5.0))
                assert self.config.gain == 1.0  # never mid-callback
            return super().forward(count)

    system = lk.System("rig")
    ticker = system.add(Ticker())
    tuning = system.add(SelfTuning(), count=ticker.count)
    sink = system.add(Sink(), scaled=tuning.scaled)
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(ticker, tuning, sink, hz=100.0)
    deployment.start(until=0.1)
    assert sink.state.values[:5] == [1.0, 2.0, 3.0, 20.0, 25.0]


def test_set_state_injects_a_state_into_a_running_component_and_it_carries_on_from_there():
    deployment, ticker, _gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 3)
        set_state(ticker, Ticker.State(n=1000))
        wait_for(lambda: sink.state.values[-1] > 1000)
        snapshot_now = get_state(deployment._system)
    finally:
        deployment.stop()
    after = [value for value in sink.state.values if value > 1000]
    assert after[0] in (1001.0, 1002.0) and after == sorted(after)
    assert snapshot_now["ticker"].n > 1000 and set(snapshot_now) == {"ticker", "gain", "sink"}


# ---------------------------------------------------------------- tier 2: replace the node (same ports)


def test_replace_is_make_before_break_and_migrates_the_renamed_state():
    EVENTS.clear()
    deployment, _ticker, gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 10)
        new = GainV2()
        report = deployment.live.replace(gain_node, new, renames={"last": "previous_output"})
        wait_for(lambda: len(sink.state.values) > 0 and sink.state.values[-1] < 0)
        before_steps = get_state(new).steps
        wait_for(lambda: get_state(new).steps > before_steps + 5)
    finally:
        deployment.stop()
    assert EVENTS[:3] == ["Gain.activate", "GainV2.activate", "Gain.deactivate"]  # make, then break
    assert report.copied == {"previous_output": "last", "steps": "steps"}
    assert report.defaulted == ("saturations",) and report.dropped == ("torn",)
    assert deployment._system.gain is new and gain_node._lk.parent is None
    values = sink.state.values
    switch = next(index for index, value in enumerate(values) if value < 0)
    old_tail, new_head = values[switch - 1], -values[switch] / 10.0
    assert new_head - old_tail in (1.0, 2.0)  # the count ran on through the swap: no gap, no repeat beyond a tick
    assert new.state.steps > report.state.steps  # the migrated step count carried on, it did not restart at 0


def test_replace_refuses_a_port_type_mismatch_naming_the_port_and_changes_nothing():
    deployment, _ticker, gain_node, sink = deployed()
    deployment.start()
    try:
        with pytest.raises(ValueError, match="scaled"):
            deployment.live.replace(gain_node, WrongPorts())
        with pytest.raises(TypeError, match="replace"):
            deployment.live.replace(gain_node, None)  # every input missing must not pass
        assert deployment._system.gain is gain_node
        count = len(sink.state.values)
        wait_for(lambda: len(sink.state.values) > count + 3)  # still running the old node
    finally:
        deployment.stop()


# ---------------------------------------------------------------- tier 3: add, connect, disconnect, remove


def test_add_and_connect_a_monitor_while_running_in_its_own_group():
    deployment, ticker, _gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 3)
        monitor = Monitor()
        with deployment.live as live:  # one batch: applied together at one step boundary
            live.add(monitor, hz=50.0)
            live.connect(ticker.count, monitor.count)
        wait_for(lambda: len(monitor.state.seen) > 5)
        sink_count = len(sink.state.values)
        wait_for(lambda: len(sink.state.values) > sink_count + 5)
    finally:
        deployment.stop()
    assert monitor.state.seen == sorted(monitor.state.seen) and monitor.state.seen[0] > 3
    assert monitor._lk.mode == "offline"  # stop() deactivated it with the rest


def test_add_with_an_unbound_input_is_refused_and_the_system_is_left_as_it_was():
    deployment, _ticker, _gain_node, _sink = deployed()
    deployment.start()
    try:
        before = dict(deployment._system._children)
        with pytest.raises(ValueError, match=r"rig\.monitor\.count is not bound"):
            deployment.live.add(Monitor(), hz=50.0)
        assert deployment._system._children == before
        with pytest.raises(TypeError):
            deployment.live.add(None)  # every input missing must not pass
    finally:
        deployment.stop()


def test_disconnect_then_remove_in_one_batch_and_a_remove_that_strands_a_reader_is_refused():
    system, ticker, gain_node, sink = chain()
    monitor = system.add(Monitor(), count=ticker.count)
    deployment = lk.Deployment(system)
    deployment.place(ticker, gain_node, sink, monitor, hz=200.0)
    deployment.start()
    try:
        wait_for(lambda: len(monitor.state.seen) > 3)
        with pytest.raises(ValueError, match=r"rig\.gain\.count is not bound"):
            deployment.live.remove(ticker)  # gain and the monitor would read nothing
        with deployment.live as live:
            live.disconnect(monitor.count)
            live.remove(monitor)
        seen = len(monitor.state.seen)
        wait_for(lambda: len(sink.state.values) > 20)
        assert len(monitor.state.seen) == seen and monitor._lk.mode == "offline"
        assert "monitor" not in deployment._system._children
        with pytest.raises(ValueError, match="not connected"):
            deployment.live.disconnect(monitor.count)  # gone with its component
    finally:
        deployment.stop()


def test_rewire_an_input_atomically_to_another_writer():
    system, ticker, gain_node, sink = chain()
    double = system.add(Gain(gain=2.0), "double", count=ticker.count)
    deployment = lk.Deployment(system)
    deployment.place(ticker, gain_node, double, sink, hz=200.0)
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 3)
        with deployment.live as live:
            live.disconnect(sink.scaled)
            live.connect(double.scaled, sink.scaled)
        count = get_state(ticker).n
        wait_for(lambda: sink.state.values[-1] > 2 * count)
    finally:
        deployment.stop()
    assert sink.state.values[-1] % 2 == 0 and sink.state.values[0] == 1.0


def test_live_edits_before_start_change_what_start_runs():
    deployment, ticker, gain_node, sink = deployed()
    new = GainV2()
    report = deployment.live.replace(gain_node, new)
    deployment.start(until=0.1)
    assert report.how == "by name" and sink.state.values and sink.state.values[-1] < 0
    assert ticker._lk.live is None  # stop() leaves nothing pointing at a run


# ---------------------------------------------------------------- backends without live changes


NO_LIVE = "no dynamic topology in this transport"


def _fake_dora():
    """dora without its 'live' capability (dora 0.5 was one): a backend that cannot change a running graph."""
    from like_keras.backends import dora

    class Run:
        def stop(self) -> None:
            pass

    return types.SimpleNamespace(NAME=dora.NAME, VERSION=dora.VERSION, LIVE_REFUSAL=NO_LIVE,
                                 CAPABILITIES=tuple(c for c in dora.CAPABILITIES if c != "live"),
                                 address=dora.address, start=lambda plan, until: Run())


def test_a_backend_without_live_refuses_naming_why_and_keeps_the_graph():
    system, ticker, gain_node, sink = chain()
    deployment = lk.Deployment(system, backend=_fake_dora())
    deployment.place(ticker, gain_node, sink, hz=100.0)
    deployment.start()
    try:
        for change in (lambda: deployment.live.add(Monitor(), count=ticker.count),
                       lambda: deployment.live.replace(gain_node, GainV2()),
                       lambda: set_config(gain_node, Gain.Config(gain=2.0)),
                       lambda: set_state(ticker, Ticker.State(n=5))):
            with pytest.raises(LiveChangeUnsupported, match=NO_LIVE):
                change()
        assert set(system._children) == {"ticker", "gain", "sink"} and system.gain is gain_node
        assert gain_node.config.gain == 1.0 and ticker.state.n == 0
    finally:
        deployment.stop()
    assert "live" in inproc.CAPABILITIES and "live" not in _fake_dora().CAPABILITIES
    set_config(gain_node, Gain.Config(gain=2.0))  # stopped: nothing runs, so it applies at once
    assert gain_node.config.gain == 2.0


def test_restore_of_a_running_system_goes_through_the_boundary_too():
    deployment, _ticker, _gain_node, sink = deployed()
    deployment.start()
    try:
        wait_for(lambda: len(sink.state.values) > 3)
        saved = snapshot(deployment._system)
        restore(deployment._system, {"ticker": Ticker.State(n=500)})
        wait_for(lambda: sink.state.values[-1] > 500)
    finally:
        deployment.stop()
    assert saved["ticker"].n < 500


def test_a_lone_thread_safe_read_of_state_while_running():
    deployment, ticker, _gain_node, _sink = deployed()
    deployment.start()
    reads: list[int] = []
    try:
        reader = threading.Thread(target=lambda: reads.extend(get_state(ticker).n for _ in range(50)))
        reader.start()
        reader.join()
    finally:
        deployment.stop()
    assert reads == sorted(reads)
