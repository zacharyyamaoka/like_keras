"""Config updates at any time, one or many fields, with feedback (CONTRACT §15 A80).

    cd ~/like_keras && env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q -p no:cacheprovider tests/test_a80_config_updates.py

Written from the spec before the code (Zach, 2026-12-11: "you should basically be able to set at any time ... it
shouldn't affect the other components at all ... set one or many configurations ... whether it's like atomic ...
of course we want feedback ... which configurations can be tuned live versus require like the component to stop ...
just do it by reference").
"""

from __future__ import annotations

import dataclasses
import time

import pytest

import like_keras as lk
from like_keras.config import ConfigUpdate, fixed, live, restart
from like_keras.system import get_config, set_config

EVENTS: list[str] = []
ACTIVATING = {"now": False, "stepped_while_activating": 0}


class Ticker(lk.Component):
    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return self.state.n


class Scaler(lk.Component):
    """count x gain + offset. gain and offset are live; bus is restart; serial is fixed; limit is unmarked."""

    count = lk.In(int)
    scaled = lk.Out(float)

    @dataclasses.dataclass(frozen=True)
    class Config:
        gain: float = live(1.0)
        offset: float = live(0.0)
        bus: str = restart("bus0")
        serial: str = fixed("A1")
        limit: float = 100.0  # unmarked: the restart tier
        activate_s: float = live(0.0)  # how long activate() takes (a device opening)
        refuse_bus: str = live("")  # activate() raises on this bus

        def __post_init__(self):
            if self.limit <= 0:
                raise ValueError(f"limit must be > 0, got {self.limit}")

    @dataclasses.dataclass
    class State:
        steps: int = 0
        gains: list = dataclasses.field(default_factory=list)  # (count, gain) per step
        reconfigured: list = dataclasses.field(default_factory=list)

    def activate(self) -> None:
        EVENTS.append(f"{self._lk.name}.activate:{self.config.bus}")
        ACTIVATING["now"] = True
        try:
            if self.config.activate_s:
                time.sleep(self.config.activate_s)
            if self.config.bus == self.config.refuse_bus:
                raise OSError(f"no such bus {self.config.bus}")
        finally:
            ACTIVATING["now"] = False

    def deactivate(self) -> None:
        EVENTS.append(f"{self._lk.name}.deactivate:{self.config.bus}")

    def reconfigure(self, old, new, changed):
        self.state.reconfigured.append((old.gain, new.gain, changed))

    def forward(self, count):
        if ACTIVATING["now"]:
            ACTIVATING["stepped_while_activating"] += 1
        if count is None:
            return None
        self.state.steps += 1
        self.state.gains.append((count, self.config.gain))  # by reference: no copy made in activate()
        return count * self.config.gain + self.config.offset


class Plain(lk.Component):
    """A component that marks no field: its datasheet is as before A80."""

    count = lk.In(int)

    @dataclasses.dataclass(frozen=True)
    class Config:
        k: float = 1.0

    @dataclasses.dataclass
    class State:
        steps: int = 0

    def activate(self) -> None:
        EVENTS.append("plain.activate")

    def deactivate(self) -> None:
        EVENTS.append("plain.deactivate")

    def forward(self, count):
        self.state.steps += 1


@pytest.fixture(autouse=True)
def _clean():
    EVENTS.clear()
    ACTIVATING.update(now=False, stepped_while_activating=0)


def rig():
    system = lk.System("rig")
    ticker = system.add(Ticker())
    scaler = system.add(Scaler(), count=ticker.count)
    plain = system.add(Plain(), count=ticker.count)
    return system, ticker, scaler, plain


def wait_for(predicate, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


def rows(update: ConfigUpdate) -> list[tuple[str, str]]:
    return [(row.field, row.outcome) for row in update.rows]


# ---------------------------------------------------------------- one or many, atomic, dry run (not deployed)


def test_one_field_is_applied_and_fed_back():
    _, _, scaler, _ = rig()
    update = set_config(scaler, {"gain": 2.0})
    assert isinstance(update, ConfigUpdate)
    assert rows(update) == [("gain", "applied")]
    assert scaler.config.gain == 2.0 and update.config is scaler.config
    assert update.generation == 1


def test_many_fields_in_one_change_and_the_generation_counts_applied_changes():
    _, _, scaler, _ = rig()
    first = set_config(scaler, {"gain": 3.0, "offset": 1.0, "bus": "bus1"})
    assert rows(first) == [("gain", "applied"), ("offset", "applied"), ("bus", "applied")]
    assert (scaler.config.gain, scaler.config.offset, scaler.config.bus) == (3.0, 1.0, "bus1")
    assert first.generation == 1
    same = set_config(scaler, {"gain": 3.0})
    assert rows(same) == [("gain", "unchanged")] and same.generation == 1  # nothing applied: no new generation
    second = set_config(scaler, Scaler.Config(gain=4.0, offset=1.0, bus="bus1"))  # a whole Config, as before A80
    assert ("gain", "applied") in rows(second) and ("offset", "unchanged") in rows(second)
    assert second.generation == 2 and scaler.config == Scaler.Config(gain=4.0, offset=1.0, bus="bus1")


def test_atomic_refusal_leaves_the_config_unchanged():
    _, _, scaler, _ = rig()
    before = scaler.config
    update = set_config(scaler, {"gain": 2.0, "limit": -1.0})  # limit fails the Config's own __post_init__
    assert rows(update) == [("gain", "refused"), ("limit", "refused")]
    assert "limit must be > 0" in update.rows[1].reason
    assert "limit" in update.rows[0].reason  # gain refused because the change is atomic, naming why
    assert scaler.config is before and update.config is before and update.generation == 0
    unknown = set_config(scaler, {"gian": 2.0})
    assert rows(unknown) == [("gian", "refused")]
    assert "gain" in unknown.rows[0].reason and "offset" in unknown.rows[0].reason  # names the fields there are
    wrong_type = set_config(scaler, {"gain": "fast"})
    assert rows(wrong_type) == [("gain", "refused")] and "float" in wrong_type.rows[0].reason
    assert scaler.config is before


def test_non_atomic_applies_each_field_that_validates_and_refuses_the_rest():
    _, _, scaler, _ = rig()
    update = set_config(scaler, {"gain": 2.0, "limit": -1.0, "nope": 1, "offset": 0.5}, atomic=False)
    assert rows(update) == [("gain", "applied"), ("limit", "refused"), ("nope", "refused"), ("offset", "applied")]
    assert (scaler.config.gain, scaler.config.offset, scaler.config.limit) == (2.0, 0.5, 100.0)
    assert update.generation == 1


def test_dry_run_validates_and_changes_nothing():
    _, _, scaler, _ = rig()
    before = scaler.config
    good = set_config(scaler, {"gain": 2.0}, dry_run=True)
    assert rows(good) == [("gain", "applied")] and good.dry_run
    bad = set_config(scaler, {"limit": 0.0}, dry_run=True)
    assert rows(bad) == [("limit", "refused")]
    assert scaler.config is before and good.generation == bad.generation == 0


def test_a_system_takes_leaf_path_to_fields_or_config_and_answers_per_leaf():
    system, _, scaler, plain = rig()
    updates = set_config(system, {"scaler": {"gain": 2.0}, "plain": Plain.Config(k=3.0)})
    assert rows(updates["scaler"]) == [("gain", "applied")] and rows(updates["plain"]) == [("k", "applied")]
    refused = set_config(system, {"scaler": {"gain": 5.0}, "plain": {"k": "x"}})  # atomic across leaves too
    assert rows(refused["scaler"]) == [("gain", "refused")] and scaler.config.gain == 2.0
    assert get_config(system)["plain"].k == 3.0


def test_malformed_requests_still_raise_naming_the_fix():
    system, _, scaler, _ = rig()
    with pytest.raises(TypeError, match=r"Scaler\.Config"):
        set_config(scaler, Plain.Config())
    with pytest.raises(TypeError, match=r"Scaler\.Config"):
        set_config(scaler, None)
    with pytest.raises(KeyError, match="no leaf 'planner'"):
        set_config(system, {"planner": {"gain": 1.0}})


# ---------------------------------------------------------------- the tiers, declared by the component


def test_describe_shows_each_fields_tier_and_leaves_an_unmarked_component_as_it_was():
    system, ticker, scaler, plain = rig()
    deployment = lk.Deployment(system)
    deployment.place(ticker, scaler, plain, hz=100.0)
    sheet = deployment.describe()["components"]
    assert sheet["rig.scaler"]["config_apply"] == {
        "gain": "live", "offset": "live", "bus": "restart", "serial": "fixed", "limit": "restart",
        "activate_s": "live", "refuse_bus": "live"}
    assert "config_apply" not in sheet["rig.plain"]  # no field marked: the sheet (and its hash) is unchanged


def test_fixed_is_settable_before_the_first_activate_and_refused_after_naming_the_fix():
    system, ticker, scaler, plain = rig()
    assert rows(set_config(scaler, {"serial": "B2"})) == [("serial", "applied")]
    deployment = lk.Deployment(system)
    deployment.place(ticker, scaler, plain, hz=100.0)
    deployment.start()
    try:
        update = set_config(scaler, {"serial": "C3", "gain": 2.0}, atomic=False)
        assert rows(update) == [("serial", "refused"), ("gain", "applied")]
        assert "fixed" in update.rows[0].reason and "replace" in update.rows[0].reason
        assert scaler.config.serial == "B2" and scaler.config.gain == 2.0
        assert rows(set_config(scaler, {"serial": "B2"})) == [("serial", "unchanged")]  # the same value is fine
    finally:
        deployment.stop()


def test_live_tier_is_seen_by_reference_from_the_very_next_step_and_calls_reconfigure():
    system = lk.System("rig")
    ticker = system.add(Ticker())

    class SelfTuning(Scaler):
        def forward(self, count):
            if count == 3:
                update = set_config(self, {"gain": 5.0, "offset": 0.5})
                assert self.config.gain == 1.0 and not update.landed  # never mid-callback
            return super().forward(count)

    tuning = system.add(SelfTuning(), count=ticker.count)
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(ticker, tuning, hz=100.0)
    deployment.start(until=0.06)
    assert tuning.state.gains[:5] == [(1, 1.0), (2, 1.0), (3, 1.0), (4, 5.0), (5, 5.0)]
    assert tuning.state.reconfigured == [(1.0, 5.0, frozenset({"gain", "offset"}))]
    assert sum("deactivate" in event for event in EVENTS) == 1  # only stop(): a live change never restarts it


def test_a_running_change_returns_once_applied_with_the_config_now_in_effect():
    system, ticker, scaler, plain = rig()
    deployment = lk.Deployment(system)
    deployment.place(ticker, scaler, plain, hz=200.0)
    deployment.start()
    try:
        wait_for(lambda: scaler.state.steps > 3)
        update = set_config(scaler, {"gain": 7.0})
        assert update.landed and update.config.gain == 7.0 and scaler.config.gain == 7.0
        seen = len(scaler.state.gains)
        wait_for(lambda: len(scaler.state.gains) > seen + 3)
        assert all(gain == 7.0 for _, gain in scaler.state.gains[seen:])
        assert update.generation == 1 and set_config(scaler, {"gain": 8.0}).generation == 2
    finally:
        deployment.stop()


def test_restart_tier_restarts_only_that_component_while_a_neighbour_keeps_stepping():
    system, ticker, scaler, plain = rig()
    deployment = lk.Deployment(system)
    deployment.place(ticker, plain, hz=200.0)  # the neighbour: its own group
    deployment.place(scaler, hz=200.0)
    deployment.start()
    try:
        set_config(scaler, {"activate_s": 0.3})  # live: the next activate() takes 0.3 s
        wait_for(lambda: scaler.state.steps > 3 and plain.state.steps > 3)
        EVENTS.clear()
        plain_before, began = plain.state.steps, time.monotonic()
        update = set_config(scaler, {"bus": "bus1"})
        took = time.monotonic() - began
        plain_during = plain.state.steps - plain_before
        assert rows(update) == [("bus", "restarted")] and update.landed
        assert EVENTS == ["scaler.deactivate:bus0", "scaler.activate:bus1"]  # the neighbour was not touched
        assert took >= 0.3
        assert plain_during >= 0.5 * took * 200.0, (plain_during, took)  # it kept stepping through the restart
        assert ACTIVATING["stepped_while_activating"] == 0  # the restarting one stepped (published) nothing
        steps = scaler.state.steps
        wait_for(lambda: scaler.state.steps > steps + 3)  # and steps again after
    finally:
        deployment.stop()


def test_a_restart_whose_activate_raises_is_refused_and_the_last_good_config_comes_back():
    system, ticker, scaler, plain = rig()
    deployment = lk.Deployment(system)
    deployment.place(ticker, plain, hz=200.0)
    deployment.place(scaler, hz=200.0)
    deployment.start()
    try:
        set_config(scaler, {"refuse_bus": "bus9"})
        wait_for(lambda: scaler.state.steps > 3)
        update = set_config(scaler, {"bus": "bus9", "gain": 3.0})
        assert rows(update) == [("bus", "refused"), ("gain", "refused")]
        assert "no such bus bus9" in update.rows[0].reason
        assert scaler.config.bus == "bus0" and scaler.config.gain == 1.0 and update.config is scaler.config
        assert scaler._lk.mode == "operational"
        steps = scaler.state.steps
        wait_for(lambda: scaler.state.steps > steps + 3)  # running again on the old config
    finally:
        deployment.stop()
