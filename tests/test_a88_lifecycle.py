"""Component lifecycle, opt-in: configure / cleanup / shutdown / on_error found by name, `deployment.lifecycle`,
managers, `lk lifecycle` (CONTRACT §15 A88; the spec is docs/design/a88-component-lifecycle.md).

    cd ~/like_keras && env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q -p no:cacheprovider tests/test_a88_lifecycle.py

Written from the spec before the code (Zach, 2026-12-12: "the component doesn't need to do that. So we can still do
the standard start/stop run etc. BUT if this is like a lower level of granularity you can do"; "I like the 1 optional
hooks that feels like what unity does. we keep our fundamental classes pure"; "so yes I agree with 1 and 3").
Prior art: ROS 2 managed nodes (rclcpp_lifecycle), Nav2 lifecycle_manager, Unity's message methods.

The legacy rule (C1) is the hard requirement: a component without configure/cleanup sees exactly today's event order,
datasheet and hash. The legacy tests below pass before the feature lands and must keep passing after it.
"""

from __future__ import annotations

import dataclasses
import json
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time
import types
import warnings

import pytest

import like_keras as lk
from like_keras.component import MEMBERS, RuntimeReport, path

EVENTS: list[str] = []
FAIL: set[str] = set()  # "name.hook": that hook raises while named here
DELAY: dict[str, float] = {}  # "name.hook": that hook sleeps this long first (a device opening or closing)
RAISE_AT: dict[str, int] = {}  # component name -> the step its forward raises on (once)
HOLD: dict[str, object] = {}  # what a component's forward reaches in the lockstep cases


@pytest.fixture(autouse=True)
def _clean():
    EVENTS.clear()
    FAIL.clear()
    DELAY.clear()
    RAISE_AT.clear()
    HOLD.clear()


def note(component, hook: str, extra: str = "") -> None:
    key = f"{component._lk.name}.{hook}"
    EVENTS.append(key + extra)
    if key in DELAY:
        time.sleep(DELAY[key])
    if key in FAIL:
        raise OSError(f"{key} refused")


def wait_for(predicate, timeout_s: float = 5.0, what: str = "") -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate():
        assert time.monotonic() < deadline, f"timed out waiting for {what or predicate}"
        time.sleep(0.005)


def of(name: str) -> list[str]:
    """The events of one component, in order."""
    return [event for event in EVENTS if event.startswith(name + ".")]


# ---------------------------------------------------------------- components


class _Hooks:
    """The four ROS-shaped hooks, noted (a mixin, not a Component)."""

    def configure(self) -> None:
        note(self, "configure")

    def activate(self) -> None:
        note(self, "activate")

    def deactivate(self) -> None:
        note(self, "deactivate")

    def cleanup(self) -> None:
        note(self, "cleanup")


class LegacySource(lk.Component):
    """Today's component: activate / deactivate only."""

    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def activate(self) -> None:
        note(self, "activate")

    def deactivate(self) -> None:
        note(self, "deactivate")

    def forward(self):
        self.state.n += 1
        return self.state.n


class ForwardOnly(lk.Component):
    """Today's simplest component: forward and nothing else."""

    count = lk.In(int)

    @dataclasses.dataclass
    class State:
        steps: int = 0

    def forward(self, count):
        self.state.steps += 1


class ManagedSource(_Hooks, lk.Component):
    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return self.state.n


class ManagedSink(_Hooks, lk.Component):
    count = lk.In(int)

    @dataclasses.dataclass
    class State:
        steps: int = 0

    def forward(self, count):
        self.state.steps += 1


class FinalSink(ManagedSink):
    """Has `shutdown`: at stop it runs in place of `cleanup`."""

    def shutdown(self) -> None:
        note(self, "shutdown")


class Stamped(_Hooks, lk.Component):
    """Portless; records the logical time of each of its steps."""

    @dataclasses.dataclass
    class State:
        stamps: list = dataclasses.field(default_factory=list)

    def forward(self):
        self.state.stamps.append(round(self.now(), 6))


class Reporter(Stamped):
    @dataclasses.dataclass
    class State:
        stamps: list = dataclasses.field(default_factory=list)
        reports: list = dataclasses.field(default_factory=list)

    def runtime_report(self, report: RuntimeReport) -> None:
        self.state.reports.append(report)


class Controller(lk.Component):
    """Asks for transitions from inside its own step, at chosen ticks of a 100 Hz lockstep run."""

    @dataclasses.dataclass
    class State:
        refused: list = dataclasses.field(default_factory=list)

    def forward(self):
        tick = round(self.now() * 100)
        transition = HOLD.get("plan", {}).get(tick)
        if transition is not None:
            HOLD["deployment"].lifecycle.set(HOLD["target"], transition)


class Faulty(_Hooks, lk.Component):
    """forward raises once, on step RAISE_AT[name]; no on_error: today's behaviour."""

    count = lk.In(int)

    @dataclasses.dataclass
    class State:
        steps: int = 0

    def forward(self, count):
        self.state.steps += 1
        if RAISE_AT.get(self._lk.name) == self.state.steps:
            RAISE_AT.pop(self._lk.name)
            raise OSError("bus fault")


def on_error_class(kind: str) -> type:
    """A Faulty with `on_error` returning True ("recovering"), False ("giving_up"), or raising ("exploding"). WHY made
    on demand, not at import: before A88 a method named on_error is refused at class definition (an on_<input>
    callback beside forward), and the module must still collect so each test fails on its own."""

    def on_error(self, error) -> bool:
        note(self, "on_error", f":{type(error).__name__}")
        if kind == "exploding":
            raise RuntimeError("on_error itself failed")
        return kind == "recovering"

    return type(kind.title().replace("_", ""), (Faulty,), {"on_error": on_error, "__module__": __name__})


# ---------------------------------------------------------------- rigs


def neighbour_rig(target_cls=ManagedSink, hz: float = 200.0):
    """ticker + a forward-only neighbour in one group; the target alone in another."""
    system = lk.System("rig")
    ticker = system.add(LegacySource(), "ticker")
    neighbour = system.add(ForwardOnly(), "neighbour", count=ticker.count)
    target = system.add(target_cls(), "target", count=ticker.count)
    deployment = lk.Deployment(system)
    deployment.place(ticker, neighbour, hz=hz)
    deployment.place(target, hz=hz)
    return deployment, ticker, neighbour, target


def faulty_rig(faulty_cls):
    """ticker, faulty and its group-mate in ONE group (the mate is deactivated with it, as today)."""
    system = lk.System("rig")
    ticker = system.add(LegacySource(), "ticker")
    faulty = system.add(faulty_cls(), "faulty", count=ticker.count)
    mate = system.add(ForwardOnly(), "mate", count=ticker.count)
    deployment = lk.Deployment(system)
    deployment.place(ticker, faulty, mate, hz=200.0)
    return deployment, ticker, faulty, mate


def lockstep_rig(target_cls=Stamped):
    system = lk.System("rig")
    controller = system.add(Controller(), "controller")
    target = system.add(target_cls(), "target")
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(controller, hz=100.0)
    deployment.place(target, hz=100.0)
    HOLD.update(deployment=deployment, target=target)
    return deployment, controller, target


# ---------------------------------------------------------------- §1 hooks found by name, typo guard


def test_the_new_hooks_are_reserved_member_names_and_never_defined_on_component():
    assert {"configure", "cleanup", "shutdown", "on_error"} <= MEMBERS
    for hook in ("configure", "cleanup", "shutdown", "on_error"):
        assert not hasattr(lk.Component, hook), f"{hook} must be found by name, never defined on Component"
    with pytest.raises(TypeError, match="collides"):
        class Clash(lk.Component):  # noqa: F841
            cleanup = lk.Out(int)

            def forward(self):
                return 1


def test_lk_hooks_lists_what_the_class_implements_activate_deactivate_only_when_overridden():
    assert ForwardOnly._lk_hooks == frozenset()
    assert LegacySource._lk_hooks == frozenset({"activate", "deactivate"})
    assert ManagedSink._lk_hooks == frozenset({"configure", "activate", "deactivate", "cleanup"})
    assert FinalSink._lk_hooks == frozenset({"configure", "activate", "deactivate", "cleanup", "shutdown"})
    assert on_error_class("recovering")._lk_hooks == frozenset({"configure", "activate", "deactivate", "cleanup", "on_error"})


def test_on_error_is_a_hook_not_an_on_input_callback():
    """`on_error` would read as the callback of an input named `error`; it is the lifecycle hook instead."""

    class Watched(lk.Component):
        count = lk.In(int)

        def forward(self, count):
            return None

        def on_error(self, error) -> bool:
            return True

    assert "on_error" in Watched._lk_hooks and Watched._lk_callbacks == ()


@pytest.mark.parametrize("ros, ours", [("on_configure", "configure"), ("on_activate", "activate"),
                                       ("on_deactivate", "deactivate"), ("on_cleanup", "cleanup"),
                                       ("on_shutdown", "shutdown")])
def test_a_ros_spelling_is_refused_at_class_definition_naming_the_like_keras_hook(ros, ours):
    with pytest.raises(TypeError) as refused:
        type("RosStyle", (lk.Component,), {"count": lk.Out(int), "forward": lambda self: 1, ros: lambda self: None})
    message = str(refused.value)
    assert ros in message
    # names the like_keras hook on its own, not only inside the ROS spelling
    assert any(ours in word and not word.startswith("on_") for word in
               message.replace("`", " ").replace("'", " ").replace("(", " ").replace(".", " ").split()), message


def test_a_near_miss_of_a_hook_name_warns_naming_the_hook():
    with pytest.warns(UserWarning, match=r"\bconfigure\b"):
        class Typo(lk.Component):  # noqa: F841
            count = lk.Out(int)

            def configre(self) -> None:
                pass

            def forward(self):
                return 1

    with pytest.warns(UserWarning, match=r"\bshutdown\b"):
        class Typo2(lk.Component):  # noqa: F841
            def shutdwn(self) -> None:
                pass


def test_real_hooks_and_unrelated_or_private_methods_do_not_warn():
    with warnings.catch_warnings():
        warnings.simplefilter("error")

        class Clean(lk.Component):  # noqa: F841
            count = lk.In(int)

            def configure(self) -> None: ...
            def cleanup(self) -> None: ...
            def shutdown(self) -> None: ...
            def on_error(self, error) -> bool: return True
            def compute(self) -> None: ...
            def connect(self) -> None: ...
            def _configre(self) -> None: ...

            def forward(self, count):
                return None


# ---------------------------------------------------------------- §1 legacy rule (C1)


def legacy_rig(realtime: bool = False):
    system = lk.System("rig")
    source = system.add(LegacySource(), "source")
    sink = system.add(ForwardOnly(), "sink", count=source.count)
    other = system.add(LegacySource(), "other")
    deployment = lk.Deployment(system, realtime=realtime)
    deployment.place(source, sink, hz=100.0)
    deployment.place(other, hz=100.0)
    return deployment, source, sink, other


def test_legacy_components_see_todays_event_order_on_start_and_stop_twice():
    deployment, source, sink, other = legacy_rig()
    deployment.start(until=0.05)
    assert EVENTS == ["source.activate", "other.activate", "other.deactivate", "source.deactivate"]
    assert sink.state.steps > 0
    EVENTS.clear()
    deployment.start(until=0.05)  # a stopped deployment starts again, as today
    assert EVENTS == ["source.activate", "other.activate", "other.deactivate", "source.deactivate"]


def test_legacy_datasheet_has_no_lifecycle_anywhere_and_its_component_sheets_keep_their_keys():
    deployment, *_ = legacy_rig()
    sheet = deployment.describe()

    def keys(value):
        if isinstance(value, dict):
            for key, inner in value.items():
                yield key
                yield from keys(inner)
        elif isinstance(value, list):
            for inner in value:
                yield from keys(inner)

    # a legacy-only System's datasheet (and hash) is unchanged by A88: no lifecycle key anywhere, no new capability
    assert not [key for key in keys(sheet) if "lifecycle" in str(key)]
    assert not [word for word in sheet["backend"]["capabilities"] if "lifecycle" in word]
    for leaf in ("rig.source", "rig.sink", "rig.other"):
        assert set(sheet["components"][leaf]) == {"impl", "language", "params", "ports"}, sheet["components"][leaf]


def test_legacy_components_go_through_the_same_verbs_configure_and_cleanup_are_no_ops():
    deployment, source, sink, other = legacy_rig(realtime=True)
    deployment.start()
    try:
        wait_for(lambda: sink.state.steps > 3)
        assert deployment.lifecycle.state(other) == "active" and deployment.lifecycle.state(sink) == "active"
        EVENTS.clear()
        assert deployment.lifecycle.set(other, "deactivate") == "inactive"
        assert EVENTS == ["other.deactivate"]
        assert deployment.lifecycle.set(other, "cleanup") == "unconfigured"
        assert deployment.lifecycle.set(other, "configure") == "inactive"
        assert EVENTS == ["other.deactivate"], "configure / cleanup of a legacy component are no-ops"
        assert deployment.lifecycle.set(other, "activate") == "active"
        assert EVENTS == ["other.deactivate", "other.activate"]
        n = other.state.n
        wait_for(lambda: other.state.n > n + 3, what="the legacy component stepping again")
        assert deployment.lifecycle.set(sink, "deactivate") == "inactive"  # forward-only: nothing to call
        steps = sink.state.steps
        time.sleep(0.1)
        assert sink.state.steps == steps
    finally:
        deployment.stop()


# ---------------------------------------------------------------- §3 start / stop (Nav2 order)


def ordered_rig():
    """Two groups: [source(managed), legacy] and [sink(managed, with shutdown)]."""
    system = lk.System("rig")
    source = system.add(ManagedSource(), "source")
    legacy = system.add(LegacySource(), "legacy")
    sink = system.add(FinalSink(), "sink", count=source.count)
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(source, legacy, hz=100.0)
    deployment.place(sink, hz=100.0)
    return deployment, source, legacy, sink


def test_start_configures_every_component_before_any_activate_and_stop_finalizes_in_reverse():
    deployment, source, legacy, sink = ordered_rig()
    assert source._lk.lifecycle == "unconfigured"
    deployment.start(until=0.05)
    assert EVENTS == [
        "source.configure", "sink.configure",  # configure ALL, across groups (legacy: a no-op)
        "source.activate", "legacy.activate", "sink.activate",  # then activate, group by group, as today
        "sink.deactivate", "legacy.deactivate", "source.deactivate",  # stop: deactivate in reverse, as today
        "sink.shutdown", "source.cleanup",  # then finalize in reverse: shutdown, else cleanup
    ]
    assert sink.state.steps > 0
    assert {source._lk.lifecycle, legacy._lk.lifecycle, sink._lk.lifecycle} == {"finalized"}


def test_a_configure_that_raises_cleans_up_the_configured_ones_and_start_raises():
    deployment, source, legacy, sink = ordered_rig()
    FAIL.add("sink.configure")
    with pytest.raises(OSError, match="sink.configure refused"):
        deployment.start(until=0.05)
    assert EVENTS == ["source.configure", "sink.configure", "source.cleanup"]  # nothing activated
    FAIL.clear()
    EVENTS.clear()
    deployment.start(until=0.05)  # nothing was left running
    assert EVENTS[:2] == ["source.configure", "sink.configure"]


def test_stop_does_not_deactivate_an_inactive_one_or_clean_up_an_unconfigured_one_twice():
    deployment, ticker, neighbour, target = neighbour_rig()
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3)
        deployment.lifecycle.set(target, "deactivate")
    finally:
        EVENTS.clear()
        deployment.stop()
    assert of("target") == ["target.cleanup"]
    assert target._lk.lifecycle == "finalized"


# ---------------------------------------------------------------- §2 + §4 runtime transitions


def test_runtime_deactivate_of_one_leaf_stops_only_it_and_reactivate_does_not_reconfigure():
    deployment, ticker, neighbour, target = neighbour_rig()
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3 and neighbour.state.steps > 3)
        assert of("target") == ["target.configure", "target.activate"]
        DELAY["target.deactivate"] = 0.3  # closing a device takes a while: only the target's group waits
        before, began = neighbour.state.steps, time.monotonic()
        assert deployment.lifecycle.set(target, "deactivate") == "inactive"
        took = time.monotonic() - began
        during = neighbour.state.steps - before
        assert took >= 0.3
        assert during >= 0.5 * took * 200.0, (during, took)  # the neighbour in another group kept stepping
        assert deployment.lifecycle.state(target) == "inactive" and target._lk.lifecycle == "inactive"
        assert target._lk.mode == "maintenance"
        assert deployment.lifecycle.state(neighbour) == "active" and neighbour._lk.mode == "operational"
        states = deployment.lifecycle.states()
        assert states["rig.target"] == "inactive" and states["rig.neighbour"] == "active"
        assert states["rig.ticker"] == "active"
        steps = target.state.steps
        time.sleep(0.2)
        assert target.state.steps == steps, "an inactive box is not stepped"
        neighbour_steps = neighbour.state.steps
        wait_for(lambda: neighbour.state.steps > neighbour_steps + 10, what="the neighbour stepping on")

        assert deployment.lifecycle.set(target, "activate") == "active"
        assert target._lk.mode == "operational"
        wait_for(lambda: target.state.steps > steps + 3, what="the target stepping again")
        assert of("target").count("target.configure") == 1, "activate after deactivate never re-runs configure"
    finally:
        deployment.stop()


def test_cleanup_then_configure_then_activate_at_runtime_runs_each_hook_once():
    deployment, ticker, neighbour, target = neighbour_rig()
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3)
        EVENTS.clear()
        assert deployment.lifecycle.set(target, "deactivate") == "inactive"
        assert deployment.lifecycle.set(target, "cleanup") == "unconfigured"
        assert deployment.lifecycle.set(target, "configure") == "inactive"
        assert deployment.lifecycle.set(target, "activate") == "active"
        assert of("target") == ["target.deactivate", "target.cleanup", "target.configure", "target.activate"]
        steps = target.state.steps
        wait_for(lambda: target.state.steps > steps + 3)
    finally:
        deployment.stop()


def test_shutdown_at_runtime_deactivates_first_and_is_final():
    deployment, ticker, neighbour, target = neighbour_rig(FinalSink)
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3)
        EVENTS.clear()
        assert deployment.lifecycle.set(target, "shutdown") == "finalized"
        assert of("target") == ["target.deactivate", "target.shutdown"]
        with pytest.raises(lk.LifecycleRefused, match="finalized"):
            deployment.lifecycle.set(target, "configure")
    finally:
        EVENTS.clear()
        deployment.stop()
    assert of("target") == [], "a finalized component is not finalized again at stop"


def test_illegal_transitions_are_refused_naming_the_state_and_what_is_allowed():
    assert issubclass(lk.LifecycleRefused, ValueError)
    deployment, ticker, neighbour, target = neighbour_rig()
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3)
        for transition in ("activate", "configure", "cleanup"):
            with pytest.raises(lk.LifecycleRefused) as refused:
                deployment.lifecycle.set(target, transition)
            message = str(refused.value)
            assert "active" in message and "deactivate" in message and "shutdown" in message, message
        deployment.lifecycle.set(target, "deactivate")
        with pytest.raises(lk.LifecycleRefused) as refused:
            deployment.lifecycle.set(target, "deactivate")
        message = str(refused.value)
        assert "inactive" in message and all(word in message for word in ("activate", "cleanup", "shutdown"))
        with pytest.raises(lk.LifecycleRefused, match="configure"):  # an unknown word names the five there are
            deployment.lifecycle.set(target, "explode")
        assert deployment.lifecycle.state(target) == "inactive"
    finally:
        deployment.stop()


def test_a_hook_that_raises_during_set_leaves_the_state_and_chains_the_error():
    deployment, ticker, neighbour, target = neighbour_rig()
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3)
        deployment.lifecycle.set(target, "deactivate")
        EVENTS.clear()
        FAIL.add("target.activate")
        with pytest.raises(lk.LifecycleRefused) as refused:
            deployment.lifecycle.set(target, "activate")
        assert isinstance(refused.value.__cause__, OSError)
        assert deployment.lifecycle.state(target) == "inactive"
        assert EVENTS == ["target.activate"], "an activate that raised is not deactivated"
        steps = target.state.steps
        time.sleep(0.1)
        assert target.state.steps == steps

        FAIL.clear()
        deployment.lifecycle.set(target, "cleanup")
        FAIL.add("target.configure")
        with pytest.raises(lk.LifecycleRefused) as refused:
            deployment.lifecycle.set(target, "configure")
        assert isinstance(refused.value.__cause__, OSError)
        assert deployment.lifecycle.state(target) == "unconfigured"
        FAIL.clear()
        deployment.lifecycle.set(target, "configure")
        deployment.lifecycle.set(target, "activate")
        wait_for(lambda: target.state.steps > steps + 3)
    finally:
        deployment.stop()


def test_transitions_before_start_and_after_stop_are_refused_naming_why():
    deployment, ticker, neighbour, target = neighbour_rig()
    with pytest.raises(lk.LifecycleRefused, match="start|running"):
        deployment.lifecycle.set(target, "configure")
    deployment.start()
    deployment.stop()
    with pytest.raises(lk.LifecycleRefused, match="stop|running"):
        deployment.lifecycle.set(target, "activate")


def test_under_lockstep_a_transition_asked_in_a_step_lands_at_the_next_boundary():
    deployment, controller, target = lockstep_rig()
    HOLD["plan"] = {10: "deactivate", 30: "activate"}
    deployment.start(until=0.5)
    stamps = target.state.stamps
    assert any(stamp <= 0.09 for stamp in stamps) and any(stamp >= 0.32 for stamp in stamps)
    assert not [stamp for stamp in stamps if 0.11 <= stamp <= 0.29], stamps  # inactive: not stepped
    assert of("target").count("target.configure") == 1
    assert of("target")[-1] == "target.cleanup"


# ---------------------------------------------------------------- §2 RuntimeReport.lifecycle


def test_runtime_report_carries_lifecycle_defaulting_to_active():
    report = RuntimeReport(path="rig.x", now=0.0, mode="operational", uptime_s=0.0, numbers={})
    assert report.lifecycle == "active"


def test_runtime_report_keeps_coming_while_inactive_with_mode_maintenance():
    deployment, controller, reporter = lockstep_rig(Reporter)
    HOLD["plan"] = {50: "deactivate"}
    deployment.start(until=2.5)
    reports = {round(report.now, 3): report for report in reporter.state.reports}
    assert {0.0, 1.0, 2.0} <= set(reports), sorted(reports)
    assert (reports[0.0].lifecycle, reports[0.0].mode) == ("active", "operational")
    for second in (1.0, 2.0):
        assert (reports[second].lifecycle, reports[second].mode) == ("inactive", "maintenance")


# ---------------------------------------------------------------- §5 errors: on_error


def test_without_on_error_a_raising_forward_is_todays_behaviour_and_lifecycle_finalized():
    deployment, ticker, faulty, mate = faulty_rig(Faulty)
    RAISE_AT["faulty"] = 5
    deployment.start()
    try:
        wait_for(lambda: faulty._lk.lifecycle == "finalized", what="finalized")
        assert faulty._lk.mode == "offline" and faulty._lk.error and "bus fault" in faulty._lk.error
        steps = mate.state.steps
        time.sleep(0.1)
        assert mate.state.steps == steps, "today: the whole group stops"
        with pytest.raises(lk.LifecycleRefused, match="finalized"):
            deployment.lifecycle.set(faulty, "configure")
    finally:
        deployment.stop()


def test_on_error_true_cleans_up_to_unconfigured_and_code_can_bring_it_back():
    deployment, ticker, faulty, mate = faulty_rig(on_error_class("recovering"))
    RAISE_AT["faulty"] = 5
    deployment.start()
    try:
        wait_for(lambda: deployment.lifecycle.state(faulty) == "unconfigured", what="unconfigured")
        events = of("faulty")
        at = events.index("faulty.on_error:OSError")
        assert events[at - 1] == "faulty.deactivate" and events[at + 1:] == ["faulty.cleanup"], events
        steps = faulty.state.steps
        mate_steps = mate.state.steps
        wait_for(lambda: mate.state.steps > mate_steps + 10, what="the group-mate reactivated and stepping")
        assert of("ticker") == ["ticker.activate", "ticker.deactivate", "ticker.activate"], "group-mates come back"
        time.sleep(0.2)
        assert faulty.state.steps == steps and deployment.lifecycle.state(faulty) == "unconfigured", \
            "never an automatic restart"
        assert deployment.lifecycle.set(faulty, "configure") == "inactive"
        assert deployment.lifecycle.set(faulty, "activate") == "active"
        wait_for(lambda: faulty.state.steps > steps + 3, what="the recovered component stepping again")
        assert faulty._lk.mode == "operational"
    finally:
        deployment.stop()


@pytest.mark.parametrize("kind", ["giving_up", "exploding"])
def test_on_error_false_or_raising_finalizes_and_later_sets_are_refused(kind):
    deployment, ticker, faulty, mate = faulty_rig(on_error_class(kind))
    RAISE_AT["faulty"] = 5
    deployment.start()
    try:
        wait_for(lambda: deployment.lifecycle.state(faulty) == "finalized", what="finalized")
        assert "faulty.on_error:OSError" in of("faulty") and of("faulty")[-1] == "faulty.cleanup"
        mate_steps = mate.state.steps
        wait_for(lambda: mate.state.steps > mate_steps + 10, what="the group-mate reactivated and stepping")
        for transition in ("configure", "activate", "shutdown"):
            with pytest.raises(lk.LifecycleRefused, match="finalized"):
                deployment.lifecycle.set(faulty, transition)
    finally:
        deployment.stop()


# ---------------------------------------------------------------- §6 managers


def manager_rig():
    """a and c in one group, b in another; all managed."""
    system = lk.System("rig")
    ticker = system.add(LegacySource(), "ticker")
    a = system.add(ManagedSink(), "a", count=ticker.count)
    b = system.add(Faulty(), "b", count=ticker.count)
    c = system.add(ManagedSink(), "c", count=ticker.count)
    deployment = lk.Deployment(system)
    deployment.place(ticker, a, c, hz=200.0)
    deployment.place(b, hz=200.0)
    return deployment, a, b, c


def test_a_manager_drives_its_members_in_nav2_order():
    deployment, a, b, c = manager_rig()
    deployment.start()
    try:
        wait_for(lambda: a.state.steps > 3 and b.state.steps > 3)
        vision = deployment.lifecycle.manager("vision", [a, b, c], bond=False)
        assert deployment.lifecycle.managers()["vision"] is vision
        assert vision.states() == {"rig.a": "active", "rig.b": "active", "rig.c": "active"}
        EVENTS.clear()
        vision.pause()
        assert EVENTS == ["c.deactivate", "b.deactivate", "a.deactivate"]
        assert set(vision.states().values()) == {"inactive"}
        EVENTS.clear()
        vision.resume()
        assert EVENTS == ["a.activate", "b.activate", "c.activate"]
        EVENTS.clear()
        vision.reset()
        assert EVENTS == ["c.deactivate", "b.deactivate", "a.deactivate", "c.cleanup", "b.cleanup", "a.cleanup"]
        assert set(vision.states().values()) == {"unconfigured"}
        EVENTS.clear()
        vision.startup()
        assert EVENTS == ["a.configure", "b.configure", "c.configure", "a.activate", "b.activate", "c.activate"]
        steps = b.state.steps
        wait_for(lambda: b.state.steps > steps + 3)
        EVENTS.clear()
        vision.shutdown()
        assert set(vision.states().values()) == {"finalized"}
        for name in ("a", "b", "c"):
            assert of(name) == [f"{name}.deactivate", f"{name}.cleanup"], of(name)
        deactivates = [event for event in EVENTS if event.endswith(".deactivate")]
        finals = [event for event in EVENTS if event.endswith(".cleanup")]
        assert deactivates == ["c.deactivate", "b.deactivate", "a.deactivate"] and finals == [
            "c.cleanup", "b.cleanup", "a.cleanup"]
    finally:
        deployment.stop()


def test_a_member_failing_in_startup_takes_down_what_the_call_brought_up_and_raises():
    deployment, a, b, c = manager_rig()
    deployment.start()
    try:
        vision = deployment.lifecycle.manager("vision", [a, b, c])
        vision.reset()
        EVENTS.clear()
        FAIL.add("b.configure")
        with pytest.raises(lk.LifecycleRefused) as refused:
            vision.startup()
        assert isinstance(refused.value.__cause__, OSError)
        assert EVENTS == ["a.configure", "b.configure", "a.cleanup"]
        assert set(vision.states().values()) == {"unconfigured"}

        FAIL.clear()
        vision.startup()
        vision.pause()
        FAIL.add("c.activate")
        with pytest.raises(lk.LifecycleRefused):
            vision.resume()
        assert "active" not in vision.states().values(), vision.states()
    finally:
        deployment.stop()


@pytest.mark.parametrize("bond", [True, False])
def test_bond_pauses_the_rest_when_a_member_leaves_active_through_an_error(bond):
    deployment, a, b, c = manager_rig()
    deployment.lifecycle.manager("vision", [a, b, c], bond=bond)  # made before start(): registered, as a builder does
    RAISE_AT["b"] = 20
    deployment.start()
    try:
        wait_for(lambda: deployment.lifecycle.state(b) == "finalized", what="b failing")
        if bond:
            wait_for(lambda: deployment.lifecycle.states()["rig.a"] == "inactive", what="the bond pausing the rest")
            assert deployment.lifecycle.managers()["vision"].states() == {
                "rig.a": "inactive", "rig.b": "finalized", "rig.c": "inactive"}
        else:
            time.sleep(0.2)
            assert deployment.lifecycle.state(a) == "active" and deployment.lifecycle.state(c) == "active"
    finally:
        deployment.stop()


# ---------------------------------------------------------------- §8 datasheet


def test_datasheet_lists_lifecycle_hooks_only_for_components_with_new_hooks_and_states_are_not_hashed():
    deployment, ticker, neighbour, target = neighbour_rig(on_error_class("recovering"))
    sheet = deployment.describe()
    components = sheet["components"]
    assert components["rig.target"]["lifecycle_hooks"] == ["activate", "cleanup", "configure", "deactivate",
                                                           "on_error"]
    assert "lifecycle_hooks" not in components["rig.ticker"]  # activate / deactivate only: legacy
    assert "lifecycle_hooks" not in components["rig.neighbour"]  # forward only
    deployment.start()
    try:
        wait_for(lambda: target.state.steps > 3)
        deployment.lifecycle.set(target, "deactivate")
        assert deployment.describe()["hash"] == sheet["hash"], "live lifecycle states are not in the hash"
    finally:
        deployment.stop()


# ---------------------------------------------------------------- §4 dora


def test_dora_refuses_a_transition_naming_the_gap():
    dora = pytest.importorskip("like_keras.backends.dora")

    class Run:  # a running dora deployment as the Deployment sees it; no per-process lifecycle seam
        def stop(self) -> None:
            pass

    backend = types.SimpleNamespace(NAME=dora.NAME, VERSION=dora.VERSION, CAPABILITIES=dora.CAPABILITIES,
                                    address=dora.address, start=lambda plan, until: Run())
    system = lk.System("rig")
    ticker = system.add(LegacySource(), "ticker")
    target = system.add(ManagedSink(), "target", count=ticker.count)
    deployment = lk.Deployment(system, backend=backend)
    deployment.place(ticker, hz=50.0)
    deployment.place(target, hz=50.0)
    deployment.start()
    try:
        with pytest.raises(lk.LifecycleRefused, match="dora"):
            deployment.lifecycle.set(target, "deactivate")
    finally:
        deployment.stop()


# ---------------------------------------------------------------- §7 CLI: lk lifecycle


SUPPORT = pathlib.Path(__file__).resolve().parent / "lifecycle_support"
CLI_KEYS = {"name", "path", "manager", "verb", "state", "states", "why"}


@pytest.fixture
def cli_env(tmp_path, monkeypatch):
    runtime = tmp_path / "rt"
    runtime.mkdir()
    values = {**os.environ, "XDG_RUNTIME_DIR": str(runtime),
              "PYTHONPATH": os.pathsep.join(filter(None, [str(SUPPORT), os.environ.get("PYTHONPATH")]))}
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(runtime))
    return values


def lk_cli(env, *args, timeout_s=60):
    done = subprocess.run([sys.executable, "-m", "like_keras.cli", *args], env=env, capture_output=True, text=True,
                          timeout=timeout_s)
    lines = done.stdout.strip().splitlines()
    last = json.loads(lines[-1]) if lines and lines[-1].startswith("{") else None
    return done.returncode, last, done


class Served:
    """`lk run a88_target:deployment --name a88:cli` in the foreground."""

    def __init__(self, env):
        self.process = subprocess.Popen(
            [sys.executable, "-m", "like_keras.cli", "run", "a88_target:deployment", "--name", "a88:cli"], env=env,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=lambda: [self.lines.append(line.rstrip()) for line in self.process.stdout],
                         daemon=True).start()

    def ready(self, timeout_s=30.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if any(line.startswith("{") and json.loads(line).get("state") == "running" for line in self.lines):
                return
            if self.process.poll() is not None:
                break
            time.sleep(0.05)
        raise AssertionError(f"lk run never served: {self.lines} (exit {self.process.poll()})")

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        return self.process.wait(timeout=30)


def test_lk_lifecycle_get_set_manage_against_a_served_deployment(cli_env):
    served = Served(cli_env)
    try:
        served.ready()
        code, reply, done = lk_cli(cli_env, "lifecycle", "a88:cli", "get", "--json")
        assert code == 0 and reply is not None and set(reply) == CLI_KEYS, done.stdout + done.stderr
        assert reply["name"] == "a88:cli" and reply["why"] is None
        assert reply["states"] == {"a88.source": "active", "a88.sink": "active"}

        code, reply, done = lk_cli(cli_env, "lifecycle", "a88:cli", "get", "a88.sink")
        assert (code, reply["path"], reply["state"]) == (0, "a88.sink", "active"), done.stdout + done.stderr

        code, reply, done = lk_cli(cli_env, "lifecycle", "a88:cli", "set", "a88.sink", "deactivate")
        assert (code, reply["path"], reply["verb"], reply["state"]) == (0, "a88.sink", "deactivate", "inactive"), \
            done.stdout + done.stderr

        code, reply, done = lk_cli(cli_env, "lifecycle", "a88:cli", "set", "a88.sink", "deactivate")
        assert code == 11 and set(reply) == CLI_KEYS and reply["state"] == "inactive", done.stdout + done.stderr
        assert "inactive" in reply["why"] and "activate" in reply["why"]

        code, reply, _ = lk_cli(cli_env, "lifecycle", "a88:cli", "set", "a88.sink", "activate")
        assert (code, reply["state"]) == (0, "active")

        code, reply, _ = lk_cli(cli_env, "lifecycle", "a88:cli", "set", "a88.nope", "activate")
        assert code == 11 and reply["why"]

        code, reply, done = lk_cli(cli_env, "lifecycle", "a88:cli", "manage", "pipeline", "pause")
        assert code == 0 and reply["manager"] == "pipeline" and reply["verb"] == "pause", done.stdout + done.stderr
        assert reply["states"] == {"a88.source": "inactive", "a88.sink": "inactive"}
        code, reply, _ = lk_cli(cli_env, "lifecycle", "a88:cli", "manage", "pipeline", "resume")
        assert code == 0 and reply["states"] == {"a88.source": "active", "a88.sink": "active"}

        code, reply, _ = lk_cli(cli_env, "lifecycle", "a88:cli", "manage", "nope", "pause")
        assert code == 11 and reply["why"]

        code, _, _ = lk_cli(cli_env, "lifecycle", "a88:cli", "set", "a88.sink")  # no transition: usage
        assert code == 2
        code, _, _ = lk_cli(cli_env, "lifecycle", "a88:cli", "set", "a88.sink", "explode")  # not a transition
        assert code == 2
    finally:
        served.stop()


def test_lk_lifecycle_of_a_name_nobody_runs_is_refused(cli_env):
    code, reply, done = lk_cli(cli_env, "lifecycle", "a88:nobody", "get", "--json")
    assert code == 11 and reply is not None and set(reply) == CLI_KEYS, done.stdout + done.stderr
    assert reply["name"] == "a88:nobody" and reply["why"]
