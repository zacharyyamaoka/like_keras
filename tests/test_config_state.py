"""Config and State nested in a component (CONTRACT §15 A54): `self.config`, `self.state`, the seal, snapshot/restore.

    cd ~/like_keras && unshare -rn .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_config_state.py
"""

from __future__ import annotations

import dataclasses
import threading
from typing import NamedTuple

import pytest
from robot_msgs.control import ServoState

import like_keras as lk
from like_keras.system import restore, snapshot

FEEDBACK = ServoState(name=("j1",), position=[0.0])


class Counter(lk.Component):
    @dataclasses.dataclass(frozen=True)
    class Config:
        step: float = 0.5

    @dataclasses.dataclass
    class State:
        total: float = 0.0
        status: str = "idle"

    def activate(self) -> None:
        self.lock = threading.Lock()  # a resource: neither copied nor carried

    class TotalOut(NamedTuple):
        total: float

    def on_joint_feedback(self, joint_feedback: ServoState) -> TotalOut:
        self.state.total += self.config.step
        self.state.status = "counting"
        return self.TotalOut(total=self.state.total)


def test_config_and_state_are_made_at_construction():
    counter = Counter(step=0.25)
    assert counter.config == Counter.Config(step=0.25) and counter.params is counter.config
    assert counter.state == Counter.State()
    assert Counter(config=Counter.Config(step=2.0)).config.step == 2.0


def test_a_whole_config_and_its_fields_together_are_refused():
    with pytest.raises(TypeError, match="not both"):
        Counter(config=Counter.Config(), step=1.0)
    with pytest.raises(TypeError, match="it takes a Counter.Config"):
        Counter(config={"step": 1.0})


def test_params_still_works_and_both_names_are_refused():
    class Old(lk.Component):
        @dataclasses.dataclass(frozen=True)
        class Params:
            gain: float = 0.3

        def forward(self):
            return None

    assert Old(gain=0.5).params.gain == 0.5 and Old(gain=0.5).config.gain == 0.5
    with pytest.raises(TypeError, match="both Config and Params"):
        class Both(lk.Component):
            @dataclasses.dataclass(frozen=True)
            class Config:
                pass

            @dataclasses.dataclass(frozen=True)
            class Params:
                pass


def test_after_activate_only_state_may_be_set():
    counter = Counter()
    counter.update(joint_feedback=FEEDBACK)
    with pytest.raises(AttributeError, match="add last_seen to Counter.State"):
        counter.last_seen = 1.0
    counter.state = Counter.State(total=9.0)  # replacing the whole State is the frozen-State way, allowed
    assert counter.update(joint_feedback=FEEDBACK).total == 9.5


def test_a_subclass_activate_calling_super_is_not_sealed_early():
    class Child(Counter):
        def activate(self) -> None:
            super().activate()
            self.second = threading.Lock()

    child = Child()
    child.update(joint_feedback=FEEDBACK)
    with pytest.raises(AttributeError):
        child.third = 1


def test_a_snapshot_is_a_value_and_restore_lands_after_activate():
    counter = Counter()
    counter.update(joint_feedback=FEEDBACK)
    saved = snapshot(counter)
    counter.update(joint_feedback=FEEDBACK)
    assert saved.total == 0.5 and counter.state.total == 1.0

    class Resetting(Counter):
        def activate(self) -> None:
            super().activate()
            self.state.total = -100.0  # an activate that writes state must not clobber a restore

    fresh = Resetting(config=Counter.Config(step=1.0))
    restore(fresh, saved)
    assert fresh.update(joint_feedback=FEEDBACK).total == 1.5


def test_a_system_snapshot_is_keyed_by_leaf_path_and_restores_into_another_copy():
    class Pair(lk.System):
        class PairOut(NamedTuple):
            total: float

        def __call__(self, joint_feedback: ServoState) -> PairOut:
            first = Counter()
            return self.PairOut(total=first(joint_feedback).total)

    one, two = Pair(), Pair()
    one.update(joint_feedback=FEEDBACK)
    saved = snapshot(one)
    assert list(saved) == ["first"]
    restore(two, saved)
    assert two.update(joint_feedback=FEEDBACK).total == 1.0
    with pytest.raises(KeyError, match="no leaf 'second'"):
        restore(two, {"second": Counter.State()})


def test_refusals_name_the_fix():
    with pytest.raises(TypeError, match="port 'state' collides"):
        class Shadowing(lk.Component):
            @dataclasses.dataclass
            class State:
                count: int = 0

            def on_state(self, state: ServoState) -> None:
                pass

    with pytest.raises(TypeError, match="has no default"):
        class NoDefault(lk.Component):
            @dataclasses.dataclass
            class State:
                count: int

    with pytest.raises(TypeError, match="carries no state of its own"):
        class Holding(lk.System):
            @dataclasses.dataclass
            class State:
                count: int = 0

    with pytest.raises(TypeError, match="declares no State"):
        class Stateless(lk.Component):
            def forward(self):
                return None

        snapshot(Stateless())


def test_a_component_without_state_is_unchanged():
    class Plain(lk.Component):
        @dataclasses.dataclass(frozen=True)
        class Params:
            gain: float = 1.0

        def activate(self) -> None:
            self.anything = 1

        class OutOut(NamedTuple):
            out: float

        def on_state(self, state: ServoState) -> OutOut:  # a port named state is fine without a State
            self.later = 2  # no seal without a State
            return self.OutOut(out=self.params.gain)

    assert Plain().update(state=FEEDBACK).out == 1.0
