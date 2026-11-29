"""`Deployment(system, scene=..., scenario=...)` (CONTRACT A55; Zach's whole-stack design, 2026-11-29): the scene is
stored and described, any value; a scenario is sim-only and is refused, naming the fix, on a deployment that is
definitely real. Additive: a deployment without either is v0's, datasheet and hash byte for byte.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras pytest tests/test_scene_scenario.py -q
"""

from __future__ import annotations

import dataclasses

import pytest

import like_keras as lk
from like_keras.backends import inproc
from robot_msgs.std import Header


class Clock(lk.Component):
    value = lk.Out(Header)

    def forward(self):
        return Header(stamp=self.now())


class Arm(lk.Component):
    """Stands in for a hardware-facing component: its Config says whether what it drives is simulated."""

    value = lk.Out(Header)

    @dataclasses.dataclass(frozen=True)
    class Config:
        simulated: bool = True

    def forward(self):
        return Header(stamp=self.now())


class _Hardware:
    def __init__(self, simulated: bool) -> None:
        self.simulated = simulated


class Driver(lk.Component):
    """Holds a robot_msgs-style HardwareInterface (anything with `.simulated`), as ServedHardwareInterface does."""

    value = lk.Out(Header)

    def forward(self):
        return Header(stamp=self.now())


def cell(leaf: lk.Component | None = None) -> lk.System:
    s = lk.System("cell")
    source = s.add(leaf if leaf is not None else Clock(), "source")
    s.expose(source.value)
    return s


def deployed(system: lk.System, *args, **kwargs) -> lk.Deployment:
    dep = lk.Deployment(system, *args, **kwargs)
    return dep.place(system, hz=10)


def driver(simulated: bool) -> Driver:
    leaf = Driver()
    leaf._hw = _Hardware(simulated)
    return leaf


SCENE = {"table_height_m": 0.74, "bins": ["plastic", "metal"]}
SCENARIO = {"items": 12, "seed": 3}


def test_existing_constructor_calls_are_unchanged():
    plain = deployed(cell())
    lockstep = deployed(cell(), realtime=False)
    positional = deployed(cell(), inproc, True, None)
    for dep in (plain, lockstep, positional):
        assert dep.scene is None and dep.scenario is None
        sheet = dep.describe()
        assert "scene" not in sheet and "scenario" not in sheet


def test_the_datasheet_without_a_scene_is_v0s_byte_for_byte():
    assert deployed(cell()).describe()["hash"] == deployed(cell(), scene=None).describe()["hash"]


def test_a_scene_is_stored_readable_and_described_whatever_its_type():
    dep = deployed(cell(), scene=SCENE)
    assert dep.scene is SCENE
    sheet = dep.describe()
    assert sheet["scene"] == SCENE
    assert sheet["hash"] != deployed(cell()).describe()["hash"]

    class Opaque:  # not JSON: described by its repr, never refused (a SceneDescription comes later)
        def __repr__(self) -> str:
            return "Opaque(cell_v1)"

    assert deployed(cell(), scene=Opaque()).describe()["scene"] == "Opaque(cell_v1)"


def test_a_scenario_is_accepted_in_a_lockstep_deployment_and_runs():
    dep = deployed(cell(), scene=SCENE, scenario=SCENARIO, realtime=False)
    assert dep.scenario is SCENARIO and dep.scene is SCENE
    assert dep.describe()["scenario"] == SCENARIO
    dep.start(until=0.3)
    dep.stop()


def test_a_scenario_is_accepted_beside_simulated_hardware_in_real_time():
    dep = deployed(cell(driver(simulated=True)), scenario=SCENARIO)
    assert dep.describe()["scenario"] == SCENARIO
    dep = deployed(cell(Arm(simulated=True)), scenario=SCENARIO)
    assert dep.describe()["scenario"] == SCENARIO


def test_a_scenario_with_nothing_marked_real_is_accepted():
    # WHY: real time alone does not make a deployment real (a sim runs in real time too); refuse only what is surely real
    assert deployed(cell(), scenario=SCENARIO).scenario is SCENARIO


@pytest.mark.parametrize("leaf", [lambda: driver(simulated=False), lambda: Arm(simulated=False)])
def test_a_scenario_on_a_real_deployment_is_refused_naming_the_fix(leaf):
    with pytest.raises(ValueError) as refused:
        lk.Deployment(cell(leaf()), scenario=SCENARIO)
    text = str(refused.value)
    assert "a scenario is sim-only" in text and "cell.source" in text and "simulated=False" in text
    assert "Fix: drop scenario=" in text


def test_a_scenario_is_refused_on_real_hardware_even_under_lockstep():
    with pytest.raises(ValueError, match="a scenario is sim-only"):
        deployed(cell(driver(simulated=False)), scenario=SCENARIO, realtime=False)


def test_a_bound_real_implementation_refuses_the_scenario():
    s = cell(Arm())
    with pytest.raises(ValueError, match=r"a scenario is sim-only.*cell.source"):
        lk.Deployment(s, bind={"source": driver(simulated=False)}, scenario=SCENARIO)


def test_hardware_attached_after_construction_is_refused_at_describe():
    leaf = Driver()
    dep = deployed(cell(leaf), scenario=SCENARIO)
    leaf._hw = _Hardware(simulated=False)
    with pytest.raises(ValueError, match="a scenario is sim-only"):
        dep.describe()


def test_a_scene_alone_is_fine_on_a_real_deployment():
    dep = deployed(cell(driver(simulated=False)), scene=SCENE)
    assert dep.describe()["scene"] == SCENE


def test_a_deployment_stays_closed_it_has_no_ports():
    dep = deployed(cell(), scene=SCENE)
    assert not isinstance(dep, lk.Component)
    assert not hasattr(type(dep), "_lk_ports")
