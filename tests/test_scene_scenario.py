"""`Deployment(system, scene=...)` and `dep.reset(scenario)` (CONTRACT A55, revised; Zach's whole-stack design and his
2026-11-29 feedback "Scenario shouldn't be apart of deployment, its something that you change even as the deployment
stays the same"): the scene is stored and described, any value; a scenario goes in through reset(), Gym-style, is
sim-only and is refused, naming the fix, on a deployment that is definitely real. Additive: a deployment without a
scene is v0's, datasheet and hash byte for byte, and a reset never changes the datasheet. The deployment's declared
ports (A57) are listed at the end.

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


def test_the_constructor_takes_no_scenario():
    # WHY (Zach, 2026-11-29): a scenario is not part of a deployment; it goes in through reset()
    with pytest.raises(TypeError, match="scenario"):
        lk.Deployment(cell(), scenario=SCENARIO)


def test_reset_puts_a_lockstep_deployment_into_a_scenario_and_it_runs():
    dep = deployed(cell(), scene=SCENE, realtime=False)
    assert dep.reset(SCENARIO) is dep  # chains: dep.reset(PILE_OF_12).start(until=120)
    assert dep.scenario is SCENARIO and dep.scene is SCENE
    dep.start(until=0.3)
    dep.stop()


def test_the_same_deployment_takes_a_different_scenario_and_its_datasheet_does_not_move():
    dep = deployed(cell(), scene=SCENE, realtime=False)
    sheet = dep.describe()
    assert "scenario" not in sheet
    dep.reset(SCENARIO).start(until=0.2)
    dep.reset({"items": 0}).start(until=0.2)
    assert dep.scenario == {"items": 0}
    assert dep.describe()["hash"] == sheet["hash"]  # the scenario is the episode's, not the deployment's
    dep.reset(None)
    assert dep.scenario is None


def test_reset_is_accepted_beside_simulated_hardware_in_real_time():
    assert deployed(cell(driver(simulated=True))).reset(SCENARIO).scenario is SCENARIO
    assert deployed(cell(Arm(simulated=True))).reset(SCENARIO).scenario is SCENARIO


def test_reset_with_nothing_marked_real_is_accepted():
    # WHY: real time alone does not make a deployment real (a sim runs in real time too); refuse only what is surely real
    assert deployed(cell()).reset(SCENARIO).scenario is SCENARIO


@pytest.mark.parametrize("leaf", [lambda: driver(simulated=False), lambda: Arm(simulated=False)])
def test_reset_on_a_real_deployment_is_refused_naming_the_fix(leaf):
    dep = lk.Deployment(cell(leaf()))
    with pytest.raises(ValueError) as refused:
        dep.reset(SCENARIO)
    text = str(refused.value)
    assert "a scenario is sim-only" in text and "cell.source" in text and "simulated=False" in text
    assert "Fix: do not reset(scenario) a real robot" in text
    assert dep.scenario is None  # a refused reset leaves the deployment as it was


def test_reset_is_refused_on_real_hardware_even_under_lockstep():
    with pytest.raises(ValueError, match="a scenario is sim-only"):
        deployed(cell(driver(simulated=False)), realtime=False).reset(SCENARIO)


def test_a_bound_real_implementation_refuses_the_scenario():
    dep = lk.Deployment(cell(Arm()), bind={"source": driver(simulated=False)})
    with pytest.raises(ValueError, match=r"a scenario is sim-only.*cell.source"):
        dep.reset(SCENARIO)


def test_hardware_attached_after_reset_is_refused_at_describe():
    leaf = Driver()
    dep = deployed(cell(leaf)).reset(SCENARIO)
    leaf._hw = _Hardware(simulated=False)
    with pytest.raises(ValueError, match="a scenario is sim-only"):
        dep.describe()


def test_a_scene_alone_is_fine_on_a_real_deployment():
    dep = deployed(cell(driver(simulated=False)), scene=SCENE)
    assert dep.describe()["scene"] == SCENE


def test_a_deployment_declares_its_outside_ports_and_wires_none_yet():
    # A57 (Zach, 2026-11-29): "a deployment actually is just as much a system as everything else. it also has ad hoc
    # connections but we 100% need the ports as well". Declared and listed here; A58 made them real ports of a
    # Deployment that is a System (tests/test_deployment_is_system.py).
    dep = deployed(cell(), scene=SCENE)
    listed = {(port.name, port.direction, port.link) for port in dep.ports}
    assert listed == {
        ("user_request", "in", "operator"),
        ("user_response", "out", "operator"),
        ("diagnostics", "out", "uplink"),
        ("logs", "out", "uplink"),
        ("episodes", "out", "uplink"),
        ("updates", "in", "downlink"),
    }
    assert lk.Deployment.ports is dep.ports  # the same on every deployment: a port is never added at runtime
    import robot_msgs

    known = robot_msgs.message_types()
    assert all(port.type in known for port in dep.ports if port.type is not None)
    assert isinstance(dep, lk.System)  # A58 (was: not a Component, A57)
    assert "ports" not in dep.describe()  # nothing wired outside: the datasheet (and its hash) is unchanged
