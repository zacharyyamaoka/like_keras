"""Typed slots: a semantic composite (a Robot, a Deployment, a fleet) is a plain nested System (A60).

    cd ~/like_keras && env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_slots.py

Written before the code (Zach, 2026-11-30, vault "The Outside View ... (2026-11-30)" §5, way 3): "yes a deployment
should 100% be a like_keras system... Basically everything now in this stack is almost like a system... so you can
continue to nest", and "Nested fleets are just like nested hardware interfaces... parent_fleet.child_fleet".

What these tests hold the implementation to:
- `Slot(Kind)` on a System subclass names the kind it takes; a wrong kind is refused when the System is made, with a
  TypeError naming the slot and the kind; a slot with a default may be left out, one without may not;
- `Robot` has the slots `hw` and `mind`; `Deployment` has `robot`, `scene` and an optional `recorder`; the robot is a
  real child, so `dep.robot.hw.j1` is attribute access down one tree;
- a Deployment nests inside a plain System, and the whole thing plans and runs;
- A58's ports and their mapping, `dep.live` wiring from outside, and the old `Deployment(system)` form keep working.
"""

from __future__ import annotations

import dataclasses

import pytest
from robot_msgs.interaction import UserResponse
from robot_msgs.std import DiagnosticRecord, Header

import like_keras as lk
from kpi.support.reporting import HEALTH, Reporting
from like_keras.component import PortRef, path, type_name
from like_keras.slot import Robot, Slot
from like_keras.system import port_of

# ---------------------------------------------------------------------------------------------------- the parts


class Joint(Reporting, lk.Component):
    """A stand-in hardware part: publishes how many steps it has run. Its `diagnostics` is its own port (A75), filled
    by the ruler's reference domain; it backs the deployment's uplink."""

    position = lk.Out(float)
    diagnostics = lk.Out(HEALTH, monitor=True)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return float(self.state.n), None


class Mind(Reporting, lk.Component):
    """The software: answers each update the company sends, reading the body's joint."""

    updates = lk.In(dict, queue=8)
    position = lk.In(float)
    user_response = lk.Out(UserResponse)
    diagnostics = lk.Out(HEALTH, monitor=True)

    @dataclasses.dataclass
    class State:
        got: list = dataclasses.field(default_factory=list)

    def forward(self, updates, position):
        if updates is None:
            return None
        self.state.got.append(updates["n"])
        return UserResponse(header=Header(stamp=self.now()), request_id=str(updates["n"]), status="done",
                            text="applied"), None


class Company(lk.Component):
    """Outside the deployment: sends update 1, 2, 3, ..."""

    software = lk.Out(dict)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return {"n": self.state.n}


class Responses(lk.Component):
    """Outside: what the deployment answered."""

    user_response = lk.In(UserResponse, queue=1000)

    @dataclasses.dataclass
    class State:
        got: list = dataclasses.field(default_factory=list)

    def forward(self, user_response):
        self.state.got.append(user_response.request_id)


class Uplink(lk.Component):
    """Outside, the company's uplink: the deployment's health records."""

    diagnostics = lk.In(DiagnosticRecord, queue=1000)

    @dataclasses.dataclass
    class State:
        paths: list = dataclasses.field(default_factory=list)

    def forward(self, diagnostics):
        self.state.paths.append(diagnostics.path)


def body() -> lk.System:
    hw = lk.System("body")
    hw.add(Joint(), "j1")
    hw.expose(hw.j1.position)
    return hw


def robot() -> Robot:
    """hw + mind, wired inside the Robot like any two siblings; the Robot exposes what the deployment's ports need."""
    bot = Robot(hw=body(), mind=Mind())
    bot.wire(bot.mind, position=bot.hw.position)
    bot.expose(bot.mind.updates, bot.mind.user_response)
    return bot


# ---------------------------------------------------------------------------------------------------- slots


class Arm(lk.Component):
    position = lk.Out(float)

    def forward(self):
        return 0.0


class Cell(lk.System):
    """A user's own slotted System: one required slot, one optional."""

    arm = Slot(Arm)
    camera = Slot(Arm, default=None)


def test_a_slot_refuses_a_wrong_kind_by_slot_and_kind_name():
    with pytest.raises(TypeError, match=r"'arm'.*Arm"):
        Cell("cell", arm=Joint())
    with pytest.raises(TypeError, match=r"'robot'.*Robot"):
        lk.Deployment(robot=lk.System("plain"))
    with pytest.raises(TypeError, match=r"'hw'"):
        Robot(mind=Mind())  # a slot with no default is required
    cell = Cell("cell", arm=Arm())
    assert cell.arm._lk.parent is cell and cell.camera is None  # the optional slot takes its default


def test_deployment_robot_hw_is_attribute_access_down_one_tree():
    bot = robot()
    dep = lk.Deployment(robot=bot, scene={"table": "pilot"})
    assert dep.robot is bot and bot._lk.parent is dep  # a real child, not a wrapped one
    assert isinstance(dep.robot.hw, lk.System) and isinstance(dep.robot.hw.j1, Joint)
    assert dep.robot.hw._lk.parent is bot and dep.robot.mind._lk.parent is bot
    assert dep.scene == {"table": "pilot"} and dep.recorder is None
    assert path(dep.robot.hw.j1) == "robot.hw.j1"  # a deployment at the top names nothing: it is the machine


# ---------------------------------------------------------------------------------------------------- A58 kept


def test_the_six_ports_keep_their_mapping_onto_the_robot():
    dep = lk.Deployment(robot=robot())
    dep.place(dep.robot, hz=20)  # describe() checks the plan: a source needs a rate
    for declared in lk.Deployment.ports:
        ref = getattr(dep, declared.name)
        assert isinstance(ref, PortRef) and ref.owner is dep
        assert port_of(ref).output == (declared.direction == "out")
        if declared.type is not None:
            assert type_name(port_of(ref).type) == declared.type
    assert dep.describe()["exposed"]["updates"] == "robot.mind.updates"


def test_outside_components_wire_to_the_slotted_deployment_in_a_lockstep_run():
    dep = lk.Deployment(robot=robot(), realtime=False)
    dep.place(dep.robot, hz=20)
    with dep.live as live:
        company, responses, uplink = Company(), Responses(), Uplink()
        live.add(company, "company", into=dep, hz=20)
        live.connect(company.software, dep.updates)
        live.add(responses, "responses", user_response=dep.user_response)
        live.add(uplink, "uplink", diagnostics=dep.diagnostics)
    dep.start(until=2.0)
    assert dep.robot.mind.state.got[:3] == [1, 2, 3], dep.robot.mind.state.got
    assert responses.state.got[:3] == ["1", "2", "3"], responses.state.got
    assert "robot.mind" in uplink.state.paths and "robot.hw.j1" in uplink.state.paths, uplink.state.paths
    assert dep.reset({"pile": 12}) is dep  # the scenario stays out: reset(), sim-only


def test_the_old_constructor_builds_the_slotted_form_and_keeps_its_paths():
    cell = lk.System("cell")
    cell.add(Mind(), "desk")
    cell.add(Joint(), "j1")
    cell.wire(cell.desk, position=cell.j1.position)
    cell.expose(cell.desk.updates, cell.desk.user_response)
    dep = lk.Deployment(cell, scene="pilot")
    dep.place(cell, hz=20)  # describe() checks the plan: a source needs a rate
    assert dep.robot is cell and cell._lk.parent is dep and dep.scene == "pilot"
    assert path(cell.desk) == "cell.desk"  # a top-level deployment's paths and hash did not move
    assert dep.describe()["system"] == "cell"


# ---------------------------------------------------------------------------------------------------- nesting


def test_a_deployment_nests_inside_a_plain_system_and_the_whole_tree_plans_and_runs():
    dep = lk.Deployment(robot=robot())
    dep.place(dep.robot, hz=20)  # a live change is checked as start() checks: a source needs a rate
    with dep.live as live:  # outside the robot, inside the deployment: as before
        live.add(Uplink(), "uplink", diagnostics=dep.diagnostics)
    site = lk.System("site")
    site.add(dep, "cell_a")
    company = site.add(Company(), "company")
    site.wire(dep, updates=company.software)  # a sibling writes the nested deployment's declared input
    responses = site.add(Responses(), "responses", user_response=dep.user_response)
    assert site.cell_a.robot.hw.j1 is dep.robot.hw.j1
    assert path(dep.robot.hw.j1) == "site.cell_a.robot.hw.j1"  # nested, the deployment is named like any child

    top = lk.Deployment(site, realtime=False)
    top.place(site, hz=20)
    sheet = top.describe()
    assert "site.cell_a.robot.mind" in sheet["components"] and "site.company" in sheet["components"]
    edges = {(edge["src"], edge["dst"]) for edge in sheet["edges"]}
    assert ("site.company.software", "site.cell_a.robot.mind.updates") in edges, edges
    assert ("site.cell_a.robot.mind.user_response", "site.responses.user_response") in edges, edges
    top.start(until=2.0)
    assert dep.robot.mind.state.got[:3] == [1, 2, 3], dep.robot.mind.state.got
    assert responses.state.got[:3] == ["1", "2", "3"], responses.state.got
    assert "site.cell_a.robot.hw.j1" in dep.uplink.state.paths, dep.uplink.state.paths


def test_a_many_slot_takes_named_members_of_its_kinds_and_refuses_others():
    class Fleet(lk.System):
        members = Slot.many(lk.Deployment, "Fleet")  # a string names a class defined later (here: itself)

    child = Fleet("pilot", members={"site_a": lk.Deployment(robot=robot())})
    parent = Fleet("bam", members={"pilot": child})
    assert parent.pilot is child and parent.pilot.site_a.robot.hw.j1 is child.site_a.robot.hw.j1
    assert list(parent.members) == ["pilot"] and list(child.members) == ["site_a"]
    with pytest.raises(TypeError, match=r"'members'.*Deployment"):
        parent.members.add(Arm(), "rogue")
    parent.add(Company(), "logic")  # a plain child is still a plain child
    assert list(parent.members) == ["pilot"]
