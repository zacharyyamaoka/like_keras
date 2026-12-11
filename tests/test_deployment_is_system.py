"""A Deployment is a System: its declared outside ports (A57) are real ports, wired like any component's (A58).

    cd ~/like_keras && env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_deployment_is_system.py

Written before the code (Zach, Daily Note 2026-11-29): "a deployment actually is just as much a system as everything
else. it also has ad hoc connections but we 100% need the ports as well". The scenario stays out of it:
`dep.reset(scenario)`, sim-only ("Scenario shouldn't be apart of deployment").
"""

from __future__ import annotations

import dataclasses
import time

import like_keras as lk
from like_keras.component import PortRef, type_name
from like_keras.system import port_of
from robot_msgs.interaction import UserResponse
from robot_msgs.std import DiagnosticRecord, Header

from kpi.support.reporting import HEALTH, Reporting


class Desk(Reporting, lk.Component):
    """Inside the robot: answers each update the company sends it. Its `diagnostics` (A75: its own port; the
    reference domain fills it) backs the deployment's uplink port of that name."""

    updates = lk.In(dict, queue=8)
    user_response = lk.Out(UserResponse)
    diagnostics = lk.Out(HEALTH, monitor=True)

    def forward(self, updates):
        if updates is None:
            return None
        return UserResponse(header=Header(stamp=self.now()), request_id=str(updates["n"]), status="done",
                            text="applied"), None


def robot() -> lk.System:
    cell = lk.System("cell")
    desk = cell.add(Desk(), "desk")
    cell.expose(desk.updates, desk.user_response)
    return cell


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


class Diagnostics(lk.Component):
    """Outside, the company's uplink: the deployment's health records."""

    diagnostics = lk.In(DiagnosticRecord, queue=1000)

    @dataclasses.dataclass
    class State:
        paths: list = dataclasses.field(default_factory=list)

    def forward(self, diagnostics):
        self.state.paths.append(diagnostics.path)


def test_a_deployment_is_a_system_and_each_declared_port_is_one_of_its_ports():
    for system in (robot(), lk.System("bare")):  # declared ports exist whatever the System inside exposes
        dep = lk.Deployment(system)
        assert isinstance(dep, lk.System) and isinstance(dep, lk.Component)
        for declared in lk.Deployment.ports:
            ref = getattr(dep, declared.name)
            assert isinstance(ref, PortRef) and ref.owner is dep and ref.name == declared.name
            port = port_of(ref)
            assert port.output == (declared.direction == "out"), declared
            if declared.type is not None:
                assert type_name(port.type) == declared.type, declared
    assert dep.reset(None) is dep  # the scenario stays where it was: reset(), not a port and not the constructor


def _wire_outside(dep: lk.Deployment, live) -> tuple[Company, Responses, Diagnostics]:
    company, responses, diagnostics = Company(), Responses(), Diagnostics()
    live.add(company, "company", into=dep, hz=20)
    live.connect(company.software, dep.updates)
    live.add(responses, "responses", user_response=dep.user_response)
    live.add(diagnostics, "uplink", diagnostics=dep.diagnostics)
    return company, responses, diagnostics


def test_outside_components_wired_to_the_ports_move_messages_in_a_lockstep_run():
    cell = robot()
    dep = lk.Deployment(cell, realtime=False)
    dep.place(cell.desk, hz=20)
    with dep.live as live:  # before start(): edits what start() runs
        company, responses, diagnostics = _wire_outside(dep, live)
    try:
        dep.start(until=2.5)
    finally:
        dep.stop()
    assert company.state.n > 10
    assert len(responses.state.got) > 10 and responses.state.got[:3] == ["1", "2", "3"], responses.state.got
    assert "cell.desk" in diagnostics.state.paths, diagnostics.state.paths


def test_outside_components_connect_to_a_running_deployment():
    cell = robot()
    dep = lk.Deployment(cell)
    dep.place(cell.desk, hz=50)
    dep.start()
    try:
        with dep.live as live:  # at runtime: the ports are there to connect to while it runs
            company, responses, diagnostics = _wire_outside(dep, live)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not (responses.state.got and diagnostics.state.paths):
            time.sleep(0.05)
    finally:
        dep.stop()
    assert responses.state.got and responses.state.got[0] == "1", responses.state.got
    assert "cell.desk" in diagnostics.state.paths, diagnostics.state.paths
