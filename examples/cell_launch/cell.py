"""The BAM five-bar arm's brain, described once and placed across two computers: one `deployment.start()` on the
workstation starts, on each computer, the processes placed there (like_keras CONTRACT §15 A68).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/like_keras uv run --directory /home/bam/like_keras/examples/cell_launch python -m examples.cell_launch.cell

Two tiers, split by lifetime, not by computer:
- the ALWAYS-ON CORE (examples/bam_fb_arm/core.py: twin hardware + controller at 100 Hz, exposing `jcs`, `jtc`,
  `state` on its attach socket) runs on the cell mini PC as the lk-host service's own process (LK_HOST_CORE in the
  balena release), OUTSIDE any launched dataflow;
- the BRAIN is launched: a link to the core (`CoreLink`, on the box, next to the core's socket), the pick tree, and
  the viewer's logs on the workstation. `--planner-on workstation` moves the tree to the workstation: the one line
  `deployment.place(cell.tree, computer=planner_on, ...)` is all that changes.

WHY the core outside (dora #4123: a daemon's event loop stops while its coordinator is down; the coordinator is on the
workstation): rebooting the workstation must never stall the arm's controller. WHY the tree on the box by default
(Zach, 2026-12-04): the controller runs the robot program the way a UR or ABB controller does; vision and viewing
stay outside. WRAPPING ONLY: the plans are arm.py's skills; the tree is a stand-in for robot_bt (home, approach the
twin's vial, grasp, again); nothing here opens a bus, a camera or a motor (the core binds the twin).

`--box lk-box-sim` runs the box's part in a local container of the same lk-host image (examples/cell_launch/
computers.ssh_config). `--viewer` also starts a Rerun viewer attached to the brain (examples/pendulum/viewer.py).
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time

from robot_msgs.control import JointCommandSequence, ServoState
from robot_msgs.geometry import Point, Pose, Vector3
from robot_msgs.std import Header
from robot_msgs.trajectory import JointTrajectory
from robot_msgs.vision import BoundingBox3D, Detection3D

import like_keras as lk
from like_keras.attach import Proxy
from like_keras.backends import dora
from like_keras.backends.dora import computers

from examples.bam_fb_arm import core, twin
from examples.bam_fb_arm.arm import SCENE, approach, grasp, home

BOX = "cell-3lf70284"  # the cell mini PC: its balena device name, its dora machine id and its ssh Host
WORKSTATION = None  # this computer: the one the launch runs on
SETTLED_DEG_S = 0.5  # a move is over when no joint moves faster than this ...
SETTLED_S = 0.5  # ... for this long


class CoreLink(Proxy):
    """The always-on core's exposed ports (core.py), reached through its attach socket on the box."""

    state = lk.Out(ServoState)
    jcs = lk.In(JointCommandSequence, optional=True)
    jtc = lk.In(JointTrajectory, optional=True)


class PickTree(lk.Component):
    """STAND-IN for robot_bt: home, approach the vial, grasp, and again; each skill sent once the arm has settled.
    `decision` says which skill it sent and which computer it decided on."""

    state = lk.In(ServoState, stale=0.2)
    jcs = lk.Out(JointCommandSequence)
    jtc = lk.Out(JointTrajectory)
    decision = lk.Out(Header)

    SKILLS = ("home", "approach", "grasp")

    def activate(self):
        self.computer, self.done, self.sent_at, self.still_since = socket.gethostname(), 0, None, None

    def forward(self, state):
        if state is None:
            return None
        if self.sent_at is not None:  # wait for the arm to settle, at least 1 s after sending
            moving = max(abs(float(v)) for v in state.velocity) > math.radians(SETTLED_DEG_S)
            self.still_since = None if moving else (self.still_since or self.now())
            if self.now() < self.sent_at + 1.0 or self.still_since is None or self.now() - self.still_since < SETTLED_S:
                return None
        skill = self.SKILLS[self.done % len(self.SKILLS)]
        self.done, self.sent_at, self.still_since = self.done + 1, self.now(), None
        start = tuple(float(p) for p in state.position)
        said = Header(stamp=self.now(), frame_id=f"{self.computer} {skill}")
        self.log.info("skill %s on %s", skill, self.computer)
        if skill == "home":
            return home(twin.DESCRIPTION), None, said
        if skill == "grasp":
            return grasp(twin.DESCRIPTION, start), None, said
        _, x, y = SCENE[0]
        vial = Detection3D(bbox=BoundingBox3D(center=Pose(position=Point(x, y, 0.0)), size=Vector3(0.02, 0.02, 0.06)))
        return None, approach(twin.DESCRIPTION, start, vial), said


class JsonLog(lk.Component):
    """The viewer's log: one JSON line per message (where it was written, and on which computer it arrived)."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = ""

    def activate(self):
        self.file, self.here = open(self.params.path, "a", encoding="utf-8"), socket.gethostname()  # noqa: SIM115

    def write(self, row: dict) -> None:
        self.file.write(json.dumps({"t": time.time(), "here": self.here, **row}) + "\n")
        self.file.flush()

    def deactivate(self):
        self.file.close()


class StateLog(JsonLog):
    state = lk.In(ServoState, queue=200)

    def forward(self, state):
        self.write({"position_deg": [round(math.degrees(float(p)), 2) for p in state.position]})


class DecisionLog(JsonLog):
    decision = lk.In(Header, queue=16)

    def forward(self, decision):
        self.write({"decision": decision.frame_id})


def brain(logs: str) -> lk.System:
    """The launched part, described once."""
    with lk.System("cell_brain") as s:
        link = CoreLink(address=core.ADDRESS)
        tree, states, decisions = PickTree(), StateLog(path=f"{logs}/state.jsonl"), DecisionLog(path=f"{logs}/decisions.jsonl")
        tree_out = tree(state=link.o.state)
        link(jcs=tree_out.jcs, jtc=tree_out.jtc)
        states(state=link.o.state)
        decisions(decision=tree_out.decision)
        s.expose(link.o.state, tree_out.decision)  # what an attached viewer (Rerun) reads
    return s


def placed(logs: str, box: str = BOX, planner_on: str | None = BOX) -> lk.Deployment:
    """Where each part runs. Moving a part between computers is its `computer=` here, nothing else."""
    cell = brain(logs)
    deployment = lk.Deployment(cell, transport="dora")
    deployment.place(cell.link, computer=box, process="core-link", hz=100)  # beside the core's socket
    deployment.place(cell.tree, computer=planner_on, process="planner", hz=50)
    deployment.place(cell.states, computer=WORKSTATION, process="viewer")  # rate-less: one step per message
    deployment.place(cell.decisions, computer=WORKSTATION, process="viewer")
    # WHY shipped: the core's twin model is a cached bundle, not code on the import path; the core (outside this
    # dataflow) runs from the files this launch mirrors to the box
    deployment.ship(twin.bundle_root())
    return deployment


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--box", default=BOX, help="the cell computer's name (lk-box-sim: the local container)")
    parser.add_argument("--planner-on", default=None, help="the computer the tree runs on (default: the box; "
                                                            "`workstation`: here)")
    parser.add_argument("--seconds", type=float, default=0.0, help="run this long, then stop (0: until Ctrl-C)")
    parser.add_argument("--logs", default="build/cell_launch", help="where the viewer's JSON lines go")
    parser.add_argument("--viewer", action="store_true", help="also attach a Rerun viewer (web, port 9096)")
    arguments = parser.parse_args(argv)
    planner_on = {None: arguments.box, "workstation": None}.get(arguments.planner_on, arguments.planner_on)
    os.makedirs(arguments.logs, exist_ok=True)
    logs = os.path.abspath(arguments.logs)
    deployment = placed(logs, arguments.box, planner_on)
    print(deployment.summary(), flush=True)
    # WHY here, only when none answers: the box's daemon joins whatever coordinator its lk-host names; a workstation
    # without an always-on one gets one for this run, on every interface, its data listener on the address the box
    # reaches (dora derives loopback from a local coordinator)
    up = None if dora.answering()[0] else dora.up(
        machine_id="workstation", interface="0.0.0.0", listen=computers.address_toward(arguments.box))
    viewer = None
    try:
        begun = time.monotonic()
        deployment.start()
        launched_s = time.monotonic() - begun
        attach = deployment.describe()["attach"]["socket"]
        print(json.dumps({"launched_s": round(launched_s, 2), "attach": attach, "logs": logs}), flush=True)
        if arguments.viewer:
            viewer = subprocess.Popen([sys.executable, "-m", "examples.pendulum.viewer", "--address", attach,
                                       "--web-port", "9096", "--save", f"{logs}/brain.rrd"])
        try:
            if arguments.seconds:
                time.sleep(arguments.seconds)
            else:
                signal.sigwait({signal.SIGTERM, signal.SIGINT})
        finally:
            if viewer is not None:
                viewer.terminate()
                viewer.wait(timeout=10)
            deployment.stop()
    finally:
        if up is not None:
            up.down()
    return 0


if __name__ == "__main__":
    if not os.environ.get("LK_SSH_CONFIG"):
        os.environ["LK_SSH_CONFIG"] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "computers.ssh_config")
    signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM, signal.SIGINT})
    # WHY imported again: a process on another computer rebuilds each component by module:qualname, and `__main__`
    # there is the dora host, not this file
    from examples.cell_launch.cell import main as imported_main

    raise SystemExit(imported_main())
