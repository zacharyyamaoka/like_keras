"""An always-on core with a script that attaches to it from another deployment, writes a trajectory and leaves.

It stands for examples/pendulum (core.py + script.py, CONTRACT §10's always-on form, R2): the core (bus -> JTC ->
guard at 100 Hz) comes up once and stays up, exposing its joint feedback and its trajectory input on an attach socket;
a script is its own deployment that attaches, reads the feedback and writes trajectories under the write lease. Zach,
Daily Note 2026-11-28: "bring up the system and display a live feed of the robot in rerun. Then launch a script, have
it run something, then launch another script."

    ┌──────────────────────────── core (the harness's deployment, 100 Hz, one thread) ───────────────────────────┐
    │  trajectory ──▶ jtc ──command──▶ guard ──safe──▶ bus ──joint_feedback──▶ (jtc, guard, the socket)          │
    │       ▲                                           ▲ └──────── command is lagged: this tick's command ──────┘ │
    └───────┼────────────────────── attach socket (unix:$XDG_RUNTIME_DIR/like_keras/<system>.sock) ──────────────┘
            │                                            │ joint_feedback
    script 50 Hz (a second deployment: lk.attach(<the core's address>) at 100 Hz + the script at 50 Hz)

On inproc the core serves the socket itself; on dora its gateway node does (CONTRACT §9.3). The script's deployment
is always inproc, in the launching process, as `python -m examples.pendulum.script` is.
"""

from __future__ import annotations

import json
import shutil
import time

import numpy as np
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.std import Header
from robot_msgs.trajectory import JointTrajectory

import like_keras as lk
from examples.usecases.mock import Mock, report_dir

JOINTS = ("hinge",)
SCRIPT = "uc_pendulum_attach_script"  # the script deployment's top System: its mocks report under its own folder


def make_joint_feedback(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random()]), velocity=np.zeros(1), seq=box.steps,
                      header=Header(stamp=box.now()))


def make_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINTS, position=np.array([box.rng.random()]), header=Header(stamp=box.now()))


def make_trajectory(box: Mock) -> JointTrajectory:
    return JointTrajectory(t=np.linspace(0.0, 1.0, 51), joint_names=JOINTS, positions=np.zeros((51, 1)) + box.rng.random(),
                           header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class Bus(Mock):
    """The pendulum's I/O: sends the command, reads the joint back."""

    command = lk.In(ServoCommand, lagged=True)  # this tick's command goes out in the next exchange
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": make_joint_feedback}


class Jtc(Mock):
    trajectory = lk.In(JointTrajectory)
    joint_feedback = lk.In(ServoState, stale=0.1)
    command = lk.Out(ServoCommand)
    make = {"command": make_command}


class Guard(Mock):
    joint_feedback = lk.In(ServoState, stale=0.1)
    command = lk.In(ServoCommand)
    safe = lk.Out(ServoCommand)
    make = {"safe": make_command}


class Script(Mock):
    """One script: plans from the measured joint, sends trajectories."""

    joint_feedback = lk.In(ServoState, stale=0.1)
    trajectory = lk.Out(JointTrajectory)
    make = {"trajectory": make_trajectory}


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("pendulum_attach") as s:
        bus, jtc, guard = Bus(), Jtc(), Guard()

        jtc_out = jtc(joint_feedback=bus.o.joint_feedback)
        guard_out = guard(bus.o.joint_feedback, jtc_out.command)
        bus(command=guard_out.safe)
        s.expose(jtc.i.trajectory, bus.o.joint_feedback)
    return s


def script(address: str) -> lk.System:
    """The script's own deployment: the attached core and the script, as examples/pendulum/script.py wires them."""
    with lk.System(SCRIPT) as s:
        pendulum, script = lk.attach(address), Script()

        script_out = script(pendulum.o.joint_feedback)
        pendulum(trajectory=script_out.trajectory)
    return s


# ---------------------------------------------------------------- the placement


def place(dep: lk.Deployment, core: lk.System) -> None:
    dep.place(core, process="pendulum_core", hz=100)


def drive(dep: lk.Deployment, core: lk.System, seconds: float) -> None:
    """The core runs; a script attaches for the middle of the run, then leaves (the core keeps going)."""
    shutil.rmtree(report_dir(SCRIPT), ignore_errors=True)
    time.sleep(seconds / 4)
    address = dep.describe()["attach"]["socket"]
    s = script(address)
    attached = lk.Deployment(s)
    attached.place(s.pendulum, hz=100)  # the proxy, as examples/pendulum/script.py places it: its own group,
    attached.place(s.script, hz=50)     # else proxy -> script -> proxy is a same-group cycle
    attached.start()
    try:
        time.sleep(seconds / 2)
    finally:
        attached.stop()
    time.sleep(seconds / 4)


def check(report: dict) -> list[str]:
    """The core's jtc received trajectories over the socket, and the script received joint feedback over it."""
    found = []
    jtc = next((box["own"] for leaf, box in report["boxes"].items() if leaf.endswith(".jtc")), None)
    if jtc is None or not jtc["seen"].get("trajectory"):
        found.append(f"jtc: never held a trajectory from the attached script (seen: {jtc and jtc['seen']})")
    file = report_dir(SCRIPT) / f"{SCRIPT}.script.json"
    if not file.exists():
        found.append(f"script: no report at {file}, so its deployment never stopped cleanly")
    else:
        own = json.loads(file.read_text())
        if not own["seen"].get("joint_feedback"):
            found.append(f"script: stepped {own['steps']} times, never held the core's joint feedback")
        else:
            print(f"  [attach] script: {own['steps']} steps at {own['hz']:.1f} Hz, joint_feedback held "
                  f"{own['seen']['joint_feedback']} times; jtc held a trajectory {jtc['seen'].get('trajectory', 0)} times")
    return found
