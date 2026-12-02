"""The brain split in two: a fast reflex loop on the robot, a slow brain in the cloud that it never waits on.

Stands for robot_brain (`robot_brain_agent/specs/S1.5-fast-loop-local-slow-loop-cloud.md`): "dual local and remote
computation cascade control with some stuff that doesn't need to be as fast in the cloud" (Zach, 2026-11-25). The
loop that closes on the actuators runs locally at the control rate; the slow loop (a large model, System 2) runs
remotely, and a late brain must never stall the reflex (the S1.5 `control_rate` gate).

    ┌ local (the robot's computer) ──────────────────────────────────────────────┐
    │ body 500 Hz ──joint_feedback──▶ reflex 100 Hz ──motor_command──▶ body       │
    │ camera 30 Hz ──frame──▶ summarizer 5 Hz                 ▲ intent (stale 3 s)│
    └──────────────────────────────┼──────────────────────────┼──────────────────┘
                                   │ scene_summary            │
    ┌ cloud ───────────────────────▼──────────────────────────┴──┐
    │ brain 0.5 Hz, 800 ms a step                                  │
    └──────────────────────────────────────────────────────────────┘

The reflex reads the LATEST intent; `stale=` turns an intent older than one brain period plus its work into None, so
the reflex keeps stepping on its own when the brain is late or gone.
"""

from __future__ import annotations

import dataclasses

import numpy as np
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.std import Header

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("brain_fast_slow_msgs", version="0.1"))
JOINTS = ("j1", "j2", "j3")
SECONDS = 6.0  # the brain steps every 2 s: a few of its steps
BRAIN_HZ, BRAIN_WORK_S = 0.5, 0.800


@msgs.message("brain_fast_slow/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    stamp: float
    seq: int


@msgs.message("brain_fast_slow/SceneSummary")
@dataclasses.dataclass(frozen=True)
class SceneSummary:
    stamp: float
    objects: tuple[str, ...]
    clutter: float


@msgs.message("brain_fast_slow/Intent")
@dataclasses.dataclass(frozen=True)
class Intent:
    stamp: float
    goal: str
    target: tuple[float, ...]


def random_joint_feedback(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random() for _ in JOINTS]),
                      velocity=np.zeros(len(JOINTS)), seq=box.steps, header=Header(stamp=box.now()))


def random_motor_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINTS, position=np.array([box.rng.random() for _ in JOINTS]),
                        header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class Body(Mock):
    """The motors and their drivers."""

    motor_command = lk.In(ServoCommand, stale=0.05)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": random_joint_feedback}


class Reflex(Mock):
    """System 1: closes the loop on the actuators, toward the brain's latest intent."""

    joint_feedback = lk.In(ServoState, stale=0.02)
    intent = lk.In(Intent, stale=1.0 / BRAIN_HZ + BRAIN_WORK_S + 0.2)  # older than a brain step + its work: None
    motor_command = lk.Out(ServoCommand)
    make = {"motor_command": random_motor_command}


class Camera(Mock):
    frame = lk.Out(Frame)


class Summarizer(Mock):
    frame = lk.In(Frame, stale=0.2)
    scene_summary = lk.Out(SceneSummary)


class Brain(Mock):
    """System 2: a large model, slow and remote."""

    scene_summary = lk.In(SceneSummary, stale=1.0)
    intent = lk.Out(Intent)


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("brain") as s:
        body, reflex = Body(), Reflex()
        camera, summarizer, brain = Camera(), Summarizer(), Brain(work_s=BRAIN_WORK_S)
        summarizer_out = summarizer(camera.o.frame)
        brain_out = brain(summarizer_out.scene_summary)
        reflex_out = reflex(body.o.joint_feedback, brain_out.intent)
        body(reflex_out.motor_command)
    return s


# ---------------------------------------------------------------- the placement: who runs where, how fast


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.body, process="local", hz=500)
    dep.place(cell.reflex, process="local", hz=100)
    dep.place(cell.camera, process="local", hz=30)
    dep.place(cell.summarizer, process="local", hz=5)
    dep.place(cell.brain, process="cloud", hz=BRAIN_HZ)  # its own process: the stand-in for the cloud


def check(report: dict) -> list[str]:
    """S1.5's gate, as far as the communication goes: the reflex kept its rate while the brain worked 800 ms a step,
    and it ran in a different OS process from the brain (dora)."""
    found = []
    boxes = {leaf.rsplit(".", 1)[1]: box for leaf, box in report["boxes"].items()}
    reflex, brain = boxes["reflex"]["own"], boxes["brain"]["own"]
    if reflex and brain:
        if report["backend"] == "dora" and reflex["pid"] == brain["pid"]:
            found.append("reflex and brain ran in one OS process: the cloud stand-in is not apart")
        if brain["steps"] < 3:
            found.append(f"brain stepped {brain['steps']} times in {report['seconds']:g} s: too few to see it late")
    return found
