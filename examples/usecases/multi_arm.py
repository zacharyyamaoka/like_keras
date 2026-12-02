"""Two arms sharing one conveyor tracker: one allocator assigns objects, each arm plans and moves on its own.

Stands for the Multi-Arm SPPM track (`/home/bam/multi_arm_sppm_agent`, vault "AGENT - Multi-Arm SPPM Agent"): "for
highest thorughput each arm should be indivudally controller ... Once the arms are executing you assume that they get
prioarity and you need to work around them", and the baseline "dispatch the fifio queue to each arm". So one tracker
and one allocator for the station, and per arm a planner (one plan per assignment) and a 100 Hz controller, each arm in
its own process. Each arm is the SAME System, built by one function and called twice: a System is a component.

                                       ┌──left_assignment──▶ ┌ left (arm) ────────────────────────────────────┐
    tracker 60 Hz ──tracks──▶ allocator 10 Hz                │ planner (per assignment, 30 ms) ──plan──▶       │
        │                         ▲    └──right_assignment─▶ │   controller 100 Hz ◀─joint_feedback (lagged)─┐ │
        │                         │                          │        └──servo_command──▶ servo 100 Hz ──────┘ │
        └──tracks (both arms) ────┼────────────────────────▶ └────────────────────────── joint_feedback ───────┘
                                  └── left_joint_feedback, right_joint_feedback (where each arm is: work around it)
                                       right (arm): the same System, another process

Every box is a mock (examples/usecases/mock.py). The joint-level edges carry robot_msgs types.
"""

from __future__ import annotations

import dataclasses

import numpy as np
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.std import Header
from robot_msgs.trajectory import JointTrajectory

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("multi_arm_msgs", version="0.1"))
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")


@msgs.message("multi_arm/Tracks")
@dataclasses.dataclass(frozen=True)
class Tracks:
    """Every object on the belt, predicted forward to `stamp`."""

    stamp: float
    ids: tuple[int, ...]
    x: tuple[float, ...]
    label: tuple[str, ...]


@msgs.message("multi_arm/Assignment")
@dataclasses.dataclass(frozen=True)
class Assignment:
    """Pick this tracked object, at this belt position, before this deadline."""

    stamp: float
    track: int
    x: float
    deadline: float


def make_servo_state(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random() for _ in JOINTS]),
                      velocity=np.zeros(len(JOINTS)), seq=box.steps, header=Header(stamp=box.now()))


def make_servo_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINTS, position=np.array([box.rng.random() for _ in JOINTS]),
                        header=Header(stamp=box.now()))


def make_plan(box: Mock) -> JointTrajectory:
    return JointTrajectory(t=np.linspace(0.0, 1.0, 51), joint_names=JOINTS,
                           positions=np.zeros((51, len(JOINTS))) + box.rng.random(), header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class Tracker(Mock):
    """Camera + belt encoder -> every object's track."""

    tracks = lk.Out(Tracks)


class Allocator(Mock):
    """FIFO dispatch: the next object an arm can reach goes to it, around where the other arm already is."""

    tracks = lk.In(Tracks, stale=0.1)
    left_joint_feedback = lk.In(ServoState, stale=0.1)
    right_joint_feedback = lk.In(ServoState, stale=0.1)
    left_assignment = lk.Out(Assignment)
    right_assignment = lk.Out(Assignment)


class Planner(Mock):
    """Pick trajectory to the assigned object's predicted pose."""

    assignment = lk.In(Assignment, queue=1)  # one plan per assignment; a newer assignment replaces a waiting one
    tracks = lk.In(Tracks, stale=0.1)
    joint_feedback = lk.In(ServoState, stale=0.1)
    plan = lk.Out(JointTrajectory)
    make = {"plan": make_plan}


class ArmController(Mock):
    plan = lk.In(JointTrajectory)
    joint_feedback = lk.In(ServoState, lagged=True)  # the servo answers this tick's command at the next tick
    servo_command = lk.Out(ServoCommand)
    make = {"servo_command": make_servo_command}


class Servo(Mock):
    """The arm (UR5e + 2F-85): commands in, feedback out."""

    servo_command = lk.In(ServoCommand)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": make_servo_state}


def arm() -> lk.System:
    """One arm: its boundary is an assignment and the tracks in, where the arm is out."""
    with lk.System("arm") as s:
        planner, controller, servo = Planner(work_s=0.030), ArmController(), Servo()
        controller_out = controller(planner.o.plan, servo.o.joint_feedback)
        servo_out = servo(controller_out.servo_command)
        planner(joint_feedback=servo_out.joint_feedback)
        s.expose(planner.i.assignment, planner.i.tracks, servo_out.joint_feedback)
    return s


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("multi_arm") as s:
        tracker, allocator = Tracker(), Allocator()
        left, right = arm(), arm()

        left_out = left(tracker.o.tracks, assignment=allocator.o.left_assignment)
        right_out = right(tracker.o.tracks, assignment=allocator.o.right_assignment)
        allocator(tracker.o.tracks, left_joint_feedback=left_out.joint_feedback,
                  right_joint_feedback=right_out.joint_feedback)
    return s


# ---------------------------------------------------------------- the placement: each arm its own process


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.tracker, process="tracker", hz=60)
    dep.place(cell.allocator, process="station", hz=10)
    for side in ("left", "right"):
        arm_ = getattr(cell, side)
        dep.place(arm_.planner, process=f"{side}_arm")  # rate-less: one plan per assignment, its own thread
        dep.place(arm_.controller, arm_.servo, process=f"{side}_arm", hz=100)
