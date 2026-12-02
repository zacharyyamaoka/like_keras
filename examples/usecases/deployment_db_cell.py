"""The UR5e pick cell placed from a deployment record: a table of rows, as the database holds it, becomes place() calls.

Stands for deployment-db (`deployment_db/bringup.py` `deployment()`, `software/systems.py` `ur5e_pick_cell` and
`ur5e_arm`): a record's SoftwareDescription names a System and a placement, a list of groups (dotted part names,
process, host, hz, cpus); bring-up turns it into `Deployment(system, bind=...)` plus one `place()` per group and
writes nothing by hand. One machine here, so no `host=`.

    camera 30 Hz ──frame──▶ perception (per frame, 40 ms) ──detections──▶ planner (per detection, 20 ms)
                                                                           │ trajectory     │ grip
                                                                           ▼                ▼
                        ┌ arm 500 Hz (the ur5e_arm System, placed whole) ┐            gripper 50 Hz
                        │ controller ──command──▶ bus                    │
                        │     ▲ └──joint_feedback (lagged)──┘            │──joint_feedback──▶ planner
                        └────────────────────────────────────────────────┘

The arm is `ur5e_arm()` nested as one part: the record places `arm`, and both of its leaves land in one group.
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

msgs = register(Catalogue("deployment_db_cell_msgs", version="0.1"))
UR5E_JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
               "wrist_3_joint")

# The record's placement, as data: one row per group, a dotted part name resolved on the System as bringup does.
# WHY the arm at 500 Hz: the UR5e's RTDE control rate.
PLACEMENT = (
    {"part": "camera", "process": "camera", "hz": 30},
    {"part": "perception", "process": "perception", "hz": None},
    {"part": "planner", "process": "planner", "hz": None},
    {"part": "arm", "process": "arm", "hz": 500},
    {"part": "gripper", "process": "gripper", "hz": 50},
)


@msgs.message("deployment_db_cell/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    stamp: float
    seq: int


@msgs.message("deployment_db_cell/Detections")
@dataclasses.dataclass(frozen=True)
class Detections:
    stamp: float
    xy: tuple[float, ...]
    label: str


@msgs.message("deployment_db_cell/GripCommand")
@dataclasses.dataclass(frozen=True)
class GripCommand:
    stamp: float
    close: bool
    force: float


def random_joint_feedback(box: Mock) -> ServoState:
    return ServoState(name=UR5E_JOINTS, position=np.array([box.rng.random() for _ in UR5E_JOINTS]),
                      velocity=np.zeros(len(UR5E_JOINTS)), seq=box.steps, header=Header(stamp=box.now()))


def random_joint_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=UR5E_JOINTS, position=np.array([box.rng.random() for _ in UR5E_JOINTS]),
                        header=Header(stamp=box.now()))


def random_pick_trajectory(box: Mock) -> JointTrajectory:
    return JointTrajectory(t=np.linspace(0.0, 1.0, 51), joint_names=UR5E_JOINTS,
                           positions=np.zeros((51, len(UR5E_JOINTS))) + box.rng.random(),
                           header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class Camera(Mock):
    frame = lk.Out(Frame)


class Perception(Mock):
    frame = lk.In(Frame, queue=2)
    detections = lk.Out(Detections)


class PickPlanner(Mock):
    detections = lk.In(Detections, queue=1)  # one plan per detection
    joint_feedback = lk.In(ServoState, stale=0.1)
    trajectory = lk.Out(JointTrajectory)
    grip = lk.Out(GripCommand)
    make = {"trajectory": random_pick_trajectory}


class JointTrajectoryController(Mock):
    trajectory = lk.In(JointTrajectory)
    joint_feedback = lk.In(ServoState, lagged=True)  # the bus answers this tick's command at the next exchange
    command = lk.Out(ServoCommand)
    make = {"command": random_joint_command}


class ServoBus(Mock):
    """The UR5e behind RTDE (in sim: a kinematic twin, chosen by the Deployment's bind)."""

    command = lk.In(ServoCommand)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": random_joint_feedback}


class Gripper(Mock):
    grip = lk.In(GripCommand)


# ---------------------------------------------------------------- the wiring


def ur5e_arm() -> lk.System:
    """The arm alone: a controller over the servo bus (deployment-db's `ur5e_arm`, its trajectory taken in)."""
    with lk.System("ur5e_arm") as s:
        controller, bus = JointTrajectoryController(), ServoBus()
        bus_out = bus(controller.o.command)
        controller(joint_feedback=bus_out.joint_feedback)
        s.expose(controller.i.trajectory, bus_out.joint_feedback)
    return s


def system() -> lk.System:
    with lk.System("ur5e_pick_cell") as s:
        camera, perception = Camera(), Perception(work_s=0.040)
        planner, arm, gripper = PickPlanner(work_s=0.020), ur5e_arm(), Gripper()
        perception_out = perception(camera.o.frame)
        planner_out = planner(perception_out.detections, arm.o.joint_feedback)
        arm(planner_out.trajectory)
        gripper(planner_out.grip)
    return s


# ---------------------------------------------------------------- the placement: driven by the record's rows


def part(system: lk.System, dotted: str) -> lk.Component:
    """A row's part on the System, as bringup's `_child` resolves it."""
    node = system
    for name in dotted.split("."):
        node = getattr(node, name)
    return node


def place(dep: lk.Deployment, cell: lk.System) -> None:
    for row in PLACEMENT:
        dep.place(part(cell, row["part"]), process=row["process"], hz=row["hz"])
