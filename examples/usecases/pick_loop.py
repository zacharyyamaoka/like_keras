"""The pick loop as cascading controllers, each loop at its own rate in its own process.

Zach, 2026-12-02: "KEY idea here is CASCADING controllers. We follow UNIx philopshy instead of making a more
complicated controller ... INstead use composition", and the tiers: "FOC Board to Motor - +1000 hz / Low level
controls ... (Gravity compensation, JTC, collision dtection, camera triggers, etc) - 100 - 1000 hz / Mid level - Task
level / High level - Business logic, diagonistics, 0.1 - 1 hz".

    supervisor 1 Hz ──mode──▶ grasp 10 Hz ──grasp──▶ planner (per grasp, 20 ms) ──plan──▶ jtc 100 Hz
    camera 30 Hz ──frame──▶ detector (per frame, 40 ms) ──detections──▶ grasp                 │ command
                                                                                              ▼
                              collision 200 Hz ◀──state── servo 1 kHz ◀──────────────────── jtc
                                   └──verdict──▶ jtc             ▲ └──torque──▶ motor 1 kHz ──state──┘

Every box is a mock (examples/usecases/mock.py): this file is the wiring and the placement, which is all like_keras
is in charge of. The joint-level edges carry robot_msgs types, as the real controllers will.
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

msgs = register(Catalogue("pick_loop_msgs", version="0.1"))
JOINTS = ("j1", "j2")


@msgs.message("pick_loop/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    stamp: float
    seq: int


@msgs.message("pick_loop/Detections")
@dataclasses.dataclass(frozen=True)
class Detections:
    stamp: float
    xy: tuple[float, ...]
    label: str


@msgs.message("pick_loop/Grasp")
@dataclasses.dataclass(frozen=True)
class Grasp:
    stamp: float
    xy: tuple[float, ...]
    quality: float


@msgs.message("pick_loop/Verdict")
@dataclasses.dataclass(frozen=True)
class Verdict:
    stamp: float
    collision: bool


@msgs.message("pick_loop/Mode")
@dataclasses.dataclass(frozen=True)
class Mode:
    stamp: float
    picking: bool


def servo_state(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random(), box.rng.random()]),
                      velocity=np.zeros(2), seq=box.steps, header=Header(stamp=box.now()))


def servo_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINTS, position=np.array([box.rng.random(), box.rng.random()]),
                        header=Header(stamp=box.now()))


def trajectory(box: Mock) -> JointTrajectory:
    return JointTrajectory(t=np.linspace(0.0, 0.5, 26), joint_names=JOINTS,
                           positions=np.zeros((26, 2)) + box.rng.random(), header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class Camera(Mock):
    frame = lk.Out(Frame)


class Detector(Mock):
    frame = lk.In(Frame, queue=2)  # one step per frame; a frame that waits behind two newer ones is dropped
    detections = lk.Out(Detections)


class GetGrasp(Mock):
    detections = lk.In(Detections, stale=0.5)
    mode = lk.In(Mode)
    grasp = lk.Out(Grasp)


class PlanGraspMotion(Mock):
    grasp = lk.In(Grasp, queue=1)  # one plan per grasp
    joint_feedback = lk.In(ServoState, stale=0.1)
    plan = lk.Out(JointTrajectory)
    make = {"plan": trajectory}


class JointTrajectoryController(Mock):
    plan = lk.In(JointTrajectory)
    joint_feedback = lk.In(ServoState, stale=0.1)
    verdict = lk.In(Verdict, stale=0.1)
    command = lk.Out(ServoCommand)
    make = {"command": servo_command}


class CollisionDetection(Mock):
    """A read-only controller: it commands nothing, others wire to its verdict."""

    joint_feedback = lk.In(ServoState, stale=0.05)
    verdict = lk.Out(Verdict)


class ServoLoop(Mock):
    command = lk.In(ServoCommand, stale=0.05)
    joint_feedback = lk.In(ServoState, lagged=True)  # this tick's torque acts on the motor at the next tick
    torque = lk.Out(ServoCommand)
    make = {"torque": servo_command}


class Motor(Mock):
    """The FOC board and the motor behind it."""

    torque = lk.In(ServoCommand)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": servo_state}


class Supervisor(Mock):
    """Business logic: is the cell picking."""

    mode = lk.Out(Mode)


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("pick_loop") as s:
        camera, detector = Camera(), Detector(work_s=0.040)
        supervisor, grasp, planner = Supervisor(), GetGrasp(), PlanGraspMotion(work_s=0.020)
        jtc, collision = JointTrajectoryController(), CollisionDetection()
        servo, motor = ServoLoop(), Motor()

        detector_out = detector(camera.o.frame)
        grasp_out = grasp(detector_out.detections, supervisor.o.mode)
        planner_out = planner(grasp_out.grasp, motor.o.joint_feedback)
        collision_out = collision(motor.o.joint_feedback)
        jtc_out = jtc(planner_out.plan, motor.o.joint_feedback, collision_out.verdict)
        servo_out = servo(jtc_out.command, motor.o.joint_feedback)
        motor(servo_out.torque)
    return s


# ---------------------------------------------------------------- the placement: who runs where, how fast


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.supervisor, process="supervisor", hz=1)
    dep.place(cell.camera, process="camera", hz=30)
    dep.place(cell.detector, process="perception")  # rate-less: one step per frame
    dep.place(cell.grasp, process="task", hz=10)
    dep.place(cell.planner, process="task")  # its own thread in the task process: one step per grasp
    dep.place(cell.jtc, process="control", hz=100)
    dep.place(cell.collision, process="control", hz=200)
    dep.place(cell.servo, cell.motor, process="servo", hz=1000)
