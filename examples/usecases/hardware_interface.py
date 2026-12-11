"""The hardware interface as a System tree of parts, called by a mind System as one function.

Stands for robot_components.hardware (`hardware(rd, parts)`, `examples/hw_parts/`): the hardware interface is a System whose
children are parts, its ports are its parts' ports, and the rest of the robot wires to it like any component (Zach,
Daily Note 2026-11-29: "we need to be able to wire to each component... like arm_out = hw.arm(...) so we call it just
like a normal component basically"; "lets call hwi just hw and it should be hw_out"). Here the parts are mocks, not
robot_models parts: the wiring and the placement are what is judged.

Inside `hw` (one process): the bus exchanges with every board once per 1 kHz tick; each part turns the mind's command
into its board frame (`tx`) and the board's answer (`rx`) into what it reads. The bus reads this tick's frames at the
next exchange (lagged), so the cycle bus -> part -> bus closes on one thread.

    ┌ mind 50 Hz ─────────────────────────┐            ┌ hw 1 kHz ────────────────────────────────────────┐
    │ arm ──j1_command, j2_command──────────────────────▶ j1, j2 ──tx──▶ bus (lagged) ──rx──▶ j1, j2       │
    │     ──gripper_command──────────────────────────────▶ gripper ──tx──▶ bus ──rx──▶ gripper              │
    │ camera ──trigger_request───────────────────────────▶ camera_trigger ──tx──▶ bus ──rx──▶ camera_trigger│
    │   ▲ ◀──j1_joint_feedback, j2_joint_feedback, gripper_state, trigger_ack── (the parts' reads)  │
    └─────────────────────────────────────┘            └──────────────────────────────────────────────────┘

Every box is a mock (examples/usecases/mock.py).
"""

from __future__ import annotations

import dataclasses

import numpy as np
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.std import Header

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("hardware_interface_msgs", version="0.1"))
JOINT = ("j",)


@msgs.message("hardware_interface/GripperCommand")
@dataclasses.dataclass(frozen=True)
class GripperCommand:
    stamp: float
    width: float
    force: float


@msgs.message("hardware_interface/GripperState")
@dataclasses.dataclass(frozen=True)
class GripperState:
    stamp: float
    width: float
    holding: bool


@msgs.message("hardware_interface/CameraTrigger")
@dataclasses.dataclass(frozen=True)
class CameraTrigger:
    stamp: float
    seq: int


@msgs.message("hardware_interface/TriggerAck")
@dataclasses.dataclass(frozen=True)
class TriggerAck:
    stamp: float
    seq: int
    fired: bool


@msgs.message("hardware_interface/BoardFrame")
@dataclasses.dataclass(frozen=True)
class BoardFrame:
    """One board's bytes on the bus, either way."""

    stamp: float
    board: int
    payload: tuple[float, ...]


def servo_state(box: Mock) -> ServoState:
    return ServoState(name=JOINT, position=np.array([box.rng.random()]), velocity=np.zeros(1), seq=box.steps,
                      header=Header(stamp=box.now()))


def servo_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINT, position=np.array([box.rng.random()]), header=Header(stamp=box.now()))


# ---------------------------------------------------------------- hw: the parts and the bus


class Bus(Mock):
    """The CAN-FD bus: one exchange per tick with every board. A frame sent this tick goes out at the next exchange."""

    j1_tx = lk.In(BoardFrame, lagged=True)
    j2_tx = lk.In(BoardFrame, lagged=True)
    gripper_tx = lk.In(BoardFrame, lagged=True)
    camera_trigger_tx = lk.In(BoardFrame, lagged=True)
    j1_rx = lk.Out(BoardFrame)
    j2_rx = lk.Out(BoardFrame)
    gripper_rx = lk.Out(BoardFrame)
    camera_trigger_rx = lk.Out(BoardFrame)


class JointPart(Mock):
    """A servo part: the newest command is applied every step, as a bus stream is."""

    command = lk.In(ServoCommand, stale=0.1)
    rx = lk.In(BoardFrame)
    tx = lk.Out(BoardFrame)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": servo_state}


class GripperPart(Mock):
    command = lk.In(GripperCommand, stale=0.5)
    rx = lk.In(BoardFrame)
    tx = lk.Out(BoardFrame)
    gripper_state = lk.Out(GripperState)


class CameraTriggerPart(Mock):
    """Fires the camera's hardware trigger line when asked."""

    trigger_request = lk.In(CameraTrigger)
    rx = lk.In(BoardFrame)
    tx = lk.Out(BoardFrame)
    trigger_ack = lk.Out(TriggerAck)


def hardware_tree() -> lk.System:
    """The hardware interface: a tree of parts behind one bus, its ports the parts' ports."""
    with lk.System("hw") as hw:
        bus = Bus()
        j1, j2, gripper, camera_trigger = JointPart(), JointPart(), GripperPart(), CameraTriggerPart()
        j1_out = j1(rx=bus.o.j1_rx)
        j2_out = j2(rx=bus.o.j2_rx)
        gripper_out = gripper(rx=bus.o.gripper_rx)
        camera_trigger_out = camera_trigger(rx=bus.o.camera_trigger_rx)
        bus(j1_tx=j1_out.tx, j2_tx=j2_out.tx, gripper_tx=gripper_out.tx, camera_trigger_tx=camera_trigger_out.tx)
        hw.expose(camera_trigger.i.trigger_request, camera_trigger_out.trigger_ack, gripper_out.gripper_state,
                  j1_command=j1.i.command, j2_command=j2.i.command, gripper_command=gripper.i.command,
                  j1_joint_feedback=j1_out.joint_feedback, j2_joint_feedback=j2_out.joint_feedback)
    return hw


# ---------------------------------------------------------------- mind: what drives the hardware


class ArmController(Mock):
    j1_joint_feedback = lk.In(ServoState, stale=0.1)
    j2_joint_feedback = lk.In(ServoState, stale=0.1)
    gripper_state = lk.In(GripperState, stale=0.1)
    j1_command = lk.Out(ServoCommand)
    j2_command = lk.Out(ServoCommand)
    gripper_command = lk.Out(GripperCommand)
    make = {"j1_command": servo_command, "j2_command": servo_command}


class CameraScheduler(Mock):
    """Asks for a photo when the arm is out of view; reads whether the trigger fired."""

    trigger_ack = lk.In(TriggerAck)
    trigger_request = lk.Out(CameraTrigger)


def mind_tree() -> lk.System:
    with lk.System("mind") as mind:
        arm, camera = ArmController(), CameraScheduler()
        mind.expose(arm.i.j1_joint_feedback, arm.i.j2_joint_feedback, arm.i.gripper_state,
                    camera.i.trigger_ack, arm.o.j1_command, arm.o.j2_command, arm.o.gripper_command,
                    camera.o.trigger_request)
    return mind


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("cell") as s:
        hw, mind = hardware_tree(), mind_tree()
        hw_out = hw(mind.o.j1_command, mind.o.j2_command, mind.o.gripper_command, mind.o.trigger_request)
        mind(hw_out.j1_joint_feedback, hw_out.j2_joint_feedback, hw_out.gripper_state, hw_out.trigger_ack)
    return s


# ---------------------------------------------------------------- the placement


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.hw, process="hw", hz=1000)  # the bus and every part, one thread: one exchange per tick
    dep.place(cell.mind, process="mind", hz=50)
