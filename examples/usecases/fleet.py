"""A fleet of three identical cart-pole cells under one 1 Hz coordinator, each cell in its own process.

Stands for robot_fleet (`robot_fleet/lk/fleet_system.py`, `lk/cartpole.py`): a fleet is a System whose members are
cells, and "a group of robots is itself a Robot" (Zach, 2026-11-29). Each cell is the cart-pole robot of
`cartpole_cell()`: a twin and a balance controller closing a loop on one thread, the twin's `servo_command` lagged.
Above them the fleet logic (here: a coordinator) reads every cell's status and sends each a setpoint.

    ┌ cell_a 100 Hz ─────────────────────────────────┐
    │ twin ──joint_feedback──▶ controller             │──status──┐
    │   ▲ └────servo_command (lagged)────┘            │          │
    └───────────────────────▲─────────────────────────┘          ▼
    cell_b 100 Hz  (the same cell)  ◀──setpoint──  coordinator 1 Hz  ◀──status── cell_b, cell_c
    cell_c 100 Hz  (the same cell)  ◀──setpoint──┘

ONE cell-building function, `cart_pole_cell()`, called three times; the fleet names each cell by its variable.
"""

from __future__ import annotations

import dataclasses

import numpy as np
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.std import Header

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("fleet_msgs", version="0.1"))
JOINTS = ("cart", "pole")
CELLS = ("cell_a", "cell_b", "cell_c")


@msgs.message("fleet/CellStatus")
@dataclasses.dataclass(frozen=True)
class CellStatus:
    stamp: float
    cell: str
    kpi: float
    balanced: bool


@msgs.message("fleet/Setpoint")
@dataclasses.dataclass(frozen=True)
class Setpoint:
    stamp: float
    cart_position: float
    gains_version: int


def servo_state(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random(), box.rng.random()]),
                      velocity=np.zeros(2), seq=box.steps, header=Header(stamp=box.now()))


def random_servo_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINTS, position=np.array([box.rng.random(), box.rng.random()]),
                        header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class CartPoleTwin(Mock):
    servo_command = lk.In(ServoCommand, lagged=True)  # the controller -> twin -> controller loop closes on one thread
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": servo_state}


class BalanceController(Mock):
    joint_feedback = lk.In(ServoState)
    setpoint = lk.In(Setpoint)  # latest: the fleet's word holds until the next one
    servo_command = lk.Out(ServoCommand)
    status = lk.Out(CellStatus)
    make = {"servo_command": random_servo_command}


class Coordinator(Mock):
    """The fleet logic: reads every cell's status, sends the cells their setpoint."""

    status = lk.In(CellStatus)
    setpoint = lk.Out(Setpoint)


# ---------------------------------------------------------------- the wiring


def cart_pole_cell() -> lk.System:
    """One cell: the same function for every member of the fleet."""
    with lk.System("cell") as s:
        twin, controller = CartPoleTwin(), BalanceController()
        controller_out = controller(twin.o.joint_feedback)
        twin(controller_out.servo_command)
        s.expose(controller.i.setpoint, controller_out.status)
    return s


def system() -> lk.System:
    with lk.System("fleet") as s:
        cell_a, cell_b, cell_c = cart_pole_cell(), cart_pole_cell(), cart_pole_cell()
        coordinator = Coordinator()
        coordinator.batch_wire(".status", [cell_a, cell_b, cell_c])
        cell_a(coordinator.o.setpoint)
        cell_b(coordinator.o.setpoint)
        cell_c(coordinator.o.setpoint)
    return s


# ---------------------------------------------------------------- the placement: who runs where, how fast


def place(dep: lk.Deployment, fleet: lk.System) -> None:
    for name in CELLS:
        dep.place(getattr(fleet, name), process=name, hz=100)  # a System placed whole: twin + controller, one thread
    dep.place(fleet.coordinator, process="coordinator", hz=1)


def check(report: dict) -> list[str]:
    """Every cell is its own member: three distinct paths, each with both boxes."""
    found = []
    for name in CELLS:
        for leaf in ("twin", "controller"):
            if not any(path.endswith(f".{name}.{leaf}") for path in report["boxes"]):
                found.append(f"fleet.{name}.{leaf}: not in the plan (the cell was not named by its variable?)")
    return found
