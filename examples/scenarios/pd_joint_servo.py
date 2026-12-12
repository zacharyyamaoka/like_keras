"""A PD + friction-feedforward joint servo loop: one shoulder joint, stepped to 30 degrees, on the twin.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.pd_joint_servo

`ShoulderServoLoop(lk.System)` wires a `PdJointController` to the joint's hardware interface. The interface is one
slot (`servo_command` in, `joint_feedback` out); `hardware="twin"` fills it with `TwinJointHwi`, `"real"` with
`RealJointHwi`, which refuses in activate(): this file opens no device. Each component declares a `Config` (what it is
built with, frozen) and a `State` (what it carries from tick to tick); anything else on `self` is a resource.

Real vs stand-in: ServoCommand / ServoState / JointState / Header are robot_msgs. STAND-IN: the twin's physics (one
rigid joint: inertia, viscous damping, Coulomb friction), not the real shoulder's MuJoCo twin.
"""

from __future__ import annotations

import dataclasses
import math
from typing import NamedTuple

from robot_msgs.control import BackendUnavailable, ServoCommand, ServoState
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

import like_keras as lk
from like_keras.config import live
from like_keras.system import snapshot

JOINT = "shoulder_j1"
DT = 0.005  # s per tick: 200 Hz
DEG = 180.0 / math.pi


class TwinJointHwi(lk.Component):
    """The shoulder joint's hardware interface, on the twin. As a moteus does, it runs the command's PD on board each
    tick: effort = stiffness x (position - measured) - damping x velocity + feedforward, capped at max effort."""

    servo_command = lk.In(ServoCommand, lagged=True)  # WHY lagged: the controller -> hardware -> controller loop

    @dataclasses.dataclass(frozen=True)
    class Config:
        inertia_kg_m2: float = 0.02
        damping_nm_s: float = 0.05
        friction_nm: float = 0.12  # Coulomb friction: what a PD with no integrator cannot push through alone
        max_effort_nm: float = 2.0

    @dataclasses.dataclass
    class State:
        position_rad: float = 0.0
        velocity_rad_s: float = 0.0
        effort_nm: float = 0.0
        command: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)  # position, stiffness, damping, feedforward

    def on_servo_command(self, servo_command: ServoCommand) -> None:
        self.state.command = tuple(float(values[0]) for values in (
            servo_command.position, servo_command.stiffness, servo_command.damping, servo_command.feedforward_effort))

    class FeedbackOut(NamedTuple):
        joint_feedback: ServoState

    def on_tick(self, tick: Header) -> FeedbackOut:
        config, state = self.config, self.state
        position, stiffness, damping, feedforward = state.command
        effort = stiffness * (position - state.position_rad) - damping * state.velocity_rad_s + feedforward
        state.effort_nm = max(-config.max_effort_nm, min(config.max_effort_nm, effort))
        drive = state.effort_nm - config.damping_nm_s * state.velocity_rad_s
        if state.velocity_rad_s == 0.0 and abs(drive) <= config.friction_nm:
            drive = 0.0  # static friction holds the joint
        else:
            drive -= math.copysign(config.friction_nm, state.velocity_rad_s or drive)
        velocity = state.velocity_rad_s + drive / config.inertia_kg_m2 * DT
        if state.velocity_rad_s and velocity * state.velocity_rad_s < 0.0:
            velocity = 0.0  # friction stops the joint; it never reverses it
        state.velocity_rad_s = velocity
        state.position_rad += velocity * DT
        feedback = ServoState(name=(JOINT,), position=[state.position_rad], velocity=[velocity],
                              effort=[state.effort_nm], header=Header(stamp=tick.stamp))
        return self.FeedbackOut(joint_feedback=feedback)


class RealJointHwi(lk.Component):
    """The same slot on the rig (moteus over CAN-FD). Refuses: this example is sim only."""

    servo_command = lk.In(ServoCommand, lagged=True)

    @dataclasses.dataclass(frozen=True)
    class Config:
        can_id: int = 11

    def activate(self) -> None:
        raise BackendUnavailable(f"{JOINT} is real (moteus CAN {self.config.can_id}): this example opens no device. "
                                 "Fix: hardware='twin'")

    def on_servo_command(self, servo_command: ServoCommand) -> None:
        raise BackendUnavailable("never reached: activate refused")

    class FeedbackOut(NamedTuple):
        joint_feedback: ServoState

    def on_tick(self, tick: Header) -> FeedbackOut:
        raise BackendUnavailable("never reached: activate refused")


HARDWARE = {"twin": TwinJointHwi, "real": RealJointHwi}  # WHY a table: anything with the slot's ports fills it


class PdJointController(lk.Component):
    """Sends the setpoint with its PD gains (the servo closes the PD on board, as a moteus does) and a friction
    feedforward in the direction of the error; tracks the error and says when the joint has settled.
    WHY PD + feedforward and no integrator (Zach, 2026-11-13): the real arm runs PD + FF only; friction is
    compensated by a calibrated feedforward (scenarios/calibrate_new_config.py fits it), never wound up."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        # A80: read each step by reference, so a set_config swaps them in at the next step, no restart
        stiffness_nm_rad: float = live(4.0)
        damping_nm_s_rad: float = live(0.4)
        friction_ff_nm: float = live(0.0)  # uncalibrated: calibrate() fits it
        settle_tolerance_rad: float = live(0.25 / DEG)

    @dataclasses.dataclass
    class State:
        setpoint_rad: float = 0.0
        error_rad: float = 0.0
        status: str = "idle"  # idle | moving | settled; WHY in State: a status is carried like any other field
        moving_ticks: int = 0

    def on_joint_setpoint(self, joint_setpoint: JointState) -> None:
        self.state.setpoint_rad = float(joint_setpoint.position[0])
        self.state.status, self.state.moving_ticks = "moving", 0

    class CommandOut(NamedTuple):
        servo_command: ServoCommand

    def on_joint_feedback(self, joint_feedback: ServoState) -> CommandOut:
        config, state = self.config, self.state
        position, velocity = float(joint_feedback.position[0]), float(joint_feedback.velocity[0])
        state.error_rad = state.setpoint_rad - position
        feedforward = 0.0
        if abs(state.error_rad) > config.settle_tolerance_rad / 4:
            feedforward = math.copysign(config.friction_ff_nm, state.error_rad)
        if state.status == "moving":
            state.moving_ticks += 1
            if abs(state.error_rad) < config.settle_tolerance_rad and abs(velocity) < 0.01:
                state.status = "settled"
        command = ServoCommand(name=(JOINT,), position=[state.setpoint_rad], feedforward_effort=[feedforward],
                               stiffness=[config.stiffness_nm_rad], damping=[config.damping_nm_s_rad])
        return self.CommandOut(servo_command=command)


class ShoulderServoLoop(lk.System):
    """One joint's servo loop: a setpoint in, the joint's feedback and the command out."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"  # twin | real: the whole interface is swapped, never the wiring
        controller: PdJointController.Config = PdJointController.Config()
        joint: TwinJointHwi.Config = TwinJointHwi.Config()

    class ShoulderServoLoopOut(NamedTuple):
        joint_feedback: ServoState
        servo_command: ServoCommand

    def __call__(self, joint_setpoint: JointState, tick: Header) -> ShoulderServoLoopOut:
        controller = PdJointController(config=self.config.controller)
        hardware_class = HARDWARE[self.config.hardware]
        joint_hw = hardware_class(config=self.config.joint) if hardware_class is TwinJointHwi else hardware_class()
        joint_hw_out = joint_hw(controller.o.servo_command, tick)
        controller_out = controller(joint_setpoint, joint_hw_out.joint_feedback)
        return self.ShoulderServoLoopOut(joint_feedback=joint_hw_out.joint_feedback,
                                         servo_command=controller_out.servo_command)


def step_response(loop: ShoulderServoLoop, target_deg: float, seconds: float = 1.5) -> dict:
    """Inline: send one setpoint, tick for `seconds`; the joint's angle every 0.25 s and when the controller settled."""
    setpoint = JointState(name=(JOINT,), position=[target_deg / DEG])
    out = loop.update(joint_setpoint=setpoint, tick=Header(stamp=0.0))
    angles, settled_at = [], None
    for tick_index in range(1, round(seconds / DT) + 1):
        out = loop.update(tick=Header(stamp=tick_index * DT))
        controller_state = snapshot(loop)["controller"]
        if settled_at is None and controller_state.status == "settled":
            settled_at = tick_index * DT
        if tick_index % round(0.25 / DT) == 0:
            angles.append(float(out.joint_feedback.position[0]) * DEG)
    error_deg = (target_deg / DEG - float(out.joint_feedback.position[0])) * DEG
    return {"angles": angles, "settled_at": settled_at, "error_deg": error_deg, "state": snapshot(loop)}


def main() -> None:
    print("== ShoulderServoLoop: PD + friction feedforward, a 30 deg step on the twin (200 Hz)")
    for label, friction_ff in (("no feedforward", 0.0), ("feedforward 0.12 Nm", 0.12)):
        config = ShoulderServoLoop.Config(controller=PdJointController.Config(friction_ff_nm=friction_ff))
        run = step_response(ShoulderServoLoop(config=config), target_deg=30.0)
        settled = f"settled at {run['settled_at']:.3f} s" if run["settled_at"] else "never settled (friction holds it)"
        print(f"  {label:<20} every 0.25 s: {' '.join(f'{angle:5.1f}' for angle in run['angles'])} deg; "
              f"{settled}; final error {run['error_deg']:+.2f} deg")
    print(f"  what the loop carries (snapshot): {run['state']}")
    print("== the real interface, same wiring")
    try:
        ShoulderServoLoop(hardware="real").update(joint_setpoint=JointState(name=(JOINT,), position=[0.5]),
                                                  tick=Header(stamp=0.0))
    except BackendUnavailable as error:
        print(f"  refused: {error}")


if __name__ == "__main__":
    main()
