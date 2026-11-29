"""Teleop: a gamepad drives a two-joint planar arm's tool in Cartesian velocity, on the twin.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.teleop_joystick_arm

`TeleopPlanarArm(lk.System)`: the gamepad's interface sends `tool_velocity` (a robot_msgs Twist, the stick deflection
scaled to m/s), `CartesianTeleop` turns it into joint setpoints through the arm's Jacobian, and the arm's interface
closes the loop with `joint_feedback`. Both interfaces are slots, each filled whole by `hardware="twin"` or `"real"`.
`CartesianTeleop` holds at a reach limit and says so in its State's status.

STAND-IN: the gamepad's scripted sticks and the arm twin (a first-order servo lag per joint), labelled at each.
"""

from __future__ import annotations

import dataclasses
import math
from typing import NamedTuple

from robot_msgs.control import BackendUnavailable, ServoCommand, ServoState
from robot_msgs.geometry import Twist, Vector3
from robot_msgs.std import Header

import like_keras as lk
from like_keras.system import snapshot

JOINTS = ("shoulder", "elbow")
DT = 0.02  # s per tick: 50 Hz, a gamepad's rate
UPPER_ARM_M, FOREARM_M = 0.30, 0.25


def tool_position(shoulder_rad: float, elbow_rad: float) -> tuple[float, float]:
    """Forward kinematics of the two-link planar arm: the tool's x, y in metres."""
    return (UPPER_ARM_M * math.cos(shoulder_rad) + FOREARM_M * math.cos(shoulder_rad + elbow_rad),
            UPPER_ARM_M * math.sin(shoulder_rad) + FOREARM_M * math.sin(shoulder_rad + elbow_rad))


# ---------------------------------------------------------------- the gamepad's interface: twin or real


class TwinGamepadHwi(lk.Component):
    """STAND-IN sticks: a scripted push (right, then up, then right into the reach limit), as a person would."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        max_tool_speed_m_s: float = 0.15
        deadzone: float = 0.08  # stick deflection below this is read as zero

    @dataclasses.dataclass
    class State:
        ticks: int = 0

    class VelocityOut(NamedTuple):
        tool_velocity: Twist

    def on_tick(self, tick: Header) -> VelocityOut:
        seconds = self.state.ticks * DT
        self.state.ticks += 1
        stick_x, stick_y = (1.0, 0.05) if seconds < 1.0 else (0.0, 1.0) if seconds < 2.0 else (1.0, 0.0)
        speed = self.config.max_tool_speed_m_s
        x, y = (0.0 if abs(axis) < self.config.deadzone else axis * speed for axis in (stick_x, stick_y))
        return self.VelocityOut(tool_velocity=Twist(linear=Vector3(x=x, y=y)))


class RealGamepadHwi(lk.Component):
    """The gamepad over evdev. Refuses: this example opens no device."""

    def activate(self) -> None:
        raise BackendUnavailable("the gamepad is real (/dev/input): this example opens no device. Fix: hardware='twin'")

    class VelocityOut(NamedTuple):
        tool_velocity: Twist

    def on_tick(self, tick: Header) -> VelocityOut:
        raise BackendUnavailable("never reached: activate refused")


# ---------------------------------------------------------------- the arm's interface: twin or real


class TwinPlanarArmHwi(lk.Component):
    """STAND-IN arm twin: each joint follows its setpoint with a first-order servo lag."""

    servo_command = lk.In(ServoCommand, lagged=True)  # WHY lagged: the teleop -> arm -> teleop loop on one thread

    @dataclasses.dataclass(frozen=True)
    class Config:
        servo_lag_s: float = 0.05

    @dataclasses.dataclass
    class State:
        positions_rad: tuple[float, float] = (0.3, 2.0)
        setpoints_rad: tuple[float, float] = (0.3, 2.0)

    def on_servo_command(self, servo_command: ServoCommand) -> None:
        self.state.setpoints_rad = tuple(float(value) for value in servo_command.position)

    class FeedbackOut(NamedTuple):
        joint_feedback: ServoState

    def on_tick(self, tick: Header) -> FeedbackOut:
        blend = DT / (self.config.servo_lag_s + DT)
        self.state.positions_rad = tuple(position + blend * (setpoint - position) for position, setpoint
                                         in zip(self.state.positions_rad, self.state.setpoints_rad))
        return self.FeedbackOut(joint_feedback=ServoState(name=JOINTS, position=list(self.state.positions_rad),
                                                          header=Header(stamp=tick.stamp)))


class RealPlanarArmHwi(lk.Component):
    servo_command = lk.In(ServoCommand, lagged=True)

    def activate(self) -> None:
        raise BackendUnavailable("the arm is real: this example opens no device. Fix: hardware='twin'")

    def on_servo_command(self, servo_command: ServoCommand) -> None:
        raise BackendUnavailable("never reached: activate refused")

    class FeedbackOut(NamedTuple):
        joint_feedback: ServoState

    def on_tick(self, tick: Header) -> FeedbackOut:
        raise BackendUnavailable("never reached: activate refused")


HARDWARE = {"twin": (TwinGamepadHwi, TwinPlanarArmHwi), "real": (RealGamepadHwi, RealPlanarArmHwi)}


# ---------------------------------------------------------------- the teleop itself


class CartesianTeleop(lk.Component):
    """Tool velocity -> joint setpoints, by the inverse of the arm's 2x2 Jacobian at the measured joints."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        max_joint_speed_rad_s: float = 1.5
        min_elbow_rad: float = 0.15  # stay this far from the straight-arm singularity

    @dataclasses.dataclass
    class State:
        tool_velocity: tuple[float, float] = (0.0, 0.0)
        setpoints_rad: tuple[float, float] | None = None  # integrated from here, not from the lagging feedback
        status: str = "holding"  # holding | moving | at_reach_limit

    def on_tool_velocity(self, tool_velocity: Twist) -> None:
        self.state.tool_velocity = (tool_velocity.linear.x, tool_velocity.linear.y)

    class CommandOut(NamedTuple):
        servo_command: ServoCommand

    def on_joint_feedback(self, joint_feedback: ServoState) -> CommandOut:
        if self.state.setpoints_rad is None:
            self.state.setpoints_rad = tuple(float(value) for value in joint_feedback.position)
        shoulder, elbow = self.state.setpoints_rad
        speed_x, speed_y = self.state.tool_velocity
        jacobian = ((-UPPER_ARM_M * math.sin(shoulder) - FOREARM_M * math.sin(shoulder + elbow),
                     -FOREARM_M * math.sin(shoulder + elbow)),
                    (UPPER_ARM_M * math.cos(shoulder) + FOREARM_M * math.cos(shoulder + elbow),
                     FOREARM_M * math.cos(shoulder + elbow)))
        determinant = jacobian[0][0] * jacobian[1][1] - jacobian[0][1] * jacobian[1][0]
        shoulder_speed = (jacobian[1][1] * speed_x - jacobian[0][1] * speed_y) / determinant
        elbow_speed = (-jacobian[1][0] * speed_x + jacobian[0][0] * speed_y) / determinant
        largest = max(abs(shoulder_speed), abs(elbow_speed), 1e-9)
        scale = min(1.0, self.config.max_joint_speed_rad_s / largest)
        next_elbow = elbow + elbow_speed * scale * DT
        if next_elbow < self.config.min_elbow_rad:  # WHY hold, not clamp one joint: the tool would curve sideways
            self.state.status = "at_reach_limit"
        else:
            self.state.status = "moving" if (speed_x or speed_y) else "holding"
            self.state.setpoints_rad = (shoulder + shoulder_speed * scale * DT, next_elbow)
        return self.CommandOut(servo_command=ServoCommand(name=JOINTS, position=list(self.state.setpoints_rad)))


class TeleopPlanarArm(lk.System):
    """A gamepad, the teleop and a two-joint arm. Takes the clock; gives the tool's joints and the teleop's command."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"

    class TeleopPlanarArmOut(NamedTuple):
        joint_feedback: ServoState
        servo_command: ServoCommand

    def __call__(self, tick: Header) -> TeleopPlanarArmOut:
        gamepad_class, arm_class = HARDWARE[self.config.hardware]
        gamepad_hw, teleop, arm_hw = gamepad_class(), CartesianTeleop(), arm_class()
        gamepad_hw_out = gamepad_hw(tick)
        arm_hw_out = arm_hw(teleop.o.servo_command, tick)
        teleop_out = teleop(gamepad_hw_out.tool_velocity, arm_hw_out.joint_feedback)
        return self.TeleopPlanarArmOut(joint_feedback=arm_hw_out.joint_feedback, servo_command=teleop_out.servo_command)


def main() -> None:
    print("== TeleopPlanarArm on the twin: right 1 s, up 1 s, right into the reach limit (50 Hz)")
    arm = TeleopPlanarArm()
    for tick_index in range(1, 151):
        out = arm.update(tick=Header(stamp=tick_index * DT))
        if tick_index % 25 == 0:
            x, y = tool_position(*(float(value) for value in out.joint_feedback.position))
            teleop_state = snapshot(arm)["teleop"]
            print(f"  t={tick_index * DT:3.1f} s  tool ({x:.3f}, {y:.3f}) m  teleop {teleop_state.status}")
    print("== the real interfaces, same wiring")
    try:
        TeleopPlanarArm(hardware="real").update(tick=Header(stamp=0.0))
    except BackendUnavailable as error:
        print(f"  refused: {error}")


if __name__ == "__main__":
    main()
