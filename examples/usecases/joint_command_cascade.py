"""Cascading joint controllers, ros2_control style but by composition: each tier its own box, rate and process.

Stands for the joint command controller track (`bam_ws/src/dev/joint_command_controller_agent/specs/
joint-command-controller.md`: "ros2_control's cascading controllers are the model"; "The JCC runs it [the JTC] as a
chained sub-controller ... so there is still one writer and the JTC is never rewritten") and robot_controllers'
feed-forward / feedback split (its CONTRACT amendment 3). Here the chain is composition, not nesting (Zach, 2026-12-02:
"KEY idea here is CASCADING controllers ... simple controllers that we can basically stack ontop of each other"):
each tier reads the tier above's output and the arm's feedback, and nothing reaches inside another.

    follow 50 Hz ──joint_trajectory──▶ jtc 100 Hz ──joint_command──▶ joint_command_controller 500 Hz ──servo_command──┐
       (task space)                                                     ▲ feedforward                                 │
                                          gravity_compensation 500 Hz ──┘                                             ▼
    ◀────────────────────────── joint_feedback (to every tier) ─────────── motor 1 kHz ◀──torque── board 1 kHz ◀─────┘
                                                                              └──joint_feedback (lagged)──▶ board

Every box is a mock (examples/usecases/mock.py). The joint-level edges carry robot_msgs types.
"""

from __future__ import annotations

import numpy as np
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.std import Header
from robot_msgs.trajectory import JointTrajectory

import like_keras as lk
from examples.usecases.mock import Mock

JOINTS = ("j1", "j2", "j3")


def make_servo_state(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random() for _ in JOINTS]),
                      velocity=np.zeros(len(JOINTS)), seq=box.steps, header=Header(stamp=box.now()))


def make_servo_command(box: Mock) -> ServoCommand:
    return ServoCommand(name=JOINTS, position=np.array([box.rng.random() for _ in JOINTS]),
                        header=Header(stamp=box.now()))


def make_feedforward(box: Mock) -> ServoCommand:
    """Gravity torque only: no position, the effort as feed-forward."""
    return ServoCommand(name=JOINTS, position=np.full(len(JOINTS), np.nan), feedforward_effort=np.array([box.rng.random() for _ in JOINTS]),
                        header=Header(stamp=box.now()))


def make_joint_trajectory(box: Mock) -> JointTrajectory:
    return JointTrajectory(t=np.linspace(0.0, 0.2, 11), joint_names=JOINTS,
                           positions=np.zeros((11, len(JOINTS))) + box.rng.random(), header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class Follow(Mock):
    """Task-space follower: a short joint trajectory every step toward a moving target (IK inside)."""

    joint_feedback = lk.In(ServoState, stale=0.1)
    joint_trajectory = lk.Out(JointTrajectory)
    make = {"joint_trajectory": make_joint_trajectory}


class JointTrajectoryController(Mock):
    """Blends to the newest trajectory and samples it every step."""

    joint_trajectory = lk.In(JointTrajectory)
    joint_feedback = lk.In(ServoState, stale=0.05)
    joint_command = lk.Out(ServoCommand)
    make = {"joint_command": make_servo_command}


class GravityCompensation(Mock):
    """Feed-forward from the arm's pose."""

    joint_feedback = lk.In(ServoState, stale=0.02)
    feedforward = lk.Out(ServoCommand)
    make = {"feedforward": make_feedforward}


class JointCommandController(Mock):
    """The one writer per joint: arbitrates commands, adds the feed-forward, checks feedback (done / failed)."""

    joint_command = lk.In(ServoCommand, stale=0.05)
    feedforward = lk.In(ServoCommand, stale=0.02)
    joint_feedback = lk.In(ServoState, stale=0.02)
    servo_command = lk.Out(ServoCommand)
    make = {"servo_command": make_servo_command}


class Board(Mock):
    """The moteus board's position loop."""

    servo_command = lk.In(ServoCommand, stale=0.01)
    joint_feedback = lk.In(ServoState, lagged=True)  # this tick's torque acts on the motor at the next tick
    torque = lk.Out(ServoCommand)
    make = {"torque": make_servo_command}


class Motor(Mock):
    torque = lk.In(ServoCommand)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": make_servo_state}


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("joint_command_cascade") as s:
        follow, jtc, gravity_compensation = Follow(), JointTrajectoryController(), GravityCompensation()
        joint_command_controller, board, motor = JointCommandController(), Board(), Motor()

        follow_out = follow(motor.o.joint_feedback)
        jtc_out = jtc(follow_out.joint_trajectory, motor.o.joint_feedback)
        gravity_compensation_out = gravity_compensation(motor.o.joint_feedback)
        joint_command_controller_out = joint_command_controller(jtc_out.joint_command,
                                                                gravity_compensation_out.feedforward,
                                                                motor.o.joint_feedback)
        board_out = board(joint_command_controller_out.servo_command, motor.o.joint_feedback)
        motor(board_out.torque)
    return s


# ---------------------------------------------------------------- the placement: one process per tier


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.follow, process="follow", hz=50)
    dep.place(cell.jtc, process="jtc", hz=100)
    dep.place(cell.gravity_compensation, process="gravity", hz=500)
    dep.place(cell.joint_command_controller, process="jcc", hz=500)
    dep.place(cell.board, cell.motor, process="board", hz=1000)
