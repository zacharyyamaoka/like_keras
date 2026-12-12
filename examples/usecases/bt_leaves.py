"""The pick loop as a behaviour tree whose leaves are components: an executor ticks, each leaf runs where it is placed.

Stands for robot_bt (`/home/bam/robot_behaviour_tree/src/robot_behaviour_tree/lk/system.py`): a `BtExecutor`, one `LeafComponent` per leaf
(each wired `request` from the executor and `status` back to it) and a joint controller the acting leaves drive, every
component its own process. The leaves here are Zach's pick loop (Daily Note 2026-12-02: "Get Grasp / Plan Grasp Motion /
Execute Grasp Motion"), and the tree's data flows leaf to leaf beside the request/status lines ("now we can wire
together with ports, you can do dataflow within a behaviour tree. but now we also layer on the conditional logic").

Zach, 2026-12-02: "you can always basically put any given subtree as a leaf it self, that executes on a fastering
ticking behaviour tree" and "We want to be able to seamless run thoose leafs within the same process OR async on another
thing". So `execute_and_monitor` is a sub-tree ticking at 200 Hz under a 20 Hz tree, and `plan_grasp_motion` is a slow
leaf (50 ms) that steps once per request, in its own process.

                    ┌──get_grasp_request──▶ get_grasp (per request, 10 ms) ──grasp──┐
    bt 20 Hz ───────┼──plan_grasp_motion_request──▶ plan_grasp_motion (per request, 50 ms) ◀┘
      ▲   ▲   ▲     └──execute_and_monitor_request──▶ execute_and_monitor 200 Hz ◀──plan──┘
      │   │   └──────────── status ◀──────────────────────────┘  │ trajectory   ▲ joint_feedback
      │   └──────────────── status ◀── plan_grasp_motion          ▼              │
      └──────────────────── status ◀── get_grasp          joint_controller 100 Hz ┘

Every box is a mock (examples/usecases/mock.py): this file is the wiring and the placement.
"""

from __future__ import annotations

import dataclasses

import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header
from robot_msgs.trajectory import JointTrajectory

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("bt_leaves_msgs", version="0.1"))
JOINTS = ("j1", "j2")


@msgs.message("bt_leaves/Request")
@dataclasses.dataclass(frozen=True)
class Request:
    """One tick of the tree reaching a leaf: run (or halt) this leaf."""

    stamp: float
    tick: int
    run: bool


@msgs.message("bt_leaves/Status")
@dataclasses.dataclass(frozen=True)
class Status:
    """A leaf's answer: running, success or failure, for the tick it answers."""

    stamp: float
    tick: int
    status: str


@msgs.message("bt_leaves/Grasp")
@dataclasses.dataclass(frozen=True)
class Grasp:
    stamp: float
    xy: tuple[float, ...]
    quality: float


def servo_state(box: Mock) -> ServoState:
    return ServoState(name=JOINTS, position=np.array([box.rng.random(), box.rng.random()]),
                      velocity=np.zeros(2), seq=box.steps, header=Header(stamp=box.now()))


def joint_trajectory(box: Mock) -> JointTrajectory:
    return JointTrajectory(t=np.linspace(0.0, 0.5, 26), joint_names=JOINTS,
                           positions=np.zeros((26, 2)) + box.rng.random(), header=Header(stamp=box.now()))


# ---------------------------------------------------------------- the boxes: ports only


class BtExecutor(Mock):
    """Ticks the tree: each tick sends a request to every leaf it visits and reads every leaf's last status."""

    get_grasp_status = lk.In(Status)
    plan_grasp_motion_status = lk.In(Status)
    execute_and_monitor_status = lk.In(Status)
    get_grasp_request = lk.Out(Request)
    plan_grasp_motion_request = lk.Out(Request)
    execute_and_monitor_request = lk.Out(Request)


class GetGrasp(Mock):
    """Leaf: photo -> detections -> pick one grasp."""

    request = lk.In(Request, queue=1)  # one step per tick that reached it; a tick it could not answer is dropped
    status = lk.Out(Status)
    grasp = lk.Out(Grasp)


class PlanGraspMotion(Mock):
    """Leaf: waypoints above and at the grasp -> a JointTrajectory (or PlanFailed)."""

    request = lk.In(Request, queue=1)
    grasp = lk.In(Grasp, stale=0.5)
    joint_feedback = lk.In(ServoState, stale=0.1)  # plans from where the arm is
    status = lk.Out(Status)
    plan = lk.Out(JointTrajectory)
    make = {"plan": joint_trajectory}


class ExecuteAndMonitor(Mock):
    """A sub-tree as a leaf, ticking faster than its parent: send the plan to the joint controller, then in parallel
    check grasp_missed / grasp_slipped, with a fallback to a retry trajectory."""

    request = lk.In(Request)  # latest: the sub-tree keeps ticking on the last thing its parent asked
    plan = lk.In(JointTrajectory)
    joint_feedback = lk.In(ServoState, stale=0.05)
    status = lk.Out(Status)
    trajectory = lk.Out(JointTrajectory)
    make = {"trajectory": joint_trajectory}


class JointController(Mock):
    """Follows the newest trajectory; the arm's feedback comes out of it (robot_bt's MockJointController)."""

    trajectory = lk.In(JointTrajectory)
    joint_feedback = lk.Out(ServoState)
    make = {"joint_feedback": servo_state}


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("bt_leaves") as s:
        bt = BtExecutor()
        get_grasp, plan_grasp_motion = GetGrasp(work_s=0.010), PlanGraspMotion(work_s=0.050)
        execute_and_monitor, joint_controller = ExecuteAndMonitor(), JointController()

        get_grasp_out = get_grasp(request=bt.o.get_grasp_request)
        plan_grasp_motion_out = plan_grasp_motion(get_grasp_out.grasp, joint_controller.o.joint_feedback,
                                                  request=bt.o.plan_grasp_motion_request)
        execute_and_monitor_out = execute_and_monitor(plan_grasp_motion_out.plan, joint_controller.o.joint_feedback,
                                                      request=bt.o.execute_and_monitor_request)
        joint_controller(execute_and_monitor_out.trajectory)
        bt(get_grasp_status=get_grasp_out.status,
           plan_grasp_motion_status=plan_grasp_motion_out.status,
           execute_and_monitor_status=execute_and_monitor_out.status)
    return s


# ---------------------------------------------------------------- the placement: every component its own process


def place(dep: lk.Deployment, cell: lk.System) -> None:
    dep.place(cell.bt, process="bt", hz=20)
    dep.place(cell.get_grasp, process="leaf-get_grasp")  # rate-less: one step per request
    dep.place(cell.plan_grasp_motion, process="leaf-plan_grasp_motion")  # rate-less, 50 ms per request
    dep.place(cell.execute_and_monitor, process="leaf-execute_and_monitor", hz=200)  # the faster-ticking sub-tree
    dep.place(cell.joint_controller, process="joint-controller", hz=100)
