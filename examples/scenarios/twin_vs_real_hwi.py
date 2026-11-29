"""Twin vs real: swap the whole hardware interface by binding, with zero wiring change; and for a comparison, wire
to TWO interfaces side by side.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.twin_vs_real_hwi

Three things, on the shoulder servo loop of pd_joint_servo.py:

1. **One interface, swapped whole.** `ShoulderServoLoop(hardware="twin" | "real")` flattens to the same graph
   (same fingerprint); only the class in the interface's slot changes. WHY whole (Zach, 2026-11-29: "You should be
   able to switch the backend implementation without changing wiring at all. So you wire to the hardware
   interface!"): a twin part beside a real one in one interface would not see the live robot.
2. **Carry-over across a swap.** The controller's State is snapshotted on one interface and restored into a loop on
   another; resources are opened anew, the state goes on.
3. **A comparison wires two interfaces.** `ShadowTwinBench(lk.System)` sends the controller's one command to the
   interface under control AND to a shadow twin, and a `TrackingComparator` reads both feedbacks. WHY two (Zach,
   2026-11-29: "if you have a system where you want to do such comparisons than you can wire to two hardware
   interfaces"): neither interface changes, and nothing downstream of a normal loop pays for it.

SIM ONLY: the interface "under control" in (3) is a STAND-IN truth twin (hidden extra friction), since this file
opens no device; on the rig it is RealJointHwi, the same slot.
"""

from __future__ import annotations

import dataclasses
import hashlib
from typing import NamedTuple

from robot_msgs.control import ServoState
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

import like_keras as lk
from examples.scenarios.pd_joint_servo import (
    DEG,
    DT,
    JOINT,
    PdJointController,
    ShoulderServoLoop,
    TwinJointHwi,
    step_response,
)
from like_keras.system import graph, path, restore, snapshot


def fingerprint(system: lk.System) -> str:
    """The flattened graph, by leaf path and port: what twin and real must share."""
    found = graph(system)
    edges = sorted(f"{path(edge.src)}.{edge.src_port}->{path(edge.dst)}.{edge.dst_port}" for edge in found.edges)
    return hashlib.sha256("\n".join(sorted(path(leaf) for leaf in found.leaves) + edges).encode()).hexdigest()[:10]


class TrackingComparator(lk.Component):
    """The gap between the interface under control and the shadow twin, joint by joint; the worst gap is State."""

    @dataclasses.dataclass
    class State:
        twin_position_rad: float = 0.0
        worst_gap_rad: float = 0.0
        compared: int = 0

    def on_twin_feedback(self, twin_feedback: ServoState) -> None:
        self.state.twin_position_rad = float(twin_feedback.position[0])

    class GapOut(NamedTuple):
        tracking_gap: JointState

    def on_real_feedback(self, real_feedback: ServoState) -> GapOut:
        gap = float(real_feedback.position[0]) - self.state.twin_position_rad
        self.state.worst_gap_rad = max(self.state.worst_gap_rad, abs(gap))
        self.state.compared += 1
        return self.GapOut(tracking_gap=JointState(name=(JOINT,), position=[gap]))


class ShadowTwinBench(lk.System):
    """A servo loop on one interface with a shadow twin beside it: one command, two interfaces, one comparison."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        # WHY a Config instance as a default is safe here: a frozen Config is a value, never changed in place
        controller: PdJointController.Config = PdJointController.Config(friction_ff_nm=0.12)  # noqa: RUF009
        twin: TwinJointHwi.Config = TwinJointHwi.Config()  # noqa: RUF009
        under_control: TwinJointHwi.Config = TwinJointHwi.Config(friction_nm=0.30)  # noqa: RUF009  STAND-IN: real

    class ShadowTwinBenchOut(NamedTuple):
        real_feedback: ServoState
        tracking_gap: JointState

    def __call__(self, joint_setpoint: JointState, tick: Header) -> ShadowTwinBenchOut:
        controller, comparator = PdJointController(config=self.config.controller), TrackingComparator()
        real_hw, twin_hw = TwinJointHwi(config=self.config.under_control), TwinJointHwi(config=self.config.twin)
        command = controller.o.servo_command
        real_hw_out = real_hw(command, tick)  # the loop closes on this interface only
        twin_hw_out = twin_hw(command, tick)  # the shadow: the same command, open loop
        controller(joint_setpoint, real_hw_out.joint_feedback)
        comparator_out = comparator(real_feedback=real_hw_out.joint_feedback, twin_feedback=twin_hw_out.joint_feedback)
        return self.ShadowTwinBenchOut(real_feedback=real_hw_out.joint_feedback, tracking_gap=comparator_out.tracking_gap)


def main() -> None:
    print("== 1. one interface, swapped whole: the wiring is the same graph")
    for hardware in ("twin", "real"):
        loop = ShoulderServoLoop(hardware=hardware)
        slot = next(leaf for leaf in graph(loop).leaves if path(leaf).endswith("joint_hw"))
        print(f"  hardware={hardware:<5} joint_hw={type(slot).__name__:<13} {len(graph(loop).leaves)} leaves, "
              f"{len(graph(loop).edges)} edges, fingerprint {fingerprint(loop)}")

    print("== 2. carry-over: the controller's state moves to a loop on another interface")
    first = ShoulderServoLoop(controller=PdJointController.Config(friction_ff_nm=0.12))
    setpoint = JointState(name=(JOINT,), position=[30.0 / DEG])
    first.update(joint_setpoint=setpoint, tick=Header(stamp=0.0))
    for tick_index in range(1, 41):
        first.update(tick=Header(stamp=tick_index * DT))
    carried = snapshot(first)
    print(f"  snapshot at 0.20 s: controller {carried['controller'].status}, "
          f"error {carried['controller'].error_rad * DEG:.2f} deg; joint at "
          f"{carried['joint_hw'].position_rad * DEG:.2f} deg")
    second = ShoulderServoLoop(controller=PdJointController.Config(friction_ff_nm=0.12),
                               joint=TwinJointHwi.Config(friction_nm=0.12, damping_nm_s=0.06))  # another interface
    restore(second, carried)
    for tick_index in range(41, 301):
        out = second.update(tick=Header(stamp=tick_index * DT))
    print(f"  restored and run to 1.5 s: controller {snapshot(second)['controller'].status}, joint at "
          f"{float(out.joint_feedback.position[0]) * DEG:.2f} deg (no new setpoint was sent: the target was carried)")

    print("== 3. a comparison wires two interfaces: one command, the loop's interface and a shadow twin")
    bench = ShadowTwinBench()
    bench.update(joint_setpoint=setpoint, tick=Header(stamp=0.0))
    gaps = []
    for tick_index in range(1, 301):
        out = bench.update(tick=Header(stamp=tick_index * DT))
        if tick_index % 60 == 0:
            gaps.append(float(out.tracking_gap.position[0]) * DEG)
    comparator = snapshot(bench)["comparator"]
    print(f"  gap every 0.3 s: {' '.join(f'{gap:+.2f}' for gap in gaps)} deg; worst "
          f"{comparator.worst_gap_rad * DEG:.2f} deg over {comparator.compared} ticks")
    print(f"  the plain loop alone, for reference: final error "
          f"{step_response(ShoulderServoLoop(controller=PdJointController.Config(friction_ff_nm=0.12)), 30.0)['error_deg']:+.2f} deg")


if __name__ == "__main__":
    main()
