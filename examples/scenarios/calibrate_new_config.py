"""calibrate(): run inline, fit, get a NEW Config, and print the same graph as a dora dataflow.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.calibrate_new_config

On the shoulder servo loop of pd_joint_servo.py. The joint's friction is unknown; the controller's friction
feedforward should match it. `calibrate()` is three plain steps, none a method on the System:

1. **Run** the excitation inline on the interface under test (`loop.update(...)`), recording `joint_feedback`.
2. **Fit**: a pure function that replays twins with candidate frictions and keeps the one whose replay matches the
   recording best (golden section). It runs twins, never the robot.
3. **Return a new Config**: `dataclasses.replace(config, ...)`; the old one is untouched. Save it, load it next run.

Then the calibrated loop is printed as the dora dataflow it places as (CONTRACT §9.2): the same graph, no new wiring.
WHY this shape (Zach, 2026-11-29, on the top-level round: "love this, and in implementation that is like exactly the
type of thing we may want to do").

SIM ONLY: the interface under test is a STAND-IN twin whose friction (0.30 Nm) the fit is not told; on the rig the
same run goes through RealJointHwi.
"""

from __future__ import annotations

import dataclasses
import math
import pathlib
import tempfile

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
from like_keras.system import leaves_of

HIDDEN_FRICTION_NM = 0.30  # the interface under test's: the fit never reads it
EXCITATION_DEG = (20.0, -10.0, 35.0, 0.0)  # setpoints, held 0.4 s each


def excite(config: ShoulderServoLoop.Config) -> list[float]:
    """The excitation run, inline: each setpoint held 0.4 s; the joint's angle at every tick."""
    loop, angles = ShoulderServoLoop(config=config), []
    loop.update(tick=Header(stamp=0.0))
    for index, target_deg in enumerate(EXCITATION_DEG):
        loop.update(joint_setpoint=JointState(name=(JOINT,), position=[target_deg / DEG]),
                    tick=Header(stamp=(index * 80 + 1) * DT))
        for tick_index in range(index * 80 + 2, (index + 1) * 80 + 1):
            out = loop.update(tick=Header(stamp=tick_index * DT))
            angles.append(float(out.joint_feedback.position[0]))
    return angles


def fit_friction(config: ShoulderServoLoop.Config, recorded: list[float]) -> float:
    """Pure: the friction whose twin replay of the same excitation is closest to the recording."""

    def mismatch(friction_nm: float) -> float:
        replay = excite(dataclasses.replace(config, joint=dataclasses.replace(config.joint, friction_nm=friction_nm)))
        return sum((a - b) ** 2 for a, b in zip(replay, recorded))

    low, high = 0.0, 1.0
    ratio = (math.sqrt(5.0) - 1.0) / 2.0
    left, right = high - ratio * (high - low), low + ratio * (high - low)
    left_cost, right_cost = mismatch(left), mismatch(right)
    while high - low > 0.002:
        if left_cost < right_cost:
            high, right, right_cost = right, left, left_cost
            left = high - ratio * (high - low)
            left_cost = mismatch(left)
        else:
            low, left, left_cost = left, right, right_cost
            right = low + ratio * (high - low)
            right_cost = mismatch(right)
    return round((low + high) / 2, 3)


def calibrate(config: ShoulderServoLoop.Config, under_test: ShoulderServoLoop.Config) -> ShoulderServoLoop.Config:
    recorded = excite(under_test)  # 1. run (on the rig: the real interface)
    friction_nm = fit_friction(config, recorded)  # 2. fit, on twins only
    return dataclasses.replace(  # 3. a new config: the twin's friction AND the controller's feedforward
        config, joint=dataclasses.replace(config.joint, friction_nm=friction_nm),
        controller=dataclasses.replace(config.controller, friction_ff_nm=friction_nm))


class ServoClock(lk.Component):
    """Placed, this writes the loop's `tick` (dora's timer would do it too)."""

    tick = lk.Out(Header)

    @dataclasses.dataclass
    class State:
        ticks: int = 0

    def forward(self):
        self.state.ticks += 1
        return Header(stamp=self.state.ticks * DT)


class StepSetpoint(lk.Component):
    """Placed, this sends one 30 deg setpoint on its first step."""

    joint_setpoint = lk.Out(JointState)

    @dataclasses.dataclass
    class State:
        sent: bool = False

    def forward(self):
        if self.state.sent:
            return None
        self.state.sent = True
        return JointState(name=(JOINT,), position=[30.0 / DEG])


def dora_dataflow(config: ShoulderServoLoop.Config) -> list[str]:
    """The calibrated loop under a bench, placed for dora: the commander in one process, the servo loop at 200 Hz in
    another. Returns the dataflow's nodes as lines (what `dataflow.yml` holds), without starting dora."""
    try:
        from like_keras.backends import dora
        from like_keras.backends.dora import emit
    except ImportError as missing:  # WHY not fatal: dora is an extra; the lean core runs everything above without it
        return [f"(skipped: the dora extra is not installed: {missing})"]

    with lk.System("servo_bench") as bench:
        clock, setpoints, loop = ServoClock(), StepSetpoint(), ShoulderServoLoop(config=config)
        loop(setpoints.o.joint_setpoint, clock.o.tick)
    deployment = lk.Deployment(bench, backend=dora)
    deployment.place(clock, setpoints, process="commander", hz=1 / DT)
    deployment.place(*leaves_of(loop), process="servo", hz=1 / DT)
    document = emit.plan_document(deployment._plan(), None, pathlib.Path(tempfile.mkdtemp()))
    lines = []
    for name, node in document["nodes"].items():
        inputs = ", ".join(f"{port} <- {spec['source']}" for port, spec in node["inputs"].items()) or "none"
        lines.append(f"node {name}: outputs [{', '.join(node['outputs'])}]; inputs [{inputs}]")
    parameters = document["nodes"]["servo"].get("groups", [{}])[0]
    lines.append(f"servo group: {parameters.get('hz')} Hz, order {parameters.get('order')}")
    return lines


def main() -> None:
    nominal = ShoulderServoLoop.Config(controller=PdJointController.Config(friction_ff_nm=0.12))
    under_test = dataclasses.replace(nominal, joint=TwinJointHwi.Config(friction_nm=HIDDEN_FRICTION_NM))
    print(f"== 1. inline: the 30 deg step on the interface under test, nominal config "
          f"(friction feedforward {nominal.controller.friction_ff_nm} Nm)")
    before = step_response(ShoulderServoLoop(config=under_test), 30.0)
    print(f"  final error {before['error_deg']:+.2f} deg; settled: {before['settled_at'] is not None}")
    print("== 2. calibrate(): excite inline, fit on twins, return a new Config")
    fitted = calibrate(nominal, under_test)
    print(f"  fitted friction {fitted.joint.friction_nm} Nm (hidden {HIDDEN_FRICTION_NM}); "
          f"the nominal config is untouched: its joint friction is still {nominal.joint.friction_nm} Nm")
    print(f"  new config: {fitted}")
    after_config = dataclasses.replace(under_test, controller=fitted.controller)
    after = step_response(ShoulderServoLoop(config=after_config), 30.0)
    print(f"  the same step with the new controller config: final error {after['error_deg']:+.2f} deg; "
          f"settled at {after['settled_at']} s")
    print("== 3. the same graph as a dora 0.5 dataflow (emitted, not started)")
    for line in dora_dataflow(fitted):
        print(f"  {line}")


if __name__ == "__main__":
    main()
