"""Live updates, tier by tier, on a shoulder servo that never stops stepping (CONTRACT §15 A56).

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.live_update_tiers

The pd_joint_servo loop runs for real time at 200 Hz on the twin, and while it runs:
- T0 `set_config`: new gains (stiffer, with a friction feedforward). The joint pushes through the friction it was
  stuck on.
- T1 `set_state`: the twin is restarted from a chosen state (the joint at 10 degrees, at rest), as a "what if it
  were knocked" check. The controller pulls it back.
- T2 `live.replace`: the controller node is swapped for a different class with the same ports. Its State renamed a
  field (`error_rad` -> `position_error_rad`), and the migration copies it and reports what kept its default.
- T3 `live.add` + `live.connect`: a monitor joins in a group of its own at 50 Hz, reading the joint's feedback.
Then the setpoint moves to 45 degrees through the new controller. The transcript shows the tick count rising
through every change, the longest gap between two ticks, and the joint angle.

Zach, Daily Note 2026-11-29: "components are purely functional with state injection — means you can restart the
system at any given state, you have complete control."

Real vs stand-in: ServoCommand / ServoState / JointState / Header are robot_msgs; the twin, the controller and its V2
are this file's stand-ins (pd_joint_servo's twin and controller, reused). Sim only: no device is opened.
"""

from __future__ import annotations

import dataclasses
import math
import time
from typing import NamedTuple

from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

import like_keras as lk
from examples.scenarios.pd_joint_servo import DEG, DT, JOINT, PdJointController, TwinJointHwi
from like_keras.config import live
from like_keras.system import get_config, get_state, set_config, set_state

HZ = 1.0 / DT  # 200 Hz, the twin's own step


class Metronome(lk.Component):
    """The servo loop's tick: one Header per step. It also measures the longest wall-clock gap between two of its
    steps, which is what "the robot never stopped" means here."""

    tick = lk.Out(Header)

    @dataclasses.dataclass
    class State:
        ticks: int = 0
        last_step_s: float = 0.0  # monotonic
        longest_gap_s: float = 0.0

    def forward(self):
        state, now = self.state, time.monotonic()
        if state.ticks:
            state.longest_gap_s = max(state.longest_gap_s, now - state.last_step_s)
        state.ticks, state.last_step_s = state.ticks + 1, now
        return Header(stamp=state.ticks * DT)


class SetpointSchedule(lk.Component):
    """Sends the joint setpoint when it changes (a set_config moves it). WHY only on a change: the controller treats
    a setpoint as a new move, so the setpoint it holds lives in its State, and a replace must carry it over."""

    joint_setpoint = lk.Out(JointState)

    @dataclasses.dataclass(frozen=True)
    class Config:
        target_deg: float = live(30.0)  # A80: read each step, so it is swapped in live

    @dataclasses.dataclass
    class State:
        sent_deg: float = math.nan

    def forward(self):
        if self.state.sent_deg == self.config.target_deg:
            return None
        self.state.sent_deg = self.config.target_deg
        return JointState(name=(JOINT,), position=[self.config.target_deg / DEG])


class PdffJointControllerV2(lk.Component):
    """Tier 2's new node: PD + friction feedforward, its feedforward faded in over the last degree instead of
    switched (no chatter at the setpoint), and a filtered velocity. Same ports as PdJointController; its State
    calls the error `position_error_rad` and adds `filtered_velocity_rad_s`."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        stiffness_nm_rad: float = 8.0
        damping_nm_s_rad: float = 0.6
        friction_ff_nm: float = 0.12
        fade_rad: float = 1.0 / DEG
        velocity_filter: float = 0.3  # first-order low-pass weight per tick

    @dataclasses.dataclass
    class State:
        setpoint_rad: float = 0.0
        position_error_rad: float = 0.0
        status: str = "idle"
        moving_ticks: int = 0
        filtered_velocity_rad_s: float = 0.0

    def on_joint_setpoint(self, joint_setpoint: JointState) -> None:
        self.state.setpoint_rad = float(joint_setpoint.position[0])
        self.state.status, self.state.moving_ticks = "moving", 0

    class CommandOut(NamedTuple):
        servo_command: ServoCommand

    def on_joint_feedback(self, joint_feedback: ServoState) -> CommandOut:
        config, state = self.config, self.state
        position, velocity = float(joint_feedback.position[0]), float(joint_feedback.velocity[0])
        state.filtered_velocity_rad_s += config.velocity_filter * (velocity - state.filtered_velocity_rad_s)
        state.position_error_rad = state.setpoint_rad - position
        fade = min(1.0, abs(state.position_error_rad) / config.fade_rad)
        feedforward = math.copysign(config.friction_ff_nm * fade, state.position_error_rad)
        if state.status == "moving":
            state.moving_ticks += 1
            if abs(state.position_error_rad) < 0.25 / DEG and abs(state.filtered_velocity_rad_s) < 0.01:
                state.status = "settled"
        command = ServoCommand(name=(JOINT,), position=[state.setpoint_rad], feedforward_effort=[feedforward],
                               stiffness=[config.stiffness_nm_rad], damping=[config.damping_nm_s_rad])
        return self.CommandOut(servo_command=command)


class JointMonitor(lk.Component):
    """Tier 3's added node: samples the joint's feedback at its own rate."""

    joint_feedback = lk.In(ServoState)

    @dataclasses.dataclass
    class State:
        samples: int = 0
        angle_deg: float = math.nan

    def forward(self, joint_feedback):
        if joint_feedback is not None:
            self.state.samples += 1
            self.state.angle_deg = float(joint_feedback.position[0]) * DEG


def servo_cell() -> tuple[lk.System, dict[str, lk.Component]]:
    """The pd_joint_servo loop with its tick and setpoint inside, so a Deployment can run it on its own."""
    cell = lk.System("servo_cell")
    metronome = cell.add(Metronome(), "metronome")
    setpoint = cell.add(SetpointSchedule(), "setpoint")
    joint_hw = cell.add(TwinJointHwi(), "joint_hw", tick=metronome.tick)
    controller = cell.add(PdJointController(), "controller", joint_setpoint=setpoint.joint_setpoint,
                          joint_feedback=joint_hw.joint_feedback)
    cell.wire(joint_hw, servo_command=controller.servo_command)
    return cell, {"metronome": metronome, "setpoint": setpoint, "joint_hw": joint_hw, "controller": controller}


def run_tiers(phase_s: float = 0.6) -> dict:
    """Run the cell in real time and apply T0-T3 while it runs; returns what each phase ended on."""
    cell, parts = servo_cell()
    deployment = lk.Deployment(cell)
    deployment.place(*parts.values(), hz=HZ)
    phases: list[dict] = []

    def phase_end(label: str, note: str = "") -> None:
        time.sleep(phase_s)
        carried = get_state(cell)  # one consistent cut, read between two steps
        target = get_config(parts["setpoint"]).target_deg
        angle = carried["joint_hw"].position_rad * DEG
        phases.append({"label": label, "note": note, "ticks": carried["metronome"].ticks, "angle_deg": angle,
                       "error_deg": target - angle, "target_deg": target})

    deployment.start()
    try:
        phase_end("start", "PdJointController, stiffness 4, no feedforward: friction holds it short")
        set_config(parts["controller"], PdJointController.Config(stiffness_nm_rad=8.0, damping_nm_s_rad=0.6,
                                                                 friction_ff_nm=0.12))
        phase_end("T0 set_config", "stiffness 8, damping 0.6, friction feedforward 0.12 Nm")
        set_state(parts["joint_hw"], TwinJointHwi.State(position_rad=10.0 / DEG))
        time.sleep(0.02)
        read_back = get_state(parts["joint_hw"]).position_rad * DEG
        phase_end("T1 set_state", f"the twin restarted from 10 deg at rest ({read_back:.1f} deg 20 ms later); "
                                  "pulled back")
        controller_v2 = PdffJointControllerV2()
        migration = deployment.live.replace(parts["controller"], controller_v2,
                                            renames={"error_rad": "position_error_rad"})
        phase_end("T2 replace", "PdffJointControllerV2 holds the migrated setpoint")
        monitor = JointMonitor()
        with deployment.live as live:  # one change, one step boundary
            live.add(monitor, hz=50.0)
            live.connect(parts["joint_hw"].joint_feedback, monitor.joint_feedback)
        phase_end("T3 add+connect", "a 50 Hz monitor reads the joint")
        set_config(parts["setpoint"], SetpointSchedule.Config(target_deg=45.0))
        phase_end("then 45 deg", "through the replaced controller")
    finally:
        deployment.stop()
    return {"phases": phases, "migration": migration, "longest_gap_s": parts["metronome"].state.longest_gap_s,
            "monitor": monitor.state, "controller": controller_v2.state, "running": cell.controller}


def main() -> None:
    print(f"== live updates on a running servo loop (twin, {HZ:.0f} Hz, real time)")
    result = run_tiers()
    for phase in result["phases"]:
        print(f"  {phase['label']:<15} ticks {phase['ticks']:5d}   joint {phase['angle_deg']:6.2f} deg "
              f"(target {phase['target_deg']:.0f}, error {phase['error_deg']:+.2f})   {phase['note']}")
    print(f"  migration: {result['migration']}")
    print(f"  the V2 controller took over holding setpoint {result['migration'].state.setpoint_rad * DEG:.1f} deg "
          "(migrated, never resent: without it V2 would have driven the joint to 0)")
    print(f"  monitor: {result['monitor'].samples} samples, last {result['monitor'].angle_deg:.2f} deg")
    print(f"  longest gap between two ticks: {result['longest_gap_s'] * 1000:.1f} ms "
          f"(the period is {DT * 1000:.0f} ms): the loop never stopped")


if __name__ == "__main__":
    main()
