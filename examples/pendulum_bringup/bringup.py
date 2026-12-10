"""The pendulum bring-up through any robot_msgs ``HardwareInterface``: home, then the hold rung.

    outcome = home(hw, values)           # robot_skills' HomePendulumBottom, played by robot_msgs' run_sequence
    rung = track_and_hold(hw, values)    # robot_controllers' LayoutController moves + JointHoldController holds

Neither function knows which backend ``hw`` is: the plain twin, or a like_keras part component over driver_moteus' firmware
twin (``adapter.PartComponentBackend``). Run as a script it does both and prints one JSON line (angles in degrees):

    env -u VIRTUAL_ENV uv run --project /home/bam/like_keras/examples/pendulum_bringup --directory /home/bam/like_keras/examples python -m pendulum_bringup.bringup

WHY (Milestone 2, 2026-12-10): "sim -> real is one switch" must hold for the bring-up too. Skills and controllers talk to
robot_msgs' HardwareInterface; Milestone 1 talks to the board through a like_keras part component. This is the seam between.
Device-free: the part is the firmware twin, never the real-board backend.
"""

from __future__ import annotations

import json
import math
from types import SimpleNamespace
from typing import Any

import numpy as np
from robot_controllers.controllers.joint_hold import JointHoldConfig, JointHoldController
from robot_controllers.controllers.layout import LayoutConfig, LayoutController
from robot_controllers.models import PD, Layout
from robot_msgs.control import run_sequence
from robot_msgs.sensor import JointState
from robot_msgs.trajectory import JointTrajectory
from robot_skills import Home, homing_result

from pendulum_bringup.feedforward import PendulumFeedforward
from pendulum_bringup.homing_outcome import HomingOutcome
from pendulum_bringup.rung_outcome import RungOutcome
from pendulum_bringup.twin import JOINT, ROBOT_CONFIG
from pendulum_bringup.twin_values import PendulumTwinValues

DEG = math.pi / 180.0
# The rung, from the homed bottom: hold, then three moves each followed by a hold. WHY +-30 deg: inside the 4.0 N.m cap with
# room for the move (gravity 4.66 sin 30 = 2.33 N.m + Coulomb 0.83 + J qdd 0.2), and far enough up that a missing gravity
# feed-forward sags past the hold gate (2.33 N.m over 700 N.m/rad is 0.19 deg).
POSES_DEG: tuple[float, ...] = (0.0, 30.0, -30.0, 0.0)
MOVE_S: tuple[float, ...] = (1.5, 2.0, 1.5)
FIRST_HOLD_S = 1.0
HOLD_S = 2.0
STEADY_S = 0.5  # a hold is read over its last 0.5 s (robot_controllers' B1.PendulumHold)
TRACK_GATE_DEG = 1.0  # robot_controllers CONTRACT R1
HOLD_GATE_DEG = 0.1


def description(values: PendulumTwinValues) -> Any:
    """What the homing skill is handed: the servo's priors (gravity, friction, damping), never the hidden bottom."""
    servo = SimpleNamespace(type="integrated_servo", parameters={
        "gravity_nm": values.gravity_nm, "frictionloss_nm": values.coulomb_nm, "damping_nm_s_rad": values.damping_nm_s_rad})
    return SimpleNamespace(components=(servo,))


def home(hw: Any, values: PendulumTwinValues) -> HomingOutcome:
    """Home the pendulum at its bottom: the sequence robot_skills picks for this copy, run by the one generic executor."""
    rd = description(values)
    sequence = Home.for_robot(rd, ROBOT_CONFIG)(rd, ROBOT_CONFIG)
    run = run_sequence(hw, sequence)
    result = homing_result(run.result)
    zero = result.zero.get(JOINT) if result.homed and result.zero else None
    cycles = max(len(run.states) - 1, 0)
    return HomingOutcome(homed=bool(result.homed), zero_rad=None if zero is None else float(zero), status=str(run.status),
                         detail=str(result.detail), cycles=cycles, duration_s=cycles * hw.period_s)


def min_jerk(fraction: float) -> float:
    s = min(max(fraction, 0.0), 1.0)
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


def min_jerk_move(start_rad: float, end_rad: float, duration_s: float, period_s: float) -> JointTrajectory:
    """A rest-to-rest minimum-jerk move of the joint, one sample per period, with its derivatives."""
    times = np.arange(int(round(duration_s / period_s)) + 1) * period_s
    positions = start_rad + (end_rad - start_rad) * np.array([min_jerk(t / duration_s) for t in times])
    return JointTrajectory(joint_names=(JOINT,), t=times, positions=positions[:, None]).with_derivatives()


def track_and_hold(hw: Any, values: PendulumTwinValues, *, feedforward: bool = True) -> RungOutcome:
    """The hold rung in the homed frame (the bottom reads 0): hold, then three min-jerk moves, each followed by a hold.

    Moves: robot_controllers' LayoutController, the rigid-body feed-forward planned along the move and the hold PD on the
    board. Holds: its JointHoldController, PD + the gravity torque at the pose, no integrator. ``feedforward=False`` is the
    mutant: neither sends any feed-forward. Judged on the joint encoder (Milestone 2: gates come from joint encoders)."""
    period = hw.period_s
    feedback = PD(values.stiffness_nm_rad, values.damping_gain_nm_s_rad)
    move_config = LayoutConfig(
        feedforward=PendulumFeedforward.of(values, "rigid_body_coulomb") if feedforward else None,
        feedback=feedback, layout=Layout("plan" if feedforward else "none", "board"), control_period_s=period)
    hold_config = JointHoldConfig(feedforward=PendulumFeedforward.of(values, "gravity") if feedforward else None,
                                  stiffness_nm_rad=values.stiffness_nm_rad, damping_nm_s_rad=values.damping_gain_nm_s_rad)
    poses = [angle * DEG for angle in POSES_DEG]

    # the phases in time order: (start_s, end_s, controller, reference(t) or None for a hold, pose index for a hold)
    phases: list[tuple[float, float, Any, Any, int | None]] = []
    at = 0.0

    def add_hold(index: int, seconds: float) -> None:
        nonlocal at
        controller = JointHoldController(JointState(name=(JOINT,), position=[poses[index]]), hold_config)
        phases.append((at, at + seconds, controller, None, index))
        at += seconds

    add_hold(0, FIRST_HOLD_S)
    for move, seconds in enumerate(MOVE_S):
        start, end, began = poses[move], poses[move + 1], at
        reference = (lambda t, start=start, end=end, began=began, seconds=seconds:
                     start + (end - start) * min_jerk((t - began) / seconds))
        controller = LayoutController(min_jerk_move(start, end, seconds, period), move_config)
        phases.append((at, at + seconds, controller, reference, None))
        at += seconds
        add_hold(move + 1, HOLD_S)

    track: list[float] = []
    holds: dict[int, list[float]] = {}
    state = hw.read()
    cycles = int(round(at / period))
    for tick in range(cycles):
        t = tick * period
        begin, end, controller, reference, pose = next(phase for phase in phases if phase[0] - 1e-9 <= t < phase[1] - 1e-9)
        q = float(state.position[0])
        if reference is not None:
            track.append(abs(q - reference(t)))
        elif t >= end - STEADY_S - 1e-9:
            holds.setdefault(pose, []).append(abs(q - poses[pose]))
        fresh = abs(t - begin) < 1e-9
        command, _defines = controller.tick(state.joint_state(), 0.0 if fresh else period)
        hw.write(command)
        state = hw.read()
    track_p95 = float(np.degrees(np.percentile(track, 95.0)))
    hold_errors = tuple(float(np.degrees(max(errors))) for _, errors in sorted(holds.items()))
    passed = track_p95 <= TRACK_GATE_DEG and max(hold_errors) <= HOLD_GATE_DEG
    return RungOutcome(moves=len(MOVE_S), track_p95_deg=track_p95, hold_errors_deg=hold_errors,
                       track_gate_deg=TRACK_GATE_DEG, hold_gate_deg=HOLD_GATE_DEG, feedforward=feedforward,
                       cycles=cycles, passed=passed)


def main() -> int:
    from pendulum_bringup.adapter import PartComponentBackend
    from pendulum_bringup.twin import KEY, firmware_twin_part, open_interface, plain_backend

    values = PendulumTwinValues()
    hidden, start = 3.7 * DEG, 5.0 * DEG  # the hidden bottom (the homing proof's first copy) and the start from it
    summary: dict[str, Any] = {"hidden_bottom_deg": round(hidden / DEG, 4)}
    with open_interface(plain_backend(values, hidden, hidden + start)) as hw:
        plain = home(hw, values)
        rung = track_and_hold(hw, values)
    summary["plain_twin"] = outcome_summary(plain, rung, hidden)
    part, _truth = firmware_twin_part(values, hidden, hidden + start)
    backend = PartComponentBackend(part, key=KEY)
    with open_interface(backend) as hw:
        component = home(hw, values)
        rung = track_and_hold(hw, values)
    summary["part_component"] = outcome_summary(component, rung, hidden) | {
        "cycles": backend.cycles, "lost_replies": backend.lost_replies}
    both = plain.zero_rad is not None and component.zero_rad is not None
    summary["zero_difference_deg"] = round(abs(component.zero_rad - plain.zero_rad) / DEG, 6) if both else None
    print(json.dumps(summary))
    return 0 if both and summary["zero_difference_deg"] <= 0.05 and rung.passed else 1


def outcome_summary(homing: HomingOutcome, rung: RungOutcome, hidden_rad: float) -> dict[str, Any]:
    found = None if homing.zero_rad is None else round(homing.zero_rad / DEG, 6)
    return {"homed": homing.homed, "found_bottom_deg": found,
            "homing_error_deg": None if found is None else round(abs(homing.zero_rad - hidden_rad) / DEG, 6),
            "homing_s": round(homing.duration_s, 2), "track_p95_deg": round(rung.track_p95_deg, 4),
            "hold_errors_deg": [round(error, 4) for error in rung.hold_errors_deg], "rung_passed": rung.passed}


if __name__ == "__main__":
    raise SystemExit(main())
