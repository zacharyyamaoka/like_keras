"""The gate of examples/pendulum_bringup: the same bring-up through a like_keras part component as through a plain twin.

THE command (one line, any shell, device-free; a few minutes on a loaded host):

    env -u VIRTUAL_ENV uv run --project /home/bam/like_keras/examples/pendulum_bringup pytest -q -s /home/bam/like_keras/examples/pendulum_bringup/tests

What it holds (Milestone 2, lane "component"; written before the implementation, committed first):

- homing: robot_skills' HomePendulumBottom, played by robot_msgs' run_sequence, finds the twin's HIDDEN bottom through
  (a) a plain HardwareInterface twin (sim2real's analytical pendulum) and (b) driver_moteus' MoteusServoPart on its
  firmware twin, served by like_keras' part_component through this example's adapter. The two zeros agree within
  0.05 deg, and each is within 0.05 deg of its own plant's hidden bottom (the plants are not the same code: the
  analytical one smooths friction with tanh, the firmware twin's sticks; each is judged on its own truth too);
- the define moves the component path's frame: after homing, the reading is the true angle from the hidden bottom;
- the robot_controllers hold rung through the component, after homing: a 3-move track within 1.0 deg p95 and every
  hold within 0.1 deg, judged on the joint encoder (Milestone 2: gates come from joint encoders);
- the same rung with the feed-forward zeroed goes RED (the gate can fail);
- one part transaction per cycle: every write is one command and one read of the part, never a retry;
- 5 % of the part's replies dropped by a test shim: the loop does not stall (its cycle count is within 1 % of the clean
  run's), every lost reply is counted, and none is waited on;
- the example opens no device and imports no viewer.
"""

from __future__ import annotations

import math
import re
import time
from pathlib import Path

import numpy as np
import pytest

from pendulum_bringup.adapter import PartComponentBackend
from pendulum_bringup.bringup import home, track_and_hold
from pendulum_bringup.twin import firmware_twin_part, open_interface, plain_backend
from pendulum_bringup.twin_values import PendulumTwinValues

from shims import CountingServoPart, DroppingServoPart, LimitedServoPart, TimedWrites

DEG = math.pi / 180.0
EXAMPLE = Path(__file__).resolve().parents[1]

VALUES = PendulumTwinValues()
SECRET = 3.7 * DEG  # the hidden bottom (the homing proof's first copy); the skill never sees it
START = 5.0 * DEG  # where the pendulum hangs at the start, from the hidden bottom: inside the friction band

ZERO_AGREE_DEG = 0.05
TRACK_P95_DEG = 1.0
HOLD_DEG = 0.1
DROP_SHARE = 0.05
CYCLE_TOLERANCE = 0.01
# WHY these three (verify round 1, 2026-12-10: a loop that slept 1 s on every lost reply passed the old checks, because the
# rung runs a fixed number of cycles and only the twin's clock was compared): a lost reply's write may cost at most one
# period more than an answered one, judged inside the same run so host load cancels; no lost-reply write may take longer
# than LOST_WAIT_MAX_S; and the dropping run's wall time stays within WALL_TOLERANCE of the clean run's.
LOST_EXTRA_PERIODS = 1.0
LOST_WAIT_MAX_S = 0.5  # WHY this wide: at load 50 one lost-reply write took 148 ms and the clean run ran 26 % slower than
WALL_TOLERANCE = 0.5  # the dropping one; the per-cycle mean comparison above is the load-proof check, these catch gross waits
FRAME_DEG = 0.05


# ---------------------------------------------------------------------------------------------------- the runs


@pytest.fixture(scope="module")
def plain_homing():
    with open_interface(plain_backend(VALUES, SECRET, SECRET + START)) as hw:
        outcome = home(hw, VALUES)
    return outcome


@pytest.fixture(scope="module")
def component_bringup():
    """Home through the part component, then run the hold rung on the same open interface."""
    part, model = firmware_twin_part(VALUES, SECRET, SECRET + START)
    backend = PartComponentBackend(part, key="can#11")
    with open_interface(backend) as hw:
        homing = home(hw, VALUES)
        reading = float(hw.read().position[0])
        truth = model_position(model)
        rung = track_and_hold(hw, VALUES)
    return {"homing": homing, "reading_after": reading, "truth_after": truth, "rung": rung,
            "lost": backend.lost_replies, "part": part}


def model_position(model) -> float:
    """The plant's true angle (white box: the test, never the adapter, reads the twin's model)."""
    return float(model.snapshot().position_rad)


def rung_on_fresh_twin(*, feedforward: bool = True, part_class=None, seed: int = 0):
    """The hold rung alone on a twin whose bottom is already at 0 (homed by construction), through the component."""
    options = {} if part_class is None else {"part_class": part_class, "seed": seed}
    part, _model = firmware_twin_part(VALUES, 0.0, 0.0, **options)
    part.clock_start_s = part.clock.monotonic()  # WHY: the twin's virtual clock does not start at 0
    backend = PartComponentBackend(part, key="can#11")
    with open_interface(backend) as hw:
        timed = TimedWrites(hw, lambda: getattr(part, "dropped", 0))
        started = time.monotonic()
        rung = track_and_hold(timed, VALUES, feedforward=feedforward)
        wall_s = time.monotonic() - started
    backend.timed_writes = timed  # the test's own per-write clock, beside the backend's counters
    return rung, backend, part, wall_s


@pytest.fixture(scope="module")
def clean_rung():
    return rung_on_fresh_twin()


@pytest.fixture(scope="module")
def dropping_rung():
    return rung_on_fresh_twin(part_class=DroppingServoPart, seed=11)


# ---------------------------------------------------------------------------------------------------- homing


def test_the_plain_twin_homes_on_its_own_hidden_bottom(plain_homing):
    assert plain_homing.homed, plain_homing
    error = abs(plain_homing.zero_rad - SECRET) / DEG
    print(f"\nplain twin: found {plain_homing.zero_rad / DEG:.4f} deg, hidden {SECRET / DEG:.4f} deg, error {error:.4f} deg")
    assert error <= ZERO_AGREE_DEG


def test_the_part_component_homes_on_its_own_hidden_bottom(component_bringup):
    homing = component_bringup["homing"]
    assert homing.homed, homing
    error = abs(homing.zero_rad - SECRET) / DEG
    print(f"\npart component: found {homing.zero_rad / DEG:.4f} deg, hidden {SECRET / DEG:.4f} deg, error {error:.4f} deg")
    assert error <= ZERO_AGREE_DEG


def test_both_paths_give_the_same_zero_within_0_05_deg(plain_homing, component_bringup):
    difference = abs(component_bringup["homing"].zero_rad - plain_homing.zero_rad) / DEG
    print(f"\nzero, part component - plain twin: {difference:.4f} deg")
    assert difference <= ZERO_AGREE_DEG


def test_the_define_moves_the_component_paths_frame(component_bringup):
    """After homing, the reading is the true angle measured from the hidden bottom (the bottom reads 0)."""
    reading, truth = component_bringup["reading_after"], component_bringup["truth_after"]
    assert abs(reading - (truth - SECRET)) / DEG <= FRAME_DEG
    assert abs(reading - truth) / DEG > 1.0  # the frame really moved (the hidden bottom is 3.7 deg away)


# ---------------------------------------------------------------------------------------------------- the hold rung


def test_after_homing_the_rung_tracks_within_1_deg_p95_and_holds_within_0_1_deg(component_bringup):
    rung = component_bringup["rung"]
    print(f"\nrung after homing: track p95 {rung.track_p95_deg:.4f} deg, holds {[round(e, 4) for e in rung.hold_errors_deg]} deg")
    assert rung.moves == 3 and len(rung.hold_errors_deg) >= 3
    assert rung.track_p95_deg <= TRACK_P95_DEG
    assert max(rung.hold_errors_deg) <= HOLD_DEG
    assert rung.passed


def test_the_rung_goes_red_with_the_feed_forward_zeroed():
    rung, *_ = rung_on_fresh_twin(feedforward=False)
    print(f"\nfeed-forward zeroed: track p95 {rung.track_p95_deg:.4f} deg, holds {[round(e, 4) for e in rung.hold_errors_deg]} deg")
    assert max(rung.hold_errors_deg) > HOLD_DEG
    assert not rung.passed


def test_no_command_carries_an_integrator(clean_rung):
    """PD + feed-forward only: the twin's board runs ki = 0, ilimit = 0 (ServoCommand has no integral field at all)."""
    _rung, _backend, part, _wall = clean_rung
    board = part.twin.board.config  # the board's position loop (driver_moteus firmware.ServoConfig)
    assert board.ki == 0.0 and board.ilimit == 0.0


# ---------------------------------------------------------------------------------------------------- the loop


def test_one_part_transaction_per_cycle():
    part, _model = firmware_twin_part(VALUES, 0.0, 0.0, part_class=CountingServoPart)
    backend = PartComponentBackend(part, key="can#11")
    with open_interface(backend) as hw:
        hw.read()
        reads_before, commands_before = part.reads, part.commands
        for _ in range(50):
            state = hw.read()
            hw.write(state_hold(state))
        # WHY counted before the close: the part component applies its newest command on every step (like_keras' latest
        # input, a bus stream), so the one step that runs while the deployment stops re-sends the last command
        commands, reads = part.commands - commands_before, part.reads - reads_before
    assert commands == 50
    assert reads == 50
    assert backend.cycles == 50
    assert part.commands - commands_before <= 51


def test_a_limit_code_is_counted_and_never_a_fault():
    """A reply carrying a board limit (102, the torque cap) counts in limited_reads and leaves the joint state's fault 0."""
    part, _model = firmware_twin_part(VALUES, 0.0, 0.0, part_class=LimitedServoPart)
    backend = PartComponentBackend(part, key="can#11")
    with open_interface(backend) as hw:
        state = hw.read()
        for _ in range(5):
            state = hw.read()
            hw.write(state_hold(state))
        state = hw.read()
    assert backend.limited_reads >= 5
    assert state.header.meta["limit_code"] == "102"
    assert state.fault is not None and int(state.fault[0]) == 0


def state_hold(state):
    from robot_msgs.control import ServoCommand

    return ServoCommand(name=tuple(state.name), position=np.array(state.position, dtype=float), velocity=np.zeros(1))


def test_dropped_replies_never_stall_the_loop(clean_rung, dropping_rung):
    clean, clean_backend, _clean_part, clean_wall = clean_rung
    dropped, backend, part, dropped_wall = dropping_rung
    share = backend.lost_replies / backend.cycles
    print(f"\n5 % drops: {backend.lost_replies} of {backend.cycles} replies lost ({100 * share:.1f} %), cycles "
          f"{backend.cycles} vs clean {clean_backend.cycles}; wall {dropped_wall:.1f} s vs clean {clean_wall:.1f} s; "
          f"track p95 {dropped.track_p95_deg:.4f} deg, holds {[round(e, 4) for e in dropped.hold_errors_deg]} deg")
    assert backend.lost_replies == part.dropped > 0  # every lost reply is counted, and only those
    assert 0.03 <= share <= 0.07
    assert abs(backend.cycles - clean_backend.cycles) <= CYCLE_TOLERANCE * clean_backend.cycles
    # the twin's clock ran one period per cycle: a lost reply cost one period, never a wait-and-retry
    elapsed = part.clock.monotonic() - part.clock_start_s
    assert elapsed == pytest.approx(backend.cycles * VALUES.period_s, rel=CYCLE_TOLERANCE)
    assert backend.longest_wait_s < 2.0
    # never waited on, measured by the test itself (the cycle count above is fixed by the rung, so it cannot see a wait)
    timed = backend.timed_writes
    assert len(timed.lost_s) == part.dropped and len(timed.answered_s) == backend.cycles - part.dropped
    lost_mean, answered_mean = float(np.mean(timed.lost_s)), float(np.mean(timed.answered_s))
    print(f"write wall time: lost-reply cycles mean {1000 * lost_mean:.2f} ms (longest {1000 * max(timed.lost_s):.2f} ms), "
          f"answered cycles mean {1000 * answered_mean:.2f} ms")
    assert lost_mean <= answered_mean + LOST_EXTRA_PERIODS * VALUES.period_s
    assert max(timed.lost_s) <= LOST_WAIT_MAX_S
    assert dropped_wall <= (1.0 + WALL_TOLERANCE) * clean_wall


def test_the_clean_loop_loses_nothing(clean_rung):
    _rung, backend, _part, _wall = clean_rung
    assert backend.lost_replies == 0 and backend.cycles > 1000


# ---------------------------------------------------------------------------------------------------- purity


def sources() -> dict[str, str]:
    return {path.name: path.read_text(encoding="utf-8") for path in sorted(EXAMPLE.glob("*.py"))}


def test_the_example_opens_no_device_and_imports_no_viewer():
    found = sources()
    assert found, EXAMPLE
    for name, text in found.items():
        assert not re.search(r"backend\s*=\s*[\"']real[\"']", text), name
        assert "fdcanusb" not in text.lower(), name
        assert not re.search(r"^\s*(import|from)\s+(rerun|viser|matplotlib)\b", text, re.MULTILINE), name
        assert "rr.log" not in text, name


def test_the_part_is_the_firmware_twin_backend():
    from driver_moteus.part import MoteusServoPart, RealMoteusServoPart

    part, _model = firmware_twin_part(VALUES, 0.0, 0.0)
    try:
        assert isinstance(part, MoteusServoPart) and not isinstance(part, RealMoteusServoPart)
    finally:
        part.close()
