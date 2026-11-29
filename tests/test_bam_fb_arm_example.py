"""The BAM five-bar arm at the top level (examples/bam_fb_arm): one S1 system, a binding that swaps twin / real / mixed
hardware without touching the wiring, run inline and wired, and calibrate() as skill + runner + fit -> a new binding.

Skipped cleanly where the example's environment is absent (MuJoCo, robot_controllers, robot_skills, sim2real, the
bam_fb_v2 cad2robot bundle): like_keras's own venv carries none of them (the lean-core gate). Run it in the example's:

    env -u VIRTUAL_ENV uv sync --directory /home/bam/like_keras/examples/bam_fb_arm
    /home/bam/like_keras/examples/bam_fb_arm/.venv/bin/python -m pytest -q -p no:cacheprovider -c /home/bam/like_keras/pyproject.toml /home/bam/like_keras/tests/test_bam_fb_arm_example.py

SIM ONLY: nothing here opens a serial port, a CAN bus or a camera; the real binding is asked only to refuse.
"""

from __future__ import annotations

import math

import pytest

for _module in ("mujoco", "robot_controllers", "robot_skills", "sim2real"):
    pytest.importorskip(_module, reason=f"{_module} is the bam_fb_arm example's dependency, not like_keras's")

from examples.bam_fb_arm import twin

if twin.bundle_root(build=False) is None:
    pytest.skip("the bam_fb_v2 cad2robot bundle is not on this machine (twin.bundle_root)", allow_module_level=True)

from robot_msgs.control import BackendUnavailable

from examples.bam_fb_arm import arm as example
from examples.bam_fb_arm.arm import MIXED, REAL, TRUTH, TWIN, BamFBArm, Task, Tick
from like_keras.system import graph

DEG = 180.0 / math.pi


def test_twin_real_and_mixed_flatten_to_the_same_graph():
    built = {label: BamFBArm(binding=binding) for label, binding in (("twin", TWIN), ("real", REAL), ("mixed", MIXED))}
    prints = {label: example.fingerprint(arm) for label, arm in built.items()}
    assert prints["twin"] == prints["real"] == prints["mixed"]
    leaves = graph(built["twin"]).leaves
    assert len(leaves) == 9 and not graph(built["twin"]).failures
    slots = {label: {leaf._lk.name: type(leaf).__name__ for leaf in arm.hw._children.values()}
             for label, arm in built.items()}
    assert slots["twin"] == {"servos": "TwinServos", "overhead_cam": "TwinCamera", "front_cam": "TwinCamera"}
    assert slots["real"] == {"servos": "RealServos", "overhead_cam": "RealSenseCamera", "front_cam": "ObsbotCamera"}
    assert slots["mixed"] == {"servos": "RealServos", "overhead_cam": "TwinCamera", "front_cam": "TwinCamera"}


@pytest.mark.parametrize("binding", [REAL, MIXED], ids=["real", "mixed"])
def test_a_real_part_refuses_with_a_clear_message_and_opens_nothing(binding):
    with pytest.raises(BackendUnavailable, match=r"hw\.servos is real .*this example opens no device"):
        BamFBArm(binding=binding).update(task=Task("pick"), tick=Tick(0.0))


@pytest.fixture(scope="module")
def picked():
    return example.pick_inline()


def test_inline_pick_homes_approaches_and_grasps_in_mujoco(picked):
    assert [(run.name, run.status) for run in picked["results"]] == [
        ("home", "done"), ("pick.approach", "done"), ("pick.grasp", "done")]
    start, end = picked["first"], picked["last"]
    moved = {joint: abs(end[i] - start[i]) * DEG for i, joint in enumerate(twin.JOINTS)}
    assert moved[twin.J1] > 5.0 and moved[twin.J2] > 20.0  # the five-bar really moved in MuJoCo
    claw = twin.JOINTS.index(twin.CLAW)
    assert abs(end[claw] - twin.CLAW_CLOSED) * DEG < 3.0  # the grasp closed the claw
    assert picked["frames"] == {"overhead_d435": picked["ticks"], "front_obsbot": picked["ticks"]}


def test_inline_equals_wired_on_inproc_lockstep():
    ticks = 60
    alone, run = example.trace_inline(ticks), example.trace_wired(ticks)
    assert len(alone) == ticks and run["trace"][: len(alone)] == alone
    assert alone[0] != alone[-1]  # the trace is a moving arm, not a still one
    assert set(run["frames"]) == {"overhead_d435", "front_obsbot"}
    # WHY wired only: an inline update() steps forward() and routes its outputs, not the log facility (system.py
    # _lk_step), so the logger's batch_wire fan-in fills only when the arm is placed
    sources = {p.removeprefix("bench.arm.") for p in run["log_paths"]}
    assert sources >= {"controller", "policy.skills"}


def test_calibrate_recovers_the_hidden_parameter():
    nominal = example.nominal_of(TRUTH)
    fitted, result = example.calibrate(twin.DESCRIPTION, TRUTH)
    hidden = TRUTH.j2_damping_nm_s
    assert nominal.j2_damping_nm_s != pytest.approx(hidden, rel=0.5)  # the nominal twin starts wrong
    assert fitted.j2_damping_nm_s == pytest.approx(hidden, rel=0.05)
    assert result.ok and fitted.servos == "twin"
    gap_nominal, gap_fitted = (example.tracking_gap_deg(binding, TRUTH) for binding in (nominal, fitted))
    assert gap_fitted < 0.2 * gap_nominal
