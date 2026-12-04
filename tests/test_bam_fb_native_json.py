"""The five-bar Controller node's C++ JSON (examples/bam_fb_arm/cpp/pyjson.hpp, messages.hpp) against Python's own text.

WHY (Zach, 2026-12-04: "with one switch from python to cpp I should be able to switch the mini PC code to cpp"): the
node's C++ side reads its `jcs` (a JointCommandSequence) and writes its `result` (a SequenceRun) and `status` as JSON text
(like_keras CONTRACT §15 A69). Whatever a Python reader sees must not depend on the language, so the C++ reader and
writer are held here to `like_keras.codec.to_json` (robot_msgs' to_dict, Python's json) byte for byte:
  a. any JSON read and written back is the same text: floats as float.__repr__ (random bit patterns, both exponent
     edges, signed zero, NaN, the infinities), strings as ensure_ascii writes them (escapes, BMP, astral);
  b. Python's format specs the node's words use ({:g}, {:.2f}, {:+.4f}, {!r}) give Python's text;
  c. every step type the node reads (Command, Delay, Condition, JointCommandStep; every predicate, Record, FailWhen, a
     follow's trajectory, every JointCommand mode) read typed and written back from the typed fields is to_json's text;
  d. a SequenceRun (its result with events and records, every ServoState: optional channels, faults, ground truth,
     header meta) read typed and written back is to_json's text, and from_json reads it back to an equal run.

The probe (examples/bam_fb_arm/cpp/json_probe.cpp) is built here with g++ (stdlib only, -std=c++17).

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras --extra test pytest -q tests/test_bam_fb_native_json.py
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import pathlib
import random
import shutil
import struct
import subprocess

import numpy as np
import pytest

from like_keras import codec

robot_msgs = pytest.importorskip("robot_msgs")
from robot_msgs.control import JointCommandResult, JointCommandSequence, ServoState  # noqa: E402
from robot_msgs.control import helpers as h  # noqa: E402
from robot_msgs.control.excitation import Excitation  # noqa: E402
from robot_msgs.control.joint_command import (  # noqa: E402
    ALL_JOINTS,
    EffortStall,
    Elapsed,
    JointCommand,
    JointCommandStep,
    Reached,
    Settled,
    Stall,
)
from robot_msgs.control.joint_command_controller import Event  # noqa: E402
from robot_msgs.control.primitives import (  # noqa: E402
    Above,
    Below,
    Command,
    Condition,
    Delay,
    Drift,
    FailWhen,
    FollowEnded,
    InCollision,
    Record,
    Reduce,
    RelaySwitches,
    Ringing,
    TrackingError,
    TravelEnd,
    ZeroCrossing,
)
from robot_msgs.control.run import SequenceRun  # noqa: E402
from robot_msgs.std import Header  # noqa: E402
from robot_msgs.trajectory import JointTrajectory  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[1]
CPP = ROOT / "examples/bam_fb_arm/cpp"
FLAGS = ("-std=c++17", "-O1", "-ffp-contract=off", "-fno-fast-math")


@pytest.fixture(scope="module")
def probe(tmp_path_factory) -> pathlib.Path:
    compiler = shutil.which("g++")
    if compiler is None:
        pytest.skip("no g++")
    sources = [CPP / "json_probe.cpp", CPP / "pyjson.hpp", CPP / "messages.hpp"]
    digest = hashlib.sha256(" ".join(FLAGS).encode())
    for source in sources:
        digest.update(source.read_bytes())
    cache = pathlib.Path(os.environ.get("LK_TEST_CACHE", "/tmp/like_keras_test_builds"))
    target = cache / f"json_probe-{digest.hexdigest()[:16]}"
    if not target.exists():
        cache.mkdir(parents=True, exist_ok=True)
        built = tmp_path_factory.mktemp("probe") / target.name
        done = subprocess.run([compiler, *FLAGS, str(CPP / "json_probe.cpp"), "-o", str(built)],
                              capture_output=True, text=True, timeout=600)
        assert done.returncode == 0, done.stderr[-3000:]
        os.replace(built, target)
    return target


def through(probe: pathlib.Path, mode: str, lines: list[str]) -> list[str]:
    done = subprocess.run([str(probe), mode], input="\n".join(lines) + "\n", capture_output=True, text=True,
                          encoding="utf-8", timeout=600)
    assert done.returncode == 0, done.stderr[-2000:]
    out = done.stdout.split("\n")[:-1]
    assert len(out) == len(lines)
    return out


def dumps(value) -> str:
    return json.dumps(value, separators=(",", ":"))


# ---------------------------------------------------------------- a. floats and strings


EDGES = [0.0, -0.0, 1.0, -1.0, 0.1, 0.2, 0.3, 1 / 3, 2 / 3, 1e16, 1e15, 9999999999999998.0, 1234567890123456.0,
         12345678901234567.0, 1e17, 1e22, 1e23, 1.5e16, 1e-4, 1e-5, 0.0001, 0.00012345, 1.2345e-5, 5e-324,
         2.2250738585072014e-308, 2.225073858507201e-308, 1.7976931348623157e308, -1.7976931348623157e308,
         123.456, 100.0, 1e100, 1e-100, 4.35, 0.5, 3.0, 2 ** 53, 2.0 ** 53 + 2, 2.0 ** -1074, 0.017453292519943295,
         math.pi, math.e, -6.406711939154121e-06, 3.829999999999689, 1.0100000000000007, math.inf, -math.inf, math.nan]


def test_floats_are_written_as_float_repr(probe):
    rng = random.Random(20261204)
    values = list(EDGES)
    while len(values) < 40000:
        value = struct.unpack("<d", rng.getrandbits(64).to_bytes(8, "little"))[0]
        if not math.isnan(value):
            values.append(value)
    values += [rng.uniform(-10, 10) for _ in range(5000)] + [float(rng.randint(-10 ** 18, 10 ** 18)) for _ in range(2000)]
    values += [float(f"1e{k}") for k in range(-330, 310)] + [-float(f"1.5e{k}") for k in range(-320, 300)]
    lines = [dumps(values[k:k + 500]) for k in range(0, len(values), 500)]
    assert through(probe, "value", lines) == lines


STRINGS = ["", "plain", "move ä 3", "plan ü", 'quote " and \\ back', "tab\tnew\nline\rcr", "\b\f\x00\x01\x1f\x7f",
           "é😀𝄞", "  ", "\ud800 lone", "日本語の名前", "'single'", "\"double\"", "both ' and \"", "€", "\u0085"]


def test_strings_are_written_as_ensure_ascii_writes_them(probe):
    lines = [dumps(s) for s in STRINGS] + [dumps({s: [s, 1, None, True, False, -12345678901234567890]}) for s in STRINGS]
    assert through(probe, "value", lines) == lines


# ---------------------------------------------------------------- b. the node's format specs


@pytest.mark.parametrize("spec", ["g", ".2f", "+.2f", "+.3f", "+.4f", ".3f"])
def test_each_format_spec_writes_what_python_formats(probe, spec):
    rng = random.Random(7)
    values = [x for x in EDGES if not math.isnan(x)] + [math.nan] + [rng.uniform(-1e4, 1e4) for _ in range(3000)]
    values += [round(rng.uniform(-10, 10), 3) + 0.005 for _ in range(500)] + [k / 1000 for k in range(-3000, 3000, 7)]
    lines = [dumps([spec, value]) for value in values]
    assert through(probe, "format", lines) == [format(value, spec) for value in values]


def test_repr_of_a_str_is_pythons(probe):
    texts = STRINGS + ["to READY", "J2 +15 deg at 1 rad/s", "it's", 'say "hi"', "back\\slash", "\xa0nbsp\xad"]
    lines = [dumps(["r", text]) for text in texts]
    assert through(probe, "format", lines) == [repr(text) for text in texts]


# ---------------------------------------------------------------- c. every step type the node reads


def trajectory(joints=("j1", "j2"), velocities=False, meta=None) -> JointTrajectory:
    t = np.linspace(0.0, 1.0, 11)
    positions = np.stack([np.sin(t * (k + 1)) for k in range(len(joints))], axis=1)
    return JointTrajectory(t=t, joint_names=joints, positions=positions,
                           velocities=np.cos(positions) if velocities else None,
                           effort=positions * 0.5 if velocities else None,
                           header=Header(stamp=1.25, frame_id="base", meta=meta or {"name": "pick.approach"}))


def sequences() -> list[JointCommandSequence]:
    j1, j2 = "j1", "j2"
    path = trajectory()
    out = [
        JointCommandSequence(name="home", steps=[h.at_once(h.move_to(j1, 0.5, 2.0, 12.0, tolerance=0.0087),
                                                           h.move_to(j2, -0.25, 2.0, 1.02, tolerance=0.0087),
                                                           timeout=8.0, name="to READY")]),
        JointCommandSequence(name="pick.grasp", steps=[h.move_to(j2, 0.05, 2.0, 0.5, tolerance=0.0087, timeout=3.0,
                                                                 name="close claw")]),
        JointCommandSequence(name="pick.approach", steps=[h.follow(path, via="jtc", timeout=3.0)]),
        JointCommandSequence(name="inside", steps=[h.follow(trajectory(velocities=True), max_effort=2.0)]),
        JointCommandSequence(name="plan ü \"quoted\"", max_speed=None, guard_policy="abort", steps=[
            Command((JointCommand(joint=j1, mode="hold", max_effort=1.5, feedforward_effort=0.25, stiffness=10.0,
                                  damping=0.5),
                     JointCommand(joint=j2, mode="move_by", distance=-0.1, speed=0.5, max_effort=3.0)), name="a",
                    label="lbl", call="c()"),
            Command((JointCommand(joint=j1, mode="velocity", velocity=-0.2, max_effort=2.0),
                     JointCommand(joint=j2, mode="effort", feedforward_effort=0.4, max_effort=1.0)), name="b"),
            Command((JointCommand(joint=j1, mode="effort_ramp", rate=0.5, limit=2.0),
                     JointCommand(joint=j2, mode="relay", levels=(-0.5, 0.5), hysteresis=0.02, max_effort=1.0)),
                    name="c"),
            Command((JointCommand(joint=j1, mode="excite",
                                  excitation=Excitation(kind="chirp", amplitude=0.3, band=(0.5, 4.0), duration=2.0)),
                     JointCommand(joint=j2, mode="heat", d_axis_current=1.5)), name="d"),
            Command((JointCommand(joint=j1, mode="define", position=0.25),), name="e"),
            Command((JointCommand(joint=ALL_JOINTS, mode="stop"),), name="f"),
            Command((JointCommand(joint=ALL_JOINTS, mode="brake"),), name="g"),
            Command((JointCommand(joint=j1, mode="limp"),), name="h"),
            Delay(0.75, name="wait"),
            Condition((Elapsed(duration=1.0), Reached(joints=(j1, j2), tolerance=0.01, speed=0.02, dwell=0.1),
                       Settled(joints=(j1,), speed=0.05, dwell=0.5, measure="position"), Stall(joint=j1),
                       EffortStall(joint=j2, effort=0.8), InCollision(j1), InCollision(j2, effort=1.2),
                       TravelEnd(j1), FollowEnded(0.02), Drift(j2, 0.3), Ringing(j1, 0.05, 3, 0.8),
                       TrackingError((j1, j2), 0.1, 0.25), Above(j1, "effort", 2.0), Below(j2, "temperature", 60.0),
                       RelaySwitches(j2, 4)),
                      mode="any", fail=((Drift(j1, 0.5), "drifted"), (TrackingError((j2,), 0.2, 0.1), "off path")),
                      timeout=4.5, record=(Record(j1, "touch:j1:a"), Record(j2, "e", "effort")), name="cond 1",
                      sample=Record(j2, "curve", "velocity")),
            Condition((Elapsed(duration=0.5),), record=Record(j1, "one"), name="cond 2"),
            Command((JointCommand(joint=j1, mode="hold", max_effort=1.0),), reduce=Reduce(j1, "touch:j1:a", define=0.0),
                    name="reduce"),
            Command((JointCommand(joint=j2, mode="hold", max_effort=1.0),),
                    reduce=ZeroCrossing(j2, "up", "down", releases=("ra", "sa", "rb", "sb")), name="zero"),
        ]),
        JointCommandSequence(joint_names=(j1, j2), name="steps", steps=[
            JointCommandStep(name="s1", commands=(JointCommand(joint=j1, mode="hold", max_effort=1.0),),
                             done_when=(Elapsed(duration=1.0),), timeout=2.0, define_position={j1: 0.5}),
        ]),
    ]
    return out


def test_every_step_type_reads_typed_and_writes_back_as_to_json(probe):
    lines = [codec.to_json(sequence) for sequence in sequences()]
    assert through(probe, "sequence", lines) == lines


def test_the_arm_examples_own_plans_read_and_write_back(probe):
    pytest.importorskip("mujoco", reason="the arm example's environment")
    arm = pytest.importorskip("examples.bam_fb_arm.arm")
    twin = pytest.importorskip("examples.bam_fb_arm.twin")
    if twin.bundle_root(build=False) is None:
        pytest.skip("the bam_fb_v2 cad2robot bundle is not on this machine")
    plans = [arm.home(twin.DESCRIPTION), arm.grasp(twin.DESCRIPTION, twin.ready()),
             *arm.calibration_sequence(twin.DESCRIPTION)]
    lines = [codec.to_json(plan) for plan in plans]
    assert through(probe, "sequence", lines) == lines


# ---------------------------------------------------------------- d. the SequenceRun


def state(k: int, **overrides) -> ServoState:
    names = ("j1", "j2", "claw")
    rng = np.random.default_rng(k)
    fields = dict(name=names, position=rng.normal(size=3), velocity=rng.normal(size=3) * 1e-3,
                  effort=rng.normal(size=3) * 7, seq=k, header=Header(stamp=k * 0.01 + 0.001, frame_id=""))
    fields.update(overrides)
    return ServoState(**fields)


def runs() -> list[SequenceRun]:
    from robot_msgs.control import GroundTruth

    truth = GroundTruth(name=("j1", "j2", "claw"), position=np.array([0.1, -0.2, 1e-7]), velocity=np.zeros(3),
                        effort=np.array([1.5, -2.0, 0.0]), stop_effort=np.array([0.0, 1.0, 2.0]), source="mujoco",
                        meta={"damping": 0.8, "k": 2.5}, header=Header(stamp=0.5, frame_id="w"))
    states = [state(0), state(1, velocity=None, effort=None), state(2, temperature=np.array([30.0, 31.5, 29.0]),
                                                                    voltage=np.array([24.0, 24.1, 23.9]),
                                                                    fault=np.array([0, 33, 0])),
              state(3, truth=truth, header=Header(stamp=3.0, frame_id="rack ä", meta={"source": "twin"}))]
    result = JointCommandResult("done", "finished all 8 primitives",
                                (Event(3.8199999999999625, "condition", None, "to READY: done"),
                                 Event(4.0, "guard", "j1", "j1 was driven faster than 3 rad/s (+3.12, it's)")),
                                records={"touch:j1:a": ((0.01, "j1", "position", 0.5), (0.02, "j1", "position", -1e-9)),
                                         "e": ((1.0, "j2", "effort", math.nan),)})
    return [
        SequenceRun(name="home", status="done", result=result, states=states),
        SequenceRun(name="pick.grasp ü", status="fault",
                    result=JointCommandResult("aborted", "timeout: step 'close claw' was not done within 3.00 s "
                                              "(waiting on Reached)", (Event(3.0, "timeout", None, "close claw"),)),
                    states=states[:1]),
        SequenceRun(name="none", status="done", result=None, states=[], steps=[(0.0, "a"), (0.5, "b")],
                    pace={"paced": False, "period_s": 0.01}),
    ]


def test_a_sequence_run_reads_typed_and_writes_back_as_to_json(probe):
    lines = [codec.to_json(run) for run in runs()]
    assert through(probe, "run", lines) == lines
    for line, run in zip(lines, runs(), strict=True):
        assert codec.to_json(codec.from_json(SequenceRun, line)) == codec.to_json(run)


def test_a_real_plans_run_with_every_state_reads_and_writes_back(probe):
    pytest.importorskip("mujoco", reason="the arm example's environment")
    arm = pytest.importorskip("examples.bam_fb_arm.arm")
    twin = pytest.importorskip("examples.bam_fb_arm.twin")
    if twin.bundle_root(build=False) is None:
        pytest.skip("the bam_fb_v2 cad2robot bundle is not on this machine")
    results = arm.pick_inline(700)["results"]
    assert [r.name for r in results] == ["home", "pick.approach", "pick.grasp"]
    lines = [codec.to_json(run) for run in results]
    assert through(probe, "run", lines) == lines
