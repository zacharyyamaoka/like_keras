"""CONTRACT §15 A69: a JSON-text native port (lk::Json<Tag>), for a type with no fixed-size C++ view.

WHY (Zach, 2026-12-04): "with one switch from python to cpp I should be able to switch the mini PC code to cpp". The
five-bar Controller node's `jcs`, `result` and `status` have no §7.4 view, so without this its C++ side could not keep
its outside, and Deployment(language="cpp") could not swap it in one line.

Held here, on inproc under lockstep: a JointCommandSequence (a catalogue message, A51) and a plain dataclass cross a
native box as their JSON and come back as the same values; a text over the default 64 KiB crosses on a port that
declares a larger capacity; describe() shows the JSON hash; a box whose Tag names another hash is refused by the port
check; dora refuses JSON-text ports by name (not built there). The .so is built here with g++ (no CMake tree needed).

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras --extra test pytest -q tests/test_native_json.py
"""

from __future__ import annotations

import hashlib
import os
import pathlib
import shutil
import subprocess
import sys

import pytest

import like_keras as lk
from like_keras import codec

ROOT = pathlib.Path(__file__).resolve().parents[1]
TESTS = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(TESTS))

from native_json_parts import Status  # noqa: E402

robot_msgs = pytest.importorskip("robot_msgs")
from robot_msgs.control import JointCommandSequence  # noqa: E402
from robot_msgs.control import helpers as h  # noqa: E402


def build(plan_hash: int, status_hash: int, tmp: pathlib.Path) -> pathlib.Path:
    """tests/cpp/json_echo.cpp with these Tag hashes, built against this checkout's runtime (cached by content)."""
    compiler = shutil.which("g++")
    if compiler is None:
        pytest.skip("no g++")
    header = f"#pragma once\n#include <cstdint>\ninline constexpr std::uint64_t kPlanHash = 0x{plan_hash:016x}ULL;\n" \
             f"inline constexpr std::uint64_t kStatusHash = 0x{status_hash:016x}ULL;\n"
    sources = [ROOT / "cpp/src/rt.cpp", ROOT / "cpp/src/abi.cpp", TESTS / "cpp/json_echo.cpp"]
    digest = hashlib.sha256(header.encode())
    for source in [*sources, *sorted((ROOT / "cpp").rglob("*.hpp")), *sorted((ROOT / "cpp").rglob("*.h"))]:
        digest.update(source.read_bytes())
    cache = pathlib.Path(os.environ.get("LK_TEST_CACHE", "/tmp/like_keras_test_builds"))
    target = cache / f"libjson_echo-{digest.hexdigest()[:16]}.so"
    if not target.exists():
        work = tmp / "json_echo"
        work.mkdir(parents=True, exist_ok=True)
        (work / "json_hashes.hpp").write_text(header)
        cache.mkdir(parents=True, exist_ok=True)
        built = work / target.name
        done = subprocess.run([compiler, "-std=c++20", "-O1", "-fPIC", "-shared", f"-I{ROOT / 'cpp/include'}",
                               f"-I{work}", *map(str, sources), "-o", str(built), "-lpthread"],
                              capture_output=True, text=True, timeout=900)
        assert done.returncode == 0, done.stderr[-3000:]
        os.replace(built, target)
    return target


def right_hashes() -> tuple[int, int]:
    return codec.json_hash(JointCommandSequence), codec.json_hash(Status)


def plan(steps: int) -> JointCommandSequence:
    moves = [h.move_to("j1", 0.001 * k, 1.0, 2.0, tolerance=0.01, name=f"move ä {k}") for k in range(steps)]
    return JointCommandSequence(name="plan ü", steps=moves)


class Source(lk.Component):
    plan = lk.Out(JointCommandSequence)

    def activate(self) -> None:
        self.k = 0

    def forward(self):
        self.k += 1
        return PLANS[self.k - 1] if self.k <= len(PLANS) else None


class Sink(lk.Component):
    echo = lk.In(JointCommandSequence, queue=8)
    status = lk.In(Status, queue=8)

    def activate(self) -> None:
        SEEN.clear()

    def forward(self, echo=None, status=None):
        if echo is not None:
            SEEN.append(("echo", echo))
        if status is not None:
            SEEN.append(("status", status))


PLANS: list = []
SEEN: list = []


def run(box_path: pathlib.Path, plans: list) -> list:
    PLANS[:] = plans
    s = lk.System("json_cell")
    source, box = Source(), lk.native(box_path)
    s.add(source, "source")
    s.add(box, "box", plan=source.plan)
    sink = s.add(Sink(), "sink", echo=box.echo, status=box.status)
    deployment = lk.Deployment(s, realtime=False)
    deployment.place(source, hz=100.0)
    deployment.place(box, hz=100.0)
    deployment.place(sink)
    try:
        deployment.start(until=0.01 * (len(plans) + 5))
    finally:
        deployment.stop()
    return list(SEEN)


def test_values_cross_a_native_box_as_their_json_and_come_back_equal(tmp_path):
    box = build(*right_hashes(), tmp_path)
    sent = [plan(3), plan(1)]
    seen = run(box, sent)
    echoes = [value for kind, value in seen if kind == "echo"]
    statuses = [value for kind, value in seen if kind == "status"]
    assert [codec.to_json(e) for e in echoes] == [codec.to_json(p) for p in sent]
    assert all(isinstance(e, JointCommandSequence) for e in echoes)
    assert statuses == [Status("echoed", 1, len(codec.to_json(sent[0]))), Status("echoed", 2, len(codec.to_json(sent[1])))]


def test_a_text_over_64_kib_crosses_on_a_port_that_declares_its_capacity(tmp_path):
    box = build(*right_hashes(), tmp_path)
    big = plan(400)
    assert len(codec.to_json(big)) > 65536
    seen = run(box, [big])
    echoes = [value for kind, value in seen if kind == "echo"]
    assert [codec.to_json(e) for e in echoes] == [codec.to_json(big)]


def test_describe_shows_the_json_hash_and_the_flag(tmp_path):
    box = lk.native(build(*right_hashes(), tmp_path))
    ports = type(box)._lk_description["ports"]
    assert ports["plan"]["json"] is True and ports["status"]["json"] is True
    assert int(ports["status"]["hash"], 16) == codec.json_hash(Status)
    s = lk.System("sheet")
    source = s.add(Source(), "source")
    s.add(box, "box", plan=source.plan)
    sink = s.add(Sink(), "sink", echo=box.echo, status=box.status)
    deployment = lk.Deployment(s, realtime=False)
    deployment.place(source, hz=100.0)
    deployment.place(box, hz=100.0)
    deployment.place(sink)
    sheet = deployment.describe()["components"]["sheet.box"]["ports"]
    assert sheet["status"]["hash"] == f"{codec.json_hash(Status):016x}", sheet["status"]


def test_a_box_whose_tag_names_another_hash_is_refused(tmp_path):
    box = build(codec.json_hash(JointCommandSequence) ^ 1, codec.json_hash(Status), tmp_path)
    with pytest.raises(ValueError, match="schema hash"):
        run(box, [plan(1)])


def test_json_round_trip_of_a_plain_dataclass_and_a_message():
    assert codec.from_json(Status, codec.to_json(Status("a", 1, 2))) == Status("a", 1, 2)
    p = plan(2)
    back = codec.from_json(JointCommandSequence, codec.to_json(p))
    assert codec.to_json(back) == codec.to_json(p)
    assert codec.json_hash(Status) != codec.json_hash(JointCommandSequence)
