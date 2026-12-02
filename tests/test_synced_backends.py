"""Synced inputs with a known truth, on every backend (CONTRACT §15 A65).

The cell of examples/synced/cell.py: an arm sending its tool position at 100 Hz, a camera at 15 frames a second whose
frames arrive 50 ms after the shutter fired, and five ways to pair a frame with a joint reading. The truth (where
the tool was when the shutter fired) is a function of time, so each pairing's error is known exactly.

- on the logical clock the three synced rules stay inside their bounds, and the two ways like_keras had before do
  not, on `inproc` and on `dora` (a process per component);
- the pairs are the same on both backends, frame for frame.

Written before the code it judges. The dora cases need a private dora (bwrap --unshare-net, as kpi/run.py runs the
dora suites); in the shared network namespace they skip, which is not a pass.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test python kpi/run.py \
        ../tests/test_synced_backends.py
"""

from __future__ import annotations

import pathlib
import statistics
import time

import pytest

import like_keras as lk
from examples.synced import cell
from kpi.support.lk import backend as load_backend

BACKENDS = ("inproc", "dora")
SECONDS = 10.0
RUNS: dict[str, dict] = {}


def run(backend_name: str, tmp_path_factory, request) -> dict:
    """The cell for 10 s of logical time on one backend, once per session: {consumer: [(frame, joints stamp, mm)]}."""
    if backend_name not in RUNS:
        if backend_name == "dora":
            request.getfixturevalue("private_dora")
        folder = tmp_path_factory.mktemp(f"synced-{backend_name}")
        system = cell.build(name=f"cell_{backend_name}", transcript=str(folder))
        dep = lk.Deployment(system, backend=load_backend(backend_name), realtime=False)
        cell.place(dep, system, separate_processes=backend_name == "dora")
        dep.start(until=SECONDS)
        dep.stop()
        RUNS[backend_name] = cell.pairings(str(folder))
    return RUNS[backend_name]


@pytest.mark.parametrize("backend_name", BACKENDS)
def test_each_rule_stays_inside_its_bound_against_the_truth(backend_name, tmp_path_factory, request):
    found = run(backend_name, tmp_path_factory, request)
    typical = {who: statistics.mean(mm for _, _, mm in rows) for who, rows in found.items()}
    worst = {who: max(mm for _, _, mm in rows) for who, rows in found.items()}
    frames = int(SECONDS * cell.CAMERA_HZ)
    # the tool moves at up to 0.5 m/s: 1 ms of mismatch is up to 0.5 mm
    assert worst["interpolate"] <= 0.05, "interpolated to the shutter time: the truth to within the line's curvature"
    assert typical["nearest"] <= 1.3 and worst["nearest"] <= 2.6, "at most half a joint period (5 ms) away"
    assert typical["latest"] <= 2.6 and worst["latest"] <= 5.1, "at most one joint period (10 ms) old"
    assert typical["latest_input"] >= 8.0, "today's latest input: the reading from when the frame ARRIVED"
    assert typical["one_of_each"] >= 2.0, "today's one-from-each-queue: paired by arrival order"
    for who in ("latest", "nearest", "interpolate"):
        assert len(found[who]) >= frames - 3, f"{who}: nearly every frame is matched"


def test_the_pairs_are_the_same_on_both_backends(tmp_path_factory, request):
    """The lockstep rule (CONTRACT §5.5) for synced inputs: which reading a frame gets depends on the stamps, so a
    process per component changes nothing."""
    inproc, dora = (run(name, tmp_path_factory, request) for name in BACKENDS)
    for who in ("latest", "nearest", "interpolate"):
        assert inproc[who] == dora[who] and inproc[who], who


def variant(backend_name: str, tmp_path, request, **how) -> list:
    """The interpolating consumer alone, placed or clocked another way: what it paired."""
    if backend_name == "dora":
        request.getfixturevalue("private_dora")
    realtime, seconds = how.pop("realtime", False), how.pop("seconds", 3.0)
    system = cell.build(name=f"cell_{backend_name}_{'rt' if realtime else 'rl'}", transcript=str(tmp_path),
                        consumers=("interpolate",))
    dep = lk.Deployment(system, backend=load_backend(backend_name), realtime=realtime)
    cell.place(dep, system, separate_processes=backend_name == "dora", **how)
    if realtime:
        # WHY wait for the pairings and not for a time: how soon a process is up belongs to the machine's load, and
        # this test is about WHAT is paired. 20 pairings, or 60 s, whichever comes first.
        dep.start()
        written, deadline = pathlib.Path(tmp_path) / "interpolate.jsonl", time.monotonic() + 60.0
        while time.monotonic() < deadline and not (written.exists() and len(written.read_text().splitlines()) >= 20):
            time.sleep(0.1)
    else:
        dep.start(until=seconds)
    dep.stop()
    return cell.pairings(str(tmp_path))["interpolate"]


@pytest.mark.parametrize("backend_name", BACKENDS)
def test_a_rate_less_consumer_gets_the_same_pairs(backend_name, tmp_path, tmp_path_factory, request):
    """Placed with no rate, a synced component steps when a message arrives; with hz it steps on its clock. The
    pairs do not depend on which: they are the frames' own stamps against the joints' own stamps."""
    stepped = run(backend_name, tmp_path_factory, request)["interpolate"]
    rate_less = variant(backend_name, tmp_path, request, rate_less=True)
    assert len(rate_less) >= 40 and rate_less == stepped[:len(rate_less)]


@pytest.mark.parametrize("backend_name", BACKENDS)
def test_real_time_keeps_the_interpolated_pair_inside_its_bound(backend_name, tmp_path, request):
    """Real threads and processes: when a frame is matched belongs to the wall clock; what it is matched with does
    not. Every pair is still the joints for the shutter time."""
    pairs = variant(backend_name, tmp_path, request, realtime=True)
    assert len(pairs) >= 20, "20 frames matched within 60 s"
    assert max(mm for _, _, mm in pairs) <= 0.05
