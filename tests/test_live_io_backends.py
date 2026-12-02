"""Rule 9 of `like_keras.live_io` (CONTRACT §15 A63): a recipe behaves the same on every backend.

The rally of examples/live_io/rally.py, with a scribe on each ball port, runs on `inproc` and on `dora`, with Ping
and Pong in one group and in two (under dora: two OS processes), on the logical clock and in real time:

- on the logical clock the balls and the times they were sent are exact, and the same on both backends;
- in real time the balls and their order are the same; the times belong to the wall clock.

Written before the code it judges. The dora cases need a private dora (bwrap --unshare-net, as kpi/run.py runs the
dora suites); in the shared network namespace they skip, which is not a pass.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test python kpi/run.py \
        ../tests/test_live_io_backends.py
"""

from __future__ import annotations

import json
import time

import pytest

import like_keras as lk
from examples.live_io import rally
from kpi.support.lk import backend as load_backend
from like_keras.live_io import how, live_io

BACKENDS = ("inproc", "dora")


class PingOnAThread(rally.Ping):
    """The example's recipe, unchanged, run on the turn-taking thread instead of as a built generator."""

    forward = live_io(rally.Ping.forward.__wrapped__, threaded=True)


class PingLaggedOnAThread(rally.PingLagged):
    forward = live_io(rally.Ping.forward.__wrapped__, threaded=True)


# What each scribe wrote on the logical clock at 10 Hz: (the time the ball was sent, its number).
# One group: Pong runs in the tick Ping published in. Two groups: every edge is one tick late (CONTRACT §5.4).
EXPECTED = {
    1: {"hit": [(0.0, 1), (0.1, 3), (0.2, 5)], "returned": [(0.0, 2), (0.1, 4), (0.2, 6)]},
    2: {"hit": [(0.0, 1), (0.2, 3), (0.4, 5)], "returned": [(0.1, 2), (0.3, 4), (0.5, 6)]},
}


def run(backend_name: str, groups: int, tmp_path, request, realtime: bool, threaded: bool = False):
    """The rally on one backend; returns {"hit": [...], "returned": [...]} as the scribes wrote them."""
    if backend_name == "dora":
        request.getfixturevalue("private_dora")
    folder = tmp_path / f"{backend_name}-{groups}-{'real' if realtime else 'lockstep'}"
    folder.mkdir()
    ping = None if not threaded else PingLaggedOnAThread() if groups == 1 else PingOnAThread()
    court = rally.court(groups=groups, transcript=str(folder), name=f"court_{backend_name}_{groups}", ping=ping)
    assert how(court.ping).runs_as == ("thread" if threaded else "generator")
    dep = lk.Deployment(court, backend=load_backend(backend_name), realtime=realtime)
    rally.place(dep, court, groups=groups, hz=10 if not realtime else 20,
                separate_processes=backend_name == "dora")
    if realtime:
        # WHY wait for the balls and not for a time: how soon a process is up belongs to the machine's load, and this
        # test is about WHICH balls are played. Three returns, or 60 s, whichever comes first.
        dep.start()
        returned, deadline = folder / "returned.jsonl", time.monotonic() + 60.0
        while time.monotonic() < deadline and not (returned.exists() and len(returned.read_text().splitlines()) >= 3):
            time.sleep(0.1)
        time.sleep(0.3)  # the last return's own line, and any ball that should NOT follow it
    else:
        dep.start(until=1.0)
    dep.stop()
    out = {}
    for tag in ("hit", "returned"):
        rows = [json.loads(line) for line in (folder / f"{tag}.jsonl").read_text().splitlines()]
        out[tag] = [(round(row["sent"], 6), row["rally"]) for row in rows]
    return out


@pytest.mark.parametrize("threaded", [False, True], ids=["built", "threaded"])
@pytest.mark.parametrize("groups", [1, 2], ids=["one-group", "two-groups"])
@pytest.mark.parametrize("backend_name", BACKENDS)
def test_the_rally_is_exact_on_the_logical_clock(backend_name, groups, threaded, tmp_path, request):
    assert run(backend_name, groups, tmp_path, request, realtime=False, threaded=threaded) == EXPECTED[groups]


@pytest.mark.parametrize("groups", [1, 2], ids=["one-group", "two-groups"])
@pytest.mark.parametrize("backend_name", BACKENDS)
def test_the_rally_plays_the_same_balls_in_real_time(backend_name, groups, tmp_path, request):
    seen = run(backend_name, groups, tmp_path, request, realtime=True)
    assert [rally for _, rally in seen["hit"]] == [1, 3, 5]
    assert [rally for _, rally in seen["returned"]] == [2, 4, 6]
    assert [sent for sent, _ in seen["hit"]] == sorted(sent for sent, _ in seen["hit"])


def test_ten_lockstep_runs_of_a_recipe_are_identical(tmp_path, request):
    """The lockstep gate's property (CONTRACT §5.5, criterion 10) for a System with a recipe in it, on the thread."""
    runs = []
    for index in range(10):
        folder = tmp_path / str(index)
        folder.mkdir()
        runs.append(run("inproc", 2, folder, request, realtime=False, threaded=True))
    assert all(one == runs[0] for one in runs) and runs[0] == EXPECTED[2]
