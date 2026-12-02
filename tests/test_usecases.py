"""Every use case in examples/usecases communicates as its placement says, on every backend it names.

Zach, 2026-12-02: "there are so many use cases throughout this code base where we are planning to use like keras
systems etc, and wire together things I want you to basically like make sure each of thoose use cases is working."
Each use case is the wiring and the placement of one consumer with mock boxes (examples/usecases/mock.py); the
harness runs it for a few seconds of real time and lists what went wrong (examples/usecases/harness.py: rates,
delivery, a clean stop in every process, facilities, the process count, nothing left running).

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test python kpi/run.py \
        ../tests/test_usecases.py

The dora cases need a private dora (bwrap --unshare-net, as kpi/run.py runs the dora suites).
"""

from __future__ import annotations

import os

import pytest

from examples.usecases import harness

CASES = [(name, backend_name) for name in harness.names()
         for backend_name in getattr(harness.load(name), "BACKENDS", ("inproc", "dora"))]


@pytest.mark.parametrize(("name", "backend_name"), CASES, ids=[f"{name}-{backend_name}" for name, backend_name in CASES])
def test_usecase_communicates(name, backend_name, request):
    if backend_name == "dora":
        request.getfixturevalue("private_dora")
    report = harness.run(name, backend_name)
    # WHY the tier: a 1 kHz Python loop's rate on this loaded, powered workstation is a timing limit, asserted as the
    # ruler asserts its own (`timing` marker): only with KPI_TIER=timing, on a quiet host (harness.TIMING_FROM_HZ)
    wrong = report["problems"] if os.environ.get("KPI_TIER") == "timing" else harness.hard(report["problems"])
    assert not wrong, "\n" + harness.table(report)
