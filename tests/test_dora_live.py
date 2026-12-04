"""Live graph changes across processes on dora 1.x (CONTRACT §15 A56; Zach's "One Way to Change a Running Robot",
gap 3): a running dora dataflow gains a process, wires it, replaces it (State migrated) and removes it, while the
processes that were there from the start never restart: same pid, and a step count that only grows.

    /home/bam/like_keras/.venv/bin/python /home/bam/like_keras/kpi/run.py ../tests/test_dora_live.py

It needs a private dora (bwrap --unshare-net, as kpi/run.py runs the dora suites).
"""

from __future__ import annotations

import dataclasses
import json
import os
import pathlib
import time

import pytest

import like_keras as lk
from kpi.support.lk import backend
from like_keras.backends import LiveChangeUnsupported
from like_keras.system import set_config
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

HZ = 50.0


def value(number: float) -> JointState:
    return JointState(name=("k",), position=[float(number)], header=Header(stamp=time.time()))


def seen(message) -> float | None:
    return None if message is None else float(message.position[0])


@dataclasses.dataclass(frozen=True)
class LogParams:
    path: str


class _Logs:
    """Not a component: one JSON line per step, with the pid of the process that stepped."""

    def _log(self, **row) -> None:
        if not hasattr(self, "_file"):
            self._file = open(self.params.path, "a", encoding="utf-8")  # noqa: SIM115 - for the component's life
        self._file.write(json.dumps({"who": type(self).__name__, "pid": os.getpid(), "wall": time.time(), **row})
                         + "\n")
        self._file.flush()


class Ticker(_Logs, lk.Component):
    """The source: 1, 2, 3, ... from its State, so a restart (State back to 0) would show."""

    count = lk.Out(JointState)
    Params = LogParams

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        self._log(n=self.state.n)
        return value(self.state.n)


class Reader(_Logs, lk.Component):
    """A running reader with a spare optional input a live change wires and unwires."""

    count = lk.In(JointState)
    extra = lk.In(JointState, optional=True)
    Params = LogParams

    @dataclasses.dataclass
    class State:
        steps: int = 0

    def forward(self, count, extra):
        self.state.steps += 1
        self._log(steps=self.state.steps, count=seen(count), extra=seen(extra))


class Doubler(_Logs, lk.Component):
    """Added live, in a process of its own."""

    count = lk.In(JointState)
    doubled = lk.Out(JointState)
    Params = LogParams

    @dataclasses.dataclass
    class State:
        seen: int = 0

    def forward(self, count):
        if count is None:
            return None
        self.state.seen += 1
        self._log(seen=self.state.seen, count=seen(count))
        return value(2 * seen(count))


class DoublerV2(_Logs, lk.Component):
    """Doubler's ports; its State calls `seen` `frames` (migrated with renames=) and adds a field."""

    count = lk.In(JointState)
    doubled = lk.Out(JointState)
    Params = LogParams

    @dataclasses.dataclass
    class State:
        frames: int = 0
        version: int = 2

    def forward(self, count):
        if count is None:
            return None
        self.state.frames += 1
        self._log(frames=self.state.frames, count=seen(count))
        return value(2 * seen(count))


def rows(log: pathlib.Path, who: str) -> list[dict]:
    if not log.exists():
        return []
    found = []
    for line in log.read_text().splitlines():
        try:
            row = json.loads(line)
        except ValueError:  # a line being written
            continue
        if row["who"] == who:
            found.append(row)
    return found


def wait_for(predicate, timeout_s: float = 30.0, what: str = "") -> None:
    deadline = time.monotonic() + timeout_s
    while not predicate():
        assert time.monotonic() < deadline, f"timed out: {what}"
        time.sleep(0.05)


def steady(log: pathlib.Path, who: str, key: str) -> None:
    """`who` ran in one process the whole time and never restarted: one pid, `key` 1, 2, 3, ... with no gap."""
    got = rows(log, who)
    assert {row["pid"] for row in got} == {got[0]["pid"]}, f"{who} restarted: pids {sorted({r['pid'] for r in got})}"
    assert [row[key] for row in got] == list(range(1, len(got) + 1)), f"{who}'s {key} restarted or skipped"


def two_running(name: str, log: pathlib.Path) -> tuple[lk.Deployment, Ticker, Reader]:
    s = lk.System(name)
    ticker = s.add(Ticker(path=str(log)), "ticker")
    reader = s.add(Reader(path=str(log)), "reader", count=ticker.count)
    deployment = lk.Deployment(s, backend=backend("dora"))
    deployment.place(ticker, process="source", hz=HZ)
    deployment.place(reader, process="sink", hz=HZ)
    return deployment, ticker, reader


def test_a_process_is_added_wired_replaced_and_removed_live(tmp_path, private_dora):
    log = tmp_path / "steps.jsonl"
    deployment, ticker, reader = two_running(f"live_{os.getpid()}", log)
    deployment.start()
    try:
        wait_for(lambda: len(rows(log, "Reader")) > 10, what="the dataflow stepping")

        # 1. add a process and wire it both ways, in one change: it reads the ticker, the running reader reads it
        doubler = Doubler(path=str(log))
        with deployment.live as live:
            live.add(doubler, "doubler", process="doubler", hz=HZ, count=ticker.count)
            live.connect(doubler.doubled, reader.extra)
        wait_for(lambda: len(rows(log, "Doubler")) > 10, what="the added process stepping")
        wait_for(lambda: any(row["extra"] is not None for row in rows(log, "Reader")), what="the new wire delivering")
        doubled = [row for row in rows(log, "Reader") if row["extra"] is not None]
        assert all(row["extra"] % 2 == 0 for row in doubled), doubled[:3]

        # 2. replace it with a new class (new code, a new process): its State carried over, a field renamed
        v1_pid = rows(log, "Doubler")[0]["pid"]
        v2 = DoublerV2(path=str(log))
        report = deployment.live.replace(doubler, v2, renames={"seen": "frames"})
        wait_for(lambda: len(rows(log, "DoublerV2")) > 10, what="the replacement stepping")
        last_v1 = rows(log, "Doubler")[-1]["seen"]
        first_v2 = rows(log, "DoublerV2")[0]["frames"]
        assert first_v2 == last_v1 + 1, f"State not carried: V1 ended at {last_v1}, V2 began at {first_v2}"
        assert report.copied == {"frames": "seen"} and report.defaulted == ("version",), report
        assert rows(log, "DoublerV2")[0]["pid"] != v1_pid, "a replace runs the new code in a new process"
        # make before break: the new process was up before the old one's last step, so the switch is about a tick
        # (13 ms measured at 50 Hz on the loaded workstation; dora's own `node replace` took 1.55 s, live.py)
        gap = rows(log, "DoublerV2")[0]["wall"] - rows(log, "Doubler")[-1]["wall"]
        assert gap < 3 / HZ, f"the switch took {gap * 1000:.0f} ms, over 3 ticks"
        replaced_at = time.time()
        wait_for(lambda: any(row["extra"] is not None and row["wall"] > replaced_at for row in rows(log, "Reader")),
                 what="the reader reading the replacement")

        # 3. unwire and remove it, in one change
        with deployment.live as live:
            live.disconnect(reader.extra)
            live.remove(v2)
        removed_at = time.time()
        wait_for(lambda: sum(row["wall"] > removed_at + 0.5 for row in rows(log, "Reader")) > 10,
                 what="the reader stepping after the remove")
        after = [row for row in rows(log, "Reader") if row["wall"] > removed_at + 0.5]
        assert all(row["extra"] is None for row in after), "an unwired optional input reads None"
        assert not [row for row in rows(log, "DoublerV2") if row["wall"] > removed_at + 0.5], "it still steps"
        assert set(deployment._system._children) == {"ticker", "reader"}
    finally:
        deployment.stop()
    steady(log, "Ticker", "n")
    steady(log, "Reader", "steps")


def test_what_dora_cannot_wire_is_refused_and_nothing_changes(tmp_path, private_dora):
    """dora 1.2.0 refuses `dora node connect` from an output that may publish directly over Zenoh (#4063): an
    output of a process that ran from the start, to a running process that did not read it then. Refused before
    anything changes. A running process that already reads that output gains a reader inside it instead (no dora
    edge is needed), and a Config change of a component in another process is refused, naming the fix."""
    log = tmp_path / "steps.jsonl"
    deployment, ticker, reader = two_running(f"refuse_{os.getpid()}", log)
    s = deployment._system
    lone = s.add(Ticker(path=str(tmp_path / "lone.jsonl")), "lone")
    loner = s.add(Reader(path=str(tmp_path / "loner.jsonl")), "loner", count=lone.count)
    deployment.place(lone, process="lone", hz=HZ)
    deployment.place(loner, process="loner", hz=HZ)
    deployment.start()
    try:
        wait_for(lambda: len(rows(log, "Reader")) > 10, what="the dataflow stepping")
        with pytest.raises(LiveChangeUnsupported, match="#4063"):
            deployment.live.connect(ticker.count, loner.extra)
        assert not any(binding.dst.owner is loner and binding.dst.name == "extra" for binding in s._bindings)

        deployment.live.connect(ticker.count, reader.extra)  # "sink" reads ticker.count already: wired inside it
        connected_at = time.time()
        wait_for(lambda: any(row["extra"] is not None and row["wall"] > connected_at for row in rows(log, "Reader")),
                 what="the in-process wire delivering")
        wait_for(lambda: sum(row["wall"] > connected_at + 0.5 for row in rows(log, "Reader")) > 10, what="steps")
        late = [row for row in rows(log, "Reader") if row["wall"] > connected_at + 0.5]
        assert all(row["extra"] == row["count"] for row in late), late[:3]

        with pytest.raises(LiveChangeUnsupported, match="its own process"):
            set_config(reader, LogParams(path=str(tmp_path / "elsewhere.jsonl")))
    finally:
        deployment.stop()
    steady(log, "Ticker", "n")
    steady(log, "Reader", "steps")
