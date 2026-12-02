"""Lane dora's tests of what "first class" means for the dora backend (Zach, 2026-12-02: "Dora RS support first
class"), each written before the fix it judges:

1. A System whose message types come from a catalogue of its own (CONTRACT §15 A61, the README's `register(...)` at
   import) runs across dora processes. Before: every node died at start-up with `KeyError: '<type>'`, because a node
   looked its port types up before it had imported the module that registers them.
2. `start()` returns only with every node stepping. A node that never starts makes it raise, naming the node and
   where its output is, and no dataflow is left running. Before: `start()` waited 30 s and returned as if all was
   well, while dora restarted the dead nodes forever.
3. A type that no catalogue has in the node's process is refused at once, naming the type and the fix.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test python kpi/run.py \
        ../tests/test_dora_first_class.py

It needs a private dora (bwrap --unshare-net, as kpi/run.py runs the dora suites).
"""

from __future__ import annotations

import dataclasses
import json
import os
import time
import types

import pytest

import like_keras as lk
from kpi.support.lk import backend
from like_keras import catalogue
from like_keras.catalogue import Catalogue, register

first = register(Catalogue("first_class_msgs", version="0.1"))  # registered when this module is imported


@first.message("first_class/Tick")
@dataclasses.dataclass(frozen=True)
class Tick:
    number: int
    stamp: float


late = Catalogue("late_msgs", version="0.1")  # NOT registered at import: only the test's own process registers it


@late.message("late/Tick")
@dataclasses.dataclass(frozen=True)
class LateTick:
    number: int


class Counter(lk.Component):
    tick = lk.Out(Tick)

    def activate(self):
        self.number = 0

    def forward(self):
        self.number += 1
        return Tick(number=self.number, stamp=self.now())


class TickLog(lk.Component):
    tick = lk.In(Tick, queue=64)

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = "ticks.jsonl"

    def forward(self, tick):
        with open(self.params.path, "a") as file:
            file.write(json.dumps({"number": tick.number, "pid": os.getpid()}) + "\n")


class LateCounter(lk.Component):
    tick = lk.Out(LateTick)

    def forward(self):
        return LateTick(number=1)


class LateLog(lk.Component):
    tick = lk.In(LateTick, queue=8)

    def forward(self, tick):
        return None


def two_processes(name: str, source: lk.Component, sink: lk.Component) -> lk.Deployment:
    s = lk.System(name)
    s.add(source, "source")
    s.add(sink, "sink", tick=s.source.tick)
    dep = lk.Deployment(s, backend=backend("dora"))
    dep.place(s.source, process="source", hz=50)
    dep.place(s.sink, process="sink")
    return dep


def running(name: str) -> bool:
    from like_keras.backends import dora

    code, listing = dora.call("list", timeout=30)  # a stopped dataflow stays listed, as Finished or Failed
    return code == 0 and any(line.split()[1:3] == [name, "Running"] for line in listing.splitlines()[1:])


def test_own_catalogue_crosses_dora_processes(tmp_path, request):
    request.getfixturevalue("private_dora")
    log = tmp_path / "ticks.jsonl"
    dep = two_processes(f"own_catalogue_{os.getpid()}", Counter(), TickLog(path=str(log)))
    begun = time.monotonic()
    try:
        dep.start()
        took = time.monotonic() - begun
        time.sleep(2.0)
    finally:
        dep.stop()
    assert took < 20.0, f"start() took {took:.1f} s"
    got = [json.loads(line) for line in log.read_text().splitlines()] if log.exists() else []
    assert len(got) >= 50, f"the reader got {len(got)} ticks in 2 s at 50 Hz"
    numbers = [row["number"] for row in got]
    assert numbers == sorted(numbers), "ticks arrived out of order"
    assert {row["pid"] for row in got} != {os.getpid()}, "the reader ran in the launching process"


def test_start_raises_when_a_node_never_starts(tmp_path, request, monkeypatch):
    request.getfixturevalue("private_dora")
    from like_keras.backends.dora import emit

    real = emit.sys  # every node's interpreter becomes /bin/false: it exits before like_keras is imported
    monkeypatch.setattr(emit, "sys", types.SimpleNamespace(executable="/bin/false", path=real.path,
                                                           prefix=real.prefix, base_prefix=real.base_prefix))
    name = f"never_starts_{os.getpid()}"
    dep = two_processes(name, Counter(), TickLog(path=str(tmp_path / "ticks.jsonl")))
    begun = time.monotonic()
    try:
        with pytest.raises((RuntimeError, TimeoutError)) as refused:
            dep.start()
        took = time.monotonic() - begun
        text = str(refused.value)
        assert "source" in text and "sink" in text, f"the error does not name the nodes: {text}"
        assert str(emit.directory_of(name)) in text, f"the error does not say where the nodes' output is: {text}"
        assert took < 45.0, f"start() raised after {took:.1f} s"
        assert not running(name), "the dataflow was left running after start() raised"
    finally:
        dep.stop()


def test_a_type_on_no_catalogue_in_the_node_is_refused_at_once(request):
    request.getfixturevalue("private_dora")
    register(late)
    name = f"late_type_{os.getpid()}"
    dep = two_processes(name, LateCounter(), LateLog())
    begun = time.monotonic()
    try:
        with pytest.raises(RuntimeError, match="late/Tick") as refused:
            dep.start()
        took = time.monotonic() - begun
        assert "register" in str(refused.value), f"the refusal does not say the fix: {refused.value}"
        assert took < 15.0, f"start() raised after {took:.1f} s"
        assert not running(name), "the dataflow was left running after start() raised"
    finally:
        dep.stop()
        catalogue._catalogues.pop("late_msgs", None)
        catalogue._changed()
