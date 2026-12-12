"""A served deployment for tests/test_a88_lifecycle.py's `lk lifecycle` cases (CONTRACT §15 A88). Nothing opens a
device.

    lk run a88_target:deployment --name a88:cli     a source and a sink with lifecycle hooks, and a manager "pipeline"
"""

from __future__ import annotations

import dataclasses

import like_keras as lk


class Source(lk.Component):
    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def configure(self) -> None:
        self.state.n = 0

    def cleanup(self) -> None:
        pass

    def forward(self):
        self.state.n += 1
        return self.state.n


class Sink(lk.Component):
    count = lk.In(int)
    seen = lk.Out(int)

    def configure(self) -> None:
        pass

    def cleanup(self) -> None:
        pass

    def forward(self, count):
        return count


def deployment() -> lk.Deployment:
    system = lk.System("a88")
    source = system.add(Source(), "source")
    sink = system.add(Sink(), "sink", count=source.count)
    system.expose(sink.seen)
    built = lk.Deployment(system)
    built.place(source, hz=50)
    built.place(sink, hz=50)
    built.lifecycle.manager("pipeline", [source, sink])  # registered before start(), so `lk lifecycle` reaches it
    return built
