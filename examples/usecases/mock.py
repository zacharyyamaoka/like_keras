"""Mock boxes for wiring a system before its components exist.

like_keras is in charge of the communication between components, never the work inside one (Zach, 2026-12-02:
"You can use mock implementation that forward like random messages and use wait timers inside to simulate work").
So a use case here is only its wiring and its placement; every box is a `Mock`:

    class Detector(Mock):
        frame = lk.In(Frame, queue=2)          # declare the ports, nothing else
        detection = lk.Out(Detection)

    detector = Detector(work_s=0.040)          # each step sleeps 40 ms (the work), then sends a random Detection

- **What a Mock sends:** one message per `Out` per step, its fields filled at random (a field named `stamp` gets
  `now()`). A robot_msgs type, or any type with a rule about its fields, gets a maker: `make = {"state": servo_state}`
  on the class, `servo_state(box) -> ServoState`.
- **What a Mock counts, on its own clock:** its steps, the wall time between its first and last step, and how many
  times each input held a value. It writes them to `<report dir>/<its path>.json` when it deactivates. WHY its own
  file and not the `metrics` port: the harness checks what the runtime reported against it, so it must not travel
  through the same path (an independent oracle), and a file written in `deactivate` is also the proof that every
  process stopped cleanly.
- **What a Mock reports:** like_keras gives a component no port (CONTRACT §15 A75), so a Mock declares its own
  `metrics` and `health` (monitor streams, std/* types) and fills them from the runtime's report (`runtime_report`)
  and from an exception in its step (`forward_raised`), the rule like_keras's health facility had until A75.
"""

from __future__ import annotations

import dataclasses
import json
import os
import pathlib
import random
import time
import typing
from collections.abc import Mapping
from typing import Any

import like_keras as lk
from like_keras.component import message_type, path

WORDS = ("pet", "paper", "can", "glass", "film", "residue")


def report_dir(system: str) -> pathlib.Path:
    """Where the mocks of the deployment whose top-level System is `system` write their counts. WHY derived from the
    name and not a param: a mock rebuilt in another process (dora) must find it with no argument threaded through
    every use case's wiring."""
    # WHY /tmp spelled out, not tempfile.gettempdir(): a node inherits its daemon's TMPDIR, not the launcher's
    return pathlib.Path("/tmp/lk-mock") / system


def random_value(annotation: Any, name: str, stamp: float, rng: random.Random) -> Any:
    """A value for one field of a plain-dataclass message, from its annotation."""
    origin, arguments = typing.get_origin(annotation), typing.get_args(annotation)
    if name == "stamp":
        return stamp
    if annotation is float:
        return rng.random()
    if annotation is bool:
        return rng.random() < 0.5
    if annotation is int:
        return rng.randrange(1000)
    if annotation is str:
        return rng.choice(WORDS)
    if origin in (tuple, list):
        inner = arguments[0] if arguments else float
        return tuple(random_value(inner, name, stamp, rng) for _ in range(3))
    if origin is not None and isinstance(origin, type) and issubclass(origin, Mapping):
        return {word: rng.random() for word in WORDS[:3]}
    if dataclasses.is_dataclass(annotation):
        return random_message(annotation, stamp, rng)
    raise TypeError(f"mock: no random value for a field {name}: {annotation!r}. Fix: give the Mock a maker, "
                    f'make = {{"<out port>": function}}')


def random_message(kind: type, stamp: float, rng: random.Random) -> Any:
    """`kind` (a frozen dataclass of a catalogue) with every field filled at random; `stamp` fields carry `stamp`."""
    hints = typing.get_type_hints(kind)
    return kind(**{field.name: random_value(hints[field.name], field.name, stamp, rng)
                   for field in dataclasses.fields(kind)})


class Mock(lk.Component):
    """A stand-in box: its ports are its whole definition. Each step it sleeps `work_s`, then sends one random
    message on every Out (with probability `chance`: below 1.0 it is an event source, a user or a detection)."""

    make: typing.ClassVar[dict[str, Any]] = {}  # out port -> function(box) -> message, where random will not do
    # its own reporting streams (CONTRACT §15 A75): the harness fans every box's in, `.metrics` and `.health`
    metrics = lk.Out("std/Metrics", monitor=True)
    health = lk.Out("std/DiagnosticRecord", monitor=True)

    @dataclasses.dataclass(frozen=True)
    class Config:
        work_s: float = 0.0  # the work one step stands for, slept
        chance: float = 1.0  # the probability that a step sends its outputs
        seed: int = 0

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        # WHY checked here: a maker named after its port is shadowed, in the class body, by the port itself
        # (`make = {"plan": plan}` then holds the Out), and the first sign was a TypeError in a running node
        for port, maker in cls.make.items():
            if port not in cls._lk_outs:
                raise TypeError(f"{cls.__qualname__}.make names {port!r}, which is no Out of it ({', '.join(cls._lk_outs)})")
            if not callable(maker):
                raise TypeError(f"{cls.__qualname__}.make[{port!r}] is {type(maker).__name__}, not a function. Fix: "
                                f"name the maker differently from the port, e.g. make_{port}")

    def activate(self) -> None:
        self.steps, self.first, self.last, self.seen = 0, 0.0, 0.0, {}
        self.rng = random.Random(self.config.seed)

    def forward(self, **inputs: Any) -> Any:
        wall = time.monotonic()
        self.first = self.first or wall
        self.last = wall
        self.steps += 1
        for name, value in inputs.items():
            if value is not None:
                self.seen[name] = self.seen.get(name, 0) + 1
        if self.config.work_s:
            time.sleep(self.config.work_s)
        outs = type(self)._lk_outs
        if not outs or self.rng.random() >= self.config.chance:
            return None
        made = tuple(None if name in REPORTS else self.message(name) for name in outs)
        return made[0] if len(made) == 1 else made

    def runtime_report(self, report) -> None:
        Header, Metrics = message_type("std/Header"), message_type("std/Metrics")
        self.send("metrics", Metrics(header=Header(stamp=report.now), path=report.path, names=tuple(report.numbers),
                                     values=[float(value) for value in report.numbers.values()]))
        self.send("health", health_record(report.path, report.now, report.mode, report.uptime_s, *_condition(report),
                                          report.stale_inputs))

    def forward_raised(self, error: BaseException) -> None:
        self.send("health", health_record(path(self), self.now(), "operational", 0.0, "error", "Exception",
                                          f"{type(error).__name__}: {error}", ()))

    def message(self, port: str) -> Any:
        maker = type(self).make.get(port)
        if maker is not None:
            return maker(self)
        return random_message(message_type(type(self)._lk_ports[port].type), self.now(), self.rng)

    def deactivate(self) -> None:
        where = path(self)
        span = self.last - self.first
        row = {
            "path": where,
            "steps": self.steps,
            "span_s": span,
            "hz": (self.steps - 1) / span if span > 0 else 0.0,
            "seen": self.seen,
            "inputs": [name for name in type(self)._lk_ins],
            "pid": os.getpid(),
        }
        folder = report_dir(where.split(".")[0])
        folder.mkdir(parents=True, exist_ok=True)
        (folder / f"{where}.json").write_text(json.dumps(row))


REPORTS = ("metrics", "health")  # a Mock's own reporting ports: never a random message


def _condition(report) -> tuple[str, str, str]:
    """(level, code, message) from the runtime's report: like_keras's health facility's rule until A75."""
    if report.error:
        return "error", "Exception", report.error
    if report.logged_error:
        return "error", "ErrorLogged", report.logged_error
    if report.stale_inputs:
        return "warn", "InputStale", f"stale: {', '.join(report.stale_inputs)}"
    if report.overruns:
        return "warn", "Overrun", f"{report.overruns} ticks skipped"
    if report.warning:
        return "warn", "WarningLogged", report.warning
    return ("ok" if report.mode != "initialization" else "unknown"), "", ""


def health_record(where: str, stamp: float, mode: str, uptime_s: float, level: str, code: str, message: str,
                  stale: tuple[str, ...]):
    Header, DiagnosticRecord = message_type("std/Header"), message_type("std/DiagnosticRecord")
    return DiagnosticRecord(header=Header(stamp=stamp), path=where, level=level, code=code, message=message, mode=mode,
                            expected_period_s=1.0, uptime_s=uptime_s, stale_inputs=tuple(stale))


class _Tap(lk.Component):
    """Append every record of one facility port to a JSON-lines file."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        path: str = "tap.jsonl"

    def write(self, row: dict) -> None:
        with open(self.config.path, "a") as file:
            file.write(json.dumps(row) + "\n")


class MetricsTap(_Tap):
    value = lk.In("std/Metrics", queue=256)

    def forward(self, value):
        numbers = dict(zip(value.names, (float(number) for number in value.values), strict=True))
        self.write({"path": value.path, "stamp": value.header.stamp, **numbers})


class HealthTap(_Tap):
    value = lk.In("std/DiagnosticRecord", queue=256)

    def forward(self, value):
        self.write({"path": value.path, "level": value.level, "code": value.code, "mode": value.mode,
                    "message": value.message, "stale_inputs": list(value.stale_inputs)})


__all__ = ["REPORTS", "HealthTap", "MetricsTap", "Mock", "random_message", "report_dir"]
