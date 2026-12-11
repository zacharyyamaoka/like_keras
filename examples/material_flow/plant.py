"""A material-recovery line as a like_keras System, with no robot type anywhere (CONTRACT §15 A61).

    feeder --stream--> sorter --pet--> baler --bale--> ledger

The message types are plain frozen dataclasses on a catalogue of their own (`flow_msgs`); like_keras finds them by
registry name exactly as it finds robot_msgs' (`control/ServoState`). like_keras gives a component no port of its own
(CONTRACT §15 A75), so how a station reports is this domain's: the baler says what happened on `notes` (its log lines,
heard in the `log_record` hook), the sorter says how it is doing on `status` (the runtime's report, heard in the
`runtime_report` hook), both flow_msgs types. No std/* type is used anywhere, and this file imports no message package.

    python examples/material_flow/plant.py            # one JSON line: what ran, what was recorded and replayed

It runs with robot_msgs absent (tests/test_catalogue.py blocks the import and runs this file). It needs numpy
(`like_keras[wire]`): a deployment's wire layout is built with it.
"""

from __future__ import annotations

import dataclasses
import json
import pathlib
import sys
import tempfile
from collections.abc import Mapping

import like_keras as lk
from like_keras.catalogue import Catalogue, register

flow = register(Catalogue("flow_msgs", version="0.1"))


@flow.message("flow/Stream")
@dataclasses.dataclass(frozen=True)
class Stream:
    """Material moving past a point in one tick: its mass, and the share of each material in it."""

    stamp: float
    mass_kg: float
    share: Mapping[str, float]


@flow.message("flow/Bale")
@dataclasses.dataclass(frozen=True)
class Bale:
    stamp: float
    material: str
    mass_kg: float
    number: int


@flow.message("flow/Note")
@dataclasses.dataclass(frozen=True)
class Note:
    """Something a station says happened: a line its log took."""

    stamp: float
    station: str
    level: int
    text: str


@flow.message("flow/StationStatus")
@dataclasses.dataclass(frozen=True)
class StationStatus:
    """How a station is doing, about once a second: running, stopped (its step raised) or starved (an input stale),
    and the numbers the runtime and the station counted."""

    stamp: float
    station: str
    mode: str
    condition: str
    numbers: Mapping[str, float]


class Feeder(lk.Component):
    stream = lk.Out(Stream)

    @dataclasses.dataclass(frozen=True)
    class Params:
        mass_kg: float = 120.0

    def forward(self):
        return Stream(stamp=self.now(), mass_kg=self.params.mass_kg, share={"pet": 0.25, "paper": 0.5, "residue": 0.25})


class Sorter(lk.Component):
    stream = lk.In(Stream)
    pet = lk.Out(Stream)
    residue = lk.Out(Stream)
    status = lk.Out(StationStatus)  # how it is doing: this domain's name and type (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Params:
        recovery: float = 0.9  # the share of the PET in the feed that reaches the PET line

    def activate(self):
        self.sorted_kg = 0.0

    def forward(self, stream):
        if stream is None:
            return None, None
        pet_kg = stream.mass_kg * stream.share["pet"] * self.params.recovery
        self.sorted_kg += stream.mass_kg
        self.metric("sorted_kg", self.sorted_kg)
        pet = Stream(stamp=stream.stamp, mass_kg=pet_kg, share={"pet": 1.0})
        rest = {name: share for name, share in stream.share.items() if name != "pet"}
        return pet, Stream(stamp=stream.stamp, mass_kg=stream.mass_kg - pet_kg, share=rest), None

    def runtime_report(self, report):
        condition = ("stopped: " + report.error if report.error else "starved: " + ", ".join(report.stale_inputs)
                     if report.stale_inputs else "running" if report.mode == "operational" else report.mode)
        self.send("status", StationStatus(stamp=report.now, station=report.path, mode=report.mode, condition=condition,
                                          numbers=dict(report.numbers)))


class Baler(lk.Component):
    pet = lk.In(Stream, queue=8)
    bale = lk.Out(Bale)
    notes = lk.Out(Note)  # what happened: its log lines, as this domain's notes (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Params:
        bale_kg: float = 100.0

    def activate(self):
        self.held_kg, self.made = 0.0, 0

    def forward(self, pet):
        self.held_kg += pet.mass_kg
        if self.held_kg < self.params.bale_kg:
            return None, None
        self.held_kg -= self.params.bale_kg
        self.made += 1
        self.log.info("bale %d tied", self.made)
        return Bale(stamp=pet.stamp, material="pet", mass_kg=self.params.bale_kg, number=self.made), None

    def log_record(self, record):
        self.send("notes", Note(stamp=self.now(), station=record.name, level=record.levelno, text=record.getMessage()))


class _Tap(lk.Component):
    """Append what arrives to a JSON-lines file: the test and `main` read it back."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = "tap.jsonl"

    def write(self, row: dict) -> None:
        with open(self.params.path, "a") as file:
            file.write(json.dumps(row) + "\n")


class Ledger(_Tap):
    bale = lk.In(Bale, queue=8)

    def forward(self, bale):
        self.write({"number": bale.number, "material": bale.material, "mass_kg": bale.mass_kg, "stamp": bale.stamp})


class NoteTap(_Tap):
    value = lk.In(Note, queue=64)

    def forward(self, value):
        self.write({"station": value.station, "level": value.level, "text": value.text})


class StatusTap(_Tap):
    value = lk.In(StationStatus, queue=64)

    def forward(self, value):
        self.write({"station": value.station, "mode": value.mode, "condition": value.condition,
                    "numbers": dict(value.numbers)})


def plant(directory: pathlib.Path) -> tuple[lk.System, lk.Deployment]:
    """The line and its lockstep deployment; the taps write under `directory`, the recording is `run.mcap`."""
    s = lk.System("plant")
    feeder = s.add(Feeder())
    sorter = s.add(Sorter(), stream=feeder.stream)
    baler = s.add(Baler(), pet=sorter.pet)
    s.add(Ledger(path=str(directory / "bales.jsonl")), bale=baler.bale)
    s.add(NoteTap(path=str(directory / "notes.jsonl")), value=baler.notes)
    s.add(StatusTap(path=str(directory / "status.jsonl")), value=sorter.status)
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.feeder, s.sorter, hz=10)
    dep.place(s.baler, s.ledger, s.note_tap, s.status_tap)
    dep.record(directory / "run.mcap", baler.bale, sorter.status)
    return s, dep


def replayed(directory: pathlib.Path) -> lk.Deployment:
    """The recording's bales played back into a second ledger, at their recorded (logical) times."""
    s = lk.System("replayed")
    replay = s.add(lk.replay(directory / "run.mcap"), "replay")
    s.add(Ledger(path=str(directory / "replayed.jsonl")), bale=replay.baler__bale)
    dep = lk.Deployment(s, realtime=False)
    dep.place(s.replay, hz=10)
    dep.place(s.ledger)
    return dep


def rows(path: pathlib.Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def declared(cls: type) -> set[str]:
    """The port names this example's own classes declare (like_keras's classes excluded)."""
    return {name for klass in cls.__mro__ if not klass.__module__.startswith("like_keras")
            for name, value in vars(klass).items() if isinstance(value, (lk.In, lk.Out))}


def main(seconds: float = 6.0) -> dict:
    from like_keras import catalogue, codec

    with tempfile.TemporaryDirectory() as scratch:
        directory = pathlib.Path(scratch)
        system, dep = plant(directory)
        sheet = dep.describe()
        dep.start(until=seconds)
        dep.stop()
        again = replayed(directory)
        again.start(until=seconds)
        again.stop()
        bale = Bale(stamp=1.5, material="pet", mass_kg=100.0, number=7)
        stream = Stream(stamp=0.1, mass_kg=120.0, share={"pet": 0.25, "paper": 0.75})
        summary = {
            "ports": sorted(f"{path}.{name}: {port['type']}" for path, row in sheet["components"].items()
                            for name, port in row["ports"].items()),
            "undeclared_ports": sorted(f"{child._lk.name}.{name}" for child in system._children.values()
                                       for name in type(child)._lk_ports if name not in declared(type(child))),
            "bales": rows(directory / "bales.jsonl"),
            "notes": rows(directory / "notes.jsonl"),
            "status": rows(directory / "status.jsonl"),
            "replayed": rows(directory / "replayed.jsonl"),
            "round_trip": codec.decode(codec.lkf(bale), Bale) == bale and codec.decode(codec.lkf(stream), Stream) == stream,
            "bale_hash": f"{codec.schema_hash(Bale):016x}",
            "std_types_loaded": any(name.startswith("std/") for name in catalogue._found),
            "robot_msgs_loaded": sys.modules.get("robot_msgs") is not None,
        }
    print(json.dumps(summary))
    return summary


if __name__ == "__main__":
    main()
