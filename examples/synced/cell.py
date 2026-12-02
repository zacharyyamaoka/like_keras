"""The mock cell the synced examples share: an arm, a camera whose frames arrive late, a belt, and a known truth.

The tool swings on a sine with a top speed of 0.5 m/s, so `truth_m(t)` says exactly where it was at any time. The arm
reports its position at 100 Hz. The camera takes 15 frames a second and stamps each with its shutter time; a cable
delivers the frame 50 ms later. So a consumer that pairs a frame with whatever joints it holds when the frame ARRIVES
is about 60 ms out, which is up to 30 mm; one that matches on the frame's stamp is not.

`build()` wires five consumers of the same two streams (the two ways like_keras had before, and the three synced
rules), each writing what it paired to a file, so tests/test_synced_backends.py can run the cell on every backend.
The camera's delay and the tool's speed are assumptions, as in Zach's note "Synced Inputs" of 2026-12-02.
"""

from __future__ import annotations

import collections
import dataclasses
import json
import math
import pathlib

import like_keras as lk
from examples.synced.msgs import BeltReading, Frame, JointReading, Pairing

ARM_HZ, CAMERA_HZ, BELT_HZ, STEP_HZ = 100, 15, 50, 100
CAMERA_DELAY_S = 0.050
WITHIN_S = 0.020
SWING_M, SWING_HZ = 0.25, 1 / math.pi  # a sine with a top speed of 0.5 m/s
BELT_M_S = 0.30


def truth_m(t: float) -> float:
    """Where the tool really is at time t."""
    return SWING_M * math.sin(2 * math.pi * SWING_HZ * t)


def pairing(frame: Frame, joints: JointReading) -> Pairing:
    return Pairing(frame=frame.number, frame_stamp=frame.stamp, joints_stamp=joints.stamp, position_m=joints.position_m)


def error_mm(pair: Pairing) -> float:
    """How far the tool really was, when the shutter fired, from where the paired reading says."""
    return 1e3 * abs(pair.position_m - truth_m(pair.frame_stamp))


# ------------------------------------------------------------------ the sources


class Arm(lk.Component):
    joints = lk.Out(JointReading)

    def forward(self):
        return JointReading(stamp=self.now(), position_m=truth_m(self.now()))


class Camera(lk.Component):
    frame = lk.Out(Frame)

    def activate(self):
        self.number = 0

    def forward(self):
        self.number += 1
        return Frame(stamp=self.now(), number=self.number)


class Cable(lk.Component):
    """The camera's delay: holds each frame and passes it on 50 ms after its shutter fired."""

    sent = lk.In(Frame, fresh=True)
    arrived = lk.Out(Frame)

    def activate(self):
        self.on_the_way = collections.deque()

    def forward(self, sent):
        if sent is not None:
            self.on_the_way.append(sent)
        if self.on_the_way and self.now() - self.on_the_way[0].stamp >= CAMERA_DELAY_S - 1e-9:
            return self.on_the_way.popleft()
        return None


class Belt(lk.Component):
    belt = lk.Out(BeltReading)

    def forward(self):
        return BeltReading(stamp=self.now(), travel_m=BELT_M_S * self.now())


# ------------------------------------------------------------------ five ways to pair a frame with the joints


class PairWithLatestInput(lk.Component):
    """Before: a latest input. The frame gets the newest joints the component holds when the frame arrives."""

    frame = lk.In(Frame, fresh=True)
    joints = lk.In(JointReading)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return None if frame is None or joints is None else pairing(frame, joints)


class PairOneOfEach(lk.Component):
    """Before: a queue on both. A step takes one message from each, in the order they arrived."""

    frame = lk.In(Frame, queue=8)
    joints = lk.In(JointReading, queue=8)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return pairing(frame, joints)


class PairLatest(lk.Component):
    """Synced: the last joints at or before the frame's stamp."""

    frame = lk.In(Frame, queue=4)
    joints = lk.In(JointReading, at="frame", match="latest", within=WITHIN_S)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return pairing(frame, joints)


class PairNearest(lk.Component):
    """Synced: the joints closest to the frame's stamp, before or after."""

    frame = lk.In(Frame, queue=4)
    joints = lk.In(JointReading, at="frame", match="nearest", within=WITHIN_S)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return pairing(frame, joints)


class PairInterpolated(lk.Component):
    """Synced: the joints for exactly the frame's stamp, between the readings either side."""

    frame = lk.In(Frame, queue=4)
    joints = lk.In(JointReading, at="frame", match="interpolate", within=WITHIN_S)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return pairing(frame, joints)


CONSUMERS = {"latest_input": PairWithLatestInput, "one_of_each": PairOneOfEach, "latest": PairLatest,
             "nearest": PairNearest, "interpolate": PairInterpolated}
TITLES = {"latest_input": "before: a latest input", "one_of_each": "before: one from each queue",
          "latest": "synced, match=\"latest\"", "nearest": "synced, match=\"nearest\"",
          "interpolate": "synced, match=\"interpolate\""}


class Scribe(lk.Component):
    """Writes every pairing it receives to `path`, one JSON line each."""

    pairing = lk.In(Pairing, queue=64)

    @dataclasses.dataclass(frozen=True)
    class Config:
        path: str

    def activate(self):
        self.file = open(self.config.path, "a", encoding="utf-8")

    def forward(self, pairing):
        self.file.write(json.dumps(dataclasses.asdict(pairing)) + "\n")
        self.file.flush()

    def deactivate(self):
        self.file.close()


# ------------------------------------------------------------------ the cell


def sources(system: lk.System) -> tuple[lk.Component, lk.Component]:
    """An arm, and a camera behind its cable: (the arm, the cable whose `arrived` is the frames as they come in)."""
    arm = system.add(Arm(), "arm")
    camera = system.add(Camera(), "camera")
    cable = system.add(Cable(), "cable", sent=camera.frame)
    return arm, cable


def build(name: str = "cell", transcript: str = "", consumers: tuple[str, ...] = tuple(CONSUMERS)) -> lk.System:
    """The arm, the camera and `consumers`, each consumer followed by a scribe that writes <transcript>/<who>.jsonl."""
    system = lk.System(name)
    arm, cable = sources(system)
    for who in consumers:
        consumer = system.add(CONSUMERS[who](), who, frame=cable.arrived, joints=arm.joints)
        system.add(Scribe(path=str(pathlib.Path(transcript) / f"{who}.jsonl")), f"{who}_log", pairing=consumer.pairing)
    return system


def place(dep: lk.Deployment, system: lk.System, separate_processes: bool = False,
          rate_less: bool = False) -> lk.Deployment:
    """Every component in a group of its own. `separate_processes` (for dora) spreads them over five processes.
    `rate_less` places the synced consumers with no rate: they then step when a message arrives."""
    process = (lambda name: name) if separate_processes else (lambda name: "main")
    dep.place(system.arm, hz=ARM_HZ, process=process("arm"))
    dep.place(system.camera, hz=CAMERA_HZ, process=process("camera"))
    dep.place(system.cable, hz=STEP_HZ, process=process("camera"))
    for who in CONSUMERS:
        if hasattr(system, who):
            before = who in ("latest_input", "one_of_each")
            dep.place(getattr(system, who), hz=STEP_HZ if before or not rate_less else None,
                      process=process("before" if before else "synced"))
            dep.place(getattr(system, f"{who}_log"), process=process("scribe"))
    return dep


def keep(kind: type) -> tuple[lk.Component, list]:
    """A component that keeps every `kind` it receives, and the list it keeps them in: how an example reads what a
    pure function returned."""
    kept: list = []
    Keep = type("Keep", (lk.Component,), {"item": lk.In(kind, queue=64), "__module__": __name__,
                                          "forward": lambda self, item: kept.append(item)})
    return Keep(), kept


def pairings(transcript: str) -> dict[str, list[tuple[int, float, float]]]:
    """What each consumer paired, from its scribe's file: (frame number, the joints' stamp, the error in mm)."""
    found = {}
    for file in sorted(pathlib.Path(transcript).glob("*.jsonl")):
        rows = [Pairing(**json.loads(line)) for line in file.read_text().splitlines()]
        found[file.stem] = [(row.frame, round(row.joints_stamp, 9), round(error_mm(row), 6)) for row in rows]
    return found


def run(seconds: float, transcript: str, consumers: tuple[str, ...] = tuple(CONSUMERS)) -> dict:
    """The cell on the logical clock, in this process; returns `pairings`."""
    system = build(transcript=transcript, consumers=consumers)
    dep = place(lk.Deployment(system, realtime=False), system)
    dep.start(until=seconds)
    dep.stop()
    return pairings(transcript)
