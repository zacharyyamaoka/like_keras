"""Sensor fusion: three cameras write into ONE input of a fuser (a list of writers), first live, then as a class.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.sensor_fusion_fan_in

Each camera sends `item_detections` (robot_msgs Detection3DArray, stamped with its frame). `ItemFuser` takes them on
one queue input, `item_detections=[overhead.item_detections, side.item_detections, front.item_detections]`, keeps
each camera's latest sighting in its State and sends a confidence-weighted `item_pose`. The same fan-in by name is
`batch_wire`, used here for the logs.

WHY both forms (Zach, 2026-11-29: "for scratch work we can support live compsition but for more stable work we should
declare it explicitly"): the live `with lk.System(...)` block is how you try three cameras in a script; once it is
kept, it becomes `FusionRig(lk.System)`, whose `__call__` signature is the boundary. Both print the same estimates.

STAND-IN: the camera twins (a known item position plus a per-camera bias and a deterministic wobble).
"""

from __future__ import annotations

import dataclasses
import math
from typing import NamedTuple

from robot_msgs.geometry import Point, Pose, PoseStamped, Vector3
from robot_msgs.std import Header, LogRecord
from robot_msgs.vision import BoundingBox3D, Detection3D, Detection3DArray, ObjectHypothesis, ObjectHypothesisWithPose

import like_keras as lk

from examples.log_port import LOG, LogPort
from like_keras.system import snapshot

ITEM = (0.30, 0.05)  # where the item really is, metres in the base frame


class Clock(lk.Component):
    """What writes the cameras' `tick` in the live block: one Header per step."""

    tick = lk.Out(Header)

    @dataclasses.dataclass
    class State:
        ticks: int = 0

    def forward(self):
        self.state.ticks += 1
        return Header(stamp=self.state.ticks * 0.033)


class TwinCamera(lk.Component):
    """STAND-IN: one camera's view of the item, with its own bias and wobble (a D435 is tighter than the OBSBOT)."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        camera: str = "overhead_d435"
        bias_m: tuple[float, float] = (0.0, 0.0)
        wobble_m: float = 0.003
        score: float = 0.9

    @dataclasses.dataclass
    class State:
        frames: int = 0

    class DetectionsOut(NamedTuple):
        item_detections: Detection3DArray

    def on_tick(self, tick: Header) -> DetectionsOut:
        self.state.frames += 1
        phase = self.state.frames * 1.7 + len(self.config.camera)
        x = ITEM[0] + self.config.bias_m[0] + self.config.wobble_m * math.sin(phase)
        y = ITEM[1] + self.config.bias_m[1] + self.config.wobble_m * math.cos(phase)
        header = Header(stamp=tick.stamp, frame_id=self.config.camera)
        pose = Pose(position=Point(x=x, y=y, z=0.0))
        hypothesis = ObjectHypothesisWithPose(hypothesis=ObjectHypothesis(class_id="vial", score=self.config.score),
                                              pose=pose)
        found = Detection3D(header=header, id="vial", results=(hypothesis,),
                            bbox=BoundingBox3D(center=pose, size=Vector3(x=0.02, y=0.02, z=0.06)))
        return self.DetectionsOut(item_detections=Detection3DArray(header=header, detections=(found,)))


class ItemFuser(LogPort, lk.Component):
    """Every camera's latest sighting, weighted by its score and its configured trust, into one item pose."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    item_detections = lk.In(Detection3DArray, queue=8)  # WHY a queue: each camera's frame counts, none overwritten

    @dataclasses.dataclass(frozen=True)
    class Config:
        trust: tuple[tuple[str, float], ...] = (("overhead_d435", 1.0), ("side_d435", 1.0), ("front_obsbot", 0.3))

    @dataclasses.dataclass
    class State:
        latest: dict[str, tuple[float, float, float]] = dataclasses.field(default_factory=dict)  # camera -> x, y, w
        sightings: int = 0

    class PoseOut(NamedTuple):
        item_pose: PoseStamped

    def on_item_detections(self, item_detections: Detection3DArray) -> PoseOut:
        trust = dict(self.config.trust)
        for detection in item_detections.detections:
            position, score = detection.bbox.center.position, detection.results[0].hypothesis.score
            camera = item_detections.header.frame_id
            self.state.latest[camera] = (position.x, position.y, score * trust.get(camera, 0.0))
            self.state.sightings += 1
        total = sum(weight for _, _, weight in self.state.latest.values()) or 1.0
        x = sum(x * weight for x, _, weight in self.state.latest.values()) / total
        y = sum(y * weight for _, y, weight in self.state.latest.values()) / total
        if len(self.state.latest) == len(trust):
            self.log.info("fused %d cameras", len(self.state.latest))
        return self.PoseOut(item_pose=PoseStamped(header=Header(frame_id="base"),
                                                  pose=Pose(position=Point(x=x, y=y, z=0.0))))


class LogKeeper(lk.Component):
    record = lk.In(LogRecord, queue=64)

    @dataclasses.dataclass
    class State:
        lines: list[str] = dataclasses.field(default_factory=list)

    def on_record(self, record: LogRecord) -> None:
        self.state.lines.append(f"{record.path.rsplit('.', 1)[-1]}: {record.message}")


CAMERAS = (TwinCamera.Config("overhead_d435", (0.002, -0.001), 0.002),
           TwinCamera.Config("side_d435", (-0.002, 0.002), 0.002),
           TwinCamera.Config("front_obsbot", (0.012, 0.010), 0.008, score=0.6))


def scratch() -> lk.System:
    """Live, for scratch work: no class, the block is the system; `expose` names its boundary."""
    with lk.System("fusion_bench") as bench:
        clock, fuser, keeper = Clock(), ItemFuser(), LogKeeper()
        overhead, side, front = (TwinCamera(config=config) for config in CAMERAS)
        overhead_out, side_out, front_out = overhead(clock.o.tick), side(clock.o.tick), front(clock.o.tick)
        fuser(item_detections=[overhead_out.item_detections, side_out.item_detections, front_out.item_detections])
        keeper.batch_wire(".log", [fuser])
        bench.expose(fuser.o.item_pose)
    return bench


class FusionRig(lk.System):
    """Kept: the same block as a class. Its `__call__` takes the clock and gives the fused pose."""

    class FusionRigOut(NamedTuple):
        item_pose: PoseStamped

    def __call__(self, tick: Header) -> FusionRigOut:
        fuser, keeper = ItemFuser(), LogKeeper()
        overhead, side, front = (TwinCamera(config=config) for config in CAMERAS)
        overhead_out, side_out, front_out = overhead(tick), side(tick), front(tick)
        fuser_out = fuser(item_detections=[overhead_out.item_detections, side_out.item_detections,
                                           front_out.item_detections])
        keeper.batch_wire(".log", [fuser])
        return self.FusionRigOut(item_pose=fuser_out.item_pose)


def error_mm(pose: PoseStamped) -> float:
    return math.dist((pose.pose.position.x, pose.pose.position.y), ITEM) * 1000


def main() -> None:
    print("== live block (scratch): three cameras -> one ItemFuser input")
    bench = scratch()
    live = [bench.update() for _ in range(5)]
    print("  fused error, mm: " + " ".join(f"{error_mm(out.item_pose):.2f}" for out in live))
    print("== FusionRig(lk.System) (kept): the same wiring as a class")
    rig = FusionRig()
    kept = [rig.update(tick=Header(stamp=(index + 1) * 0.033)) for index in range(5)]
    print("  fused error, mm: " + " ".join(f"{error_mm(out.item_pose):.2f}" for out in kept))
    print(f"  same estimates both ways: {[error_mm(o.item_pose) for o in live] == [error_mm(o.item_pose) for o in kept]}")
    carried = snapshot(rig)
    fuser_state = carried["fuser"]
    print(f"  fuser carries {fuser_state.sightings} sightings from {sorted(fuser_state.latest)}; "
          f"log keeper got {len(carried['keeper'].lines)} lines, first: {carried['keeper'].lines[0]!r}")
    for camera in ("overhead_d435", "front_obsbot"):
        x, y, _ = fuser_state.latest[camera]
        print(f"  {camera:<14} alone would be off by {math.dist((x, y), ITEM) * 1000:.2f} mm")


if __name__ == "__main__":
    main()
