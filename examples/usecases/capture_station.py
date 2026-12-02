"""A capture station: three cameras and a joint encoder synchronised into one recording, read back after the run.

It stands for robot_dashboards' capture station (docs/proposals/robot-viewer-2026-11-29/capture_station.py: a camera
and a servo on a rig, their frames and joint states recorded for the robot viewer) grown to three cameras, with the
recording being like_keras's own (`Deployment.record`, MCAP, CONTRACT §8) instead of a hand-written listener.

    front 50 Hz ──frame──▶ ┐
    side  50 Hz ──frame──▶ ├─▶ sync 50 Hz ──bundle──▶ sink (per bundle)
    top   50 Hz ──frame──▶ │
    encoder 200 Hz ─tick─▶ ┘
                              every edge between groups ──▶ run.mcap, read back with like_keras.record.read

Each camera is its own process (a USB camera owns its driver); the encoder samples four times per frame and `sync`
reads the newest of each, so the recording holds 200 encoder ticks a second beside 50 frames a second per camera.
"""

from __future__ import annotations

import collections
import dataclasses

import like_keras as lk
from examples.usecases.mock import Mock, report_dir
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("capture_station_msgs", version="0.1"))


@msgs.message("capture_station/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    stamp: float
    seq: int
    exposure_s: float


@msgs.message("capture_station/Tick")
@dataclasses.dataclass(frozen=True)
class Tick:
    """One encoder sample: the joint angle, counted."""

    stamp: float
    count: int
    angle: float


@msgs.message("capture_station/Bundle")
@dataclasses.dataclass(frozen=True)
class Bundle:
    """The newest frame of each camera and the newest encoder tick, taken at one instant."""

    stamp: float
    frame_stamps: tuple[float, ...]
    angle: float


# ---------------------------------------------------------------- the boxes: ports only


class Camera(Mock):
    frame = lk.Out(Frame)


class Encoder(Mock):
    tick = lk.Out(Tick)


class Sync(Mock):
    front = lk.In(Frame, stale=0.05)
    side = lk.In(Frame, stale=0.05)
    top = lk.In(Frame, stale=0.05)
    encoder = lk.In(Tick, stale=0.02)
    bundle = lk.Out(Bundle)


class Sink(Mock):
    """Where the bundles go: the viewer's feed, a dataset writer."""

    bundle = lk.In(Bundle, queue=8)


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("capture_station") as s:
        front, side, top, encoder = Camera(), Camera(), Camera(), Encoder()
        sync, sink = Sync(), Sink(work_s=0.005)

        sync_out = sync(front=front.o.frame, side=side.o.frame, top=top.o.frame, encoder=encoder.o.tick)
        sink(sync_out.bundle)
    return s


# ---------------------------------------------------------------- the placement


def recording(top: str = "uc_capture_station"):
    return report_dir(top) / "run.mcap"


def place(dep: lk.Deployment, station: lk.System) -> None:
    dep.place(station.front, process="front", hz=50)
    dep.place(station.side, process="side", hz=50)
    dep.place(station.top, process="top", hz=50)
    dep.place(station.encoder, process="encoder", hz=200)
    dep.place(station.sync, process="sync", hz=50)
    dep.place(station.sink, process="sink")  # rate-less: one write per bundle
    dep.record(recording())  # no ports: every edge between groups (CONTRACT §4.4)


# ---------------------------------------------------------------- reading the recording back

OUTS = {"front": "frame", "side": "frame", "top": "frame", "encoder": "tick", "sync": "bundle"}  # child -> its Out


def check(report: dict) -> list[str]:
    """Every edge between groups is in the recording with about as many messages as its writer stepped (the box's
    own count, an oracle that never went through the recorder), and every box's facilities about one a second."""
    from like_keras.record import read

    path = recording()
    if not path.exists():
        return [f"recording: {path} was not written"]
    channels, messages = read(path)
    counts = collections.Counter(channels[channel][0] for channel, _, _ in messages)
    found = []
    for leaf, box in report["boxes"].items():
        if box["own"] is None:
            continue
        expected = {f"{leaf}.metrics": report["seconds"], f"{leaf}.health": report["seconds"]}
        port = OUTS.get(leaf.rsplit(".", 1)[1])
        if port is not None:
            expected[f"{leaf}.{port}"] = box["own"]["steps"]
        for topic, want in expected.items():
            got = counts.get(topic, 0)
            if abs(got - want) > max(2.0, 0.05 * want):
                found.append(f"recording: {topic} holds {got} messages, expected about {want:g}")
    return found
