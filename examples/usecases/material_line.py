"""A material-recovery line, every station in its own process: a domain with no robot in it.

It stands for Tycoon's operations model (/home/bam/tycoon, docs/OPS.md: the line, its stations and their throughput)
run as live stations instead of a simulation, and for examples/material_flow/plant.py grown to two baling lines. Zach,
2026-11-15: like_keras "can literatly work for any domain!" - so this file imports no robot_msgs, and its catalogue is
its own (the A61 path: a System with its own catalogue across processes).

    manager 0.5 Hz ──feed_rate──▶ feeder 10 Hz ──stream──▶ sorter (per stream) ──pet───▶ pet_baler (per load) ──bale──┐
          ▲                                                       └──────────paper──▶ paper_baler (per load) ──bale──┤
          └──────────────────────────────────tally─── ledger (per bale) ◀────────────────────────────────────────┘

The balers and the ledger are rate-less: each steps once per message on its queue input. The ledger's one `bale`
input is fed by both balers (`batch_wire`), so it steps once per bale from either line.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping

import like_keras as lk
from examples.usecases.mock import Mock
from like_keras.catalogue import Catalogue, register

msgs = register(Catalogue("material_line_msgs", version="0.1"))


@msgs.message("material_line/Stream")
@dataclasses.dataclass(frozen=True)
class Stream:
    """Material moving past a point in one tick: its mass, and the share of each material in it."""

    stamp: float
    mass_kg: float
    share: Mapping[str, float]


@msgs.message("material_line/Bale")
@dataclasses.dataclass(frozen=True)
class Bale:
    stamp: float
    material: str
    mass_kg: float
    number: int


@msgs.message("material_line/FeedRate")
@dataclasses.dataclass(frozen=True)
class FeedRate:
    stamp: float
    kg_per_s: float


@msgs.message("material_line/Tally")
@dataclasses.dataclass(frozen=True)
class Tally:
    """What the ledger has booked so far, per material."""

    stamp: float
    bales: int
    mass_kg: Mapping[str, float]


# ---------------------------------------------------------------- the stations: ports only


class Feeder(Mock):
    """The infeed conveyor: it meters material onto the line at the rate the manager sets."""

    feed_rate = lk.In(FeedRate)
    stream = lk.Out(Stream)


class Sorter(Mock):
    stream = lk.In(Stream, queue=4)  # one sort per load on the belt
    pet = lk.Out(Stream)
    paper = lk.Out(Stream)


class Baler(Mock):
    load = lk.In(Stream, queue=8)  # one press per load that reaches it
    bale = lk.Out(Bale)


class Ledger(Mock):
    """Books every bale, from either line."""

    bale = lk.In(Bale, queue=16)
    tally = lk.Out(Tally)


class Manager(Mock):
    """Business logic: how fast to feed, from what was baled."""

    tally = lk.In(Tally, stale=5.0)
    feed_rate = lk.Out(FeedRate)


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("material_line") as s:
        manager, feeder, sorter = Manager(), Feeder(), Sorter(work_s=0.020)
        pet_baler, paper_baler, ledger = Baler(work_s=0.030), Baler(work_s=0.030), Ledger()

        feeder_out = feeder(manager.o.feed_rate)
        sorter_out = sorter(feeder_out.stream)
        pet_baler(load=sorter_out.pet)
        paper_baler(load=sorter_out.paper)
        ledger.batch_wire(".bale", [pet_baler, paper_baler])
        manager(ledger.o.tally)
    return s


# ---------------------------------------------------------------- the placement: every station its own process


def place(dep: lk.Deployment, line: lk.System) -> None:
    dep.place(line.manager, process="manager", hz=0.5)
    dep.place(line.feeder, process="feeder", hz=10)
    dep.place(line.sorter, process="sorter")  # rate-less: one step per stream
    dep.place(line.pet_baler, process="pet_baler")
    dep.place(line.paper_baler, process="paper_baler")
    dep.place(line.ledger, process="ledger")


SECONDS = 6.0  # WHY 6 and not the default 4: the manager steps at 0.5 Hz, so 4 s give it only 2-3 steps to time


def check(report: dict) -> list[str]:
    """The ledger must have booked bales from BOTH lines: about two per stream the feeder sent."""
    boxes = {leaf.rsplit(".", 1)[1]: box["own"] for leaf, box in report["boxes"].items() if box["own"]}
    found = []
    feeder, ledger = boxes.get("feeder"), boxes.get("ledger")
    if feeder and ledger:
        want = 2 * feeder["steps"]
        if ledger["steps"] < 0.8 * want:
            found.append(f"ledger: booked {ledger['steps']} bales, the two balers made about {want} "
                         f"(feeder sent {feeder['steps']} streams)")
    return found
