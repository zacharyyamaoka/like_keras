"""A software update while the robot runs: the policy is replaced and a watchdog added, without stopping the loop.

It stands for software_updates_agent's stand-in device (/home/bam/software_updates_agent, src/software_updates/
standin.py: a mini PC with one camera and one actuator, MockCamera -> Policy -> TwinActuator, updated level by level
through like_keras's live API). Zach, 2026-11-29: "make sure the new node starts up before you start running the new
wires" - make before break, at one step boundary (CONTRACT §15 A56).

    camera 30 Hz ──frame──▶ policy 100 Hz ──command──▶ actuator 100 Hz
                               ▲  (PolicyV2 from halfway)       │
                               └────────feedback (lagged)───────┘──▶ watchdog 10 Hz (added halfway)

The feedback loop is lagged: the actuator's state of the last tick is what the policy reads this tick, which is what
lets the policy and the actuator share one thread. Halfway through the run, `drive` replaces the policy and adds the
watchdog; the harness then judges the loop as it judges any other.
"""

from __future__ import annotations

import dataclasses
import time

import like_keras as lk
from examples.usecases.mock import Mock, report_dir
from like_keras.catalogue import Catalogue, register
from like_keras.component import path

msgs = register(Catalogue("software_update_msgs", version="0.1"))
BACKENDS = ("inproc",)  # dora 0.5 has no live topology: its refusal is in the report, not hidden here


@msgs.message("software_update/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    stamp: float
    seq: int


@msgs.message("software_update/Command")
@dataclasses.dataclass(frozen=True)
class Command:
    stamp: float
    target: float


@msgs.message("software_update/Feedback")
@dataclasses.dataclass(frozen=True)
class Feedback:
    stamp: float
    position: float
    fault: bool


# ---------------------------------------------------------------- the boxes: ports only


class Camera(Mock):
    frame = lk.Out(Frame)


class Policy(Mock):
    frame = lk.In(Frame, stale=0.1)
    feedback = lk.In(Feedback, lagged=True)  # the actuator's last tick
    command = lk.Out(Command)


class PolicyV2(Policy):
    """The update: the same ports, a new implementation."""


class Actuator(Mock):
    command = lk.In(Command, stale=0.05)
    feedback = lk.Out(Feedback)


class Watchdog(Mock):
    """Added by the update: reads the actuator's feedback and commands nothing."""

    feedback = lk.In(Feedback, stale=0.1)


# ---------------------------------------------------------------- the wiring


def system() -> lk.System:
    with lk.System("software_update") as s:
        camera, policy, actuator = Camera(), Policy(work_s=0.002), Actuator()

        policy_out = policy(camera.o.frame, actuator.o.feedback)
        actuator(policy_out.command)
    return s


# ---------------------------------------------------------------- the placement


def place(dep: lk.Deployment, device: lk.System) -> None:
    dep.place(device.camera, process="camera", hz=30)
    dep.place(device.policy, device.actuator, process="control", hz=100)  # one thread: the lagged loop


# ---------------------------------------------------------------- the update, while it runs

UPDATED: dict = {}  # what drive saw: both policies and the watchdog, as objects (inproc: they live in this process)


def drive(dep: lk.Deployment, device: lk.System, seconds: float) -> None:
    time.sleep(seconds / 2)
    old, new = device.policy, PolicyV2(work_s=0.004)
    began = time.monotonic()
    migration = dep.live.replace(old, new)
    watchdog = dep.live.add(Watchdog(), into=device, hz=10, feedback=device.actuator.o.feedback)
    UPDATED.update(old=old, new=new, watchdog=watchdog, migration=migration, update_s=time.monotonic() - began)
    time.sleep(seconds / 2)


def check(report: dict) -> list[str]:
    """Both policies stepped, the new one only after the old one stopped, and the watchdog read feedback."""
    if not UPDATED:
        return ["drive: the update never ran"]
    old, new, watchdog = UPDATED["old"], UPDATED["new"], UPDATED["watchdog"]
    found = []
    for name, box in (("policy (v1)", old), ("policy (v2)", new), ("watchdog", watchdog)):
        if not getattr(box, "steps", 0):
            found.append(f"{name}: never stepped after the update")
    if getattr(old, "last", 0.0) and getattr(new, "first", 0.0) and new.first < old.last:
        found.append(f"policy: v2 stepped at {new.first:.3f}, before v1's last step at {old.last:.3f}: two writers")
    if getattr(new, "steps", 0) and not new.seen.get("feedback"):
        found.append("policy (v2): its lagged feedback never held a value")
    if getattr(watchdog, "steps", 0) and not watchdog.seen.get("feedback"):
        found.append("watchdog: wired to the actuator's feedback, but it never held a value")
    taps = report_dir(report["system"]) / "metrics.jsonl"
    if taps.exists() and f'"{path(watchdog)}"' not in taps.read_text():
        found.append(f"watchdog: added live, but no metrics record of {path(watchdog)} reached the tap")
    for name, box in (("policy (v1)", old), ("policy (v2)", new), ("watchdog", watchdog)):
        if hasattr(box, "steps"):
            print(f"  [update] {name}: {box.steps} steps, seen {box.seen}")
    print(f"  [update] replace + add took {UPDATED['update_s'] * 1e3:.1f} ms; migration {UPDATED['migration']}")
    return found
