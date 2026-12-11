"""One script = one attached cell on the always-on core (core.py): read `state`, send ONE plan under the write lease,
wait until the arm settles, leave. The core never notices it came or went, apart from the lease.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/like_keras uv run --directory /home/bam/like_keras/examples/bam_fb_arm python -m examples.bam_fb_arm.script approach
    ... script home | approach | grasp | hang  (hang = send approach, then never leave: kill it to test the lease)

WRAPPING ONLY: the plans are arm.py's skills (home / approach / grasp, pure functions -> robot_msgs plans); the
attach-and-leave shape is examples/pendulum/script.py's.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import logging
import math
import threading

from robot_msgs.control import JointCommandSequence, ServoState
from robot_msgs.geometry import Point, Pose, Vector3
from robot_msgs.trajectory import JointTrajectory
from robot_msgs.vision import BoundingBox3D, Detection3D

import like_keras as lk

from . import twin
from .arm import approach, grasp, home
from .core import ADDRESS

DONE = threading.Event()
RESULT: dict = {}
REFUSED: list[str] = []  # the attach proxy's "write refused: the lease is held by ..." line, when our write was refused


class _HearRefusal(logging.Handler):
    """The attach proxy says a refused write on its log (CONTRACT §4.5). WHY a logging handler, not a health port:
    like_keras gives the proxy no port of its own (CONTRACT §15 A75); its logger is plain Python logging."""

    def emit(self, record: logging.LogRecord) -> None:
        if record.getMessage().startswith("write refused"):
            REFUSED.append(record.getMessage())


class OneShot(lk.Component):
    """Plans once from the first fresh state, sends it, then sets DONE when the arm has settled."""

    state = lk.In(ServoState, stale=0.1)
    jcs = lk.Out(JointCommandSequence)
    jtc = lk.Out(JointTrajectory)  # forward returns (jcs, jtc): several Outs are a tuple in declaration order

    @dataclasses.dataclass(frozen=True)
    class Params:
        kind: str = "approach"
        x: float = 0.30
        y: float = 0.05

    def activate(self):
        self._sent, self._still_since = None, None

    def forward(self, state):
        if self._sent is not None:
            if REFUSED:  # WHY: a refused plan must not read as done
                RESULT.update(plan=self._sent, refused=REFUSED[0])
                DONE.set()
                return None
            # done = the arm settled (no joint over 0.5 deg/s for 0.5 s), at least 1.2 s after sending:
            # WHY 1.2 s: kept from when a refusal came on the proxy's 1 Hz health; it now comes at once, on its log
            if state is None or self.now() < self._sent_at + 1.2:
                return None
            moving = max(abs(float(v)) for v in state.velocity) > math.radians(0.5)
            self._still_since = None if moving else (self._still_since or self.now())
            if self._still_since is not None and self.now() - self._still_since > 0.5:
                RESULT.update(plan=self._sent, seconds=round(self._still_since - self._sent_at, 2),
                              joints_deg={n: round(math.degrees(float(p)), 1) for n, p in zip(state.name, state.position)})
                DONE.set()
            return None
        if state is None:
            return None
        self._sent_at = self.now()
        start = tuple(float(p) for p in state.position)
        kind = self.params.kind
        if kind == "home":
            plan = home(twin.DESCRIPTION)
            self._sent = plan.name
            return plan, None
        if kind == "grasp":
            plan = grasp(twin.DESCRIPTION, start)
            self._sent = plan.name
            return plan, None
        target = Detection3D(bbox=BoundingBox3D(center=Pose(position=Point(self.params.x, self.params.y, 0.0)),
                                                size=Vector3(0.02, 0.02, 0.05)))
        plan = approach(twin.DESCRIPTION, start, target)
        self._sent = plan.header.meta.get("name", "follow")  # WHY: Controller.on_jtc names the run from this meta
        return None, plan


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("kind", choices=("home", "approach", "grasp", "hang"))
    parser.add_argument("--x", type=float, default=0.30)
    parser.add_argument("--y", type=float, default=0.05)
    parser.add_argument("--address", default=ADDRESS)
    parser.add_argument("--timeout", type=float, default=30.0)
    arguments = parser.parse_args(argv)
    s = lk.System(f"script_{arguments.kind}")
    core = s.add(lk.attach(arguments.address), "core")
    core.log.addHandler(_HearRefusal())
    shot = s.add(OneShot(kind=arguments.kind, x=arguments.x, y=arguments.y), "shot", state=core.state)
    s.wire(core, jtc=shot.jtc, jcs=shot.jcs)
    deployment = lk.Deployment(s)
    deployment.place(s.core, hz=100)  # the proxy: sends what is new, publishes what arrived
    deployment.place(s.shot, hz=50)
    deployment.start()
    try:
        if arguments.kind == "hang":
            threading.Event().wait()  # never leaves: SIGKILL it to watch the lease lapse
        if not DONE.wait(timeout=arguments.timeout):
            print(json.dumps({"error": "no result", "kind": arguments.kind}), flush=True)
            return 1
        print(json.dumps({"kind": arguments.kind, **RESULT}), flush=True)
        if "refused" in RESULT:
            return 2
    finally:
        deployment.stop()  # leaving: the lease lapses, the core retracts what this script wrote
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
