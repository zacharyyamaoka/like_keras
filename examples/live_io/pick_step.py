"""4. A pick step: send a trajectory to a (mock) joint trajectory controller, wait for its status, and report a
timeout as a failure.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.pick_step

What to see: the controller publishes its status every step, as a level ("running", "running", "done"), which is how
a status survives a lost message. So the wait is not for the next status but for the one that says this trajectory
ended: `where=` names it. Silence past the timeout is a FAILURE, said out loud on the `outcome` port.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
from examples.live_io.mock import say
from examples.live_io.msgs import PickOutcome, Trajectory, TrajectoryStatus
from like_keras.live_io import live_io

HZ = 20


class PickStep(lk.Component):
    """Sends one trajectory and reports how it ended."""

    status = lk.In(TrajectoryStatus)
    trajectory = lk.Out(Trajectory)
    outcome = lk.Out(PickOutcome)

    @dataclasses.dataclass(frozen=True)
    class Config:
        duration_s: float = 0.4
        timeout_s: float = 1.0

    @live_io
    def forward(self):
        number, config = 1, self.config
        self.print(f"sending trajectory {number} ({config.duration_s:g} s)")
        self.o.trajectory.publish(Trajectory(number=number, duration_s=config.duration_s))
        ended = self.wait_for(self.i.status, timeout=config.timeout_s,
                              where=lambda status: status.number == number and status.state in ("done", "aborted"))
        if ended is None:
            self.print(f"FAILURE: no result within {config.timeout_s:g} s")
            self.o.outcome.publish(PickOutcome(success=False, reason="timeout"))
        elif ended.state == "aborted":
            self.print("FAILURE: the controller aborted the trajectory")
            self.o.outcome.publish(PickOutcome(success=False, reason="aborted"))
        else:
            self.print("SUCCESS: the trajectory is done")
            self.o.outcome.publish(PickOutcome(success=True))


class MockJtc(lk.Component):
    """A joint trajectory controller reduced to its status: running for the trajectory's duration, then done.
    `aborts` ends it aborted instead; `stalls` never ends it. The status goes out every step."""

    trajectory = lk.In(Trajectory, fresh=True)
    status = lk.Out(TrajectoryStatus)

    @dataclasses.dataclass(frozen=True)
    class Config:
        aborts: bool = False
        stalls: bool = False

    def activate(self):
        self.number, self.state, self.ends = 0, "idle", 0.0

    def forward(self, trajectory):
        if trajectory is not None:
            self.number, self.state = trajectory.number, "running"
            self.ends = self.now() + trajectory.duration_s - 1e-9
            say(self, f"trajectory {self.number} accepted")
        elif self.state == "running" and self.now() >= self.ends and not self.config.stalls:
            self.state = "aborted" if self.config.aborts else "done"
            say(self, f"trajectory {self.number} {self.state}")
        return TrajectoryStatus(number=self.number, state=self.state)


class OutcomeLog(lk.Component):
    """What the rest of the robot hears: the pick step's outcome."""

    outcome = lk.In(PickOutcome, queue=4)

    def forward(self, outcome):
        say(self, f"outcome: success={outcome.success}" + (f", reason={outcome.reason}" if outcome.reason else ""))


def cell(jtc: dict | None = None, **step) -> lk.System:
    system = lk.System("cell")
    pick = system.add(PickStep(**step), "pick")
    system.add(MockJtc(**(jtc or {})), "jtc", trajectory=pick.trajectory)
    system.wire(pick, status=system.jtc.status)
    system.add(OutcomeLog(), "robot", outcome=pick.outcome)
    return system


def run(until: float = 2.0, **options) -> None:
    system = cell(**options)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.pick, hz=HZ)
    dep.place(system.jtc, hz=HZ)
    dep.place(system.robot)
    dep.start(until=until)
    dep.stop()


def main() -> None:
    print("The controller finishes the trajectory:")
    run()
    print("\nThe controller stalls: silence becomes a failure:")
    run(jtc={"stalls": True})
    print("\nThe controller aborts:")
    run(jtc={"aborts": True})


if __name__ == "__main__":
    main()
