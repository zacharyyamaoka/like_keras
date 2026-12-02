"""6. A recipe split into helper functions that wait.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.helpers_that_wait

What to see: `move_to` and `dwell` are ordinary functions. They publish, wait and sleep, return a value, and the
recipe calls them like any other function. With the word `yield` every one of them would need `yield from` at each
call; here the build step writes that in (`how()` lists the lines), and the recipe reads as plain Python.
"""

from __future__ import annotations

import like_keras as lk
from examples.live_io.msgs import Reading, ServoConfig, Target
from examples.live_io.servo_calibrate import MockServo
from like_keras.live_io import how, live_io

HZ = 20


def move_to(self, angle_deg: float, timeout: float = 1.5) -> bool:
    """Ask for an angle and wait until the servo reports it within 1 degree; False if `timeout` passes first."""
    self.o.target.publish(Target(angle_deg=angle_deg))
    reached = self.wait_for(self.i.reading, timeout=timeout,
                            where=lambda reading: abs(reading.angle_deg - angle_deg) < 1.0)
    self.print(f"{'reached' if reached else 'did not reach'} {angle_deg:.0f} deg")
    return reached is not None


def dwell(self, seconds: float) -> None:
    self.print(f"dwelling {seconds:g} s")
    self.sleep(seconds)


def visit(self, angle_deg: float) -> bool:
    """A helper that calls helpers: go there, and stay a moment if it got there."""
    if not move_to(self, angle_deg):
        return False
    dwell(self, 0.2)
    return True


class Sweep(lk.Component):
    """Visits three angles in turn and stops at the first one it cannot reach."""

    reading = lk.In(Reading)
    servo_config = lk.Out(ServoConfig)
    target = lk.Out(Target)

    @live_io
    def forward(self):
        self.o.servo_config.publish(ServoConfig(kp=8.0, limit_deg=90.0))
        for angle in (30.0, 60.0, 0.0):
            if not visit(self, angle):
                self.print("stopping the sweep")
                return
        self.print("sweep done")


def main() -> None:
    system = lk.System("bench")
    sweep = system.add(Sweep(), "sweep")
    system.add(MockServo(offset_deg=0.0), "servo", servo_config=sweep.servo_config, target=sweep.target)
    system.wire(sweep, reading=system.servo.reading)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.sweep, hz=HZ)
    dep.place(system.servo, hz=HZ)
    dep.start(until=4.0)
    dep.stop()
    print(f"\nhow(Sweep): {how(Sweep)}")


if __name__ == "__main__":
    main()
