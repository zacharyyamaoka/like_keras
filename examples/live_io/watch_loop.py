"""5. A loop that sleeps and reads.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.watch_loop

What to see: `read()` never waits and gives whatever the input holds now; `sleep` is what gives the thread back, so
the tank (in the same group) keeps filling between two looks. The same loop with `time.sleep` would hold the thread
and read the same value every time, which is why a live_io class with `time.sleep` in it is refused when it is made.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
from examples.live_io.msgs import Alarm, Level
from like_keras.live_io import live_io

HZ = 10


class Watchman(lk.Component):
    """Looks at the tank every `every_s` seconds and raises an alarm once, when it passes `limit` percent."""

    level = lk.In(Level)
    alarm = lk.Out(Alarm)

    @dataclasses.dataclass(frozen=True)
    class Config:
        every_s: float = 0.5
        limit: float = 80.0

    @live_io
    def forward(self):
        while True:
            level = self.i.level.read()
            if level is None:
                self.print("no level yet")
            elif level.percent > self.config.limit:
                self.print(f"level {level.percent:.0f} %: over {self.config.limit:.0f} %, raising the alarm")
                self.o.alarm.publish(Alarm(percent=level.percent, limit=self.config.limit))
                return
            else:
                self.print(f"level {level.percent:.0f} %")
            self.sleep(self.config.every_s)


class Tank(lk.Component):
    """Fills by `rate` percent per second."""

    level = lk.Out(Level)

    @dataclasses.dataclass(frozen=True)
    class Config:
        rate: float = 40.0

    def activate(self):
        self.percent = 0.0

    def forward(self):
        self.percent += self.config.rate * self.period()
        return Level(percent=self.percent)


def main() -> None:
    system = lk.System("plant")
    tank = system.add(Tank(), "tank")
    system.add(Watchman(), "watchman", level=tank.level)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.watchman, system.tank, hz=HZ)
    dep.start(until=3.0)
    dep.stop()


if __name__ == "__main__":
    main()
