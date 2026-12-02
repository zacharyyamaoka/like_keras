"""7. The same rally three ways, side by side: a recipe, stock Python with `.value` and `yield`, and today's state
machine.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.three_ways

What to see: all three print the same lines at the same times, in one group and in two. The recipe is the one to
write. The other two are the back door: the `yield` version when you want to place every pause yourself, the state
machine (a plain `forward`, today's API) when a step must cost as little as a step can. `examples/live_io/measure.py`
times all three.
"""

from __future__ import annotations

import like_keras as lk
from examples.live_io.msgs import Ball
from examples.live_io.rally import HZ, Pong
from like_keras.live_io import how, live_io

RALLIES = 3


class PingRecipe(lk.Component):
    """A recipe: read it from the top. `publish` sends on its line; `wait_for` is the wait."""

    ball_back = lk.In(Ball)
    ball_out = lk.Out(Ball)

    @live_io
    def forward(self):
        ball = Ball(1)
        for _ in range(RALLIES):
            self.print(f"hitting {ball}")
            self.o.ball_out.publish(ball)
            ball = self.wait_for(self.i.ball_back)
            self.print(f"got {ball} back")
            ball = Ball(ball.rally + 1)


class PingYield(lk.Component):
    """Stock Python: `.value = x` holds a value until the step ends, and `yield` ends the step. The wait is a loop
    you write: here it compares values, so two equal balls in a row would look like one."""

    ball_back = lk.In(Ball)
    ball_out = lk.Out(Ball)

    @live_io
    def forward(self):
        ball, seen = Ball(1), None
        for _ in range(RALLIES):
            self.print(f"hitting {ball}")
            self.o.ball_out.value = ball
            yield
            while self.i.ball_back.value == seen:
                yield
            seen = self.i.ball_back.value
            self.print(f"got {seen} back")
            ball = Ball(seen.rally + 1)


class PingStateMachine(lk.Component):
    """Today's API: forward runs from the top on every tick, takes its inputs as arguments and sends by returning.
    The place in the rally is a variable the author keeps by hand."""

    ball_back = lk.In(Ball)
    ball_out = lk.Out(Ball)

    def activate(self):
        self.expecting = None  # the ball Ping is waiting for; None until it has served

    def forward(self, ball_back):
        if self.expecting is None:
            self.expecting = 2
            self.say("hitting ball 1")
            return Ball(1)
        if ball_back is None or ball_back.rally != self.expecting:
            return None
        self.say(f"got {ball_back} back")
        if ball_back.rally >= 2 * RALLIES:
            self.expecting = -1
            return None
        self.expecting = ball_back.rally + 2
        self.say(f"hitting ball {ball_back.rally + 1}")
        return Ball(ball_back.rally + 1)

    def say(self, text):
        print(f"t={self.now():.3f} s  {self.log.name}  {text}")


def lagged(ping_class: type) -> type:
    """The same Ping for the placement where Pong shares its group (rally.PingLagged says why)."""
    return type(ping_class.__name__, (ping_class,), {"ball_back": lk.In(Ball, lagged=True),
                                                     "__module__": ping_class.__module__, "__doc__": ping_class.__doc__})


def play(ping_class: type, groups: int) -> None:
    system = lk.System("court")
    ping = system.add((lagged(ping_class) if groups == 1 else ping_class)(), "ping")
    pong = system.add(type("QuietPong", (Pong,), {"forward": lambda self, ball_in: None if ball_in is None
                                                  else Ball(ball_in.rally + 1)})(), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=pong.ball_back)
    dep = lk.Deployment(system, realtime=False)
    if groups == 1:
        dep.place(system.ping, system.pong, hz=HZ)
    else:
        dep.place(system.ping, hz=HZ)
        dep.place(system.pong, hz=HZ)
    dep.start(until=1.0)
    dep.stop()


def main() -> None:
    for ping_class in (PingRecipe, PingYield, PingStateMachine):
        runs_as = how(ping_class).runs_as if hasattr(ping_class, "_lk_live") else "a plain forward"
        print(f"{ping_class.__name__} ({runs_as}), one group:")
        play(ping_class, groups=1)
        print(f"{ping_class.__name__}, two groups:")
        play(ping_class, groups=2)
        print()


if __name__ == "__main__":
    main()
