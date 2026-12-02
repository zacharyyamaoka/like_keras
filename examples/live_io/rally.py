"""1. A ping-pong rally, with Ping and Pong in one group and in two.

Ping is the recipe: hit, wait for the return, hit again. Pong is a plain component that hits back what it receives.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.rally

What to see: the recipe is the same in both placements, and only the times differ. In one group Pong runs in the
tick Ping published in, so an exchange takes one tick. In two groups every edge is one tick late (CONTRACT §5.4),
so it takes two. That is why a recipe waits for the ball and never for a number of ticks.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
from examples.live_io.mock import Scribe, say
from examples.live_io.msgs import Ball
from like_keras.live_io import live_io

HZ = 10


class Ping(lk.Component):
    """Serves ball 1, then hits each return back one higher, `rallies` times."""

    ball_back = lk.In(Ball)
    ball_out = lk.Out(Ball)

    @dataclasses.dataclass(frozen=True)
    class Config:
        rallies: int = 3

    @live_io
    def forward(self):
        ball = Ball(1)
        for _ in range(self.config.rallies):
            self.print(f"hitting {ball}")
            self.o.ball_out.publish(ball)
            ball = self.wait_for(self.i.ball_back, timeout=1.0)
            if ball is None:
                self.print("no return within 1 s: the rally is over")
                return
            self.print(f"got {ball} back")
            ball = Ball(ball.rally + 1)


class PingLagged(Ping):
    """Ping for the placement where Pong shares its group. WHY a class of its own: Ping -> Pong -> Ping is a cycle,
    and on one thread a cycle is legal only when one input reads the previous step's value (CONTRACT §5.3). Across
    groups every edge is delayed already, and `lagged=True` there is refused."""

    ball_back = lk.In(Ball, lagged=True)


class Pong(lk.Component):
    """Hits back whatever it receives, one higher. `tired_after=n`: it lets every ball above n go."""

    ball_in = lk.In(Ball, fresh=True)
    ball_back = lk.Out(Ball)

    @dataclasses.dataclass(frozen=True)
    class Config:
        tired_after: int = 0

    def forward(self, ball_in):
        if ball_in is None:
            return None
        if self.config.tired_after and ball_in.rally > self.config.tired_after:
            say(self, f"got {ball_in}, too tired to hit it back")
            return None
        returned = Ball(ball_in.rally + 1)
        say(self, f"got {ball_in}, hit {returned} back")
        return returned


def court(groups: int = 1, rallies: int = 3, transcript: str = "", name: str = "court", ping: Ping | None = None,
          tired_after: int = 0) -> lk.System:
    """Ping and Pong, wired. `transcript` is a folder: a scribe on each ball port writes hit.jsonl and
    returned.jsonl there (what tests/test_live_io_backends.py compares across backends)."""
    system = lk.System(name)
    ping = system.add(ping or (PingLagged if groups == 1 else Ping)(rallies=rallies), "ping")
    pong = system.add(Pong(tired_after=tired_after), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=pong.ball_back)
    if transcript:
        system.add(Scribe(path=f"{transcript}/hit.jsonl"), "hit_log", ball=ping.ball_out)
        system.add(Scribe(path=f"{transcript}/returned.jsonl"), "returned_log", ball=pong.ball_back)
    return system


def place(dep: lk.Deployment, system: lk.System, groups: int = 1, hz: float = HZ,
          separate_processes: bool = False) -> lk.Deployment:
    """One group: Ping and Pong on one thread. Two: a thread each (under dora, a process each)."""
    process = (lambda name: name) if separate_processes else (lambda name: "main")
    if groups == 1:
        dep.place(system.ping, system.pong, hz=hz, process=process("players"))
    else:
        dep.place(system.ping, hz=hz, process=process("ping"))
        dep.place(system.pong, hz=hz, process=process("pong"))
    for scribe in ("hit_log", "returned_log"):
        if hasattr(system, scribe):
            dep.place(getattr(system, scribe), process=process(scribe))
    return dep


def play(groups: int, until: float = 1.0, **options) -> None:
    system = court(groups, **options)
    dep = place(lk.Deployment(system, realtime=False), system, groups)
    dep.start(until=until)
    dep.stop()


def main() -> None:
    print("Ping and Pong in one group (one thread):")
    play(groups=1)
    print("\nPing and Pong in two groups (two threads):")
    play(groups=2)
    print("\nPong stops after ball 2, in one group:")
    play(groups=1, until=2.0, tired_after=2)


if __name__ == "__main__":
    main()
