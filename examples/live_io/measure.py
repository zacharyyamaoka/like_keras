"""What a recipe costs: step time and missed ticks for one endless rally written four ways.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.measure

The four ways, same rally, Ping and Pong in one group so Ping hits a ball on every tick:

- a state machine: a plain `forward`, today's API (the baseline);
- your own `yield`: the back door, `.value` and `yield`;
- a recipe, built: `publish` and `wait_for`, with the build step's generator underneath (what `@live_io` gives);
- a recipe, on a thread: the same recipe on the turn-taking thread (what a recipe the build step cannot follow gets).

Three measurements:

1. real time, at 100 Hz and at 1 kHz: like_keras's own numbers for Ping from its runtime report (step time, how
   late a tick started, ticks missed), `--repeats` runs of `--seconds` each, the four ways interleaved so they share
   the machine's weather;
2. the logical clock, no sleeping: CPU time per tick of the whole rally, which the machine's load moves far less;
3. one pause and resume with nothing around it: a generator's `yield` against a hand-over between two threads.

`--out file.json` keeps the numbers. `--spinners N` runs N busy processes beside the measurement (a machine under
load); `--label` says where it was taken. Never compare numbers taken on two hosts.
"""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing
import os
import platform
import statistics
import sys
import threading
import time

import like_keras as lk
from examples.live_io.msgs import Ball
from like_keras.live_io import how, live_io


class StateMachine(lk.Component):
    ball_back = lk.In(Ball, lagged=True)
    ball_out = lk.Out(Ball)

    def activate(self):
        self.expecting = None

    def forward(self, ball_back):
        if self.expecting is None:
            self.expecting = 2
            return Ball(1)
        if ball_back is None or ball_back.rally != self.expecting:
            return None
        self.expecting = ball_back.rally + 2
        return Ball(ball_back.rally + 1)


class OwnYield(lk.Component):
    ball_back = lk.In(Ball, lagged=True)
    ball_out = lk.Out(Ball)

    @live_io
    def forward(self):
        ball, seen = Ball(1), None
        while True:
            self.o.ball_out.value = ball
            yield
            while self.i.ball_back.value == seen:
                yield
            seen = self.i.ball_back.value
            ball = Ball(seen.rally + 1)


def endless_rally(self):
    ball = Ball(1)
    while True:
        self.o.ball_out.publish(ball)
        ball = self.wait_for(self.i.ball_back)
        ball = Ball(ball.rally + 1)


class RecipeBuilt(lk.Component):
    ball_back = lk.In(Ball, lagged=True)
    ball_out = lk.Out(Ball)
    forward = live_io(endless_rally)


class RecipeOnAThread(lk.Component):
    ball_back = lk.In(Ball, lagged=True)
    ball_out = lk.Out(Ball)
    forward = live_io(endless_rally, threaded=True)


class Pong(lk.Component):
    ball_in = lk.In(Ball, fresh=True)
    ball_back = lk.Out(Ball)

    def forward(self, ball_in):
        return None if ball_in is None else Ball(ball_in.rally + 1)


class Reports:
    """Keeps every RuntimeReport the runtime hands Ping (one a second): like_keras's own account of its steps.

    WHY a hook, not a `metrics` port and a tap (CONTRACT §15 A75): the bare Component has no `metrics` port any more,
    and declaring one would need a `std/Metrics` catalogue (robot_msgs), which this tool's runner does not install
    (numpy alone). The report's `numbers` are the very values the metrics facility published (inproc `_report`: steps,
    step_p50_s, step_p99_s, step_max_s, period_error_p99_s, overruns) on the same whole-second rounds, so the
    measurement is unchanged; only the third component that used to receive them is gone."""

    seen: list = []

    def runtime_report(self, report):
        Reports.seen.append(dict(report.numbers))


STYLES = (("a state machine (today's API)", StateMachine), ("your own yield (the back door)", OwnYield),
          ("a recipe, built (a generator underneath)", RecipeBuilt), ("a recipe, on a thread", RecipeOnAThread))


def court(ping_class: type, tap: bool) -> lk.System:
    system = lk.System("court")
    # WHY only when tapped: a component that overrides runtime_report is the only one the runtime builds a report for,
    # so the logical-clock run keeps the untapped class and its cost per tick as before
    ping = system.add(type(ping_class.__name__, (Reports, ping_class), {})() if tap else ping_class(), "ping")
    pong = system.add(Pong(), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=pong.ball_back)
    return system


def real_time(ping_class: type, hz: int, seconds: float) -> dict:
    """One real-time run: what the runtime reported of Ping, over the whole seconds of the run."""
    Reports.seen = []
    system = court(ping_class, tap=True)
    dep = lk.Deployment(system, realtime=True)
    dep.place(system.ping, system.pong, hz=hz)
    dep.start(until=seconds + 0.5)  # the facilities publish on whole seconds: the record at `seconds` is the last
    dep.stop()
    windows = [record for record in Reports.seen if not math.isnan(record["step_p50_s"])]
    last = windows[-1]
    return {"steps": int(last["steps"]), "missed": int(last["overruns"]),
            "p50_us": statistics.median(record["step_p50_s"] for record in windows) * 1e6,
            "p99_us": statistics.median(record["step_p99_s"] for record in windows) * 1e6,
            "worst_us": max(record["step_max_s"] for record in windows) * 1e6,
            "late_p99_us": statistics.median(record["period_error_p99_s"] for record in windows) * 1e6}


def logical_clock(ping_class: type, ticks: int = 20000) -> dict:
    """The whole rally on the logical clock, no sleeping: CPU and wall time per tick (Ping, Pong and the runtime)."""
    system = court(ping_class, tap=False)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.ping, system.pong, hz=1000)
    cpu, wall = time.process_time(), time.perf_counter()
    dep.start(until=ticks / 1000)
    cpu, wall = time.process_time() - cpu, time.perf_counter() - wall
    dep.stop()
    return {"cpu_us_per_tick": cpu / ticks * 1e6, "wall_us_per_tick": wall / ticks * 1e6}


def one_pause(pauses: int = 50000) -> dict:
    """One pause and resume with nothing else around it. Every pause is timed on its own: the slow ones are what
    make a tick late."""
    def spread(took: list[float]) -> dict:
        ordered = sorted(took)
        pick = lambda share: ordered[min(len(ordered) - 1, int(share * len(ordered)))] * 1e6
        return {"median_us": pick(0.5), "p99_us": pick(0.99), "p999_us": pick(0.999), "worst_us": ordered[-1] * 1e6}

    def counting():
        while True:
            yield

    generator, took = counting(), []
    for _ in range(pauses):
        started = time.perf_counter()
        next(generator)
        took.append(time.perf_counter() - started)
    with_a_yield = spread(took)
    go, back = threading.Semaphore(0), threading.Semaphore(0)

    def taking_turns():
        while True:
            back.release()
            go.acquire()

    threading.Thread(target=taking_turns, daemon=True).start()
    back.acquire()
    took = []
    for _ in range(pauses):
        started = time.perf_counter()
        go.release()
        back.acquire()
        took.append(time.perf_counter() - started)
    return {"pauses": pauses, "yield": with_a_yield, "thread": spread(took)}


def spin() -> None:
    while True:
        pass


def measure(seconds: float, repeats: int, rates: tuple[int, ...], spinners: int = 0, label: str = "") -> dict:
    busy = [multiprocessing.Process(target=spin, daemon=True) for _ in range(spinners)]
    for process in busy:
        process.start()
    try:
        return measured(seconds, repeats, rates) | {"spinners": spinners, "label": label}
    finally:
        for process in busy:
            process.terminate()


def measured(seconds: float, repeats: int, rates: tuple[int, ...]) -> dict:
    load_before = os.getloadavg()[0]
    runs: dict[tuple[str, int], list[dict]] = {(label, hz): [] for label, _ in STYLES for hz in rates}
    for repeat in range(repeats):  # interleaved: every style sees every stretch of the machine's weather
        for hz in rates:
            for label, ping_class in STYLES:
                runs[(label, hz)].append(real_time(ping_class, hz, seconds))
                print(f"  run {repeat + 1}/{repeats}  {hz:>5} Hz  {label}", file=sys.stderr)
    rows = []
    for (label, hz), taken in runs.items():
        middle = lambda name: statistics.median(run[name] for run in taken)
        ticks = [run["steps"] + run["missed"] for run in taken]
        rows.append({"style": label, "hz": hz, "repeats": repeats, "p50_us": middle("p50_us"), "p99_us": middle("p99_us"),
                     "worst_us": max(run["worst_us"] for run in taken), "late_p99_us": middle("late_p99_us"),
                     "missed": [run["missed"] for run in taken], "ticks": ticks,
                     "missed_total": sum(run["missed"] for run in taken), "ticks_total": sum(ticks)})
    logical = {label: logical_clock(ping_class) for label, ping_class in STYLES}
    return {"when": time.strftime("%Y-%m-%d %H:%M:%S %Z"), "host": platform.node(), "cores": os.cpu_count(),
            "python": platform.python_version(), "load_before": round(load_before, 1),
            "load_after": round(os.getloadavg()[0], 1), "seconds": seconds, "repeats": repeats,
            "runs_as": {label: (how(cls).runs_as if hasattr(cls, "_lk_live") else "a plain forward")
                        for label, cls in STYLES},
            "real_time": rows, "logical_clock": logical, "one_pause": one_pause()}


def show(found: dict) -> None:
    print(f"\n{found['label'] or found['host']}, {found['cores']} cores, {found['spinners']} busy processes beside it, "
          f"load average {found['load_before']} before and {found['load_after']} after, Python {found['python']}, "
          f"{found['when']}")
    print(f"\nReal time, {found['repeats']} runs of {found['seconds']:g} s each, interleaved. From Ping's runtime report.")
    print(f"{'how Ping is written':<42}{'rate':>8}{'step median':>13}{'step p99':>10}{'worst step':>12}"
          f"{'tick late p99':>15}  ticks missed")
    for row in found["real_time"]:
        share = 100 * row["missed_total"] / max(1, row["ticks_total"])
        print(f"{row['style']:<42}{row['hz']:>5} Hz{row['p50_us']:>10.1f} us{row['p99_us']:>7.0f} us"
              f"{row['worst_us']:>9.0f} us{row['late_p99_us']:>12.0f} us  {row['missed_total']} of {row['ticks_total']} "
              f"({share:.2f} %), per run {min(row['missed'])} to {max(row['missed'])}")
    print("\nThe logical clock, no sleeping: the whole rally (Ping, Pong and the runtime), per tick.")
    for label, cost in found["logical_clock"].items():
        print(f"{label:<42}{cost['cpu_us_per_tick']:>8.2f} us of CPU{cost['wall_us_per_tick']:>9.2f} us of wall time")
    pause = found["one_pause"]
    print(f"\nOne pause and resume, alone ({pause['pauses']} of each):")
    for name, label in (("yield", "a generator's yield"), ("thread", "a hand-over between two threads")):
        one = pause[name]
        print(f"{label:<42}median {one['median_us']:.2f} us   p99 {one['p99_us']:.1f}   p99.9 {one['p999_us']:.1f}   "
              f"worst {one['worst_us']:.0f}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=4.0)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--rates", type=int, nargs="+", default=[100, 1000])
    parser.add_argument("--spinners", type=int, default=0, help="busy processes to run beside the measurement")
    parser.add_argument("--label", default="", help="where this was taken, in words")
    parser.add_argument("--out", help="write the numbers to this JSON file")
    args = parser.parse_args()
    found = measure(args.seconds, args.repeats, tuple(args.rates), args.spinners, args.label)
    show(found)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as file:
            json.dump(found, file, indent=1)
        print(f"\nwrote {args.out}")


if __name__ == "__main__":
    main()
