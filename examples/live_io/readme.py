"""The words of README.md around the examples. `python -m examples.live_io --write-readme` puts each example's
recipe and its real printed output between HEAD and TAIL; the timing table in TAIL is read from the measurement kept
in docs/live_io/, so no number in the README is typed by hand."""

from __future__ import annotations

import json
import pathlib

DOCS = pathlib.Path(__file__).parents[2] / "docs" / "live_io"

HEAD = '''# live_io: a step written as a recipe

A function marked `@live_io` is a component's step written as a recipe: plain Python read from the top, taking only
`self`, with its ports live on any line. Zach, 2026-12-02: "you are just writing the recipe".

```python
import like_keras as lk
from like_keras.live_io import live_io


class Ping(lk.Component):
    ball_back = lk.In(Ball)
    ball_out = lk.Out(Ball)

    @live_io
    def forward(self):
        ball = Ball(1)
        for _ in range(3):
            self.o.ball_out.publish(ball)                        # sends on this line
            ball = self.wait_for(self.i.ball_back, timeout=1.0)  # gives the thread back until one arrives
            ball = Ball(ball.rally + 1)
```

Run every example below, on the logical clock, in about a second:

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io
```

## The calls

| Call | What it does |
|---|---|
| `self.o.<port>.publish(value)` | Sends on that line. The step ends there and the thread is handed over, so a listener can run. The recipe carries on from the next line at its next step. |
| `self.o.<port>.publish(value, hand_over=False)` | Sets the value and keeps going. It leaves at the recipe's next pause. |
| `self.i.<port>.read()` | What the input holds right now. It never waits, and reading twice in one step gives the same thing. |
| `self.wait_for(self.i.<port>, timeout=seconds)` | Gives the thread back until a new value arrives, and returns it. `None` once the timeout has passed. `where=` says which value this wait is for. |
| `self.sleep(seconds)` | Gives the thread back for that long on the component's clock: the same number of steps in real time and in simulation. `sleep(0)` gives it back once. |
| `self.print(...)` | One line on stdout with the step's time, and one record on the component's `log` port. |

`self.i` and `self.o` are the ports like_keras already had. Outside a step they still name ports for wiring
(`system.add(pong, ball_in=ping.o.ball_out)`), exactly as before.

**The back door.** A step that is a generator is stock Python, for full control and speed: `self.o.<port>.value = x`
holds a value until the step ends, `self.i.<port>.value` is what the input holds, and `yield` ends the step. Nothing is
rewritten. Example 7 shows the same rally both ways, and as today's state machine.

**The name `hand_over`.** Zach asked for `publish(yield=True)` as the default. `yield` is a Python keyword and cannot
name an argument, so the argument says what happens instead: the thread is handed over.

## The rules

1. **A reply is never visible in the step that asked for it.** One hand-over is enough when the other component
   shares the group, and not enough across groups. So a recipe waits for the value (`wait_for`), never for a number
   of steps. Example 1 shows both placements.
2. **A recipe touches the world only through the calls above.** `time.sleep`, the wall clock (`time.time`,
   `time.monotonic`), `print`, `open`, `input`, threads, processes and sockets are refused when the class is made,
   with the line and the fix. So is a `while True:` that never gives the thread back. The functions a recipe hands
   `self` to are checked when the recipe is first needed (`describe()`, `start()`, the first step). This is what keeps
   a recipe something a tool can turn into a generator or C++. What cannot be seen in the source (a library that
   sleeps inside a call) is not caught: keep such a call in a component of its own.
3. **A recipe starts at the component's first step after `activate()`, and runs once.** After its last line the
   component keeps stepping and sends nothing. A recipe that serves requests is a `while True:` whose first line waits
   for one. A request that arrives while a job runs does not interrupt it: the input keeps the newest one, and the
   next `wait_for` on that port returns it at once. `activate()` after `deactivate()` starts the recipe from the top.
4. **A halt raises inside a parked recipe.** `stop()`, a live remove or replace, or the group stopping after an error
   raise `like_keras.live_io.Halted` on the line the recipe is parked at, so its `finally` blocks run, before the
   component's own `deactivate()`. A halted recipe cannot wait: any line that would give the thread back raises
   `Halted` again, and what it publishes is not sent, because nothing steps after a halt. Nothing parked outlives a
   stopped deployment.
5. **An exception in a recipe surfaces in the step that was waiting for it,** as a plain `forward`'s would: the group
   stops and `health` says why. The traceback names the recipe's own file and line.
6. **A recipe needs a rate.** In a group without `hz` it is refused by `describe()` and `start()`: a pause ends at the
   component's next step, and a rate-less group has none to count. For the same reason a recipe's inputs are latest
   inputs: `In(queue=n)` on a live_io class is refused when the class is made.
7. **A late reply is the next arrival, unless the recipe says which one it wants.** "New" means "arrived since the
   last `wait_for` on this port returned". Arrivals are counted, values are never compared, so two equal messages are
   two arrivals. A `wait_for` cannot know which request a value answers. So a reply that will be retried carries the
   request's number, and `where=lambda frame: frame.tag == tag` skips the late one. A skipped value does not restart
   the timeout. Example 2 shows it.
8. **One frame per sender step,** as before (CONTRACT section 5.5). A publish that hands over ends the step, so it is
   that step's frame. A second publish on the same port before the first has left is refused, because it would
   silently replace it. `publish(None)` is refused: `None` means not sent.
9. **The same behaviour everywhere:** the eager call, `inproc` and `dora`, real time and the logical clock. An eager
   call has no clock, so every timed wait there is one call long.

## How a recipe is run

How a recipe is run is not the recipe's business: the source is the same either way.

- **Built (the default).** A build step reads the recipe and writes the `yield` in at each line that pauses, and at
  each call of a function that pauses. A generator then runs underneath: no thread, and a pause costs what a `yield`
  costs. Tracebacks and breakpoints land on the lines you wrote.
- **On a thread.** Any Python is a legal recipe. When the build step cannot see every pause (a pause inside a
  `lambda`, a nested function or a comprehension; `self`, an output port or a bound `self.sleep` kept under another
  name or handed to code it cannot read), the recipe runs on its own thread that takes turns with the scheduler. Only
  one of the two ever runs, so there is still no concurrency inside a component. The result is the same; a pause
  costs a hand-over between two threads.

```python
from like_keras.live_io import how

print(how(Ping))  # runs as a generator: the build step wrote the pauses in; pauses at rally.py:42, rally.py:43
```

`@live_io(threaded=True)` always uses the thread. `@live_io(threaded=False)` demands the build step and is refused,
before anything runs, where it cannot follow: for a step that must never pay for a thread hand-over.

'''

NOT_YET = '''
## Not in this version

- **Waiting for the first of several ports** (`wait_for(self.i.status, self.i.cancel)`). Today: a short timeout in a
  loop, and `read()` on the other port.
- **A queue input on a recipe.** A queue input makes a component step only when a message is queued (CONTRACT section
  5.2), which a sleep cannot live with. Lifting it needs the backends to step a recipe on every tick.
- **C++.** A recipe is Python. The rules above are what would let a tool generate a C++ state machine from one.
- **A parked thread after an eager call.** A recipe run by calling the component (`ping()`), on the thread, stays
  parked until `ping.deactivate()`. A deployment's `stop()` always halts it.
'''


def reading(found: list[pathlib.Path]) -> str:
    """What the kept measurements say, in sentences made from their own numbers."""
    def row(data: dict, style: str, hz: int) -> dict:
        return next(one for one in data["real_time"] if one["style"].startswith(style) and one["hz"] == hz)

    def missed(data: dict, style: str, hz: int) -> str:
        one = row(data, style, hz)
        return f"{one['missed_total']:,} of {one['ticks_total']:,}"

    named = {path.name.split("-2026")[0]: json.loads(path.read_text()) for path in found}
    idle, loaded = named.get("measure-github-runner-idle"), named.get("measure-github-runner-loaded")
    if idle is None or loaded is None:
        return "Never compare numbers taken on two hosts.\n"
    machine, own, built, thread = "a state machine", "your own yield", "a recipe, built", "a recipe, on a thread"
    return "\n".join([
        "Read it as:\n",
        f"- **A built recipe costs about what your own `yield` costs.** On the idle runner a step at 1 kHz takes "
        f"{row(idle, built, 1000)['p50_us']:.1f} µs built, {row(idle, own, 1000)['p50_us']:.1f} µs with your own "
        f"`yield` and {row(idle, machine, 1000)['p50_us']:.1f} µs as a state machine. A recipe on a thread takes "
        f"{row(idle, thread, 1000)['p50_us']:.0f} µs: each pause is a hand-over between two threads.",
        f"- **On an idle machine nothing misses a tick,** in any of the four ways, at 100 Hz or 1 kHz.",
        f"- **Under load a built recipe misses what the state machine misses.** At 1 kHz beside six busy processes: "
        f"{missed(loaded, machine, 1000)} for the state machine, {missed(loaded, own, 1000)} with your own `yield`, "
        f"{missed(loaded, built, 1000)} built. That is the machine's load, not the style.",
        f"- **Under load a recipe on a thread misses more:** {missed(loaded, thread, 1000)} at 1 kHz, and its step's "
        f"99th percentile is {row(loaded, thread, 1000)['p99_us']:,.0f} µs against "
        f"{row(loaded, built, 1000)['p99_us']:.0f} µs built. At 100 Hz it missed {missed(loaded, thread, 100)}.",
        "- **So:** write the recipe. At task rates (10 to 100 Hz) either way of running it holds. A step that must hold "
        "1 kHz is built (`@live_io(threaded=False)` makes that a check), or is a state machine, or is C++.",
        "- Never compare numbers taken on two hosts: each block above is one host.\n",
    ])


def cost_table() -> str:
    """The timing section, from the newest measurement in docs/live_io/ (examples/live_io/measure.py wrote it)."""
    found = sorted(DOCS.glob("measure-*.json"))
    if not found:
        return ""
    lines = ["## What it costs\n",
             ("One endless rally written four ways, Ping and Pong in one group, so Ping hits a ball on every tick. "
              "The numbers are like_keras's own, read from Ping's `metrics` port.\n"),
             ("```bash\nenv -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m "
              "examples.live_io.measure\n```\n")]
    for path in found:
        data = json.loads(path.read_text())
        beside = f", {data['spinners']} busy processes beside it" if data.get("spinners") else ""
        lines.append(f"**{data.get('label') or data['host']}: {data['cores']} cores{beside}, load average "
                     f"{data['load_before']} to {data['load_after']}** ({data['when']}; {data['repeats']} runs of "
                     f"{data['seconds']:g} s each, interleaved; `docs/live_io/{path.name}`).\n")
        lines.append("| How Ping is written | Rate | Step, median | Step, 99th percentile | Worst step | "
                     "Ticks missed |\n|---|---|---|---|---|---|")
        for row in data["real_time"]:
            share = 100 * row["missed_total"] / max(1, row["ticks_total"])
            lines.append(f"| {row['style']} | {row['hz']} Hz | {row['p50_us']:.1f} µs | {row['p99_us']:.0f} µs | "
                         f"{row['worst_us']:.0f} µs | {row['missed_total']} of {row['ticks_total']} ({share:.2f} %) |")
        lines.append("\n| The whole rally on the logical clock, per tick | CPU time |\n|---|---|")
        lines += [f"| {label} | {cost['cpu_us_per_tick']:.1f} µs |" for label, cost in data["logical_clock"].items()]
        pause = data["one_pause"]
        lines.append(f"\n| One pause and resume, alone ({pause['pauses']} of each) | Median | 99th percentile | "
                     "99.9th percentile | Worst |\n|---|---|---|---|---|")
        for name, label in (("yield", "a generator's `yield`"), ("thread", "a hand-over between two threads")):
            one = pause[name]
            lines.append(f"| {label} | {one['median_us']:.2f} µs | {one['p99_us']:.1f} µs | {one['p999_us']:.1f} µs | "
                         f"{one['worst_us']:.0f} µs |")
        lines.append("")
    lines.append(reading(found))
    return "\n".join(lines)


TAIL = cost_table() + NOT_YET
