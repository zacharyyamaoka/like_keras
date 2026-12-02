# live_io: a step written as a recipe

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

## 1. A ping-pong rally, with Ping and Pong in one group and in two

The recipe is the same in both placements, and only the times differ. In one group Pong runs in the tick Ping published in, so an exchange takes one tick. In two groups every edge is one tick late (CONTRACT §5.4), so it takes two. That is why a recipe waits for the ball and never for a number of ticks.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.rally
```

```python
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
```

It prints:

```
Ping and Pong in one group (one thread):
t=0.000 s  court.ping  hitting ball 1
t=0.000 s  court.pong  got ball 1, hit ball 2 back
t=0.100 s  court.ping  got ball 2 back
t=0.100 s  court.ping  hitting ball 3
t=0.100 s  court.pong  got ball 3, hit ball 4 back
t=0.200 s  court.ping  got ball 4 back
t=0.200 s  court.ping  hitting ball 5
t=0.200 s  court.pong  got ball 5, hit ball 6 back
t=0.300 s  court.ping  got ball 6 back

Ping and Pong in two groups (two threads):
t=0.000 s  court.ping  hitting ball 1
t=0.100 s  court.pong  got ball 1, hit ball 2 back
t=0.200 s  court.ping  got ball 2 back
t=0.200 s  court.ping  hitting ball 3
t=0.300 s  court.pong  got ball 3, hit ball 4 back
t=0.400 s  court.ping  got ball 4 back
t=0.400 s  court.ping  hitting ball 5
t=0.500 s  court.pong  got ball 5, hit ball 6 back
t=0.600 s  court.ping  got ball 6 back

Pong stops after ball 2, in one group:
t=0.000 s  court.ping  hitting ball 1
t=0.000 s  court.pong  got ball 1, hit ball 2 back
t=0.100 s  court.ping  got ball 2 back
t=0.100 s  court.ping  hitting ball 3
t=0.100 s  court.pong  got ball 3, too tired to hit it back
t=1.200 s  court.ping  no return within 1 s: the rally is over
```

## 2. Trigger a camera and wait for the frame, with a timeout and one retry

`shoot` is one request and one wait. The frame carries the tag of the trigger that asked for it, and `where=` says which frame this wait is for, so a frame that arrives late (after its wait gave up) is skipped and is never taken for the answer to the retry. Without the tag nobody could tell the two apart: that is the Correlation Identifier of request-reply over one-way channels.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.camera_trigger
```

```python
def shoot(self, tag: int) -> Frame | None:
    self.print(f"trigger {tag}")
    self.o.trigger.publish(Trigger(tag))
    return self.wait_for(self.i.frame, timeout=0.3, where=lambda frame: frame.tag == tag)

@live_io
def forward(self):
    frame = self.shoot(tag=1)
    if frame is None:
        self.print("no frame within 0.3 s: one retry")
        frame = self.shoot(tag=2)
    if frame is None:
        self.print("the camera did not answer: giving up")
        return
    self.print(f"got frame {frame.tag} ({frame.pixels} px)")
    self.o.photo.publish(frame)
```

It prints:

```
The camera answers:
t=0.000 s  studio.photographer  trigger 1
t=0.200 s  studio.camera  frame 1 sent
t=0.300 s  studio.photographer  got frame 1 (307200 px)

The first trigger is lost, the retry works:
t=0.000 s  studio.photographer  trigger 1
t=0.100 s  studio.camera  trigger 1 lost
t=0.400 s  studio.photographer  no frame within 0.3 s: one retry
t=0.400 s  studio.photographer  trigger 2
t=0.600 s  studio.camera  frame 2 sent
t=0.700 s  studio.photographer  got frame 2 (307200 px)

The first frame is late (0.5 s): it arrives during the retry and is skipped:
t=0.000 s  studio.photographer  trigger 1
t=0.400 s  studio.photographer  no frame within 0.3 s: one retry
t=0.400 s  studio.photographer  trigger 2
t=0.600 s  studio.camera  frame 1 sent
t=0.700 s  studio.camera  frame 2 sent
t=0.800 s  studio.photographer  got frame 2 (307200 px)

The camera is dead:
t=0.000 s  studio.photographer  trigger 1
t=0.400 s  studio.photographer  no frame within 0.3 s: one retry
t=0.400 s  studio.photographer  trigger 2
t=0.800 s  studio.photographer  the camera did not answer: giving up
```

## 3. Calibrate a servo: send a config, wait for the acknowledgement, step through a few angles with a sleep between them

The recipe is the procedure as a technician would write it down. `sleep` is on the component's clock, so on the logical clock the whole calibration takes no wall time and gives the same numbers every run.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.servo_calibrate
```

```python
@live_io
def forward(self):
    config = self.config
    self.print(f"sending the config (kp {config.kp:g}, limit {config.limit_deg:g} deg)")
    self.o.servo_config.publish(ServoConfig(kp=config.kp, limit_deg=config.limit_deg))
    ack = self.wait_for(self.i.ack, timeout=0.5)
    if ack is None or not ack.ok:
        self.print(f"not configured: {'no answer within 0.5 s' if ack is None else ack.reason}")
        return
    self.print("configured")
    offsets = []
    for step in range(1, config.steps + 1):
        angle = step * config.step_deg
        self.o.target.publish(Target(angle_deg=angle))
        self.sleep(config.settle_s)
        read = self.i.reading.read().angle_deg
        self.print(f"asked for {angle:5.1f} deg, read {read:5.1f} deg")
        offsets.append(read - angle)
    offset = sum(offsets) / len(offsets)
    self.print(f"offset {offset:+.2f} deg over {len(offsets)} angles")
    self.o.calibration.publish(Calibration(offset_deg=offset, samples=len(offsets)))
```

It prints:

```
A servo that reads 1.5 deg high:
t=0.000 s  bench.calibrator  sending the config (kp 10, limit 90 deg)
t=0.050 s  bench.servo  config accepted
t=0.100 s  bench.calibrator  configured
t=0.650 s  bench.calibrator  asked for  30.0 deg, read  31.5 deg
t=1.200 s  bench.calibrator  asked for  60.0 deg, read  61.5 deg
t=1.750 s  bench.calibrator  asked for  90.0 deg, read  91.5 deg
t=1.750 s  bench.calibrator  offset +1.47 deg over 3 angles

A config the servo refuses:
t=0.000 s  bench.calibrator  sending the config (kp 10, limit 150 deg)
t=0.050 s  bench.servo  config refused: limit 150 deg is past 120 deg
t=0.100 s  bench.calibrator  not configured: limit 150 deg is past 120 deg

A servo that never answers:
t=0.000 s  bench.calibrator  sending the config (kp 10, limit 90 deg)
t=0.550 s  bench.calibrator  not configured: no answer within 0.5 s
```

## 4. A pick step: send a trajectory to a (mock) joint trajectory controller, wait for its status, and report a timeout as a failure

The controller publishes its status every step, as a level ("running", "running", "done"), which is how a status survives a lost message. So the wait is not for the next status but for the one that says this trajectory ended: `where=` names it. Silence past the timeout is a FAILURE, said out loud on the `outcome` port.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.pick_step
```

```python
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
```

It prints:

```
The controller finishes the trajectory:
t=0.000 s  cell.pick  sending trajectory 1 (0.4 s)
t=0.050 s  cell.jtc  trajectory 1 accepted
t=0.450 s  cell.jtc  trajectory 1 done
t=0.500 s  cell.pick  SUCCESS: the trajectory is done
t=0.500 s  cell.robot  outcome: success=True

The controller stalls: silence becomes a failure:
t=0.000 s  cell.pick  sending trajectory 1 (0.4 s)
t=0.050 s  cell.jtc  trajectory 1 accepted
t=1.050 s  cell.pick  FAILURE: no result within 1 s
t=1.050 s  cell.robot  outcome: success=False, reason=timeout

The controller aborts:
t=0.000 s  cell.pick  sending trajectory 1 (0.4 s)
t=0.050 s  cell.jtc  trajectory 1 accepted
t=0.450 s  cell.jtc  trajectory 1 aborted
t=0.500 s  cell.pick  FAILURE: the controller aborted the trajectory
t=0.500 s  cell.robot  outcome: success=False, reason=aborted
```

## 5. A loop that sleeps and reads

`read()` never waits and gives whatever the input holds now; `sleep` is what gives the thread back, so the tank (in the same group) keeps filling between two looks. The same loop with `time.sleep` would hold the thread and read the same value every time, which is why a live_io class with `time.sleep` in it is refused when it is made.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.watch_loop
```

```python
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
```

It prints:

```
t=0.000 s  plant.watchman  level 4 %
t=0.500 s  plant.watchman  level 24 %
t=1.000 s  plant.watchman  level 44 %
t=1.500 s  plant.watchman  level 64 %
t=2.000 s  plant.watchman  level 84 %: over 80 %, raising the alarm
```

## 6. A recipe split into helper functions that wait

`move_to` and `dwell` are ordinary functions. They publish, wait and sleep, return a value, and the recipe calls them like any other function. With the word `yield` every one of them would need `yield from` at each call; here the build step writes that in (`how()` lists the lines), and the recipe reads as plain Python.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.helpers_that_wait
```

```python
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

@live_io
def forward(self):
    self.o.servo_config.publish(ServoConfig(kp=8.0, limit_deg=90.0))
    for angle in (30.0, 60.0, 0.0):
        if not visit(self, angle):
            self.print("stopping the sweep")
            return
    self.print("sweep done")
```

It prints:

```
t=0.050 s  bench.servo  config accepted
t=0.450 s  bench.sweep  reached 30 deg
t=0.450 s  bench.sweep  dwelling 0.2 s
t=1.050 s  bench.sweep  reached 60 deg
t=1.050 s  bench.sweep  dwelling 0.2 s
t=1.750 s  bench.sweep  reached 0 deg
t=1.750 s  bench.sweep  dwelling 0.2 s
t=1.950 s  bench.sweep  sweep done

how(Sweep): runs as a generator: the build step wrote the pauses in; pauses at helpers_that_wait.py:51, helpers_that_wait.py:22, helpers_that_wait.py:23, helpers_that_wait.py:36, helpers_that_wait.py:31, helpers_that_wait.py:38, helpers_that_wait.py:53; followed move_to, dwell, visit
```

## 7. The same rally three ways, side by side: a recipe, stock Python with `.value` and `yield`, and today's state machine

All three print the same lines at the same times, in one group and in two. The recipe is the one to write. The other two are the back door: the `yield` version when you want to place every pause yourself, the state machine (a plain `forward`, today's API) when a step must cost as little as a step can. `examples/live_io/measure.py` times all three.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.three_ways
```

It prints:

```
PingRecipe (generator), one group:
t=0.000 s  court.ping  hitting ball 1
t=0.100 s  court.ping  got ball 2 back
t=0.100 s  court.ping  hitting ball 3
t=0.200 s  court.ping  got ball 4 back
t=0.200 s  court.ping  hitting ball 5
t=0.300 s  court.ping  got ball 6 back
PingRecipe, two groups:
t=0.000 s  court.ping  hitting ball 1
t=0.200 s  court.ping  got ball 2 back
t=0.200 s  court.ping  hitting ball 3
t=0.400 s  court.ping  got ball 4 back
t=0.400 s  court.ping  hitting ball 5
t=0.600 s  court.ping  got ball 6 back

PingYield (your own yield), one group:
t=0.000 s  court.ping  hitting ball 1
t=0.100 s  court.ping  got ball 2 back
t=0.100 s  court.ping  hitting ball 3
t=0.200 s  court.ping  got ball 4 back
t=0.200 s  court.ping  hitting ball 5
t=0.300 s  court.ping  got ball 6 back
PingYield, two groups:
t=0.000 s  court.ping  hitting ball 1
t=0.200 s  court.ping  got ball 2 back
t=0.200 s  court.ping  hitting ball 3
t=0.400 s  court.ping  got ball 4 back
t=0.400 s  court.ping  hitting ball 5
t=0.600 s  court.ping  got ball 6 back

PingStateMachine (a plain forward), one group:
t=0.000 s  court.ping  hitting ball 1
t=0.100 s  court.ping  got ball 2 back
t=0.100 s  court.ping  hitting ball 3
t=0.200 s  court.ping  got ball 4 back
t=0.200 s  court.ping  hitting ball 5
t=0.300 s  court.ping  got ball 6 back
PingStateMachine, two groups:
t=0.000 s  court.ping  hitting ball 1
t=0.200 s  court.ping  got ball 2 back
t=0.200 s  court.ping  hitting ball 3
t=0.400 s  court.ping  got ball 4 back
t=0.400 s  court.ping  hitting ball 5
t=0.600 s  court.ping  got ball 6 back
```
## What it costs

One endless rally written four ways, Ping and Pong in one group, so Ping hits a ball on every tick. The numbers are like_keras's own, read from Ping's `metrics` port.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.measure
```

**A GitHub runner (ubuntu-latest), idle: 4 cores, load average 0.3 to 0.3** (2026-12-02 17:18:54 UTC; 5 runs of 4 s each, interleaved; `docs/live_io/measure-github-runner-idle-2026-12-02.json`).

| How Ping is written | Rate | Step, median | Step, 99th percentile | Worst step | Ticks missed |
|---|---|---|---|---|---|
| a state machine (today's API) | 100 Hz | 2.3 µs | 4 µs | 20 µs | 0 of 2005 (0.00 %) |
| a state machine (today's API) | 1000 Hz | 0.7 µs | 1 µs | 7 µs | 0 of 20005 (0.00 %) |
| your own yield (the back door) | 100 Hz | 7.9 µs | 12 µs | 186 µs | 0 of 2003 (0.00 %) |
| your own yield (the back door) | 1000 Hz | 2.1 µs | 4 µs | 39 µs | 0 of 20005 (0.00 %) |
| a recipe, built (a generator underneath) | 100 Hz | 9.5 µs | 15 µs | 179 µs | 0 of 2003 (0.00 %) |
| a recipe, built (a generator underneath) | 1000 Hz | 2.7 µs | 4 µs | 34 µs | 0 of 20005 (0.00 %) |
| a recipe, on a thread | 100 Hz | 51.8 µs | 62 µs | 727 µs | 0 of 2004 (0.00 %) |
| a recipe, on a thread | 1000 Hz | 22.6 µs | 32 µs | 323 µs | 0 of 20000 (0.00 %) |

| The whole rally on the logical clock, per tick | CPU time |
|---|---|
| a state machine (today's API) | 4.8 µs |
| your own yield (the back door) | 6.2 µs |
| a recipe, built (a generator underneath) | 6.8 µs |
| a recipe, on a thread | 23.5 µs |

| One pause and resume, alone (50000 of each) | Median | 99th percentile | 99.9th percentile | Worst |
|---|---|---|---|---|
| a generator's `yield` | 0.06 µs | 0.1 µs | 0.1 µs | 16 µs |
| a hand-over between two threads | 15.79 µs | 22.3 µs | 26.9 µs | 51 µs |

**The same GitHub runner, under load: 4 cores, 6 busy processes beside it, load average 0.3 to 7.0** (2026-12-02 17:21:57 UTC; 5 runs of 4 s each, interleaved; `docs/live_io/measure-github-runner-loaded-2026-12-02.json`).

| How Ping is written | Rate | Step, median | Step, 99th percentile | Worst step | Ticks missed |
|---|---|---|---|---|---|
| a state machine (today's API) | 100 Hz | 0.9 µs | 3 µs | 5 µs | 0 of 2002 (0.00 %) |
| a state machine (today's API) | 1000 Hz | 0.9 µs | 1 µs | 5 µs | 331 of 20003 (1.65 %) |
| your own yield (the back door) | 100 Hz | 3.0 µs | 13 µs | 260 µs | 0 of 2003 (0.00 %) |
| your own yield (the back door) | 1000 Hz | 3.0 µs | 4 µs | 71 µs | 377 of 20003 (1.88 %) |
| a recipe, built (a generator underneath) | 100 Hz | 3.8 µs | 11 µs | 216 µs | 0 of 2001 (0.00 %) |
| a recipe, built (a generator underneath) | 1000 Hz | 3.6 µs | 6 µs | 39 µs | 383 of 20001 (1.91 %) |
| a recipe, on a thread | 100 Hz | 18.2 µs | 704 µs | 8954 µs | 1 of 2001 (0.05 %) |
| a recipe, on a thread | 1000 Hz | 17.9 µs | 1113 µs | 5963 µs | 2055 of 20001 (10.27 %) |

| The whole rally on the logical clock, per tick | CPU time |
|---|---|
| a state machine (today's API) | 7.0 µs |
| your own yield (the back door) | 9.1 µs |
| a recipe, built (a generator underneath) | 9.8 µs |
| a recipe, on a thread | 26.8 µs |

| One pause and resume, alone (50000 of each) | Median | 99th percentile | 99.9th percentile | Worst |
|---|---|---|---|---|
| a generator's `yield` | 0.09 µs | 0.1 µs | 0.1 µs | 2016 µs |
| a hand-over between two threads | 13.51 µs | 29.2 µs | 2899.3 µs | 3112 µs |

**The workstation (bam-GPU), loaded by other work: 24 cores, load average 28.3 to 30.7** (2026-12-02 10:06:21 MST; 5 runs of 4 s each, interleaved; `docs/live_io/measure-workstation-loaded-2026-12-02.json`).

| How Ping is written | Rate | Step, median | Step, 99th percentile | Worst step | Ticks missed |
|---|---|---|---|---|---|
| a state machine (today's API) | 100 Hz | 6.9 µs | 15 µs | 540 µs | 6 of 2002 (0.30 %) |
| a state machine (today's API) | 1000 Hz | 2.8 µs | 9 µs | 530 µs | 429 of 20006 (2.14 %) |
| your own yield (the back door) | 100 Hz | 22.8 µs | 45 µs | 252 µs | 7 of 2005 (0.35 %) |
| your own yield (the back door) | 1000 Hz | 9.1 µs | 30 µs | 3981 µs | 321 of 20003 (1.60 %) |
| a recipe, built (a generator underneath) | 100 Hz | 32.3 µs | 94 µs | 27033 µs | 8 of 2004 (0.40 %) |
| a recipe, built (a generator underneath) | 1000 Hz | 10.2 µs | 27 µs | 1566 µs | 174 of 20005 (0.87 %) |
| a recipe, on a thread | 100 Hz | 68.0 µs | 250 µs | 65023 µs | 23 of 2002 (1.15 %) |
| a recipe, on a thread | 1000 Hz | 36.0 µs | 112 µs | 9521 µs | 34 of 20003 (0.17 %) |

| The whole rally on the logical clock, per tick | CPU time |
|---|---|
| a state machine (today's API) | 5.0 µs |
| your own yield (the back door) | 7.2 µs |
| a recipe, built (a generator underneath) | 7.4 µs |
| a recipe, on a thread | 25.9 µs |

| One pause and resume, alone (50000 of each) | Median | 99th percentile | 99.9th percentile | Worst |
|---|---|---|---|---|
| a generator's `yield` | 0.07 µs | 0.1 µs | 0.2 µs | 11 µs |
| a hand-over between two threads | 11.31 µs | 34.1 µs | 172.5 µs | 1028 µs |

Read it as:

- **A built recipe costs about what your own `yield` costs.** On the idle runner a step at 1 kHz takes 2.7 µs built, 2.1 µs with your own `yield` and 0.7 µs as a state machine. A recipe on a thread takes 23 µs: each pause is a hand-over between two threads.
- **On an idle machine nothing misses a tick,** in any of the four ways, at 100 Hz or 1 kHz.
- **Under load a built recipe misses what the state machine misses.** At 1 kHz beside six busy processes: 331 of 20,003 for the state machine, 377 of 20,003 with your own `yield`, 383 of 20,001 built. That is the machine's load, not the style.
- **Under load a recipe on a thread misses more:** 2,055 of 20,001 at 1 kHz, and its step's 99th percentile is 1,113 µs against 6 µs built. At 100 Hz it missed 1 of 2,001.
- **So:** write the recipe. At task rates (10 to 100 Hz) either way of running it holds. A step that must hold 1 kHz is built (`@live_io(threaded=False)` makes that a check), or is a state machine, or is C++.
- Never compare numbers taken on two hosts: each block above is one host.

## Not in this version

- **Waiting for the first of several ports** (`wait_for(self.i.status, self.i.cancel)`). Today: a short timeout in a
  loop, and `read()` on the other port.
- **A queue input on a recipe.** A queue input makes a component step only when a message is queued (CONTRACT section
  5.2), which a sleep cannot live with. Lifting it needs the backends to step a recipe on every tick.
- **C++.** A recipe is Python. The rules above are what would let a tool generate a C++ state machine from one.
- **A parked thread after an eager call.** A recipe run by calling the component (`ping()`), on the thread, stays
  parked until `ping.deactivate()`. A deployment's `stop()` always halts it.
