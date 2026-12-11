"""`like_keras.live_io`: a component's step written as a recipe, read from the top (CONTRACT §15 A63).

Zach, 2026-12-02: "you are just writing the recipe"; "The location in the recipe is where the work should be
happening". Each test here was written before the code it judges. What they pin:

    self.o.<port>.publish(value)                  sends on that line: the step ends there, the thread is handed over
    self.o.<port>.publish(value, hand_over=False) sets it and keeps going; it leaves at the recipe's next pause
    self.i.<port>.read()                          what the input holds right now, without waiting
    self.wait_for(self.i.<port>, timeout=s)       gives the thread back until a NEW value arrives; None after s
    self.sleep(seconds)                           gives the thread back for that long on the component's clock
    self.print(...)                               through the component's log, with the step's time
    the back door, in a step that is a generator: self.o.<port>.value = x, self.i.<port>.value, and `yield`

The rules, each named where it is tested: (1) a reply is never visible in the step that asked for it; (2) a recipe
touches the world only through these calls; (3) what starts a recipe and what a new trigger does to a running one;
(4) a halt raises inside a parked recipe; (5) an exception surfaces in the step that was waiting; (6) a rate-less
group is refused; (7) a late reply can be told apart; (8) one frame per sender step; (9) the same behaviour
everywhere (the other backends: tests/test_live_io_backends.py).

Every behaviour test runs twice: `built` (the build step wrote the pauses in: a generator underneath) and `threaded`
(the recipe on its own thread, taking turns with the scheduler). The recipe's source is the same in both.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_live_io.py
"""

from __future__ import annotations

import dataclasses
import functools
import inspect
import re
import sys
import threading
import time
import traceback

import pytest

import like_keras as lk
from like_keras.component import PortRef
from like_keras.live_io import Halted, how, live_io

HZ = 10
HERE = __file__.rsplit("/", 1)[-1]


@dataclasses.dataclass(frozen=True)
class Ball:
    rally: int

    def __str__(self) -> str:
        return f"ball {self.rally}"


def show(ball) -> str:
    return "nothing" if ball is None else str(ball)


@pytest.fixture(params=[None, True], ids=["built", "threaded"])
def threaded(request):
    """None: live_io picks (a plain recipe is built into a generator). True: the turn-taking thread."""
    return request.param


@pytest.fixture(params=[1, 2], ids=["one-group", "two-groups"])
def groups(request):
    return request.param


# ------------------------------------------------------------------ the other side of the net


class Pong(lk.Component):
    """Hits back whatever it receives, one higher. `tired_after=n` ignores every ball above n; `same=True` always
    returns ball 7, so two returns are equal messages."""

    ball_in = lk.In(Ball, fresh=True)
    ball_back = lk.Out(Ball)

    @dataclasses.dataclass(frozen=True)
    class Params:
        tired_after: int = 0
        same: bool = False

    def forward(self, ball_in):
        if ball_in is None or (self.params.tired_after and ball_in.rally > self.params.tired_after):
            return None
        return Ball(7) if self.params.same else Ball(ball_in.rally + 1)


class SlowPong(lk.Component):
    """Returns ball n itself, `DELAYS[n]` steps after it arrived; a ball that is not in DELAYS is never returned."""

    ball_in = lk.In(Ball, fresh=True)
    ball_back = lk.Out(Ball)
    DELAYS = {1: 4, 2: 2}

    def activate(self):
        self.step, self.due = -1, {}

    def forward(self, ball_in):
        self.step += 1
        if ball_in is not None and ball_in.rally in self.DELAYS:
            self.due[self.step + self.DELAYS[ball_in.rally]] = Ball(ball_in.rally)
        return self.due.pop(self.step, None)


class NeverAnswersTheRetry(SlowPong):
    DELAYS = {1: 4}


def ping_class(recipe, groups=1, threaded=None, **members):
    """A Ping whose step is `recipe`. WHY lagged only in one group: Ping -> Pong -> Ping is a cycle, legal on one
    thread only when one input reads the previous step's value; across groups every edge is delayed already."""
    return type("Ping", (lk.Component,), {
        "ball_back": lk.In(Ball, lagged=groups == 1), "ball_out": lk.Out(Ball),
        "forward": live_io(recipe, threaded=threaded), "__module__": __name__, **members})


def court(ping, pong, groups=1, hz=HZ, realtime=False):
    system = lk.System("court")
    system.add(ping, "ping")
    system.add(pong, "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=system.pong.ball_back)
    dep = lk.Deployment(system, realtime=realtime)
    if groups == 1:
        dep.place(system.ping, system.pong, hz=hz)
    else:
        dep.place(system.ping, hz=hz)
        dep.place(system.pong, hz=hz)
    return dep


def play(recipe, capsys, groups=1, threaded=None, pong=None, until=1.0, hz=HZ, realtime=False, **members):
    """Run `recipe` as Ping against a Pong on the logical clock; return (what Ping printed, the Ping)."""
    capsys.readouterr()
    ping = ping_class(recipe, groups, threaded, **members)()
    dep = court(ping, pong or Pong(), groups, hz, realtime)
    dep.start(until=until)
    dep.stop()
    return said(capsys), ping


def said(capsys, who: str = "court.ping") -> list[tuple[float, str]]:
    """What `who` printed with self.print: (seconds since it started, text), in order."""
    rows = []
    for line in capsys.readouterr().out.splitlines():
        match = re.fullmatch(r"t=\s*([0-9.]+) s  (\S+)  (.*)", line)
        if match and match.group(2) == who:
            rows.append((float(match.group(1)), match.group(3)))
    return rows


def line_of(function, text: str) -> int:
    lines, first = inspect.getsourcelines(function)
    return next(first + offset for offset, line in enumerate(lines) if text in line)


def recipe_threads() -> list[str]:
    return [thread.name for thread in threading.enumerate() if thread.name.startswith("lk-live-io")]


# ------------------------------------------------------------------ the ping-pong facts, in both placements


def rally(self):
    ball = Ball(1)
    for _ in range(3):
        self.print(f"hitting {ball}")
        self.o.ball_out.publish(ball)
        ball = self.wait_for(self.i.ball_back, timeout=1.0)
        self.print(f"got {ball} back")
        ball = Ball(ball.rally + 1)


def test_a_rally_reads_top_to_bottom(capsys, groups, threaded):
    """A publish sends on its own line and the wait is one more line. On one thread Pong runs in the tick Ping
    published in, so each exchange takes one tick; on two threads every edge is delayed, so it takes two."""
    lines, ping = play(rally, capsys, groups, threaded)
    tick = 0.1 * groups
    assert lines == [(0.0, "hitting ball 1"),
                     (pytest.approx(tick), "got ball 2 back"), (pytest.approx(tick), "hitting ball 3"),
                     (pytest.approx(2 * tick), "got ball 4 back"), (pytest.approx(2 * tick), "hitting ball 5"),
                     (pytest.approx(3 * tick), "got ball 6 back")]
    assert ping._lk.error is None


def look_after_each_hand_over(self):
    self.o.ball_out.publish(Ball(1), hand_over=False)
    self.print(f"in the step that asked: {show(self.i.ball_back.read())}")
    self.sleep(0)
    self.print(f"one hand-over later: {show(self.i.ball_back.read())}")
    self.sleep(0)
    self.print(f"two hand-overs later: {show(self.i.ball_back.read())}")


def test_a_reply_is_never_visible_in_the_step_that_asked(capsys, groups, threaded):
    """Rule 1. One hand-over is enough when Pong shares the group and not enough across groups (the trap the
    ping-pong spike measured: 30 of 30 real-thread runs missed). So a recipe waits for the value, never for steps."""
    lines, _ = play(look_after_each_hand_over, capsys, groups, threaded)
    assert lines == [(0.0, "in the step that asked: nothing"),
                     (pytest.approx(0.1), "one hand-over later: " + ("ball 2" if groups == 1 else "nothing")),
                     (pytest.approx(0.2), "two hand-overs later: ball 2")]


def publish_then_carry_on(self):
    self.print("before")
    self.o.ball_out.publish(Ball(1))
    self.print("after the publish that handed over")
    self.o.ball_out.publish(Ball(3), hand_over=False)
    self.print("after the publish that kept going")


def test_publish_ends_the_step_unless_told_to_keep_going(capsys, threaded):
    """`publish(value)`: the step ends on that line, and the next line runs at the next step.
    `publish(value, hand_over=False)`: the next line runs in the same step."""
    lines, _ = play(publish_then_carry_on, capsys, 1, threaded)
    assert lines == [(0.0, "before"), (pytest.approx(0.1), "after the publish that handed over"),
                     (pytest.approx(0.1), "after the publish that kept going")]


def read_twice(self):
    self.o.ball_out.publish(Ball(1))
    first, second = self.i.ball_back.read(), self.i.ball_back.value
    self.print(f"{show(first)}, {show(second)}")
    self.sleep(0.3)
    self.print(f"still {show(self.i.ball_back.read())}")


def test_read_never_waits_and_keeps_the_newest(capsys, threaded):
    lines, _ = play(read_twice, capsys, 1, threaded)
    assert lines == [(pytest.approx(0.1), "ball 2, ball 2"), (pytest.approx(0.4), "still ball 2")]


def naps(self):
    self.print("start")
    self.sleep(0.2)
    self.print("after 0.2 s")
    self.sleep(0.25)
    self.print("after 0.25 s more")
    self.sleep(0)
    self.print("after sleep(0)")


def test_sleep_counts_steps_on_the_components_clock(capsys, threaded):
    """`sleep(seconds)` is whole steps of period(), never less than asked: 0.25 s at 10 Hz is 3 steps; sleep(0)
    gives the thread back once."""
    lines, _ = play(naps, capsys, 1, threaded)
    assert lines == [(0.0, "start"), (pytest.approx(0.2), "after 0.2 s"), (pytest.approx(0.5), "after 0.25 s more"),
                     (pytest.approx(0.6), "after sleep(0)")]


def rally_until_no_return(self):
    ball = Ball(1)
    while True:
        self.print(f"hitting {ball}")
        self.o.ball_out.publish(ball)
        ball = self.wait_for(self.i.ball_back, timeout=0.3)
        if ball is None:
            self.print("no return within 0.3 s")
            return
        self.print(f"got {ball} back")
        ball = Ball(ball.rally + 1)


def test_wait_for_gives_up_after_its_timeout(capsys, groups, threaded):
    """The timeout runs from the wait_for line: the step after the publish that handed over."""
    lines, _ = play(rally_until_no_return, capsys, groups, threaded, pong=Pong(tired_after=2))
    tick = 0.1 * groups
    assert lines == [(0.0, "hitting ball 1"), (pytest.approx(tick), "got ball 2 back"),
                     (pytest.approx(tick), "hitting ball 3"), (pytest.approx(tick + 0.1 + 0.3), "no return within 0.3 s")]


def three_equal_returns(self):
    for hit in (1, 2, 3):
        self.o.ball_out.publish(Ball(hit))
        self.print(f"return {hit}: {show(self.wait_for(self.i.ball_back, timeout=1.0))}")
    self.print(f"then: {show(self.wait_for(self.i.ball_back, timeout=0.2))}")


def test_new_means_arrived_since_the_last_wait_for_returned(capsys, groups, threaded):
    """wait_for counts arrivals; it never compares values. Pong returns the SAME ball three times: each wait_for takes
    one, and a wait_for with nothing new since the last one times out however equal the held value is."""
    lines, _ = play(three_equal_returns, capsys, groups, threaded, pong=Pong(same=True))
    tick = 0.1 * groups
    assert lines == [(pytest.approx(tick), "return 1: ball 7"), (pytest.approx(2 * tick), "return 2: ball 7"),
                     (pytest.approx(3 * tick), "return 3: ball 7"), (pytest.approx(3 * tick + 0.2), "then: nothing")]


# ------------------------------------------------------------------ rule 7: a late reply


def retry_taking_whatever_comes(self):
    self.o.ball_out.publish(Ball(1))
    self.print(f"first try: {show(self.wait_for(self.i.ball_back, timeout=0.2))}")
    self.o.ball_out.publish(Ball(2))
    self.print(f"second try: {show(self.wait_for(self.i.ball_back, timeout=0.5))}")


def retry_asking_for_its_own(self):
    self.o.ball_out.publish(Ball(1))
    self.print(f"first try: {show(self.wait_for(self.i.ball_back, timeout=0.2))}")
    self.o.ball_out.publish(Ball(2))
    self.print(f"second try: {show(self.wait_for(self.i.ball_back, timeout=0.5, where=lambda ball: ball.rally == 2))}")


def test_a_late_reply_is_the_next_arrival_unless_the_recipe_says_which_it_wants(capsys, threaded):
    """Rule 7. The reply to ball 1 arrives 0.2 s after its wait_for gave up. A wait_for cannot know which request a
    value answers, so without `where=` the retry takes the late one: pinned here, so nobody is surprised."""
    lines, _ = play(retry_taking_whatever_comes, capsys, 1, threaded, pong=SlowPong())
    assert lines == [(pytest.approx(0.3), "first try: nothing"), (pytest.approx(0.5), "second try: ball 1")]


def test_where_skips_a_late_reply_and_takes_the_one_asked_for(capsys, threaded):
    """Rule 7, the cure: the reply carries the request's number, and `where=` says which one this wait is for. The
    late ball 1 is skipped; ball 2 is taken a tick later."""
    lines, _ = play(retry_asking_for_its_own, capsys, 1, threaded, pong=SlowPong())
    assert lines == [(pytest.approx(0.3), "first try: nothing"), (pytest.approx(0.6), "second try: ball 2")]


def test_where_times_out_when_only_the_late_reply_comes(capsys, threaded):
    """A skipped value does not restart the clock: the timeout still runs from the wait_for line."""
    lines, _ = play(retry_asking_for_its_own, capsys, 1, threaded, pong=NeverAnswersTheRetry())
    assert lines == [(pytest.approx(0.3), "first try: nothing"), (pytest.approx(0.9), "second try: nothing")]


# ------------------------------------------------------------------ rule 3: what starts a recipe


def once(self):
    self.print(f"first line, activated: {self.ready}")
    self.o.ball_out.publish(Ball(1))
    self.print("last line")


def test_a_recipe_starts_at_the_first_step_and_runs_once(capsys, threaded):
    """Rule 3. Nothing runs at construction or in activate(); the first step runs the first line. After its last
    line the component keeps stepping and sends nothing."""
    def activate(self):
        self.ready = True

    lines, ping = play(once, capsys, 1, threaded, activate=activate)
    assert lines == [(0.0, "first line, activated: True"), (pytest.approx(0.1), "last line")]
    assert ping._lk.steps == 10 and ping._lk.error is None


@dataclasses.dataclass(frozen=True)
class Goal:
    number: int


class Goals(lk.Component):
    """Asks for job 1 at tick 0, job 2 at tick 2 and job 3 at tick 3."""

    goal = lk.Out(Goal)

    def activate(self):
        self.tick = -1

    def forward(self):
        self.tick += 1
        return {0: Goal(1), 2: Goal(2), 3: Goal(3)}.get(self.tick)


def serve(self):
    while True:
        goal = self.wait_for(self.i.goal)
        self.print(f"started job {goal.number}")
        self.sleep(0.5)
        self.print(f"finished job {goal.number}")
        self.o.done.publish(goal)


def test_a_new_trigger_waits_for_the_running_job_and_only_the_newest_is_kept(capsys, threaded):
    """Rule 3. A recipe that serves requests is a `while True:` whose first line waits for one. Jobs 2 and 3 are
    asked for while job 1 runs: nothing interrupts job 1, and the next wait_for returns the newest request at once
    (an input holds the latest value: job 2 was superseded)."""
    Worker = type("Worker", (lk.Component,), {"goal": lk.In(Goal), "done": lk.Out(Goal), "__module__": __name__,
                                              "forward": live_io(serve, threaded=threaded)})
    system = lk.System("shop")
    goals = system.add(Goals(), "goals")
    system.add(Worker(), "worker", goal=goals.goal)
    dep = lk.Deployment(system, realtime=False).place(system.goals, system.worker, hz=HZ)
    capsys.readouterr()
    dep.start(until=1.5)
    dep.stop()
    assert said(capsys, "shop.worker") == [
        (0.0, "started job 1"), (pytest.approx(0.5), "finished job 1"),
        (pytest.approx(0.6), "started job 3"), (pytest.approx(1.1), "finished job 3")]


def test_activate_starts_the_recipe_from_the_top_again(threaded):
    ping = ping_class(rally, threaded=threaded)()
    assert ping() == Ball(1)
    assert ping(ball_back=Ball(2)) == Ball(3)
    ping.deactivate()
    ping.activate()
    assert ping() == Ball(1), "a recipe keeps no place across deactivate / activate"
    ping.deactivate()


# ------------------------------------------------------------------ rule 9: the eager call


def test_the_eager_call_steps_a_recipe_one_call_at_a_time(threaded, capsys):
    """Rule 9. `ping(...)` is one step: it runs the recipe to its next pause and returns what it published."""
    ping = ping_class(rally, threaded=threaded)()
    assert ping() == Ball(1)
    assert ping(ball_back=Ball(2)) == Ball(3)
    assert ping(ball_back=Ball(4)) == Ball(5)
    assert ping(ball_back=Ball(6)) is None, "the recipe ended on its last line"
    assert ping() is None
    assert [text for _, text in said(capsys, "ping")][-1] == "got ball 6 back"


def test_an_eager_call_has_no_clock_so_every_timed_wait_is_one_call_long(threaded, capsys):
    """period() is 0.0 when eager, so seconds cannot be counted in steps: a sleep ends at the next call, and a
    wait_for that has a timeout gives up after one call with no value."""
    ping = ping_class(rally_until_no_return, threaded=threaded)()
    assert ping() == Ball(1)
    assert ping() is None, "the wait_for line: nothing yet"
    assert ping() is None, "one call later it gives up"
    assert said(capsys, "ping")[-1] == (0.0, "no return within 0.3 s")


def test_a_whole_system_called_as_plain_python_delivers_what_a_placed_run_delivers(threaded, capsys):
    """Rule 9, through CONTRACT §15 A52: calling the System steps every child once, in one group's order."""
    system = lk.System("court")
    ping = system.add(ping_class(rally, 1, threaded)(), "ping")
    system.add(Pong(), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=system.pong.ball_back)
    for _ in range(5):
        system()
    assert [text for _, text in said(capsys)] == ["hitting ball 1", "got ball 2 back", "hitting ball 3",
                                                  "got ball 4 back", "hitting ball 5", "got ball 6 back"]


def test_real_time_gives_the_same_lines_as_the_logical_clock(capsys, groups, threaded):
    """Rule 9. Real threads at 50 Hz: the same lines in the same order; only the times belong to the wall clock."""
    lockstep, _ = play(rally, capsys, groups, threaded)
    real, ping = play(rally, capsys, groups, threaded, until=1.0, hz=50, realtime=True)
    assert [text for _, text in real] == [text for _, text in lockstep]
    assert ping._lk.error is None and recipe_threads() == []


def test_ten_runs_on_the_logical_clock_are_identical(capsys, groups, threaded):
    """The lockstep gate's property (CONTRACT §5.5) for a recipe: only one side ever runs, so nothing races."""
    runs = [play(rally_until_no_return, capsys, groups, threaded, pong=Pong(tired_after=4))[0] for _ in range(10)]
    assert all(run == runs[0] for run in runs) and len(runs[0]) == 6


# ------------------------------------------------------------------ rule 4: halt


def parked_in_a_wait(self):
    try:
        self.print("waiting")
        self.wait_for(self.i.ball_back)
        self.print("never reached")
    finally:
        self.trail.append(f"finally ran, halted: {isinstance(sys.exc_info()[1], Halted)}")
        self.o.ball_out.publish(Ball(9), hand_over=False)


def test_stop_raises_inside_a_parked_recipe_so_its_finally_runs(capsys, groups, threaded):
    """Rule 4. stop() deactivates: `Halted` is raised on the line the recipe is parked at, its finally runs BEFORE
    the component's own deactivate(), and nothing parked outlives the deployment. What a halted recipe publishes is
    not sent: nothing steps after a halt."""
    trail = []

    def deactivate(self):
        trail.append("deactivate ran")

    ping = ping_class(parked_in_a_wait, groups, threaded, trail=trail, deactivate=deactivate)()
    dep = court(ping, Pong(tired_after=-1), groups)
    dep.start(until=0.5)  # on the logical clock, start(until=...) runs to that time and stops (CONTRACT §4.4)
    assert trail == ["finally ran, halted: True", "deactivate ran"]
    assert said(capsys) == [(0.0, "waiting")]
    assert recipe_threads() == []
    dep.stop()  # idempotent
    assert trail == ["finally ran, halted: True", "deactivate ran"]


def waits_again_while_halted(self):
    try:
        self.sleep(10)
    finally:
        self.trail.append("cleaning up")
        self.sleep(1)
        self.trail.append("never reached")


def test_a_halted_recipe_cannot_wait(threaded):
    """Rule 4. Every line that would give the thread back raises Halted again: there is no next step to wait for."""
    trail = []
    ping = ping_class(waits_again_while_halted, threaded=threaded, trail=trail)()
    ping()
    assert len(recipe_threads()) == (1 if threaded else 0), "a threaded recipe is parked on its own thread; a built one is not"
    ping.deactivate()
    assert trail == ["cleaning up"] and recipe_threads() == []


class Faulty(lk.Component):
    """Raises on its fourth step."""

    ball_in = lk.In(Ball, fresh=True)
    ball_back = lk.Out(Ball)

    def activate(self):
        self.steps = 0

    def forward(self, ball_in):
        self.steps += 1
        if self.steps == 4:
            raise RuntimeError("the other component broke")


def test_a_group_that_stops_halts_its_parked_recipes(capsys, threaded, caplog):
    """Rule 4, CONTRACT §5.7: an exception in one component deactivates its group; a recipe parked in it is halted."""
    trail = []
    ping = ping_class(parked_in_a_wait, 1, threaded, trail=trail)()
    dep = court(ping, Faulty(), 1)
    dep.start(until=1.0)
    assert trail == ["finally ran, halted: True"] and recipe_threads() == []
    dep.stop()


# ------------------------------------------------------------------ rule 5: exceptions


def fails_after_a_wait(self):
    self.sleep(0.2)
    raise ValueError(f"the gripper is not there (t={self.now():.1f})")


def test_an_exception_surfaces_in_the_step_that_was_waiting_for_it(capsys, groups, threaded, caplog):
    """Rule 5. The step that resumed the recipe is the one that fails, as a plain forward's would (§5.7): the group
    stops and health says why."""
    _, ping = play(fails_after_a_wait, capsys, groups, threaded)
    assert ping._lk.error == "ValueError: the gripper is not there (t=0.2)"
    assert ping._lk.steps == 2, "the steps at 0.0 and 0.1 ended; the one at 0.2 raised"
    assert recipe_threads() == []


def test_an_eager_call_raises_the_recipes_exception_with_the_recipes_own_line(threaded):
    ping = ping_class(fails_after_a_wait, threaded=threaded)()
    ping()
    with pytest.raises(ValueError, match="the gripper is not there") as raised:
        ping()
    frames = [frame for frame in traceback.extract_tb(raised.value.__traceback__) if frame.name == "fails_after_a_wait"]
    assert frames and frames[-1].filename == __file__
    assert frames[-1].lineno == line_of(fails_after_a_wait, "raise ValueError")
    assert ping() is None, "a recipe that raised has ended"


# ------------------------------------------------------------------ rule 6: a rate-less group


def test_a_recipe_in_a_rate_less_group_is_refused_saying_why():
    """Rule 6, CONTRACT §4.3: a pause ends at the component's next step, and a rate-less group has none to count."""
    system = lk.System("court")
    ping = system.add(ping_class(rally, groups=2)(), "ping")
    system.add(Pong(), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=system.pong.ball_back)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.pong, hz=HZ)
    dep.place(system.ping)
    with pytest.raises(ValueError) as refused:
        dep.describe()
    message = str(refused.value)
    assert "court.ping" in message and "live_io" in message and "rate-less" in message
    assert "hz=" in message and HERE in message, "it names the fix and the place() call"
    assert "can never step" not in message, "one cause, one message"


# ------------------------------------------------------------------ rule 2: only through the live calls


def sleeps_on_the_wall_clock(self):
    self.o.ball_out.publish(Ball(1))
    time.sleep(0.1)


def writes_to_stdout(self):
    print("served")
    self.o.ball_out.publish(Ball(1))


def reads_the_wall_clock(self):
    started = time.monotonic()
    self.sleep(1)
    self.print(time.monotonic() - started)


def reads_a_device(self):
    with open("/dev/ttyUSB0") as port:
        self.o.ball_out.publish(Ball(len(port.read())))


def starts_a_thread(self):
    threading.Thread(target=self.sleep, args=(1,)).start()


def never_gives_the_thread_back(self):
    while True:
        if self.i.ball_back.read() is not None:
            self.print("got one")


def yields_and_sleeps_on_the_wall_clock(self):
    self.o.ball_out.value = Ball(1)
    time.sleep(0.1)
    yield


@pytest.mark.parametrize(("recipe", "what", "fix"), [
    (sleeps_on_the_wall_clock, "time.sleep", "self.sleep("),
    (writes_to_stdout, "print", "self.print("),
    (reads_the_wall_clock, "time.monotonic", "self.now()"),
    (reads_a_device, "open", "port"),
    (starts_a_thread, "threading.Thread", "thread"),
    (never_gives_the_thread_back, "while True", "self.sleep("),
    (yields_and_sleeps_on_the_wall_clock, "time.sleep", "self.sleep("),
])
def test_what_a_recipe_may_not_touch_is_refused_at_class_creation(recipe, what, fix):
    """Rule 2. A recipe touches the world only through its live calls: that is what keeps it something a tool can
    turn into a generator or C++. What can be seen in its source is refused when the class is made, naming the line."""
    with pytest.raises(TypeError) as refused:
        ping_class(recipe)
    message = str(refused.value)
    assert what in message and fix in message
    assert f"{HERE}:{line_of(recipe, what)}" in message


def test_a_helper_that_breaks_the_rule_is_refused_before_anything_runs():
    """Rule 2 for the functions a recipe calls: they are read when the recipe is first needed (they may be defined
    below the class), so describe() refuses them with every other wiring failure."""
    def naps_in_a_helper(self):
        self.o.ball_out.publish(Ball(1))
        helper_that_sleeps(self)

    dep = court(ping_class(naps_in_a_helper)(), Pong())
    with pytest.raises((TypeError, ValueError), match=r"time\.sleep") as refused:
        dep.describe()
    assert f"{HERE}:{line_of(helper_that_sleeps, 'time.sleep')}" in str(refused.value)


def helper_that_sleeps(self):
    time.sleep(0.1)


def test_a_live_io_class_is_checked_when_it_is_made():
    with pytest.raises(TypeError, match="queue") as refused:
        type("Queued", (lk.Component,), {"goal": lk.In(Goal, queue=4), "forward": live_io(rally)})
    assert "wait_for" in str(refused.value), "the fix: a latest input, and wait_for"
    for name in ("sleep", "wait_for", "print"):
        with pytest.raises(TypeError, match=name):
            type("Clash", (lk.Component,), {name: lk.Out(Ball), "forward": live_io(rally)})
    with pytest.raises(TypeError, match="only self"):
        live_io(lambda self, ball_back: None)

    async def later(self):
        pass

    with pytest.raises(TypeError, match="async"):
        live_io(later)


def test_wait_for_takes_one_of_this_components_inputs(threaded):
    def waits_on_an_output(self):
        self.wait_for(self.o.ball_out)

    def waits_on_a_name(self):
        self.wait_for("ball_back")

    for recipe in (waits_on_an_output, waits_on_a_name):
        with pytest.raises(TypeError, match=r"self\.i\."):
            ping_class(recipe, threaded=threaded)()()


# ------------------------------------------------------------------ rule 8: one frame per sender step


def two_values_on_one_port(self):
    self.o.ball_out.publish(Ball(1), hand_over=False)
    self.o.ball_out.publish(Ball(2), hand_over=False)


def publishes_nothing(self):
    self.o.ball_out.publish(None)


def test_one_value_per_output_per_step(threaded):
    """Rule 8, CONTRACT §5.5: a step sends one frame. A second publish on the same port before the first has left
    would silently replace it, so it is refused; None means "not sent" and is refused too."""
    with pytest.raises(RuntimeError, match="one value per output per step"):
        ping_class(two_values_on_one_port, threaded=threaded)()()
    with pytest.raises(TypeError, match="None"):
        ping_class(publishes_nothing, threaded=threaded)()()


def two_ports(self):
    self.o.left.publish(Ball(1), hand_over=False)
    self.o.right.publish(Ball(2))
    self.o.right.publish(Ball(3))


def test_values_set_in_one_step_leave_together(threaded):
    Both = type("Both", (lk.Component,), {"left": lk.Out(Ball), "right": lk.Out(Ball), "__module__": __name__,
                                          "forward": live_io(two_ports, threaded=threaded)})
    both = Both()
    assert both() == (Ball(1), Ball(2))
    assert both() == (None, Ball(3))
    assert both() is None


# ------------------------------------------------------------------ the back door: .value and yield


def rally_with_yield(self):
    ball, seen = Ball(1), None
    for _ in range(3):
        self.print(f"hitting {ball}")
        self.o.ball_out.value = ball
        while self.i.ball_back.value == seen:
            yield
        seen = self.i.ball_back.value
        self.print(f"got {seen} back")
        ball = Ball(seen.rally + 1)


def test_the_back_door_is_stock_python(capsys, groups):
    """A step that is a generator: `.value = x` holds a value until the step ends, `.value` is what the input holds,
    and `yield` ends the step. Nothing is rewritten and no thread is started."""
    lines, ping = play(rally_with_yield, capsys, groups)
    tick = 0.1 * groups
    assert lines[-1] == (pytest.approx(3 * tick), "got ball 6 back") and len(lines) == 6
    assert how(ping).runs_as == "your own yield" and recipe_threads() == []


def yields_but_calls_a_recipe_line(self):
    self.o.ball_out.publish(Ball(1))
    yield


def yields_but_sleeps(self):
    self.sleep(0.1)
    yield


def test_in_the_back_door_a_line_that_pauses_says_to_yield():
    for recipe, fix in ((yields_but_calls_a_recipe_line, ".value"), (yields_but_sleeps, "yield")):
        with pytest.raises(RuntimeError, match="yield") as refused:
            ping_class(recipe)()()
        assert fix in str(refused.value)


def test_halt_reaches_a_parked_generator_too():
    trail = []

    def parked(self):
        try:
            while True:
                yield
        finally:
            trail.append("finally ran")

    ping = ping_class(parked)()
    ping()
    ping.deactivate()
    assert trail == ["finally ran"]


# ------------------------------------------------------------------ helpers that wait


def rally_with_a_helper(self):
    ball = Ball(1)
    for _ in range(2):
        returned = exchange(self, ball)
        self.print(f"got {returned} back")
        ball = Ball(returned.rally + 1)


def rally_with_a_method(self):
    self.print(f"got {self.exchange(Ball(1))} back")
    self.print(f"got {self.twice(Ball(3))} back")


def exchange(self, ball):  # defined BELOW the recipes that call it: read when a recipe is first needed
    self.print(f"hitting {ball}")
    self.o.ball_out.publish(ball)
    return self.wait_for(self.i.ball_back, timeout=1.0)


def twice(self, ball):
    return exchange(self, Ball(exchange(self, ball).rally + 1))


def test_a_recipe_splits_into_ordinary_functions_that_wait(capsys, groups, threaded):
    """A function a recipe calls can publish, wait and sleep too, and return a value: no `yield from` to remember."""
    lines, _ = play(rally_with_a_helper, capsys, groups, threaded)
    assert [text for _, text in lines] == ["hitting ball 1", "got ball 2 back", "hitting ball 3", "got ball 4 back"]
    lines, _ = play(rally_with_a_method, capsys, groups, threaded, exchange=exchange, twice=twice)
    assert [text for _, text in lines] == ["hitting ball 1", "got ball 2 back", "hitting ball 3", "hitting ball 5",
                                           "got ball 6 back"]
    assert lines[-1][0] == pytest.approx(0.3 * groups)


def test_a_subclass_may_replace_a_helper(capsys, threaded):
    def lob(self, ball):
        self.print(f"lobbing {ball}")
        self.o.ball_out.publish(ball)
        return self.wait_for(self.i.ball_back, timeout=1.0)

    Base = ping_class(rally_with_a_method, 1, threaded, exchange=exchange, twice=twice)
    Lobber = type("Lobber", (Base,), {"exchange": lob, "__module__": __name__})
    dep = court(Lobber(), Pong())
    capsys.readouterr()
    dep.start(until=1.0)
    dep.stop()
    assert [text for _, text in said(capsys)][:2] == ["lobbing ball 1", "got ball 2 back"]


def send(port, ball):
    port.publish(ball)


def hits_through_a_helper_that_is_handed_the_port(self):
    send(self.o.ball_out, Ball(1))
    self.print(f"got {self.wait_for(self.i.ball_back, timeout=1.0)} back")


def test_a_helper_may_be_handed_an_output_port(capsys, groups, threaded):
    lines, ping = play(hits_through_a_helper_that_is_handed_the_port, capsys, groups, threaded)
    assert lines == [(pytest.approx(0.1 * groups), "got ball 2 back")]
    assert how(ping).runs_as == ("thread" if threaded else "generator")


class Radio:
    """Not a port: something a component holds whose methods happen to share a live call's name."""

    def __init__(self):
        self.said = []

    def publish(self, text):
        self.said.append(text)
        return len(self.said)

    def sleep(self, seconds):
        self.said.append(f"slept {seconds}")


def uses_something_else_that_publishes(self):
    count = self.radio.publish("hello")
    self.radio.sleep(3)
    self.print(f"the radio said {count} thing, then {self.radio.said[-1]}")
    self.o.ball_out.publish(Ball(1), hand_over=False)


def test_another_objects_publish_and_sleep_are_ordinary_calls(capsys, threaded):
    """The build step rewrites `.publish(`, `.sleep(` and `.wait_for(` on any receiver, and what it wrote checks
    the receiver when it runs: only the component and its own output ports pause."""
    def activate(self):
        self.radio = Radio()

    lines, ping = play(uses_something_else_that_publishes, capsys, 1, threaded, activate=activate)
    assert lines == [(0.0, "the radio said 1 thing, then slept 3")]
    assert how(ping).runs_as == ("thread" if threaded else "generator")


def test_a_value_set_on_the_last_line_still_leaves(threaded):
    ping = ping_class(uses_something_else_that_publishes, threaded=threaded, radio=Radio())()
    assert ping() == Ball(1), "the recipe ended in this step, and what it published in it is sent"
    assert ping() is None


# ------------------------------------------------------------------ how a recipe is run


def test_a_plain_recipe_is_built_into_a_generator_and_says_so():
    """The build step (Zach, Dec 2025: "AST transform"; 2026-12-02: "a build step that writes the yield in") rewrites
    each line that pauses, and each call of a helper that pauses, so no thread is needed."""
    for recipe, members in ((rally, {}), (rally_with_a_helper, {}), (retry_asking_for_its_own, {}),
                            (rally_with_a_method, {"exchange": exchange, "twice": twice})):
        Ping = ping_class(recipe, **members)
        found = how(Ping)
        assert found.runs_as == "generator", str(found)
        assert found.pauses, "it lists the lines it rewrote"
    assert how(ping_class(rally, threaded=True)).runs_as == "thread"
    assert "exchange" in how(ping_class(rally_with_a_helper)).helpers
    assert "generator" in str(how(ping_class(rally)))


def pauses_in_a_lambda(self):
    wait = lambda: self.wait_for(self.i.ball_back, timeout=1.0)
    self.o.ball_out.publish(Ball(1))
    self.print(f"got {wait()} back")


def pauses_in_a_comprehension(self):
    self.o.ball_out.publish(Ball(1))
    self.print(f"got {[self.wait_for(self.i.ball_back, timeout=1.0) for _ in range(1)][0]} back")


def hands_self_to_something_unreadable(self):
    self.print(f"got {functools.partial(exchange, self)(Ball(1))} back")


def keeps_a_bound_pause(self):
    nap = self.sleep
    self.o.ball_out.publish(Ball(1))
    nap(0)
    self.print(f"got {self.i.ball_back.read()} back")


def renames_self(self):
    me = self
    me.o.ball_out.publish(Ball(1))
    me.print(f"got {me.wait_for(me.i.ball_back, timeout=1.0)} back")


CANNOT_BE_BUILT = [pauses_in_a_lambda, pauses_in_a_comprehension, hands_self_to_something_unreadable,
                   keeps_a_bound_pause, renames_self]


@pytest.mark.parametrize("recipe", CANNOT_BE_BUILT, ids=lambda recipe: recipe.__name__)
def test_what_the_build_step_cannot_follow_runs_on_a_thread_and_says_why(recipe, capsys, groups):
    """Any Python is a legal recipe. When the build step cannot see every pause (here: inside a lambda or a
    comprehension, behind functools.partial, through a kept bound method, through another name for self), the recipe
    runs on the turn-taking thread instead, with the same result."""
    lines, ping = play(recipe, capsys, groups)
    found = how(ping)
    assert found.runs_as == "thread" and f"{HERE}:" in found.why, str(found)
    assert [text for _, text in lines][-1] == "got ball 2 back"
    assert recipe_threads() == []


@pytest.mark.parametrize("recipe", CANNOT_BE_BUILT, ids=lambda recipe: recipe.__name__)
def test_threaded_false_demands_the_build_step_and_is_refused_where_it_cannot_follow(recipe):
    """`@live_io(threaded=False)`: for a step that must never pay for a thread hand-over. Refused before anything
    runs, naming the line."""
    dep = court(ping_class(recipe, threaded=False)(), Pong())
    with pytest.raises((TypeError, ValueError), match="threaded=False") as refused:
        dep.describe()
    assert f"{HERE}:" in str(refused.value)


def test_both_ways_of_running_a_recipe_print_the_same(capsys, groups):
    for recipe, pong in ((rally, Pong()), (rally_until_no_return, Pong(tired_after=2)), (naps, Pong()),
                         (retry_asking_for_its_own, SlowPong()), (rally_with_a_helper, Pong())):
        built, _ = play(recipe, capsys, groups, None, pong=type(pong)(**dataclasses.asdict(pong.params)))
        on_a_thread, _ = play(recipe, capsys, groups, True, pong=type(pong)(**dataclasses.asdict(pong.params)))
        assert built == on_a_thread and built, recipe.__name__


# ------------------------------------------------------------------ self.i / self.o stay ports for wiring


def test_i_and_o_still_name_ports_for_wiring(threaded):
    ping = ping_class(rally, threaded=threaded)()
    assert ping.i.ball_back == PortRef(ping, "ball_back") == ping.inputs.ball_back == ping.ball_back
    assert ping.o.ball_out == PortRef(ping, "ball_out") and isinstance(ping.o.ball_out, PortRef)
    assert hash(ping.o.ball_out) == hash(PortRef(ping, "ball_out"))
    assert ping.o._fields == ("ball_out",) and ping.i._fields == ("ball_back",)  # A75: no facility ports
    assert ping.o is ping.outputs, "one object per component: a recipe reads self.o on every line"
    system = lk.System("court")
    system.add(ping, "ping")
    pong = system.add(Pong(), "pong", ball_in=ping.o.ball_out)
    system.wire(ping, ball_back=pong.o.ball_back)
    assert lk.Deployment(system, realtime=False).place(system.ping, system.pong, hz=HZ).describe()["edges"]
    assert ping.i.ball_back.read() is None, "before any step an input holds nothing"
    with pytest.raises(RuntimeError, match="inside"):
        ping.o.ball_out.publish(Ball(1))


def test_a_component_without_live_io_is_unchanged():
    pong = Pong()
    assert type(pong.i.ball_in) is PortRef and type(pong.o.ball_back) is PortRef
    assert not hasattr(pong, "wait_for") and not hasattr(pong, "sleep")
    with pytest.raises(AttributeError, match="live_io"):
        pong.o.ball_back.publish(Ball(1))
    assert "live_io" not in lk.__all__ and len(lk.__all__) == 9


def test_importing_like_keras_does_not_import_live_io():
    """The lean-core gate (CONTRACT §2.1): `import like_keras` does not load this module, and this module loads
    the standard library only."""
    import subprocess

    code = ("import sys, like_keras; assert 'like_keras.live_io' not in sys.modules; "
            "import like_keras.live_io; heavy = {'numpy', 'robot_msgs', 'dora', 'pyarrow', 'yaml'} & set(sys.modules); "
            "assert not heavy, heavy")
    subprocess.run([sys.executable, "-c", code], check=True)


# ------------------------------------------------------------------ the rest of a component still works


class LogTap(lk.Component):
    record = lk.In("std/LogRecord", queue=64)

    def activate(self):
        self.seen = []

    def forward(self, record):
        self.seen.append((record.tick, record.message))


def test_print_goes_through_the_components_log_with_the_steps_time(capsys, threaded):
    """`self.print(...)` is one line on stdout stamped with the step's time, and one line on `self.log`: one record on
    a `log` port when the component declares one (A75: the ruler's reference domain, kpi/support/reporting.py)."""
    from kpi.support.reporting import LOG, Reporting

    system = lk.System("court")
    ping = system.add(ping_class(rally, 1, threaded, log=lk.Out(LOG, monitor=True),
                                 log_record=Reporting.log_record)(), "ping")
    system.add(Pong(), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=system.pong.ball_back)
    tap = system.add(LogTap(), "tap", record=ping.log)
    dep = lk.Deployment(system, realtime=False).place(system.ping, system.pong, hz=HZ).place(system.tap)
    dep.start(until=1.0)
    dep.stop()
    out = capsys.readouterr().out.splitlines()
    assert out[0] == "t=0.000 s  court.ping  hitting ball 1" and out[-1] == "t=0.300 s  court.ping  got ball 6 back"
    assert tap.seen[0] == (0, "hitting ball 1") and tap.seen[-1] == (3, "got ball 6 back") and len(tap.seen) == 6


def test_a_stale_input_reads_as_nothing(capsys, threaded):
    """`In(stale=s)` keeps its meaning for read(): a value that arrived more than s seconds ago reads as None."""
    def watch(self):
        self.o.ball_out.publish(Ball(1))
        for _ in range(4):
            self.print(show(self.i.ball_back.read()))
            self.sleep(0.1)

    Ping = type("Ping", (lk.Component,), {"ball_back": lk.In(Ball, lagged=True, stale=0.2), "ball_out": lk.Out(Ball),
                                          "forward": live_io(watch, threaded=threaded), "__module__": __name__})
    dep = court(Ping(), Pong())
    capsys.readouterr()
    dep.start(until=1.0)
    dep.stop()
    assert [text for _, text in said(capsys)] == ["ball 2", "ball 2", "ball 2", "nothing"]


def test_a_recipe_component_may_declare_config_and_state(capsys, threaded):
    def counts(self):
        for _ in range(self.config.hits):
            self.state.sent += 1
            self.o.ball_out.publish(Ball(self.state.sent))

    @dataclasses.dataclass(frozen=True)
    class Config:
        hits: int = 2

    @dataclasses.dataclass
    class State:
        sent: int = 0

    _, ping = play(counts, capsys, 1, threaded, Config=Config, State=State)
    assert ping.state.sent == 2 and ping._lk.error is None
