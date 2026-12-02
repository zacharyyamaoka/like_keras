"""live_io: a component's step written as a recipe, read from the top (CONTRACT §15 A63).

    import like_keras as lk
    from like_keras.live_io import live_io

    class Ping(lk.Component):
        ball_back = lk.In(Ball)
        ball_out = lk.Out(Ball)

        @live_io
        def forward(self):
            ball = Ball(1)
            for _ in range(3):
                self.o.ball_out.publish(ball)                       # sends on this line
                ball = self.wait_for(self.i.ball_back, timeout=1.0)  # gives the thread back until one arrives
                ball = Ball(ball.rally + 1)

Inside a `@live_io` step the component's ports are live on any line:

    self.o.<port>.publish(value)                    sends on that line: the step ends there and the thread is handed
                                                    over, so a listener can run; the next line runs at the next step
    self.o.<port>.publish(value, hand_over=False)   sets it and keeps going; it leaves at the recipe's next pause
    self.i.<port>.read()                            what the input holds right now, without waiting
    self.wait_for(self.i.<port>, timeout=s)         gives the thread back until a NEW value arrives; None after s.
                                                    `where=` says which value this wait is for (a late reply is skipped)
    self.sleep(seconds)                             gives the thread back for that long on the component's clock
    self.print(...)                                 through the component's log, with the step's time

The back door, for full control and speed, is a step that is a generator: `self.o.<port>.value = x`,
`self.i.<port>.value`, and `yield` to end the step.

WHY the name (Zach, 2026-12-02): "@story ... for the user I want it to be more meaningful. what does it do? ... io is
something short and concise and lets you know what it lets you do". WHY a module and not a top-level name: the public
surface of CONTRACT §3 does not grow.

WHY `hand_over` (Zach asked for `publish(yield=True)` as the default): `yield` is a Python keyword and cannot name an
argument. `hand_over` says what happens: the thread is handed over.

How a recipe is run is not the recipe's business (Zach: "we can always have the backdoor of writing the more high
performance code ourselves, or generating it"). A plain recipe is BUILT: the build step (like_keras._live_io_build)
writes the `yield` in at each line that pauses, so a generator runs underneath. A recipe it cannot follow (a pause
inside a lambda, `self` handed to code it cannot read) runs on its own THREAD that takes turns with the scheduler:
only one of the two ever runs, so there is still no concurrency inside a component. `how(Ping)` says which, and why.
"""

from __future__ import annotations

import builtins
import copy
import dataclasses
import functools
import inspect
import math
import threading
from typing import Any

from like_keras.component import FACILITY_PORTS, PortRef, _Port, _ports_type, path

RESERVED = ("wait_for", "sleep", "print")  # what a live_io class gains; a port may not take these names
HALT_PATIENCE_S = 2.0  # how long stop() waits for a halted recipe's thread to end before it says so and moves on
_NOTHING = object()


class Halted(BaseException):
    """Raised inside a recipe on the line it is parked at when its component is deactivated (stop(), a live remove
    or replace, its group stopping after an error), so its `finally` blocks run. WHY a BaseException: a recipe's
    `except Exception:` must not swallow a stop, as it does not swallow KeyboardInterrupt."""


@dataclasses.dataclass(frozen=True)
class How:
    """How one live_io step is run, and why: `how(Ping)`."""

    runs_as: str  # "generator" (the build step wrote the pauses in), "thread" (turn-taking), or "your own yield"
    why: str
    pauses: tuple[str, ...] = ()  # file:line of each line the build step rewrote, the helpers' included
    helpers: tuple[str, ...] = ()  # the functions it followed because they pause

    def __str__(self) -> str:
        text = f"runs as {'a ' if self.runs_as != 'your own yield' else ''}{self.runs_as}: {self.why}"
        if self.pauses:
            text += f"; pauses at {', '.join(self.pauses)}"
        return text + (f"; followed {', '.join(self.helpers)}" if self.helpers else "")


def live_io(step: Any = None, *, threaded: bool | None = None) -> Any:
    """Mark a component's step as a recipe: plain Python read from the top, taking only `self`, its ports live on
    any line (the module docstring lists the calls). On a generator function it is the back door: `.value` and
    `yield`, stock Python, nothing rewritten.

    `threaded=None` (the default) builds the recipe into a generator when the build step can see every pause, and
    runs it on a turn-taking thread when it cannot. `threaded=True` always uses the thread. `threaded=False` demands
    the build step and is refused, before anything runs, where it cannot follow."""
    if step is None:
        return lambda function: live_io(function, threaded=threaded)
    if not inspect.isfunction(step):
        raise TypeError(f"@live_io marks a function (a component's forward), not {step!r}")
    name, kinds = step.__qualname__, [parameter.kind for parameter in inspect.signature(step).parameters.values()]
    if inspect.iscoroutinefunction(step) or inspect.isasyncgenfunction(step):
        raise TypeError(f"@live_io {name} is async: a recipe is plain Python, and its pauses are self.sleep, "
                        "self.wait_for and publish. Fix: drop `async` and `await`")
    if len(kinds) != 1 or kinds[0] not in (inspect.Parameter.POSITIONAL_ONLY, inspect.Parameter.POSITIONAL_OR_KEYWORD):
        raise TypeError(f"@live_io {name}{inspect.signature(step)}: a recipe takes only self. Fix: read an input with "
                        "self.i.<port>.read(), or wait for it with self.wait_for(self.i.<port>)")
    from like_keras import _live_io_build

    _live_io_build.refuse_what_a_recipe_may_not_touch(step)  # rule 2, when the class is made

    def forward(self, **inputs: Any) -> Any:
        return _step(self, inputs)

    functools.update_wrapper(forward, step)
    forward._lk_live_io = (step, threaded, inspect.isgeneratorfunction(step))
    forward._lk_install = _install
    return forward


def how(component: Any) -> How:
    """How this component's (or class's) live_io step is run, and why. Decided once per class, the first time it is
    needed (a helper may be defined below the class), so calling this also runs the build step's checks."""
    cls = component if isinstance(component, type) else type(component)
    plan = getattr(cls, "_lk_live", None)
    if plan is None:
        raise TypeError(f"{cls.__qualname__} has no @live_io step")
    return plan.how()


# ---------------------------------------------------------------- self.i.<port> and self.o.<port>, with data


class LiveIn(PortRef):
    """`self.i.ball_back` of a live_io component: a port for wiring, and inside a step what the input holds."""

    __slots__ = ()

    def read(self) -> Any:
        """What the input holds right now: the newest value that arrived, None before the first (or once it is
        older than the port's `stale=`). Never waits; reading twice in one step gives the same thing."""
        live = self.owner.__dict__.get("_lk_live")
        if live is None:
            return None
        name = self.name
        value = live.held.get(name)
        stale = live.stale.get(name)
        # WHY steps, not a time comparison: now() is epoch seconds in real time, too coarse to count ticks with
        if stale is not None and value is not None and (live.step - live.arrived[name]) * self.owner._lk.period > stale:
            return None
        return value

    value = property(read, doc="The same as read(): the back door's spelling.")


class LiveOut(PortRef):
    """`self.o.ball_out` of a live_io component: a port for wiring, and inside a step where a value is sent."""

    __slots__ = ()

    def publish(self, value: Any, hand_over: bool = True) -> None:
        """Send `value` on this line: the step ends here and the thread is handed over, so a listener can run; the
        recipe carries on from the next line at its next step. `hand_over=False` sets the value and keeps going: it
        leaves at the recipe's next pause."""
        live = _in_step(self.owner, f"o.{self.name}.publish")
        live.runner.run(_publish(self, value, hand_over), "publish" if hand_over else None)

    def _get(self) -> Any:
        live = self.owner.__dict__.get("_lk_live")
        return None if live is None else live.outbox.get(self.name)

    def _set(self, value: Any) -> None:
        live = _in_step(self.owner, f"o.{self.name}.value")
        if value is None:
            live.outbox.pop(self.name, None)
        else:
            live.outbox[self.name] = value

    value = property(_get, _set, doc="This step's value, held until the step ends (the back door: set it, then yield).")


def _inputs(self) -> Any:
    made = self.__dict__.get("_lk_i")
    if made is None:
        names = type(self)._lk_ins
        made = _ports_type(type(self).__name__ + "In", names)(*(LiveIn(self, name) for name in names))
        self.__dict__["_lk_i"] = made
    return made


def _outputs(self) -> Any:
    made = self.__dict__.get("_lk_o")
    if made is None:
        outs = type(self)._lk_outs
        made = _ports_type(type(self).__name__ + "Out", (*outs, *FACILITY_PORTS))(
            *(LiveOut(self, name) for name in outs), *(PortRef(self, name) for name in FACILITY_PORTS))
        self.__dict__["_lk_o"] = made
    return made


# ---------------------------------------------------------------- the calls a recipe makes


def _in_step(component: Any, what: str) -> _Live:
    live = component.__dict__.get("_lk_live")
    if live is None or not (live.in_step or live.halting):
        raise RuntimeError(f"{path(component)}.{what}(...) is live only inside the component's @live_io step. "
                           "Outside one, a port names itself for wiring and nothing more")
    return live


def _steps(component: Any, seconds: float, what: str) -> int:
    """`seconds` as whole steps of the component's period, never fewer than asked, at least one. WHY one when there
    is no period: an eager call has no clock, so every timed wait is one call long."""
    if not seconds >= 0:
        raise ValueError(f"{path(component)}.{what}: {seconds!r} is not a time in seconds, >= 0")
    period = component._lk.period
    return 1 if period <= 0 else max(1, math.ceil(seconds / period - 1e-9))


def _publish(port: LiveOut, value: Any, hand_over: bool = True):
    component, name = port.owner, port.name
    live = _in_step(component, f"o.{name}.publish")
    if value is None:
        raise TypeError(f"{path(component)}.o.{name}.publish(None): None means not sent (CONTRACT §4.1). Fix: "
                        "publish a value, or skip the line")
    if name in live.outbox:
        # WHY refused (rule 8): one frame per sender step (CONTRACT §5.5); a second value would silently replace the first
        raise RuntimeError(f"{path(component)}.o.{name} already holds a value in this step: one value per output per "
                           "step (CONTRACT §5.5), and a second would silently replace the first. Fix: let the first "
                           "leave (publish(value) hands over; self.sleep(0) gives the thread back once)")
    live.outbox[name] = value
    if hand_over:
        if live.halting:
            raise Halted()
        yield


def _sleep(component: Any, seconds: float):
    live = _in_step(component, "sleep")
    for _ in range(_steps(component, seconds, f"sleep({seconds!r})")):
        if live.halting:
            raise Halted()
        yield


def _wait_for(component: Any, port: Any, timeout: float | None = None, where: Any = None):
    live = _in_step(component, "wait_for")
    name = getattr(port, "name", None)
    if not isinstance(port, PortRef) or port.owner is not component or name not in live.arrivals:
        raise TypeError(f"{path(component)}.wait_for({port!r}): it waits for one of this component's inputs. Fix: "
                        f"self.wait_for(self.i.<port>), one of: {', '.join(live.arrivals) or 'none'}")
    allowed = None if timeout is None else _steps(component, timeout, f"wait_for(timeout={timeout!r})")
    waited = 0
    while True:
        # WHY arrivals are counted, never values compared: two equal messages are two arrivals. "New" is "arrived
        # since the last wait_for on this port returned": a publish hands the thread over, so on one thread the
        # answer is often already there when this line runs.
        count = live.arrivals[name]
        if count != live.taken[name]:
            live.taken[name] = count
            value = live.held[name]
            if where is None or where(value):
                return value
            # WHY debug: on a status sent every step, most arrivals are not the one asked for
            component.log.debug("wait_for(%s): skipped a %s that is not the one asked for", name, type(value).__name__)
        if allowed is not None and waited >= allowed:
            return None
        if live.halting:
            raise Halted()
        yield
        waited += 1


def _wait_for_call(self, port: Any, timeout: float | None = None, where: Any = None) -> Any:
    """Give the thread back until a new value arrives on `port` (`self.i.<port>`), and return it; None once
    `timeout` seconds have passed. New means arrived since the last wait_for on this port returned. `where=` is a
    test of the value: one that fails it is skipped, so a reply to an earlier request is not taken for this one."""
    return _in_step(self, "wait_for").runner.run(_wait_for(self, port, timeout, where), "wait_for")


def _sleep_call(self, seconds: float) -> None:
    """Give the thread back for `seconds` on the component's clock: whole steps, never fewer than asked, the same
    in real time and on the logical clock. sleep(0) gives it back once."""
    _in_step(self, "sleep").runner.run(_sleep(self, seconds), "sleep")


def _print(self, *values: Any, sep: str = " ") -> None:
    """Print through the component's log with the step's time: one line on stdout, one record on the `log` port."""
    text, state = sep.join(map(str, values)), self._lk
    builtins.print(f"t={state.now - state.started:.3f} s  {path(self)}  {text}")
    self.log.info("%s", text)


class _Trampolines:
    """What built code calls where the recipe said `x.wait_for(...)`, `x.sleep(...)`, `x.publish(...)` or called a
    helper that pauses: each is a generator the built recipe `yield from`s. WHY the type checks: the build step
    rewrites these names on any receiver, so a camera's own `.publish()` must still be an ordinary call."""

    def __init__(self) -> None:
        self.built: dict[Any, Any] = {}  # a helper's code -> its built (generator) twin

    def wait_for(self, receiver: Any, *args: Any, **kwargs: Any):
        if getattr(type(receiver), "_lk_live", None) is None:
            return receiver.wait_for(*args, **kwargs)
        return (yield from _wait_for(receiver, *args, **kwargs))

    def sleep(self, receiver: Any, *args: Any, **kwargs: Any):
        if getattr(type(receiver), "_lk_live", None) is None:
            return receiver.sleep(*args, **kwargs)
        return (yield from _sleep(receiver, *args, **kwargs))

    def publish(self, receiver: Any, *args: Any, **kwargs: Any):
        if type(receiver) is not LiveOut:
            return receiver.publish(*args, **kwargs)
        return (yield from _publish(receiver, *args, **kwargs))

    def call(self, function: Any, *args: Any, **kwargs: Any):
        target = getattr(function, "__func__", function)
        built = self.built.get(getattr(target, "__code__", None))
        if built is None:  # rebound since the build step read it: an ordinary call
            return function(*args, **kwargs)
        if target is not function:
            args = (function.__self__, *args)
        return (yield from built(*args, **kwargs))


# ---------------------------------------------------------------- running a recipe


class _Live:
    """One component's live state: what each input holds, what this step sends, and the recipe's place."""

    __slots__ = ("arrivals", "arrived", "finished", "halting", "held", "in_step", "outbox", "runner", "stale", "step",
                 "taken")

    def __init__(self, component: Any) -> None:
        cls = type(component)
        self.held: dict[str, Any] = {}
        self.arrivals = dict.fromkeys(cls._lk_ins, 0)  # how many values have arrived on each input
        self.taken = dict.fromkeys(cls._lk_ins, 0)  # the arrival count when the last wait_for on it returned
        self.arrived: dict[str, int] = {}  # the step each held value arrived in
        self.stale = {name: cls._lk_ports[name].stale for name in cls._lk_ins if cls._lk_ports[name].stale}
        self.outbox: dict[str, Any] = {}
        self.step, self.in_step, self.halting, self.finished, self.runner = 0, False, False, False, None


def _step(component: Any, inputs: dict[str, Any]) -> Any:
    """One step of a live_io component, which is how every backend and the eager call run it: note what arrived,
    run the recipe to its next pause, send what it published. WHY above `forward` and nowhere else: delivery stays
    one frame per sender step (CONTRACT §5.5), and no backend knows a recipe from a plain forward."""
    live = component.__dict__.get("_lk_live")
    if live is None:
        live = component.__dict__["_lk_live"] = _Live(component)
    step = live.step = live.step + 1
    for name, value in inputs.items():
        if value is not None:  # its inputs are fresh (see _install): a value here is an arrival
            if name not in live.arrivals:
                raise TypeError(f"{path(component)} has no input {name!r}; its inputs: "
                                f"{', '.join(live.arrivals) or 'none'}")
            live.held[name], live.arrived[name] = value, step
            live.arrivals[name] += 1
    if live.finished:
        return None
    if live.runner is None:
        live.runner = type(component)._lk_live.start(component)
    live.in_step = True
    try:
        live.finished = live.runner.resume()
    except BaseException:
        live.finished = True  # rule 5: the step that resumed it is the one that fails; the recipe has ended
        live.outbox = {}
        raise
    finally:
        live.in_step = False
    outbox = live.outbox
    if not outbox:
        return None
    live.outbox = {}
    outs = type(component)._lk_outs
    return outbox.get(outs[0]) if len(outs) == 1 else tuple(outbox.get(name) for name in outs)


class _Generator:
    """A generator underneath: the build step's, or the author's own (the back door). Each `yield` ends a step."""

    def __init__(self, generator: Any, own: bool, name: str) -> None:
        self.generator, self.own, self.name = generator, own, name

    def resume(self) -> bool:
        try:
            next(self.generator)
        except StopIteration:
            return True
        return False

    def run(self, primitive: Any, pauses: str | None) -> Any:
        """A live call reached as an ordinary call. In the back door that is fine while it does not pause."""
        if pauses is None:
            try:
                next(primitive)
            except StopIteration as done:
                return done.value
        primitive.close()
        if self.own:
            raise RuntimeError(f"{self.name}: {pauses}() gives the thread back, and in a step that uses yield that "
                               "is the word yield. Fix: set self.o.<port>.value and then yield, or drop every "
                               "yield and let live_io pause for you")
        raise RuntimeError(f"{self.name}: {pauses}() was reached through a call the build step did not rewrite. "
                           "Fix: call it on the recipe's own line, or mark the step @live_io(threaded=True)")

    def halt(self) -> None:
        try:
            self.generator.throw(Halted())  # raised on the line it is parked at: its finally blocks run
        except (Halted, StopIteration):
            return
        self.generator.close()  # an own generator that yielded again: GeneratorExit there, RuntimeError if it insists


class _Thread:
    """The recipe on its own thread, TAKING TURNS with the scheduler: `go` lets the recipe run, `back` returns the
    turn. Only one side ever runs, so nothing here is shared between two running threads (Zach, 2025-12-03: "I
    defeintly do not want concucreency within the components")."""

    def __init__(self, component: Any, recipe: Any) -> None:
        self.go, self.back = threading.Semaphore(0), threading.Semaphore(0)
        self.error: BaseException | None = None
        self.ended, self.halting, self.name = False, False, path(component)
        self.thread = threading.Thread(target=self._run, args=(component, recipe), daemon=True,
                                       name=f"lk-live-io-{self.name}")
        self.thread.start()

    def _run(self, component: Any, recipe: Any) -> None:
        self.go.acquire()
        try:
            if not self.halting:
                recipe(component)
        except Halted:
            pass
        except BaseException as error:  # rule 5: handed to the step that is waiting for this recipe
            self.error = error
        finally:
            self.ended = True
            self.back.release()

    def resume(self) -> bool:
        self.go.release()
        self.back.acquire()
        if self.error is not None:
            error, self.error = self.error, None
            raise error
        return self.ended

    def run(self, primitive: Any, pauses: str | None) -> Any:
        if threading.current_thread() is not self.thread:
            raise RuntimeError(f"{self.name}: a live call from another thread than the recipe's. A recipe starts no "
                               "threads of its own")
        try:
            while True:
                next(primitive)
                self.back.release()  # the step ends here; the scheduler carries on
                self.go.acquire()  # ... and this is the component's next step
                if self.halting:
                    raise Halted()
        except StopIteration as done:
            return done.value

    def halt(self) -> None:
        if self.ended:
            return
        self.halting = True
        self.go.release()
        ended = self.back.acquire(timeout=HALT_PATIENCE_S)
        self.thread.join(HALT_PATIENCE_S if ended else 0)
        if not ended or self.thread.is_alive():
            raise RuntimeError(f"{self.name}: the recipe did not end within {HALT_PATIENCE_S:g} s of being halted "
                               "(it swallowed Halted, or it is in a loop that never pauses); its thread is left behind")
        if self.error is not None:
            error, self.error = self.error, None
            raise error


def _halt(component: Any) -> None:
    """Rule 4: raise Halted inside a parked recipe so its finally blocks run, and leave nothing parked."""
    live = component.__dict__.get("_lk_live")
    if live is None:
        return
    runner = live.runner
    if runner is None or live.finished:
        live.finished = True
        return
    live.halting, live.finished = True, True  # while halting, every line that would pause raises Halted again
    try:
        runner.halt()
    except Exception as error:  # deactivate must not raise (CONTRACT §4.1): say it and keep shutting down
        component.log.error("the recipe raised while it was halted: %s", error, exc_info=error)
    finally:
        live.halting, live.runner = False, None
        if live.outbox:
            component.log.warning("published on %s while halted: not sent, nothing steps after a halt",
                                  ", ".join(live.outbox))
            live.outbox = {}


def _activating(original: Any) -> Any:
    @functools.wraps(original)
    def activate(self, *args: Any, **kwargs: Any) -> Any:
        _halt(self)
        self.__dict__.pop("_lk_live", None)  # rule 3: a recipe starts from the top at the first step after activate
        return original(self, *args, **kwargs)

    activate._lk_live_wrapped = True
    return activate


def _deactivating(original: Any) -> Any:
    @functools.wraps(original)
    def deactivate(self, *args: Any, **kwargs: Any) -> Any:
        _halt(self)  # first: the recipe's finally blocks run while the component's devices are still open
        return original(self, *args, **kwargs)

    deactivate._lk_live_wrapped = True
    return deactivate


# ---------------------------------------------------------------- one class's plan, made when the class is


class _Plan:
    """What a live_io class knows about its step: the recipe, and (decided once, when first needed) how it runs."""

    def __init__(self, cls: type, step: Any, threaded: bool | None, own: bool) -> None:
        self.cls, self.step, self.threaded, self.own = cls, step, threaded, own
        self.built: Any = None
        self.decided: How | None = None

    def how(self) -> How:
        if self.decided is None:
            self.decided = self._decide()
        return self.decided

    def _decide(self) -> How:
        from like_keras import _live_io_build as build

        if self.own:
            return How("your own yield", "the step is a generator: each yield ends a step, nothing is rewritten")
        name = f"{self.cls.__qualname__}.{self.step.__name__}"
        try:
            result = build.build(self.step, self.cls, _Trampolines())  # also refuses what its helpers may not touch
        except build.CannotFollow as cannot:
            if self.threaded is False:
                raise TypeError(f"{name} is @live_io(threaded=False), which demands the build step, and it cannot "
                                f"follow the recipe: {cannot}. Fix: put the pause on a line of the recipe or of a "
                                "function it calls directly, or drop threaded=False") from None
            if self.threaded is None:
                return How("thread", f"the build step cannot follow it: {cannot}")
        if self.threaded:
            return How("thread", "asked for with @live_io(threaded=True)")
        self.built = result.function
        return How("generator", "the build step wrote the pauses in", result.pauses, result.helpers)

    def start(self, component: Any) -> Any:
        found, name = self.how(), f"{path(component)}.{self.step.__name__}"
        if found.runs_as == "thread":
            return _Thread(component, self.step)
        return _Generator((self.step if self.own else self.built)(component), self.own, name)

    def check(self, leaf: Any, rateless: bool, at: str) -> list[str]:
        """This leaf's failures for CONTRACT §4.3, listed by describe() and start() with every other one."""
        from like_keras.system import problem

        failures = [problem("live_io_rateless", child=path(leaf), at=at)] if rateless else []
        try:
            self.how()
        except TypeError as refused:
            failures.append(f"{path(leaf)}: {refused} (added at {leaf._lk.site})")
        return failures


def _install(cls: type) -> None:
    """Called by Component.__init_subclass__ for a class whose forward is a live_io step: check what a recipe's
    class may not have, make its inputs count arrivals, and give it the live calls."""
    step, threaded, own = cls.forward._lk_live_io
    ports: dict[str, _Port] = {}
    for klass in reversed(cls.__mro__):
        ports.update({name: value for name, value in vars(klass).items() if isinstance(value, _Port)})
    for name in RESERVED:
        if name in ports:
            raise TypeError(f"{cls.__qualname__}: port {name!r} collides with self.{name}(...), which a live_io step "
                            "gives the component; rename the port")
    for name, port in ports.items():
        if port.output:
            continue
        if port.queue is not None:
            # WHY refused: a component with a queue input steps only when a message is queued (CONTRACT §5.2), so a
            # sleep or a timeout could never end. A recipe waits for its inputs itself.
            raise TypeError(f"{cls.__qualname__}.{name} is In(queue={port.queue}) on a live_io step: a queue input "
                            "makes the component step only when a message is queued (CONTRACT §5.2), so a sleep or a "
                            f"timeout could never end. Fix: {name} = In(<type>), and self.wait_for(self.i.{name})")
        if not port.fresh:
            # WHY fresh (CONTRACT §15 A25): the backend hands a value over only in the step it arrived in, which is
            # what lets wait_for count arrivals instead of comparing values. read() keeps the newest one itself.
            if name not in vars(cls):  # never change a parent class's port
                port = copy.copy(port)
                setattr(cls, name, port)
            port.fresh = True
    cls.wait_for, cls.sleep, cls.print = _wait_for_call, _sleep_call, _print
    cls.inputs = cls.i = property(_inputs, doc="Every input port: for wiring, and inside a step with .read().")
    cls.outputs = cls.o = property(_outputs, doc="Every output port: for wiring, and inside a step with .publish().")
    for name, wrap in (("activate", _activating), ("deactivate", _deactivating)):
        method = getattr(cls, name)
        if not getattr(method, "_lk_live_wrapped", False):
            setattr(cls, name, wrap(method))
    cls._lk_live = _Plan(cls, step, threaded, own)
