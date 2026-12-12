"""The in-process backend (CONTRACT §9.1): every group a thread, every edge between groups a lock-free slot, and
under lockstep one logical clock stepping every group in time order on the calling thread (§5.5).

Every `process` collapses into this one, with the same slot semantics as across processes, so moving a component
between processes is one edit of `process=` or of `backend=`, never both.
"""

from __future__ import annotations

import collections
import functools
import heapq
import itertools
import json
import logging
import math
import struct
import sys
import threading
import time
import types
from typing import Any

from like_keras.backends import address  # noqa: F401  (part of the backend's surface: describe() prints it)
from like_keras.component import NATIVE_STREAMS, Component, RuntimeReport, _hook, message_type, path, step_values

NAME = "inproc"
VERSION = "0.1.0"
CAPABILITIES = ("latest", "queue", "lagged", "lockstep", "mixed_process", "live")


def start(plan, until: float | None):
    run = Run(plan)
    try:
        run.start(until)
    except BaseException:  # WHY: a signal (CONTRACT §15 A18) or Ctrl-C may unwind a lockstep run; never leave it half up
        run.stop()
        raise
    return run


class Latest:
    """latest (CONTRACT §5.4): the newest value, its send time and its write count, and the same of the one before
    it, so a reader stepping at t sees only what was sent strictly before t. One tuple swap per write: no lock, no
    wait on either side. WHY a count: In(fresh=True) (§15 A25) asks whether a write arrived since the last step,
    which a send time cannot say when one writer sends twice at the same logical time."""

    __slots__ = ("cell",)

    def __init__(self) -> None:
        self.cell = (None, -math.inf, 0, None, -math.inf, 0)

    def write(self, value: Any, sent: float) -> None:
        current = self.cell
        written = current[2] + 1
        self.cell = (value, sent, written, *current[:3]) if sent > current[1] else (value, sent, written, *current[3:])

    def read(self, now: float, strict: bool) -> tuple[Any, float, int]:
        cell = self.cell
        return cell[:3] if not strict or cell[1] < now else cell[3:]


class Queue:
    """queue(n) (CONTRACT §5.4): drop-oldest beyond n, drops counted; one per edge (single producer, single
    consumer). WHY `arriving` under lockstep: a message sent at t must not push out one the reader stepping at t
    is still due; it joins the queue only once a step strictly after t could see it."""

    __slots__ = ("arriving", "drops", "lockstep", "ready", "wake")

    def __init__(self, size: int, lockstep: bool, wake=None) -> None:
        self.ready, self.arriving = collections.deque(maxlen=size), collections.deque()
        self.drops, self.wake, self.lockstep = 0, wake, lockstep

    def push(self, value: Any, sent: float) -> None:
        if self.lockstep:
            self._arrive(sent, True)
            self.arriving.append((sent, value))
        else:
            self._admit((sent, value))
        if self.wake is not None:
            self.wake(sent)

    def has(self, now: float, strict: bool) -> bool:
        self._arrive(now, strict)
        return bool(self.ready)

    def take(self, now: float, strict: bool) -> Any:
        return self.ready.popleft()[1] if self.has(now, strict) else None

    def take_all(self, now: float, strict: bool) -> list:
        """Every message that has arrived, oldest first (a synced input is read whole, CONTRACT §15 A65)."""
        self._arrive(now, strict)
        found = [value for _, value in self.ready]
        self.ready.clear()
        return found

    def _arrive(self, now: float, strict: bool) -> None:
        while self.arriving and (self.arriving[0][0] < now or not strict and self.arriving[0][0] == now):
            self._admit(self.arriving.popleft())

    def _admit(self, item: tuple[float, Any]) -> None:
        if len(self.ready) == self.ready.maxlen:
            self.drops += 1
        self.ready.append(item)


class Box:
    """One Python leaf at run time: where each input reads from, where each output goes, and its step."""

    def __init__(self, component) -> None:
        self.component, self.state = component, component._lk
        self.outs = type(component)._lk_outs
        self.queues: list[tuple[str, Queue, bool]] = []
        self.latest: list[tuple[str, Latest, bool, float | None]] = []
        self.fresh: dict[str, int] = {}  # In(fresh=True) inputs -> the write count forward saw last (§15 A25)
        self.unwired = dict.fromkeys(type(component)._lk_ins)  # forward gets None for an input with no slot (§15 A32)
        self.sinks = {name: [] for name, port in type(component)._lk_ports.items() if port.output}
        self.upstream: list[Box] = []  # same-group writers: in a rate-less group they let this one step (§5.2)
        # WHY (CONTRACT §15 A65, like_keras.synced): a component with synced inputs must miss no message between two
        # steps, however slowly it steps. So its queues do not gate one another and are read whole: it steps when any
        # of them holds a message, or when a lead it has already matched is waiting for a step of its own.
        self.sync = getattr(type(component), "_lk_sync", None)

    def ready(self, now: float) -> bool:
        if self.sync is not None:
            return (any(slot.has(now, strict) for _, slot, strict in self.queues) or self.sync.ready(self.component)
                    or self.sync.every_tick and self.state.period > 0)
        return all(slot.has(now, strict) for _, slot, strict in self.queues)

    def step(self, now: float) -> None:
        state = self.state
        inputs = self.unwired.copy()
        if self.sync is not None:
            inputs.update((name, slot.take_all(now, strict)) for name, slot, strict in self.queues)
        else:
            inputs.update((name, slot.take(now, strict)) for name, slot, strict in self.queues)
        fresh = self.fresh
        for name, slot, strict, stale in self.latest:
            value, sent, written = slot.read(now, strict)
            if value is not None:
                state.ages[name] = now - sent
                if stale is not None and now - sent > stale:  # §4.1: delivered as None, reported in health
                    value = None
                    state.stale.add(name)
            if name in fresh:  # §15 A25: None unless a write arrived since the last step
                value, fresh[name] = (value if written != fresh[name] else None), written
            inputs[name] = value
        state.now = now
        self.entered = time.monotonic()  # when forward really began: Group.loop's burst rule reads it (§5.2)
        started = time.perf_counter()
        result = self.component.forward(**inputs)
        state.durations.append(time.perf_counter() - started)
        state.steps += 1
        if result is not None and self.outs:
            for name, value in zip(self.outs, step_values(type(self.component), result), strict=True):
                if value is not None:  # None is not sent (§4.1)
                    for sink in self.sinks[name]:
                        sink(value, now)


class Group:
    """One place() call on one thread: its components as plain calls in the derived order (CONTRACT §5.1-5.3)."""

    def __init__(self, run: Run, placed, index: int) -> None:
        self.run, self.index, self.hz, self.dead = run, index, placed.hz, False
        self.key, self.first_tick = placed.key, 0  # a live change keeps this group by key; one added live starts late
        self.boxes = [run.boxes[id(leaf)] for leaf in placed.order]
        for box in self.boxes:
            box.state.period = 1.0 / placed.hz if placed.hz else 0.0  # period(), from activate() on (§15 A20)
        self.wake = threading.Event()
        # WHY a lock per group, held for its step (CONTRACT §15 A56): a live change takes every group's lock, so it
        # lands between two steps of each, never mid-callback. Uncontended, it costs a step one acquire and release.
        self.lock, self.owner = threading.Lock(), None

    def activate(self, now: float) -> None:
        done = []
        for box in self.boxes:
            try:
                box.component.activate()
            except Exception as error:
                for activated in reversed(done):
                    _deactivate(activated)
                error.add_note(f"raised by {path(box.component)}.activate(): its group never started (CONTRACT §5.7)")
                raise
            done.append(box)
            box.state.mode, box.state.started, box.state.lifecycle = "operational", now, "active"

    def deactivate(self) -> None:
        for box in reversed(self.boxes):
            _deactivate(box)

    def notify(self, sent: float) -> None:
        """A message reached a queue input of this rate-less group: one step, at its send time under lockstep."""
        if self.run.lockstep:
            heapq.heappush(self.run.heap, (sent, 1, next(self.run.sequence), self.index, 0))
        else:
            self.wake.set()

    def step(self, now: float) -> bool:
        """One step of the group; True when a component stepped on a queued message. A live change asked during it
        (from one of its callbacks) is applied right after it, at the boundary (CONTRACT §15 A56)."""
        with self.lock:
            self.owner = threading.get_ident()
            try:
                triggered = self._step(now)
            finally:
                self.owner = None
        if self.run.pending:
            self.run.drain()
        # WHY (CONTRACT §15 A65): a step calls a synced function once (one frame per sender step, §5.5). When a
        # second matched lead is waiting, a rate-less group under lockstep steps again at the same logical time; in
        # real time its loop already steps while a box is ready, and a group with hz steps at its next tick.
        if self.hz is None and self.run.lockstep and not self.dead and any(
                box.sync is not None and box.sync.ready(box.component) for box in self.boxes):
            heapq.heappush(self.run.heap, (now, 1, next(self.run.sequence), self.index, 0))
        return triggered

    def _step(self, now: float) -> bool:
        stepped, triggered, box = set(), False, None
        self.entered = None  # when the step's first forward began (monotonic), None when nothing stepped
        try:
            for box in self.boxes:
                if box.state.lifecycle != "active":  # A88: an inactive box is not stepped; its inputs keep filling
                    continue
                if box.queues:
                    if not box.ready(now):
                        continue
                    triggered = True
                elif self.hz is None and not any(id(writer) in stepped for writer in box.upstream):
                    continue
                box.step(now)
                stepped.add(id(box))
                if self.entered is None:
                    self.entered = box.entered
        except Exception as error:  # §5.7: the group stops; its reports say why; the process keeps serving
            box.state.error = f"{type(error).__name__}: {error}"
            # WHY two wordings (A88): with on_error the component may recover and its group-mates step on, so
            # "its group stops" would be untrue in the log a person reads first
            fate = "on_error decides" if "on_error" in getattr(type(box.component), "_lk_hooks", ()) else "its group stops"
            box.component.log.error("forward raised; %s: %s", fate, error, exc_info=error)
            _hear(box, "forward_raised", error, now)  # CONTRACT §15 A75: the domain hears it, names its own port
            self._fault(box, error)
        return triggered

    def _fault(self, box: Box, error: BaseException) -> None:
        """forward raised in `box` (CONTRACT §5.7, §15 A88). Its group deactivates, as it always has. Without
        `on_error` that is all: the group is dead and the component finalized. With it: error_processing, then
        on_error(error): True -> cleanup -> unconfigured (never an automatic restart), False or raising -> finalized;
        and the group-mates it took down with it are activated again (they did nothing wrong), so the group steps on."""
        mates = [other for other in self.boxes if other is not box and other.state.lifecycle == "active"]
        self.deactivate()
        component = box.component
        if "on_error" not in type(component)._lk_hooks:
            self.dead = True  # today's §5.7: the whole group stops for good
            _finalize(box)
            self.run.errored(box)
            return
        box.state.lifecycle = "error_processing"
        try:
            recovered = bool(component.on_error(error))
        except Exception as raised:  # ROS: on_error raising is FAILURE
            component.log.error("on_error raised: %s", raised, exc_info=raised)
            recovered = False
        if recovered:
            _cleanup(box)
            box.state.mode = "maintenance"
        else:
            _finalize(box)
        self.run.errored(box)
        if self.run.stopping.is_set():
            return
        for mate in mates:
            try:
                mate.component.activate()
            except Exception as raised:  # it stays inactive; its own error is logged
                mate.component.log.error("activate raised after a group-mate's error: %s", raised, exc_info=raised)
                mate.state.mode = "maintenance"
                continue
            mate.state.mode, mate.state.lifecycle = "operational", "active"

    def loop(self) -> None:
        """Real time. hz: absolute deadlines from the deployment's start; an overrun skips the missed ticks, counted,
        never caught up with a burst (§5.2). Rate-less: steps while queued messages let a component step."""
        run, tick, not_before = self.run, self.first_tick, -math.inf
        while not self.dead:
            if self.hz is None:
                if run.stopping.is_set():
                    return
                self.wake.wait(0.1)
                self.wake.clear()
                while self.step(run.epoch0 + time.monotonic() - run.mono0) and not self.dead:
                    pass
                continue
            deadline = run.mono0 + tick / self.hz
            if not _sleep_until(max(deadline, not_before), run.stopping):
                return
            started = time.monotonic()
            for box in self.boxes:
                box.state.period_errors.append(started - deadline)
            self.step(run.epoch0 + tick / self.hz)
            # WHY skip only past deadlines: §5.2 skips and counts the MISSED ticks. Round 1 also gave up the next tick
            # after a forward that began over half a period late, and counted it, though its deadline had not passed:
            # Overrun in 23 of 30 health periods at 50 Hz on the loaded host (verifier, M1 fix round 2).
            ended_tick = (time.monotonic() - run.mono0) * self.hz
            following = max(tick + 1, math.floor(ended_tick) + 1)
            for box in self.boxes:
                box.state.overruns += following - tick - 1
            tick = following
            # WHY never a burst by delay: the next forward waits for its deadline AND half a period after this one's
            # forward began. WHY the forward's start, not the wake-up: a thread preempted between waking and forward
            # (8.7 ms at 100 Hz, rack powered) stepped again 0.61 ms later (tests/test_inproc_ticks.py).
            began = started if self.entered is None else self.entered
            not_before = began + 0.5 / self.hz


def _sleep_until(moment: float, stopping: threading.Event) -> bool:
    """Wait until time.monotonic() reaches `moment`; False when the run is stopping. WHY a loop: a timed wait that
    returns a hair early would start a step before its deadline, or within half a period of the last (§5.2)."""
    while (remaining := moment - time.monotonic()) > 0:
        if stopping.wait(remaining):
            return False
    return not stopping.is_set()


def _deactivate(box: Box) -> None:
    if box.state.mode != "operational":
        return
    box.state.mode = "offline"
    box.state.lifecycle = "inactive"
    try:
        box.component.deactivate()
    except Exception as error:  # deactivate must not raise; if it does, say so and keep shutting down
        box.component.log.error("deactivate raised: %s", error, exc_info=error)


# ---------------------------------------------------------------- the managed lifecycle's hooks (CONTRACT §15 A88)
# WHY each looked up by name: Component defines none of them (Zach, 2026-12-12: "we keep our fundamental classes
# pure"), so a component without them costs one getattr and behaves exactly as before A88 (the legacy rule, C1).


def _configure(box: Box) -> None:
    """unconfigured -> inactive. Raises what the hook raises (the caller refuses or rolls back)."""
    hook = getattr(box.component, "configure", None)
    if hook is not None:
        hook()
    box.state.lifecycle = "inactive"


def _quietly(box: Box, name: str) -> None:
    """cleanup / shutdown: must not raise; if one does, say so and go on (as deactivate)."""
    hook = getattr(box.component, name, None)
    if hook is None:
        return
    try:
        hook()
    except Exception as error:
        box.component.log.error("%s raised: %s", name, error, exc_info=error)


def _cleanup(box: Box) -> None:
    """inactive -> unconfigured: release what configure opened."""
    _quietly(box, "cleanup")
    box.state.lifecycle = "unconfigured"


def _finalize(box: Box) -> None:
    """-> finalized, once: an active one is deactivated first; a configured one gets `shutdown`, else `cleanup` in its
    place; an unconfigured one holds nothing, so no hook runs."""
    state = box.state
    if state.lifecycle == "finalized":
        return
    _deactivate(box)
    if state.lifecycle in ("inactive", "error_processing"):
        _quietly(box, "shutdown" if callable(getattr(box.component, "shutdown", None)) else "cleanup")
    state.lifecycle = "finalized"
    if state.mode != "initialization":
        state.mode = "offline"


class NativeGroup:
    """A native .so's System on its own RT thread inside this process, driven through its C ABI (CONTRACT §6.3, §9.1).
    Python never runs on that thread and that thread never takes the GIL: Python reaches the box only through
    lk_push and lk_take (lk_step under lockstep), which never block, and a pump thread hands its outputs to readers."""

    def __init__(self, run: Run, placed, index: int) -> None:
        import ctypes

        (self.component,) = placed.order
        self.run, self.index, self.hz, self.placed, self.dead, self.last = run, index, placed.hz, placed, False, 0.0
        self.wake, self.box, self.refusals = threading.Event(), None, 0
        ports, cls = type(self.component)._lk_description["ports"], type(self.component)
        self.ins = [name for name, spec in ports.items() if spec["dir"] == "in"]
        self.queued = {name for name in self.ins if ports[name]["queue"]}
        # its data outputs, then the C ABI v1's log, health and metrics streams (component.NATIVE_STREAMS, A75)
        self.outs = [name for name, spec in ports.items() if spec["dir"] == "out"] + list(NATIVE_STREAMS)
        self.types = [message_type(cls._lk_ports[name].type) for name in self.outs]
        # CONTRACT §15 A69: a JSON-text port's value crosses as codec.JsonText; the host converts at the boundary
        self.json = {name for name, spec in ports.items() if spec.get("json")}
        self.sinks = {name: [] for name in self.outs}
        self.waiting: dict[str, list] = {name: [] for name in self.ins}  # lockstep: (sent, value) not yet visible
        self.wired: set[str] = set()  # the exposed inputs this deployment writes (receive)
        self.calls = ctypes.CDLL(cls._lk_impl)  # lk_create, lk_start, lk_wait, lk_stop: they block, the GIL is released
        # WHY PyDLL for push/take/step: they never block, and CDLL's release and re-take of the GIL could wait a
        # whole 5 ms switch interval behind a spinning Python thread (CONTRACT §6.3).
        self.hot = ctypes.PyDLL(cls._lk_impl)
        pointer, text = ctypes.c_void_p, ctypes.c_char_p
        for function, argtypes, restype in (
            (self.calls.lk_create, [text, text, ctypes.c_size_t], pointer),
            (self.calls.lk_start, [pointer, pointer, text, ctypes.c_size_t], ctypes.c_int),
            (self.calls.lk_wait, [pointer, ctypes.c_int], ctypes.c_int),
            (self.calls.lk_stop, [pointer], None),
            (self.calls.lk_destroy, [pointer], None),
            (self.hot.lk_step, [pointer, ctypes.c_double], ctypes.c_int),
            (self.hot.lk_push, [pointer, ctypes.c_uint32, pointer], ctypes.c_int),
            (self.hot.lk_take, [pointer, ctypes.c_uint32, pointer], ctypes.c_int),
        ):
            function.argtypes, function.restype = argtypes, restype

    def activate(self, now: float) -> None:
        import ctypes

        error = ctypes.create_string_buffer(1024)
        box = self.calls.lk_create(json.dumps(self.component._lk_params()).encode(), error, len(error))
        if not box:
            raise RuntimeError(f"{path(self.component)}: lk_create refused: {error.value.decode(errors='replace')}")
        for port, name in enumerate(self.ins):  # WHY (§15 A23, abi.h): a queue this host wires gates; one it leaves
            if name in self.queued and name in self.wired:  # unwired (an optional one) reads NULL and gates nothing
                self.hot.lk_push(box, port, None)
        cpus = list(self.placed.cpus or [])
        place = _arrow().Place(
            self.hz or 0.0,
            (ctypes.c_int * len(cpus))(*cpus) if cpus else None,
            len(cpus),
            self.placed.fifo or 0,
            0,
            int(self.run.lockstep),
        )
        if self.calls.lk_start(box, ctypes.byref(place), error, len(error)) != 0:
            self.calls.lk_destroy(box)
            raise RuntimeError(f"{path(self.component)}: {error.value.decode(errors='replace')} (CONTRACT §5.7)")
        self.box = box
        self.component._lk.lifecycle = "active"  # A88: C ABI v1 has activate/deactivate only (the legacy rule)

    def deactivate(self) -> None:
        box = self.box
        if box:
            self.calls.lk_stop(box)  # the RT thread joined, the components deactivated in reverse order
            # WHY once more (CONTRACT §15 A28): what the box logged in its last partial second and in deactivate(),
            # and its last health and metrics, on every stop: at the last step's time under lockstep, else now
            now = self.last if self.run.lockstep else self.run.epoch0 + time.monotonic() - self.run.mono0
            self._drain(now, len(self.outs), len(self.outs) - len(NATIVE_STREAMS))
            self.box = None
            self.calls.lk_destroy(box)
            self.component._lk.lifecycle = "inactive"

    def receive(self, name: str):
        """The writer of one exposed input: under lockstep held until a step strictly after its send time (a
        rate-less group's queue: at it), in real time pushed at once from the writer's thread."""
        port, queued = self.ins.index(name), name in self.queued
        self.wired.add(name)

        def write(value, sent: float) -> None:
            if self.run.lockstep:
                self.waiting[name].append((sent, value))
                if queued and self.hz is None:
                    heapq.heappush(self.run.heap, (sent, 1, next(self.run.sequence), self.index, 0))
            elif self.box is not None:
                self._push(port, value)

        return write

    def _push(self, port: int, value) -> None:
        # WHY no word here (CONTRACT §15 A42): the box counts and logs a push it refuses, under every host alike
        if value is not None and self.ins[port] in self.json:
            from like_keras import codec

            value = codec.JsonText(codec.to_json(value))
        self.hot.lk_push(self.box, port, 0 if value is None else _export(value))  # None: retracted (CONTRACT §5.4)

    def step(self, now: float) -> bool:
        """Lockstep: deliver what is due, one step through lk_step on this thread, hand on what it sent at `now`."""
        if self.dead or self.box is None:
            return False
        self.last = now
        for port, name in enumerate(self.ins):
            waiting, strict = self.waiting[name], not (name in self.queued and self.hz is None)
            due = 0
            while due < len(waiting) and (waiting[due][0] < now or not strict and waiting[due][0] == now):
                due += 1
            for _, value in waiting[:due] if name in self.queued else waiting[due - 1 : due]:
                self._push(port, value)
            del waiting[:due]
        if self.hot.lk_step(self.box, now) != 0:
            self.dead = True  # §5.7: the box deactivated itself; its health says why
        # WHY the log port too, every step: a Python component's line reaches its readers in the step that logs it,
        # and a native box's must as well, or a log tap reads a swap differently (consumer-012; fix round 1, item 3)
        self._drain(now, len(self.outs) - len(NATIVE_STREAMS) + 1)
        return False

    def loop(self) -> None:
        """Real time: the box steps on its own RT thread; this thread waits on its wake and hands outputs on."""
        run = self.run
        while not run.stopping.is_set() and self.box is not None:
            if self.calls.lk_wait(self.box, 100) > 0:
                self._drain(run.epoch0 + time.monotonic() - run.mono0, len(self.outs) - len(NATIVE_STREAMS))

    def publish(self, now: float, log_only: bool = False) -> None:
        """The facilities thread (CONTRACT §8): the box's log, health and metrics records, under this path."""
        if self.box is not None:
            first = len(self.outs) - len(NATIVE_STREAMS)
            self._drain(now, first + 1 if log_only else len(self.outs), first)

    def _drain(self, sent: float, end: int, begin: int = 0) -> None:
        import ctypes

        # WHY a destination per call, never one per group: the pump thread (loop) and the facilities thread (publish)
        # drain at once, and a shared struct let one thread's lk_take overwrite the other's message between its take
        # and its release: a double release, heap-use-after-free under ASan, and the always-on node's startup
        # SIGSEGV (6 in 102 starts at 8f09ce7, rack powered, cores 22-23).
        received = _arrow().Array()  # where lk_take moves each output (it is copied out and released at once)
        taken, facility = ctypes.addressof(received), len(self.outs) - len(NATIVE_STREAMS)
        for port in range(begin, end):
            name = self.outs[port]
            if port >= facility and name != "log" and not self.sinks[name]:
                continue  # nobody reads it: the box need not build the records
            while self.hot.lk_take(self.box, port, taken) == 1:
                try:
                    if name in self.json:
                        from like_keras import codec

                        text = _import(taken, codec.JsonText, keep=bool(self.sinks[name]))
                        value = None if text is None else codec.from_json(self.types[port], text.text)
                    else:
                        value = _import(taken, self.types[port], keep=bool(self.sinks[name]) or name == "log")
                except ValueError as refused:  # the message type refused what the box sent: drop it, say so once
                    if not self.refusals:
                        self.component.log.error(
                            "%s sent an invalid %s on %s: %s",
                            path(self.component),
                            self.types[port].type_name,
                            name,
                            refused,
                        )
                    self.refusals += 1
                    continue
                if value is None:
                    continue
                if port >= facility:  # the box names its components; the records carry the full path
                    value = value.replace(path=".".join(filter(None, (path(self.component), value.path))))
                if port > facility and self.run.lockstep:  # health and metrics, never a log line (wall time)
                    value = _at_tick(value, sent)
                if name == "log" and value.level >= logging.WARNING:  # as a Python component's (component._Log)
                    logging.getLogger("like_keras").log(value.level, "%s: %s", value.path, value.message)
                for sink in self.sinks[name]:
                    sink(value, sent)


def _at_tick(record, tick: float):
    """A native box's health or metrics record stamped at its facility tick, uptime_s shifted with it.
    WHY (CONTRACT §15 A10): under lockstep the box stamps its last step's time (0.98 s at the tick 1.0, at 50 Hz)
    where a Python component is stamped at the tick, so a Python <-> C++ swap shifted every stamp by one period.
    The native process host does the same (cpp/hosts, restamp)."""
    shift = tick - record.header.stamp
    if getattr(record, "mode", None) == "operational":  # the box sends uptime 0 unless operational
        record = record.replace(uptime_s=record.uptime_s + shift)
    return record.replace(header=record.header.replace(stamp=tick))


@functools.cache
def _arrow():
    """The two C structs of CONTRACT §6.3 through ctypes, and the release an exported message carries."""
    import ctypes

    class Array(ctypes.Structure):  # the Arrow C Data Interface's ArrowArray
        _fields_ = [(name, ctypes.c_int64) for name in ("length", "null_count", "offset", "n_buffers", "n_children")]
        _fields_ += [
            (name, ctypes.c_void_p) for name in ("buffers", "children", "dictionary", "release", "private_data")
        ]

    class Place(ctypes.Structure):  # lk_place
        _fields_ = [
            ("hz", ctypes.c_double),
            ("cpus", ctypes.POINTER(ctypes.c_int)),
            ("ncpus", ctypes.c_int),
            ("fifo", ctypes.c_int),
            ("lock_memory", ctypes.c_int),
            ("stepped", ctypes.c_int),
        ]

    alive: dict[int, list] = {}

    @ctypes.CFUNCTYPE(None, ctypes.c_void_p)
    def release(root):
        # WHY here and never on the RT thread: the box hands a consumed message back to a host thread (lk_push,
        # lk_take, lk_step or lk_destroy), and only there does this drop the references that kept its buffers alive.
        words = (ctypes.c_int64 * 10).from_address(root)
        alive.pop(words[9], None)
        words[8] = 0

    caller = ctypes.CFUNCTYPE(None, ctypes.c_void_p)
    return types.SimpleNamespace(
        Array=Array,
        Place=Place,
        alive=alive,
        release=release,
        keys=itertools.count(1),
        release_address=ctypes.cast(release, ctypes.c_void_p).value,
        caller=caller,
    )


def _export(value) -> int:
    """`value` as an Arrow C Data struct array of length 1 (CONTRACT §7.1) whose array buffers ARE its frozen numpy
    arrays (no copy, §6.3); the address of its root, which lk_push moves into the box."""
    import numpy as np

    from like_keras import codec

    cls, nodes = type(value), []
    _one(codec.Node("", "+s", children=codec.schema(cls), message=cls), value, nodes, codec, np)
    buffers = [buffer for node in nodes for buffer in node[2]]
    layout = _layout(cls, nodes, len(buffers))
    # WHY one block for the small buffers (validity, offsets, scalars, strings), and the node table from the type's
    # cached layout with three vector writes (CONTRACT §15 A26): building the table field by field cost more than
    # the walk itself, 50 of 73 us p50 for a 7 x 1000 plan (rack powered, cores 22-23, not the timing tier).
    pointers, small, arrays, parts, end = [0] * len(buffers), [], [], [], 0
    for at, buffer in enumerate(buffers):
        if type(buffer) is np.ndarray:
            if buffer.nbytes:
                arrays.append(buffer)
                pointers[at] = buffer.__array_interface__["data"][0]
        elif buffer:
            small.append(at)
            pointers[at] = end  # a spot in the block, resolved once the block has an address
            pad = -len(buffer) % 8  # 8-byte aligned, as Arrow buffers are
            parts += (buffer, PADDING[pad])
            end += len(buffer) + pad
    held = np.frombuffer(b"".join(parts) or bytes(8), np.uint8)
    pointers = np.array(pointers, np.int64)
    pointers[small] += held.__array_interface__["data"][0]
    words = layout.template.copy()
    base = words.__array_interface__["data"][0]
    words[layout.relative] += base
    words[layout.lengths] = [node[0] for node in nodes]
    words[layout.nulls] = [node[1] for node in nodes]
    words[layout.pointers] = pointers
    arrow = _arrow()
    key = words[9] = next(arrow.keys)  # the root's private_data: what its release drops
    arrow.alive[key] = (words, held, arrays)
    return base


_LAYOUTS: dict[tuple, types.SimpleNamespace] = {}
PADDING = tuple(bytes(size) for size in range(8))


def _layout(cls, nodes: list, buffer_count: int) -> types.SimpleNamespace:
    """A message type's ArrowArray table with every field that never changes filled in: the counts, the release,
    the buffer and child pointers relative to the table's start. WHY per type: a type's nodes have one shape
    whatever its values (a None field still has its node, empty), so only lengths, null counts and buffer
    addresses differ from one message to the next. The key also holds the counts, so a shape never seen is built."""
    import numpy as np

    key = (cls, len(nodes), buffer_count)
    if (layout := _LAYOUTS.get(key)) is not None:
        return layout
    count = len(nodes)
    template = np.zeros(10 * count + buffer_count + sum(len(node[3]) for node in nodes), np.int64)
    relative, buffer_at, kid_at = [], 0, 0
    for index, (_, _, parts, kids) in enumerate(nodes):
        row = template[10 * index : 10 * index + 10]
        row[3:6] = len(parts), len(kids), 80 * count + 8 * buffer_at
        row[8] = _arrow().release_address
        relative.append(10 * index + 5)
        if kids:
            row[6] = 80 * count + 8 * buffer_count + 8 * kid_at
            relative.append(10 * index + 6)
        for kid in kids:
            template[10 * count + buffer_count + kid_at] = 80 * kid
            relative.append(10 * count + buffer_count + kid_at)
            kid_at += 1
        buffer_at += len(parts)
    rows = np.arange(count) * 10
    layout = types.SimpleNamespace(template=template, relative=np.array(relative), lengths=rows, nulls=rows + 1,
                                   pointers=np.arange(10 * count, 10 * count + buffer_count))
    _LAYOUTS[key] = layout
    return layout


_CONSTANT: dict[tuple, tuple] = {}  # (schema node id, which values are None, start) -> that subtree's nodes


def _nodes(node, values: list, nodes: list, codec, np) -> int:
    """codec's layout (its _encode, field for field) as Arrow nodes over the values' own buffers: (length,
    null count, buffers, child indices), depth first. A buffer is bytes, or a numpy array sent as it is."""
    # WHY a cache: a subtree whose values are all None, or empty lists and maps, is the same Arrow nodes every time,
    # yet the walk built them anew for each plan: limits, channels, accelerations and effort are 26 of a 7 x 1000
    # plan's 42 nodes (contract-005 §5; A2 and T2 allow 0.1 ms per push, M2 verifier round 1). The buffers are the
    # same bytes, so the layout is unchanged (kpi/golden, T10).
    if node.children and all(value is None or node.format != "+s" and len(value) == 0 for value in values):
        # WHY the start index in the key: a subtree sits at the same place in every message of its type, so its
        # cached nodes carry their absolute child indices and are appended as they are (CONTRACT §15 A26)
        base = len(nodes)
        key = (id(node), tuple(value is None for value in values), base)
        if (subtree := _CONSTANT.get(key)) is None:
            built: list = []
            _walk(node, values, built, codec, np)
            subtree = _CONSTANT[key] = tuple(
                (
                    length,
                    nulls,
                    tuple(b"" if isinstance(part, np.ndarray) else part for part in parts),
                    tuple(base + kid for kid in kids),
                )
                for length, nulls, parts, kids in built
            )  # an empty numpy buffer and b"" both export as a null pointer
        nodes += subtree
        return base
    return _walk(node, values, nodes, codec, np)


def _one(node, value, nodes: list, codec, np) -> int:
    """_nodes for one value, an exported message: the same nodes, without building a column per field. WHY: the walk
    over columns of one cost 24 of a 7 x 1000 plan's ~50 us export (CONTRACT §15 A26; rack powered, cores 22-23)."""
    kind = node.format
    if node.children and (value is None or kind != "+s" and len(value) == 0) or kind in ("b", "+m"):
        return _nodes(node, [value], nodes, codec, np)  # the cached constant subtrees, and the rare kinds
    index = len(nodes)
    present = value is not None
    entry = (1, 0 if present else 1, [b"" if present else b"\x00"], [])
    nodes.append(entry)
    buffers, kids = entry[2], entry[3]
    if kind in codec.NUMBER:  # struct packs a float's bits as they are: a NaN keeps its payload
        buffers.append(struct.pack("<d" if kind == "g" else "<q", value if present else 0))
    elif kind == "u":
        encoded = (codec.text(node, value) if node.json else value).encode() if present else b""
        buffers += [struct.pack("<2i", 0, len(encoded)), encoded]
    elif kind == "+l":
        item = node.children[0]
        if item.format in codec.NUMBER:  # WHY ascontiguousarray: a frozen C-order array comes back as itself
            data = np.ascontiguousarray(value, codec.NUMBER[item.format]).ravel()
            buffers.append(struct.pack("<2i", 0, len(data)))
            kids.append(len(nodes))
            nodes.append((len(data), 0, [None, data], []))
        else:
            buffers.append(struct.pack("<2i", 0, len(value)))
            kids.append(_nodes(item, list(value), nodes, codec, np))
    else:  # +s
        for child in node.children:
            column = getattr(value, child.name) if present else None if child.nullable else codec._zero(child)
            kids.append(_one(child, column, nodes, codec, np))
    return index


def _walk(node, values: list, nodes: list, codec, np) -> int:
    index = len(nodes)
    entry = (len(values), sum(value is None for value in values), [codec._validity(values)], [])
    nodes.append(entry)
    kind, buffers, kids = node.format, entry[2], entry[3]
    if kind in codec.NUMBER:  # struct packs a float's bits as they are: a NaN keeps its payload
        buffers.append(
            struct.pack(
                f"<{len(values)}{'d' if kind == 'g' else 'q'}", *(0 if value is None else value for value in values)
            )
        )
    elif kind == "b":
        buffers.append(np.packbits(np.array([bool(value) for value in values]), bitorder="little").tobytes())
    elif kind == "u":
        texts = [codec.text(node, value) if node.json and value is not None else value for value in values]
        encoded = [b"" if value is None else value.encode() for value in texts]
        buffers += [codec._offsets(map(len, encoded)), b"".join(encoded)]
    elif kind == "+l":
        item, rows = node.children[0], [() if value is None else value for value in values]
        if item.format in codec.NUMBER:  # WHY ascontiguousarray: a frozen C-order array comes back as itself
            arrays = [np.ascontiguousarray(row, codec.NUMBER[item.format]).ravel() for row in rows]
            buffers.append(codec._offsets(map(len, arrays)))
            data = arrays[0] if len(arrays) == 1 else np.concatenate([np.empty(0, codec.NUMBER[item.format]), *arrays])
            kids.append(len(nodes))
            nodes.append((len(data), 0, [None, data], []))
        else:
            buffers.append(codec._offsets(map(len, rows)))
            kids.append(_nodes(item, [element for row in rows for element in row], nodes, codec, np))
    elif kind == "+s":
        for child in node.children:
            column = [
                getattr(value, child.name) if value is not None else None if child.nullable else codec._zero(child)
                for value in values
            ]
            kids.append(_nodes(child, column, nodes, codec, np))
    elif kind == "+m":
        rows = [list(value.items()) if value is not None else [] for value in values]
        buffers.append(codec._offsets(map(len, rows)))
        pairs = [pair for row in rows for pair in row]
        key, item = node.children[0].children
        kids.append(len(nodes))
        entries = (len(pairs), 0, [None], [])
        nodes.append(entries)
        entries[3].extend(
            (
                _nodes(key, [name for name, _ in pairs], nodes, codec, np),
                _nodes(item, [element for _, element in pairs], nodes, codec, np),
            )
        )
    return index


def _import(root_at: int, cls, keep: bool = True):
    """The message lk_take moved to `root_at`, copied out (a per-joint message is small) and released at once."""
    import ctypes

    from like_keras import codec

    arrow = _arrow()
    root = arrow.Array.from_address(root_at)
    try:
        if not keep:
            return None
        parts: list[bytes] = []
        node = codec.Node("", "+s", children=codec.schema(cls), message=cls)
        _parts(node, root, parts, arrow, ctypes)
        return codec._decode(node, root.length, iter(parts))[0]
    finally:
        if root.release:
            arrow.caller(root.release)(root_at)


def _parts(node, array, parts: list, arrow, ctypes) -> None:
    """The array's buffers, depth first, each its exact size, in the order codec._decode reads an LKF frame."""
    length, buffers = array.length, (ctypes.c_void_p * array.n_buffers).from_address(array.buffers)
    if array.offset:
        raise ValueError("an Arrow array with an offset: the box's encoder never writes one")

    def read(at: int, size: int) -> bytes:
        return ctypes.string_at(buffers[at], size) if size and buffers[at] else b""

    parts.append(read(0, (length + 7) // 8) if array.null_count else b"")
    kind = node.format
    if kind in ("g", "l"):
        parts.append(read(1, 8 * length))
    elif kind == "b":
        parts.append(read(1, (length + 7) // 8))
    elif kind == "u":
        offsets = read(1, 4 * (length + 1))
        parts += [offsets, read(2, int.from_bytes(offsets[-4:], "little", signed=True))]
    elif kind in ("+l", "+m"):
        parts.append(read(1, 4 * (length + 1)))
    children = (ctypes.c_void_p * array.n_children).from_address(array.children) if array.n_children else ()
    for child, child_address in zip(node.children, children, strict=True):
        _parts(child, arrow.Array.from_address(child_address), parts, arrow, ctypes)


class Run:
    """A started deployment in this process."""

    def __init__(self, plan) -> None:
        self.plan, self.lockstep, self.stopped = plan, not plan.realtime, False
        self.stopping, self.threads, self.server = threading.Event(), [], None
        self.heap: list = []
        self.slots: dict[tuple[int, str], Latest | Queue] = {}  # (leaf, input) -> the one slot it reads
        self.sequence = itertools.count()
        self.epoch0 = self.mono0 = 0.0
        plan.run = self  # a live change during a lockstep start() reaches this run before start() returns it (A56)
        self.wires: dict[tuple, tuple] = {}  # (src, src port, dst, dst port) -> (writer, its sink): what to undo
        self.pending: list = []  # live changes asked inside a step, applied after it (A56)
        self.clock = 0.0  # lockstep: the logical time of the step being run
        self.facility_lock, self.facility_owner = threading.Lock(), None
        self.lifecycle = getattr(plan, "lifecycle", None)  # A88: the deployment's, told when a forward raises (bond)
        self.boxes = {
            id(leaf): Box(leaf) for group in plan.groups if group.language == "python" for leaf in group.order
        }
        for box in self.boxes.values():
            box.state.reset()
        self.groups = [
            (Group if placed.language == "python" else NativeGroup)(self, placed, index)
            for index, placed in enumerate(plan.groups)
        ]
        group_of = {
            id(leaf): group for group, placed in zip(self.groups, plan.groups, strict=True) for leaf in placed.order
        }
        self.natives = {id(group.component): group for group in self.groups if isinstance(group, NativeGroup)}
        for group, placed in zip(self.groups, plan.groups, strict=True):
            group.key = placed.key
        self._gone: dict[int, Box] = {}  # boxes a live change took out, deactivated after the switch
        self.warm: dict[int, Box] = {}  # replaced boxes kept activated, unwired and unstepped, for a rollback (A67)
        for edge in plan.graph.edges:
            self._connect(edge, group_of[id(edge.src)], group_of[id(edge.dst)])
        self.inputs = {
            name: [self._slot(ref.owner, ref.name, group_of[id(ref.owner)], None) for ref in refs]
            for name, refs in plan.graph.exposed_in.items()
        }  # what an attach client writes
        self.outputs = {}  # what an attach client reads: the newest value of each exposed Out
        for name, ref in plan.graph.exposed_out.items():
            self.outputs[name] = Latest()
            self.subscribe(ref.owner, ref.name, self.outputs[name].write)
        from like_keras.record import Recorder

        self.recorders = []
        for file, channels in plan.recordings:
            self.recorders.append(file if hasattr(file, "channel") else Recorder(file))  # a DataRecorder: itself
            for leaf, port, topic in channels:
                kind = message_type(type(leaf)._lk_ports[port].type)
                self.subscribe(leaf, port, self.recorders[-1].channel(topic, kind))
        for box in self.boxes.values():
            box.state.sinks = box.sinks  # where Component.send delivers: the same lists the step's outputs go to

    def subscribe(self, leaf, port: str, sink) -> None:
        """`sink(value, sent)` gets every value `leaf` sends on `port`, by forward or by `send` (a native box's log,
        health and metrics included), on the thread that sends it; it must hand the value over and return, never block.
        WHY one seam (CONTRACT §15 A11): attach, `lk top` and a transport backend's Python host subscribe here, so
        a rework of the boxes (M4) keeps them working."""
        box = self._box(leaf)
        box.sinks[port].append(sink)

    def _box(self, leaf) -> Box | NativeGroup:
        """Where a leaf's outputs go: its Box, or for a native .so its group (`sinks` by port either way)."""
        return self.boxes[id(leaf)] if id(leaf) in self.boxes else self.natives[id(leaf)]

    def _slot(self, leaf, name: str, consumer, producer):
        """The slot an input reads: latest or queue(n); strict (sent < now) unless written earlier in this step. A
        native box keeps its own slots (CONTRACT §5.1): its input is a push through the C ABI."""
        if id(leaf) in self.natives:
            write = self.natives[id(leaf)].receive(name)
            return types.SimpleNamespace(write=write, push=write)
        box, port = self._box(leaf), type(leaf)._lk_ports[name]
        same = consumer is producer
        wake = None if same or consumer.hz is not None else consumer.notify
        strict = not same and consumer.hz is not None if port.queue else port.lagged or not same
        if (slot := self.slots.get((id(leaf), name))) is not None:
            # WHY one slot for several writers: only a System's fanned-in port (CONTRACT §15 A21) and batch_wire fan in, and a box
            # reads one slot per input. Strict if any writer is in another group; woken if any writer can wake it.
            for entries in (box.queues, box.latest):
                entries[:] = [(*entry[:2], entry[2] or strict, *entry[3:]) if entry[0] == name else entry
                              for entry in entries]
            if port.queue and slot.wake is None:
                slot.wake = wake
            return slot
        if port.queue:
            slot = Queue(port.queue, self.lockstep, wake)
            box.queues.append((name, slot, strict))
        else:
            slot = Latest()
            box.latest.append((name, slot, strict, port.stale))
            if port.fresh:
                box.fresh[name] = 0
        self.slots[(id(leaf), name)] = slot
        return slot

    def _connect(self, edge, producer, consumer) -> None:
        slot = self._slot(edge.dst, edge.dst_port, consumer, producer)
        writer = self._box(edge.src)
        sink = slot.push if isinstance(slot, Queue) else slot.write
        writer.sinks[edge.src_port].append(sink)
        self.wires[(id(edge.src), edge.src_port, id(edge.dst), edge.dst_port)] = (writer, sink)
        if consumer is producer and not type(edge.dst)._lk_ports[edge.dst_port].lagged:
            self._box(edge.dst).upstream.append(writer)

    # ------------------------------------------------------------ running

    def start(self, until: float | None) -> None:
        self.epoch0, self.mono0 = (0.0, 0.0) if self.lockstep else (time.time(), time.monotonic())
        # A88 (Nav2's order): configure every component, across groups in derived order, before any activate. A
        # configure raising: the ones configured so far are cleaned up in reverse, nothing is activated, start raises
        configured = []
        try:
            for group in self.groups:
                for box in group.boxes if isinstance(group, Group) else ():
                    try:
                        _configure(box)
                    except Exception as error:
                        error.add_note(f"raised by {path(box.component)}.configure(): nothing was activated "
                                       "(CONTRACT §15 A88)")
                        raise
                    configured.append(box)
        except BaseException:
            for box in reversed(configured):
                _cleanup(box)
            self._close()
            raise
        activated = []
        try:
            for group in self.groups:  # §5.7: activate every group's components before any first step
                group.activate(self.epoch0)
                activated.append(group)
        except BaseException:
            for group in reversed(activated):
                group.deactivate()
            for box in reversed(configured):  # A88: what configure opened is released too
                if box.state.lifecycle == "inactive":
                    _cleanup(box)
            self._close()
            raise
        if self.lockstep:
            self._lockstep(until)
            return
        attach = sys.modules.get("like_keras.attach")  # the attach socket, when its module is installed (§9.3)
        if attach is not None and (self.inputs or self.outputs):
            self.server = attach.serve(self)
        workers = [*(group.loop for group in self.groups), self._facilities]
        for index, target in enumerate(workers):
            self.threads.append(
                threading.Thread(target=target, name=f"lk-{path(self.plan.system)}-{index}", daemon=True)
            )
            self.threads[-1].start()
        if until is not None:
            self.stopping.wait(until)

    def _lockstep(self, until: float) -> None:
        """One logical clock (§5.5): tick i of an hz group at i / hz, ticks at equal times in place() order, a
        rate-less group at the send time of each message that reaches it, after every tick at that time."""
        heap = self.heap
        for group in self.groups:
            if group.hz:
                heapq.heappush(heap, (0.0, 0, group.index, group.index, 0))
        heapq.heappush(heap, (0.0, -1, 0, 0, 0))  # the facilities, once a logical second
        while heap and heap[0][0] < until:
            now, kind, _, index, tick = heapq.heappop(heap)
            self.clock = now
            if kind < 0:
                self._publish(now)
                heapq.heappush(heap, (float(tick + 1), -1, 0, 0, tick + 1))
                continue
            group = self.groups[index]
            if not group.dead:
                group.step(now)
            if kind == 0 and not group.dead:
                heapq.heappush(heap, ((tick + 1) / group.hz, 0, index, index, tick + 1))

    def _facilities(self) -> None:
        # WHY a native box's log every 0.1 s: a Python component's line reaches its readers at once, a native box's
        # only when this thread (the one that drains its facility ports) takes it; once a second left a reader a line
        # short of a Python twin's, and the last second's for good once the readers stopped (fix round 1, item 3)
        tenth = 0
        while not self.stopping.wait(max(0.0, self.mono0 + tenth / 10 - time.monotonic())):
            if tenth % 10 == 0:
                self._publish(self.epoch0 + tenth // 10)
            else:
                for native in self.natives.values():
                    native.publish(self.epoch0 + tenth / 10, log_only=True)
            tenth += 1

    def _publish(self, now: float) -> None:
        """health and metrics of every component, once a second (CONTRACT §8); the recordings written out. Held
        apart from a live change, which adds and removes boxes (CONTRACT §15 A56)."""
        with self.facility_lock:
            self.facility_owner = threading.get_ident()
            try:
                self._publish_all(now)
            finally:
                self.facility_owner = None

    def _publish_all(self, now: float) -> None:
        for box in list(self.boxes.values()):
            state = box.state
            durations, state.durations = state.durations, []
            lateness, state.period_errors = state.period_errors, []
            stale, state.stale = state.stale, set()
            warning, state.warning = state.warning, None
            logged, state.logged_error = state.logged_error, None
            overrun, state.overruns_reported = state.overruns - state.overruns_reported, state.overruns
            if type(box.component).runtime_report is not Component.runtime_report:
                report = self._report(box, now, durations, lateness, stale, overrun, warning, logged)
                _hear(box, "runtime_report", report, now)
        for native in self.natives.values():
            native.publish(now)
        for recorder in self.recorders:
            recorder.flush()

    def _report(self, box: Box, now: float, durations: list[float], lateness: list[float], stale: set[str],
                overrun: int, warning: str | None, logged: str | None) -> RuntimeReport:
        """What the runtime saw of one Python component this period (CONTRACT §15 A75): the numbers the metrics
        facility published until A75, and the conditions its health rule read, for the component's domain to use."""
        state = box.state
        numbers = {
            "steps": state.steps,
            "step_p50_s": _percentile(durations, 50),
            "step_p99_s": _percentile(durations, 99),
            "step_max_s": max(durations, default=math.nan),
            "period_error_p99_s": _percentile(lateness, 99),
            "overruns": state.overruns,
        }
        numbers |= {f"input_age_s.{name}": state.ages.get(name, math.nan) for name, *_ in box.latest}
        numbers |= {f"drops.{name}": slot.drops for name, slot, _ in box.queues}
        numbers |= state.custom
        return RuntimeReport(
            path=path(box.component), now=now, mode=state.mode,
            uptime_s=now - state.started if state.mode != "initialization" else 0.0,
            numbers={name: float(value) for name, value in numbers.items()}, stale_inputs=tuple(sorted(stale)),
            overruns=overrun, warning=warning, logged_error=logged, error=state.error, lifecycle=state.lifecycle)

    # ------------------------------------------------------------ live changes (CONTRACT §15 A56)

    def stepping_here(self) -> bool:
        """True on a thread inside a step of this run (or its facility round): a change asked there waits for it."""
        me = threading.get_ident()
        return self.facility_owner == me or any(getattr(group, "owner", None) == me for group in self.groups)

    def change(self, fn, plan=None, added=(), removed=(), replaced=(), read: bool = False, keep=()):
        """The live seam (like_keras.backends): make `added` (activate them while the old graph runs), then with
        every group between two steps call `fn` and move the running graph to `plan`, keeping each replaced
        component's slots and readers for its replacement; then break `removed` (deactivate). Returns fn's result.
        Asked from inside a step, `fn` alone runs right after that step (`read=True`: at once, on this thread).
        A67: a leaf of `removed` in `keep` stays activated, unwired and unstepped (warm) until `release(leaf)`; a
        warm leaf in `added` comes back as it is, never activated twice; a replacement that already runs (a
        promoted shadow) takes the old one's slots and readers, its own input wires giving way."""
        if self.stepping_here():
            if read:
                return fn()
            if plan is not None:
                raise RuntimeError("a live graph change from inside a step: make it from another thread")
            self.pending.append(fn)
            return None
        if self.stopped:
            return fn()
        boxes, rewarm = {}, {}
        if plan is not None:
            hz = {id(leaf): placed.hz for placed in plan.groups for leaf in placed.leaves}
            try:
                for leaf in added:  # make: before the switch, while the old graph still runs
                    if id(leaf) in self.warm:  # a rollback: already made and activated
                        boxes[id(leaf)] = rewarm[id(leaf)] = self.warm.pop(id(leaf))
                        continue
                    box = boxes[id(leaf)] = Box(leaf)
                    box.state.reset()
                    box.state.period = 1.0 / hz[id(leaf)] if hz.get(id(leaf)) else 0.0
                    _configure(box)  # A88: a joining component is configured, then activated, as at start
                    leaf.activate()
                    box.state.mode, box.state.started, box.state.lifecycle = "operational", self._now(), "active"
            except BaseException as error:
                self._unmake(boxes, rewarm)
                error.add_note("raised by a component's activate() in a live change: nothing was switched")
                raise
        started = []
        with self._paused():
            try:
                result = fn()
            except BaseException:
                self._unmake(boxes, rewarm)
                raise
            if plan is not None:
                started = self._rewire(plan, boxes, replaced)
        kept = {id(leaf) for leaf in keep}
        for leaf in removed:  # break: after the switch
            box = self._gone.pop(id(leaf), None)
            if box is not None and id(leaf) in kept:
                self.warm[id(leaf)] = box
            elif box is not None:
                _deactivate(box)
                _finalize(box)  # A88: it leaves the deployment
        for group in started:
            self.threads.append(threading.Thread(target=group.loop, name=f"lk-{path(plan.system)}-{group.index}",
                                                 daemon=True))
            self.threads[-1].start()
        return result

    def restart(self, leaf, fn):
        """Run `fn` (a restart-tier Config change: deactivate, the new Config, activate) holding only the lock of the
        group that steps `leaf` (CONTRACT §15 A80): that group, `leaf` and its group-mates, waits between two steps;
        every other group keeps stepping. Not running, or not in a Python group: at the boundary of every group."""
        group = next((group for group in self.groups if isinstance(group, Group) and not group.dead
                      and any(box.component is leaf for box in group.boxes)), None)
        if self.stopped or group is None:
            return self.change(fn)
        with group.lock:
            return fn()

    def release(self, leaf) -> None:
        """Deactivate a warm leaf (kept by `change(..., keep=)`); nothing when it is not warm (any more)."""
        box = self.warm.pop(id(leaf), None)
        if box is not None:
            _deactivate(box)
            _finalize(box)

    # ------------------------------------------------------------ the managed lifecycle (CONTRACT §15 A88)

    def transition(self, leaf, transition: str) -> str:
        """The lifecycle seam (like_keras.managed): one transition of one Python leaf, holding only its group's lock
        (A80's `restart` scope), so every other group keeps stepping. Returns the new state. Asked from inside a step
        it lands at that step's boundary (under lockstep: before the next step) and returns the state it will reach.
        WHY through restart's lock: an inactive box must never be mid-forward when its deactivate runs."""
        from like_keras.managed import TARGET, LifecycleRefused, check

        name = path(leaf)
        box = self.boxes.get(id(leaf))
        if box is None:
            if id(leaf) in self.natives:
                raise LifecycleRefused(f"{name}: {transition} refused: a native box (C ABI v1) has no per-component "
                                       "lifecycle seam; it is activated and deactivated with its deployment "
                                       "(CONTRACT §15 A88, still open: C ABI v2 hooks)")
            raise LifecycleRefused(f"{name}: {transition} refused: it is not in this running deployment")
        check(name, box.state.lifecycle, transition)
        if self.stopped:
            raise LifecycleRefused(f"{name}: {transition} refused: the deployment is stopping")
        group = next((group for group in self.groups if isinstance(group, Group)
                      and any(other is box for other in group.boxes)), None)
        if group is None or group.dead:
            raise LifecycleRefused(f"{name}: {transition} refused: its group stopped when a forward raised "
                                   "(CONTRACT §5.7) and steps nothing again in this run. Fix: stop() and start() the "
                                   "deployment, or give the component that raised an on_error hook")
        if self.stepping_here():
            self.pending.append(functools.partial(self._transition_later, box, transition))
            return TARGET[transition]
        return self.restart(leaf, functools.partial(self._transition, box, transition))

    def _transition_later(self, box: Box, transition: str) -> None:
        from like_keras.managed import LifecycleRefused

        try:
            self._transition(box, transition)
        except LifecycleRefused as refused:  # asked inside a step: nobody is waiting for the refusal, so it is logged
            box.component.log.error("lifecycle %s at the step boundary refused: %s", transition, refused)

    def _transition(self, box: Box, transition: str) -> str:
        """Run one transition's hooks (called with the box's group between two steps). A configure or activate that
        raises leaves the state as it was (ROS FAILURE: an activate that raised is not deactivated), chained."""
        from like_keras.managed import LifecycleRefused, check

        state, component, name = box.state, box.component, path(box.component)
        check(name, state.lifecycle, transition)  # again: another transition may have landed since it was asked
        if transition in ("configure", "activate"):
            try:
                if transition == "configure":
                    _configure(box)
                else:
                    component.activate()
            except Exception as error:
                raise LifecycleRefused(f"{name}: {transition}() raised {type(error).__name__}: {error}; it stays "
                                       f"{state.lifecycle}") from error
            if transition == "configure":
                state.mode, state.error = "maintenance", None  # a fresh start: the old error is not its any more
            else:
                state.mode, state.started, state.lifecycle = "operational", self._now(), "active"
        elif transition == "deactivate":
            _deactivate(box)
            state.mode = "maintenance"  # DroneCAN's word: not doing its job, on purpose
        elif transition == "cleanup":
            _cleanup(box)
            state.mode = "maintenance"
        else:
            _finalize(box)
        return state.lifecycle

    def errored(self, box: Box) -> None:
        """A forward raised and `box` left active (A88): the deployment's managers hear it (a bond pauses the rest)."""
        if self.lifecycle is None:
            return
        try:
            self.lifecycle._errored(box.component)
        except Exception as error:  # noqa: BLE001  the runtime's thread: never let a manager stop it
            logging.getLogger("like_keras").error("lifecycle after %s raised: %s", path(box.component), error,
                                                  exc_info=error)

    def _unmake(self, boxes: dict, rewarm: dict) -> None:
        """A refused change: what it activated is deactivated, what it took from the warm boxes goes back warm."""
        for key, box in boxes.items():
            if key in rewarm:
                self.warm[key] = box
            else:
                _deactivate(box)
                if box.state.lifecycle == "inactive":
                    _cleanup(box)

    def drain(self) -> None:
        """Apply the changes asked inside a step, now that it is over: at one boundary of every group."""
        if not self.pending or self.stepping_here():
            return
        with self._paused():
            pending, self.pending = self.pending, []
            for fn in pending:
                fn()

    def _now(self) -> float:
        return self.clock if self.lockstep else self.epoch0 + time.monotonic() - self.mono0

    def _paused(self):
        """Every Python group between two steps, and no facility round: the boundary a live change lands at.
        WHY in index order: two changes at once then take the locks in one order, never deadlocking."""
        run = self

        class Paused:
            def __enter__(self):
                self.locks = [group.lock for group in run.groups if isinstance(group, Group)] + [run.facility_lock]
                for lock in self.locks:
                    lock.acquire()

            def __exit__(self, *_):
                for lock in reversed(self.locks):
                    lock.release()

        return Paused()

    def _rewire(self, plan, made: dict, replaced) -> list:
        """Move the running graph to `plan` (called paused). A replacement takes over the old box's slots (latest
        values and queued messages stay) and its readers (edges, attach, recordings, facility subscribers): make
        before break, nothing dropped. Returns the groups that need a thread."""
        self._gone = {}
        for old, new in replaced:
            old_box = self.boxes.pop(id(old))
            new_box, writes = (made.pop(id(new)), {}) if id(new) in made else self._takes_over(new)
            new_box.queues, new_box.latest, new_box.fresh = old_box.queues, old_box.latest, old_box.fresh
            for port, sinks in old_box.sinks.items():
                new_box.sinks[port] = sinks + writes[port] if port in writes else sinks
            self.slots = {(id(new) if leaf == id(old) else leaf, name): slot
                          for (leaf, name), slot in self.slots.items()}
            self.wires = {
                (id(new) if src == id(old) else src, src_port, id(new) if dst == id(old) else dst, dst_port):
                    (new_box if writer is old_box else writer, sink)
                for (src, src_port, dst, dst_port), (writer, sink) in self.wires.items()
            }
            for group in self.groups:
                if isinstance(group, Group):
                    group.boxes = [new_box if box is old_box else box for box in group.boxes]
            self.boxes[id(new)] = new_box
            self._gone[id(old)] = old_box
        self.boxes.update(made)
        for sink, channels in plan.recordings:  # A67: the data recorder records a joining component (a shadow) too
            if hasattr(sink, "channel") and any(sink is recorder for recorder in self.recorders):
                for leaf, port, topic in channels:
                    if id(leaf) in made:
                        self.subscribe(leaf, port, sink.channel(topic, message_type(type(leaf)._lk_ports[port].type)))
        group_of_leaf = {id(leaf): placed for placed in plan.groups for leaf in placed.leaves}
        runtime = {group.key: group for group in self.groups if not getattr(group, "dead", False)}
        started = []
        for placed in plan.groups:  # groups first: a new edge's slot reads its consumer's group
            group = runtime.get(placed.key)
            if group is None:
                group = Group(self, placed, len(self.groups))
                if placed.hz:
                    now = self._now()
                    group.first_tick = math.floor((now - self.epoch0) * placed.hz) + 1
                    if self.lockstep:
                        heapq.heappush(self.heap, (group.first_tick / placed.hz, 0, group.index, group.index,
                                                   group.first_tick))
                self.groups.append(group)
                started.append(group)
                runtime[placed.key] = group
            elif isinstance(group, Group):
                group.boxes = [self.boxes[id(leaf)] for leaf in placed.order]
        keys = {placed.key for placed in plan.groups}
        for group in list(runtime.values()):
            if group.key not in keys and isinstance(group, Group):  # its last component left: its thread ends
                group.dead, group.boxes = True, []
                group.wake.set()
        group_by_key = {group.key: group for group in self.groups if not getattr(group, "dead", False)}
        new_edges = {(id(edge.src), edge.src_port, id(edge.dst), edge.dst_port): edge for edge in plan.graph.edges}
        for key in [key for key in self.wires if key not in new_edges]:
            writer, sink = self.wires.pop(key)
            writer.sinks[key[1]].remove(sink)
            dst, port = key[2], key[3]
            if not any(other[2:] == key[2:] for other in self.wires) and (dst, port) in self.slots:
                slot = self.slots.pop((dst, port))
                box = self.boxes.get(dst) or self._gone.get(dst)
                if box is not None:
                    box.queues[:] = [entry for entry in box.queues if entry[1] is not slot]
                    box.latest[:] = [entry for entry in box.latest if entry[1] is not slot]
                    box.fresh.pop(port, None)
        for key, edge in new_edges.items():
            if key not in self.wires:
                producer = group_by_key[group_of_leaf[id(edge.src)].key]
                consumer = group_by_key[group_of_leaf[id(edge.dst)].key]
                self._connect(edge, producer, consumer)
        leaves = {id(leaf) for leaf in plan.graph.leaves}
        for key in [key for key in self.boxes if key not in leaves]:
            self._gone[key] = self.boxes.pop(key)
        for box in self.boxes.values():  # same-group writers, as _connect derives them, for the new graph
            box.upstream = []
            box.state.sinks = box.sinks
        for edge in plan.graph.edges:
            same = group_of_leaf[id(edge.src)].key == group_of_leaf[id(edge.dst)].key
            if same and id(edge.dst) in self.boxes and not type(edge.dst)._lk_ports[edge.dst_port].lagged:
                self.boxes[id(edge.dst)].upstream.append(self._box(edge.src))
        self.plan = plan
        return [] if self.lockstep else started

    def _takes_over(self, new) -> tuple[Box, dict[str, list]]:
        """A running component (a promoted shadow) about to take a replaced one's place: its own input wires and
        slots go (the old one's replace them), its subscriptions end (the recorder's shadow topic: from now on it
        is recorded under the old one's name), the edges it writes stay. Returns its box and those edges' sinks."""
        box = self.boxes.pop(id(new))
        writes: dict[str, list] = {}
        for key in [key for key in self.wires if id(new) in (key[0], key[2])]:
            writer, sink = self.wires[key]
            if key[2] == id(new):
                del self.wires[key]
                writer.sinks[key[1]].remove(sink)
                self.slots.pop((id(new), key[3]), None)
            else:
                writes.setdefault(key[1], []).append(sink)
        return box, writes

    def stop(self) -> None:
        if self.stopped:
            return
        self.stopped = True
        self.stopping.set()
        for group in self.groups:
            group.wake.set()
        for thread in self.threads:
            for _ in range(1000):  # WHY: a signal (§15 A18) can unwind start() inside Thread.start(), whose thread then
                try:  # starts a moment later or never, and join() refuses one that has not started yet
                    thread.join()
                    break
                except RuntimeError:
                    time.sleep(0.001)
        if self.server is not None:
            self.server.close()
        if not self.lockstep:
            # WHY: a rate-less group steps on every message that reached it before the stop, as it would have a moment
            # later. In a reader process of a transport backend the stop follows right behind a native node's last
            # records, before its group has woken for them (fix round 1 after the first consumer, item 2).
            now = self.epoch0 + time.monotonic() - self.mono0
            for group in self.groups:
                while isinstance(group, Group) and group.hz is None and not group.dead and group.step(now):
                    pass
        for group in reversed(self.groups):
            group.deactivate()
        warm = [self.warm.pop(leaf) for leaf in list(self.warm)]
        for box in warm:  # A67: a warm leaf is deactivated with the run, after the ones that ran
            _deactivate(box)
        # A88 (Nav2's order): then every configured one is finalized, in reverse: shutdown, else cleanup. Never twice:
        # one finalized at runtime gets nothing here
        for group in reversed(self.groups):
            if isinstance(group, Group):
                for box in reversed(group.boxes):
                    _finalize(box)
            else:
                group.component._lk.lifecycle = "finalized"
        for box in warm:
            _finalize(box)
        self._close()

    def _close(self) -> None:
        for box in self.boxes.values():
            box.state.sinks = {}
        for recorder in self.recorders:
            recorder.close()


def _hear(box: Box, hook: str, value, now: float) -> None:
    """Call one of the component's runtime hooks (CONTRACT §15 A75); what it `send`s goes out at `now`. A hook that
    raises is logged, never allowed to stop the run (it is the domain's code, on the runtime's thread)."""
    _hook.at = now
    try:
        getattr(box.component, hook)(value)
    except Exception as error:
        logging.getLogger("like_keras").error("%s.%s raised: %s", path(box.component), hook, error, exc_info=error)
    finally:
        _hook.at = None


def _percentile(values: list[float], percent: float) -> float:
    if not values:
        return math.nan
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(len(ordered) * percent / 100))]
