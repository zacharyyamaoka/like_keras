"""Deployment: where components run (CONTRACT §4.4, §15 A64). A component's address is a computer, a process and a
thread: each `place()` call is one thread (calls naming the same `thread=` share it), each distinct `process` one OS
process (every one a thread of this one under `one_process=True`, the inproc backend); the transport carries what
crosses between processes.

`describe()` and `start()` run every check of §4.3 first and raise one ValueError listing every failure (the texts
are system.PROBLEMS), then `describe()` returns the plan as JSON-ready data: the device datasheet.
"""

from __future__ import annotations

import copy
import dataclasses
import hashlib
import importlib
import json
import math
import os
import pkgutil
import re
import signal
import sys
import threading
import time
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from types import ModuleType
from typing import Any, Self

from like_keras import backends, implementations, slot
from like_keras.backends import LiveChangeUnsupported, inproc
from like_keras.component import (
    ABI,
    LIFECYCLE_HOOKS,
    Component,
    ComponentState,
    In,
    Migration,
    Out,
    PortRef,
    _Log,
    as_ref,
    is_message,
    message_type,
    migrate_state,
    native,
    path,
    site,
    type_name,
)
from like_keras.config import marked as config_marked
from like_keras.managed import Lifecycle
from like_keras.config import tiers as config_tiers
from like_keras.slot import Robot, Slot
from like_keras.system import (
    _ORDER,
    Binding,
    Edge,
    Graph,
    System,
    _check_types,
    graph,
    leaves_of,
    out_leaves,
    port_of,
    problem,
)

VERSION = "0.1.0"
# WHY 22: on this machine a shared transport daemon runs there and has stalled for up to 4 s (CONTRACT §4.3 check 4).
RESERVED_CPUS = [22]


@dataclass
class Group:
    """One thread running its components in the derived order (CONTRACT §5.1, §5.3): one place() call, or every
    call naming the same `thread=` (A64)."""

    leaves: list[Component]
    process: str = "main"
    host: str | None = None  # the computer (A64: `computer=` on place(); `host=` is its old word)
    hz: float | None = None
    cpus: list[int] | None = None
    fifo: int | None = None
    at: str = ""
    order: list[Component] = field(default_factory=list)
    language: str = "python"
    key: int = 0  # which place() call made it (its index): a live change keeps a running group by this key (A56)
    # WHY last, with a default: a transport's host process builds a Group positionally from its plan (its host.py)
    thread: str = ""  # its name (A64): given as place(thread=...), else made up by _thread_names


@dataclass
class Plan:
    """What a backend runs: the checked groups and edges, the recordings, and the datasheet describe() returns."""

    system: System
    groups: list[Group]
    graph: Graph
    crossing: dict[Edge, str | None]  # None (same group), "group", "process" or "language"
    recordings: list[tuple[str, list[tuple[Component, str, str]]]]  # file -> (leaf, Out port, MCAP topic)
    realtime: bool
    datasheet: dict[str, Any] = field(default_factory=dict)
    shipped: tuple[str, ...] = ()  # A70: files (absolute paths) every other computer of the plan is sent with the code
    run: Any = None  # set by a backend whose run steps here, as it is made: a live change made during a lockstep
    # start() (from a callback, or another thread) reaches the run before start() returns it (CONTRACT §15 A56)
    lifecycle: Any = None  # A88: the deployment's `lifecycle`, so a run reports errors to its managers (bond)


# WHY declared ports only (Zach, 2026-11-29, revising his "closed" call the same day): "a deployment is yes another
# system. its a type of system ... A fleet is also a system", with "explicit wires to the deployment" back to the
# company "so that like now you can run daignistics on thoose"; and later that day: "a deployment actually is just as
# much a system as everything else. it also has ad hoc connections but we 100% need the ports as well". Target: a
# Deployment is a System whose ONLY outside ports are declared ones (operator user_request/user_response, uplink of
# Dx/logs/episodes, downlink of updates). Connections onto a declared port can be made at runtime (many users on the
# one operator port); adding a port at runtime is not allowed, and ad-hoc sessions (a browser user) enter through a
# sensor inside (`dep.live.connect`, A56). Replacing the system still means a new Deployment. `Deployment.ports` lists
# them so a fleet can read the shape; since A58 they are also real ports of the Deployment, which is a System (the WHY
# at `class Deployment`). The fleet design is like_keras reports/fleet-architecture-2026-11-29.html.
@dataclass(frozen=True)
class DeclaredPort:
    """One declared outside port of a Deployment (A57): its name, "in" or "out" (seen from the deployment), the link it
    belongs to (operator / uplink / downlink), what it carries, and its robot_msgs type name (None: no message type yet)."""

    name: str
    direction: str
    link: str
    carries: str
    type: str | None = None


DEPLOYMENT_PORTS = (
    DeclaredPort("user_request", "in", "operator", "what an operator asks the deployment", "interaction/UserRequest"),
    DeclaredPort("user_response", "out", "operator", "what the deployment answers", "interaction/UserResponse"),
    DeclaredPort("diagnostics", "out", "uplink", "health and diagnostics, to the company", "std/DiagnosticRecord"),
    DeclaredPort("logs", "out", "uplink", "log records, to the company", "std/LogRecord"),
    DeclaredPort("episodes", "out", "uplink", "recorded episodes (runs) for training and review"),
    DeclaredPort("updates", "in", "downlink", "software / config updates from the company (A56's tiers)"),
)


# WHY no backing table any more (CONTRACT §15 A75): diagnostics and logs used to default to the System's health and log
# facility ports. A declared port is now backed by the System's port of the same name, exposed or fanned in from every
# component inside that has one (A21): a robot's `diagnostics` (robot_components.RobotComponent) backs the uplink's.


# WHY a System (A58; Zach, 2026-11-29): "a deployment actually is just as much a system as everything else. it also
# has ad hoc connections but we 100% need the ports as well", and "a deployment is yes another system. its a type of
# system ... A fleet is also a system". So `dep.updates`, `dep.diagnostics`, ... are ports like any component's: each
# declared port is the System inside's exposed port of that name (diagnostics and logs default to its health and log),
# and a declared port it does not back is still a port, with nothing inside behind it. Components outside the robot
# (the company's uplink, an operator) are children of the Deployment, not of the System it deploys, and are wired to
# these ports with `dep.live` (`live.add(..., into=dep)`, `live.connect(out, dep.updates)`), running or not. Until
# A60 the System inside was not re-parented (now it is the robot slot's child, below). NOT a port and not in
# the constructor: the scenario ("Scenario shouldn't be apart of deployment"): `dep.reset(scenario)`, sim-only (A55).
#
# WHY slots (A60; Zach, 2026-11-30): "yes a deployment should 100% be a like_keras system... Basically everything now in
# this stack is almost like a system... so you can continue to nest", and "Nested fleets are just like nested hardware
# interfaces... parent_fleet.child_fleet". So the robot is no longer held beside the Deployment (A58) but is its child
# in the `robot` slot, with the `scene` and an optional `recorder` beside it: `dep.robot.hw.j1` is attribute access
# down one tree, and a Deployment nests in a fleet like any System. A58's "not re-parented" is superseded; a Deployment
# at the top names nothing in paths (component.path), so the old `Deployment(system)` form keeps its paths and hash.
class Deployment(System):
    ports: tuple[DeclaredPort, ...] = DEPLOYMENT_PORTS  # A57: what a fleet reads; the ports themselves follow
    robot = Slot(Robot)  # A60: a Robot (hw + mind); the old positional form holds any System here, under its own name
    scene = Slot(object, default=None)  # A55: the world this robot is put in, any value
    recorder = Slot(Component, default=None)  # what records it: a component outside the robot, wired to the ports
    _lk_unnamed_at_top = True  # A60: at the top it is the machine, and names nothing below it (component.path)
    # A58: the declared ports as ports (In/Out), so each is a port of every deployment. No message type yet: object.
    user_request = In("interaction/UserRequest", optional=True)
    user_response = Out("interaction/UserResponse")
    diagnostics = Out("std/DiagnosticRecord")
    logs = Out("std/LogRecord")
    episodes = Out(object)
    updates = In(object, optional=True)

    def __init__(
        self,
        system: Component | None = None,
        backend: ModuleType = inproc,
        realtime: bool = True,
        bind: Mapping[type[Component] | str, Component] | None = None,
        *,
        robot: Robot | None = None,
        scene: object | None = None,
        recorder: Component | None = None,
        transport: str | None = None,
        one_process: bool | None = None,
        language: str | Mapping[str, str] | Any | None = None,
        strict: bool = False,
    ) -> None:
        """`Deployment(robot=Robot(hw=..., mind=...), scene=..., recorder=...)` (A60), or the old form
        `Deployment(system)`: any System (or one component) in the robot slot under its own name.

        `transport` (A64) names what carries messages between processes, by its backend's module name (the known
        ones are listed when a name is refused). `one_process=True` is the test switch: every process runs as a
        thread of this one, with the same ports and copies (`one_process=False`: each process its own, on the one
        transport like_keras knows; refused, naming them, once it knows several). Give one of the two, or neither:
        then `backend=`, their old word, decides (inproc unless given), exactly as before.

        `bind` (P5) chooses what runs in place of a role or a node: `{Arm: TwinArm(), "arm": lk.native(SO)}`. A
        class key binds every node of that class, a node path (`"arm"`, `"arm.io"`) one node and wins; a value is a
        template, so each Deployment builds its own instance (a System value is used as given).

        `language` (A68) asks each node for its Python reference or its C++ side: "python" | "cpp" | a mapping by
        node path (`{"*": "cpp", "arm.io": "python"}`, nearest dotted ancestor wins) | an object with
        `choose(node_path, "module:qualname")` (robot_msgs' `Language`). `bind` wins. A node asked for C++ that keeps
        its Python reference says why in describe(); `strict=True` makes each such node a problem of describe()/start().

        `scene` (A55) is the world this robot is put in, any value (a SceneDescription comes later): stored as
        `self.scene` and in the datasheet; nothing pushes it into components (hand it to the mind as Config).
        A scenario is not given here: it changes while the deployment stays the same, so it goes in through
        `reset(scenario)` (A55, revised)."""
        at = site()
        if (system is None) == (robot is None):
            raise TypeError(f"Deployment(...) takes one robot (at {at}): Deployment(robot=Robot(hw=..., mind=...)), or "
                            "the old form Deployment(system); not both, not neither")
        backend = _carrier(backend, transport, one_process, at)
        line = _line(language)  # A68: a word outside python|cpp is refused here, before anything is adopted
        self.__dict__["_lk_legacy"] = system
        given = {"scene": scene, "recorder": recorder, **({} if robot is None else {"robot": robot})}
        super().__init__("deployment", **given)  # A58: a System; A60: the robot is its child, in a slot
        system = self.robot
        self._system, self._backend, self._realtime, self._at = system, backend, realtime, at
        self.scenario = None
        self._places: list[tuple[tuple[Component, ...], dict[str, Any], str]] = []
        self._recordings: list[tuple[str, list[PortRef], str]] = []
        self._shipped: list[str] = []  # A70: files another computer needs beside the code
        self._run = None
        self._running_plan: Plan | None = None  # the plan the backend runs, from start() to stop()
        self.live = Live(self)
        # A88: the managed lifecycle (like_keras.managed), beside `live`: an instance attribute, so §3's count holds
        self.lifecycle = Lifecycle(self)
        self._stopping = threading.RLock()  # a stop in progress on another thread finishes before a signal ends us
        # WHY resolved here, not in the System (P5): the System wires roles and stays the same in sim, on the robot
        # and in a test; which implementation runs is this deployment's one line. `cell.arm` reads the bound one.
        self._binds = None if bind is None else dict(bind)
        self._swaps, self._bound, self._bound_by, self._bind_failures = _resolve(system, self._binds or {}, self._at)
        # A68: the language line, after bind (bind wins per node); for None and "python" nothing changes, hash included
        swaps, self._asked, refused = _choose(system, line, strict, self._bound, self._at)
        self._swaps += swaps
        self._bound.update({id(node): implementation for _, _, node, implementation in swaps})
        self._bind_failures += refused
        _apply(system, self._swaps)
        self._declare()

    def _lk_fill(self, given: dict[str, Any], at: str) -> None:
        """A60: the old form first: its System goes in the robot slot unchecked, keeping its name (so its paths and
        hash stay A58's). Already in another top-level Deployment (one System, a sim and a real deployment of it, P5),
        this one takes it over; a System inside some other tree is held, not adopted, as A58 held every one."""
        legacy = self.__dict__.pop("_lk_legacy")
        if legacy is not None:
            parent = legacy._lk.parent
            if parent is None:
                slot.fill(self, Deployment.robot, legacy, at, legacy=True)
            elif isinstance(parent, Deployment) and parent._lk.parent is None:
                parent._children.pop(legacy._lk.name, None)  # moved here; that deployment still runs it (its _system)
                legacy._lk.parent = None
                slot.fill(self, Deployment.robot, legacy, at, legacy=True)
            else:
                slot.system_slots(self)["robot"] = legacy
        super()._lk_fill(given, at)

    def _declare(self) -> None:
        """A58: back each declared port with the deployed System's port of its name, exposed or fanned in from the
        components inside that have one (A21, A75); refuse one exposed the wrong way round or with another type."""
        from like_keras.system import _fanned_port

        exposed = {}
        for declared in DEPLOYMENT_PORTS:
            given = getattr(self._system, "_exposed", {})  # a leaf deployed alone exposes nothing
            fanned = declared.direction == "out" and isinstance(self._system, System) and _fanned_port(
                self._system, declared.name) is not None
            inner = declared.name if declared.name in given or fanned else None
            if inner is None:
                continue
            ref = PortRef(self._system, inner)
            port = port_of(ref)
            wrong = port.output != (declared.direction == "out")
            if wrong or declared.type is not None and type_name(port.type) != declared.type:
                raise TypeError(f"{ref!r} backs the deployment's {declared.direction} port {declared.name!r} "
                                f"({declared.type or 'any type'}), but it is {_side(port)} (Deployment at {self._at}). "
                                f"Fix: expose {declared.name!r} as {'an Out' if declared.direction == 'out' else 'an In'}"
                                f" of {declared.type or 'any type'}, or give the port another name")
            exposed[declared.name] = (ref, self._at)
        self._exposed = exposed

    def wire(self, component: Component, **inputs: PortRef) -> None:
        """Bind inputs of an outside component, or (`dep.wire(dep, updates=company.software)`) a declared input."""
        if component is self:
            self._bind(self, inputs, site())
            return
        super().wire(component, **inputs)

    def _bind(self, component: Component, inputs: dict[str, Any], at: str, order: int | None = None,
              fan: bool = False) -> None:
        """A58: outside, a writer is an outside component's Out or one of this deployment's declared Outs; a declared
        In is written by an outside component's Out."""
        for name, source in inputs.items():
            if isinstance(source, (list, tuple)):
                fanned = next(_ORDER) if order is None else order
                for port in source:
                    self._bind(component, {name: port}, at, fanned, fan=True)
                continue
            dst, src = PortRef(component, name), as_ref(source)
            dst_port, src_port = port_of(dst, at), port_of(src, at)
            if dst_port.output:
                raise ValueError(problem("not_input", port=dst, at=at))
            outside = src.owner is not self and src.owner._lk.parent is self
            if not src_port.output or not (outside or src.owner is self and component is not self):
                raise ValueError(problem("writer", port=dst, src=src, system=path(self), at=at))
            for binding in self._bindings:
                if binding.dst == dst and not (fan and binding.fan):
                    writers = ", ".join(f"{ref.owner._lk.name}.{ref.name}" for ref in (binding.src, src))
                    raise ValueError(problem("twice", port=dst, src=binding.src, first=binding.at, at=at,
                                             child=component._lk.name, name=name, writers=writers))
            _check_types(dst, dst_port, src, src_port, at)
            self._bindings.append(Binding(dst, src, at, next(_ORDER) if order is None else order, fan))

    def _claim(self, name: str, at: str, value: Component | PortRef) -> None:
        if hasattr(Deployment, name) or name in self.__dict__:  # start, live, updates, ...: attributes too
            raise ValueError(problem("member", port=f"{path(self)}.{name}", at=at))
        super()._claim(name, at, value)

    def _outside(self, found: Graph) -> Graph:
        """A58: the run's graph with the components outside the robot and their edges through the declared ports."""
        leaves, edges, failures = [*found.leaves], [*found.edges], [*found.failures]
        exposed_in = {name: list(refs) for name, refs in found.exposed_in.items()}

        def sources(ref: PortRef) -> list[PortRef]:  # a declared Out: the leaf Outs of what backs it, if anything
            if ref.owner is self:
                return out_leaves(self._exposed[ref.name][0]) if ref.name in self._exposed else []
            return out_leaves(ref) if ref.owner is self._system else [ref]  # A60: the robot is a child, read as one

        for child in self._children.values():
            if child is self._system:  # A60: the robot, planned above (graph of the System inside)
                continue
            if isinstance(child, System):
                failures.append(f"{path(child)}: a System outside the robot (added at {child._lk.site}). Fix: in v0 "
                                "a component outside a Deployment is a leaf; add its components one by one")
                continue
            if getattr(child, "_lk_sink", False):  # the data recorder: subscribed to the run, never planned (_sink)
                continue
            leaves.append(child)
            if child._lk_language == "python" and type(child).forward is Component.forward:
                failures.append(problem("no_forward", child=path(child), at=child._lk.site))
        bound, into = {binding.dst for binding in self._bindings}, {}
        for binding in self._bindings:
            if binding.dst.owner is self or binding.dst.owner is self._system:  # a declared In (or, A60, the robot's
                # own exposed In): the leaf inputs the System inside exposes under it
                inner = (self._exposed.get(binding.dst.name, (None,))[0] if binding.dst.owner is self
                         else binding.dst)
                name = None if inner is None else inner.name
                if name not in into:  # wired from outside now, so no longer an attach client's to write
                    into[name] = exposed_in.pop(name, []) if name is not None else []
                targets = into[name]
            else:
                targets = [binding.dst]
            edges += [Edge(src.owner, src.name, dst.owner, dst.name, binding.at, binding.order)
                      for src in sources(binding.src) for dst in targets]
        for leaf in (child for child in self._children.values() if not isinstance(child, System)
                     and child is not self._system):
            for name in type(leaf)._lk_ins:
                ref = PortRef(leaf, name)
                if ref not in bound and not type(leaf)._lk_ports[name].optional:
                    failures.append(problem("unbound", port=ref, name=name, at=leaf._lk.site))
        return Graph(leaves, edges, found.exposed_out, exposed_in, failures)

    # WHY reset, not a constructor argument (Zach, 2026-11-29): "Scenario shouldn't be apart of deployment, its something
    # that you change even as the deployment stays the same." Gym's env.reset(): the same deployment, a new episode.
    def reset(self, scenario: object) -> Deployment:
        """Put this simulated deployment into `scenario` (start state, item stream, events, scoring), any value; the
        deployment itself (system, scene, placement, bindings, datasheet) is unchanged. Sim-only: refused (`ValueError`,
        `scenario_real`) when any leaf is definitely real (`_real_leaves`), here and again at describe/start, since
        hardware may be handed over later. `reset(None)` clears it. No backend consumes a scenario yet. Returns self:
        `dep.reset(PILE_OF_12).start(until=120)`."""
        previous, self.scenario = self.scenario, scenario
        if (refused := self._scenario_problem()) is not None:  # at once: a scenario never silently drives a real robot
            self.scenario = previous
            raise ValueError(refused)
        return self

    def _scenario_problem(self) -> str | None:
        if self.scenario is None or not (real := _real_leaves(self._system)):
            return None
        return problem("scenario_real", system=path(self._system), children=", ".join(real), at=self._at)

    # WHY three words, one per dimension of an address (Zach, 2026-12-02, picking "A. Address": "it just tells you
    # basically where it runs", "I prefer to just have like different dimensions for each thing and make them very
    # clear ... we don't want to tangle things together"): `computer=` (was `host=`), `process=`, and a named
    # `thread=` (a group had no name). `host=` stays as the old word: open lanes and the frozen kpi ruler use it.
    def place(
        self,
        *components: Component,
        process: str = "main",
        computer: str | None = None,
        thread: str | None = None,
        hz: float | None = None,
        cpus: Sequence[int] | None = None,
        fifo: int | None = None,
        host: str | None = None,
    ) -> Deployment:
        """Where these components run: on `computer` (None: this one), in `process`, on one `thread`, stepped in
        order at `hz` (or, without hz, once per message on a queue input). Calls naming the same `thread` are one
        thread, in call order, and must agree on everything else; an unnamed call is a thread of its own, its name
        made up. `cpus` and `fifo` apply to a native thread's real-time scheduling. `host=` is the old word for
        `computer=`."""
        at = site()
        if host is not None and computer is not None and host != computer:
            raise ValueError(f"place(computer={computer!r}, host={host!r}) (at {at}): host= is the old word for "
                             "computer=, and these name two computers. Fix: give computer= alone")
        if thread is not None and not (isinstance(thread, str) and thread):
            raise ValueError(f"place(thread={thread!r}) (at {at}): a thread's name is a non-empty string. Fix: "
                             'thread="control", or no thread= for a thread of its own')
        cpus = None if cpus is None else list(cpus)
        where = {"process": process, "host": host if computer is None else computer, "thread": thread}
        self._places.append((components, {**where, "hz": hz, "cpus": cpus, "fifo": fifo}, at))
        return self

    def record(self, path: str | os.PathLike, *ports: PortRef) -> Deployment:
        """Record to MCAP: these Outs, or with none every edge between groups and every exposed Out (CONTRACT §8)."""
        self._recordings.append((os.fspath(path), [as_ref(port) for port in ports], site()))
        return self

    def ship(self, *paths: str | os.PathLike) -> Deployment:
        """Files a process on another computer needs beside its code (a model, a MuJoCo bundle): start() sends them
        there at the same absolute path, with the interpreter environment, the import path and the plan (CONTRACT
        §15 A70). Code needs no ship: every import path entry is sent."""
        self._shipped.extend(os.path.abspath(os.fspath(path)) for path in paths)
        return self

    def slice(self, computer: str | None) -> str:
        """One computer's part as a launch file of its own (CONTRACT §15 A70): the processes placed on `computer`
        (None: this one's), wired among themselves, written where the transport writes its runs; returns its path.
        Any one computer then starts alone (dora: `dora run <path>`), from the same one description."""
        writer = getattr(self._backend, "write_slice", None)
        if writer is None:
            raise ValueError(f"{path(self._system)}: transport {self._backend.NAME} has no per-computer launch file "
                             "(one process runs every part). Fix: transport=\"dora\"")
        return writer(self._plan(), computer)

    def start(self, until: float | None = None) -> Deployment:
        """Real time: launch and return at once, or with `until` run that long and stop. Lockstep (realtime=False):
        run to logical time `until` at full speed and stop (CONTRACT §5.5)."""
        if self._run is not None:
            raise RuntimeError(f"{path(self._system)} is running: stop() it before starting again")
        if not self._realtime and until is None:
            raise ValueError("lockstep (realtime=False) runs to a logical time: start(until=<seconds>)")
        main = threading.current_thread() is threading.main_thread()
        if main:
            _ending.install()
        _ending.starting += main
        try:
            plan = self._plan()
            if (sink := self._sink()) is not None:
                sink._lk_open(plan.datasheet)  # the graph it draws, before the run's first message
                # A87: where it streams, for a passive reader of the attach socket (served from this very dict); after
                # `hash`, never in it: the same deployment hashes the same whatever ports were free
                plan.datasheet["recorder"] = sink.advertised()
            self._running_plan = plan
            plan.lifecycle = self.lifecycle
            for leaf in [*leaves_of(self._system), *leaves_of(self)]:  # get/set Config, State go through the run (A56)
                leaf._lk.live = self.live
            self._run = self._backend.start(plan, None if self._realtime else until)
            _ending.running.append(self)
        except _Ended as ended:  # a signal unwound the start; the backend stopped what it had started
            self.stop()
            _ending.end(ended.signal)
        except BaseException:
            self._unlive()
            raise
        finally:
            _ending.starting -= main
        if until is not None:
            try:  # WHY short sleeps, not an Event: a signal handler may stop() meanwhile, and must take no lock here
                deadline = time.monotonic() + until if self._realtime else 0.0
                while self._run is not None and (left := deadline - time.monotonic()) > 0:
                    time.sleep(min(left, 0.05))
            finally:
                self.stop()
        return self

    def stop(self) -> None:
        """Deactivate in reverse order, join the threads, close the recordings. Idempotent."""
        main = threading.current_thread() is threading.main_thread()
        with self._stopping:
            _ending.stops += main  # WHY first: a signal from here on waits for this stop to finish
            try:
                run, self._run = self._run, None
                if run is not None:
                    run.stop()
                self._unlive()
            finally:
                _ending.stops -= main
                if self in _ending.running:
                    _ending.running.remove(self)
        if main and not _ending.stops:
            _ending.after_stop()

    def describe(self) -> dict[str, Any]:
        """Run every check (CONTRACT §4.3), then return the plan: the device datasheet. While its data recorder runs, the
        sheet also says where it streams (`recorder`, A87; not in `hash`)."""
        sheet = self._plan().datasheet
        sink = self._sink() if self._running_plan is not None else None
        if sink is not None and (said := sink.advertised()) is not None:
            sheet["recorder"] = said
        return sheet

    def summary(self) -> str:
        """Print and return the placement: each process, its threads and their rates with the boxes each steps in
        order, then every edge between threads with its delivery policy and both ends' rates.
        WHY its own (Zach, 2026-12-02: the diagram must "make it clear like what loop hz different parts of the
        system are running at"): a System has no rates, and System.summary(), inherited here, described ONE group
        stepping everything and reported that group's problems for a deployment placed in many."""
        try:
            sheet = self.describe()
        except ValueError as refused:
            text = "\n".join([f"{path(self._system)}: cannot run as placed", *(f"  problem: {line}" for line in
                                                                              str(refused).splitlines() if line)])
            print(text)
            return text
        top = sheet["system"]

        def short(name: str) -> str:
            return name[len(top) + 1 :] if name.startswith(top + ".") else name

        def rate(hz: float | None) -> str:
            return f"{hz:g} Hz" if hz else "on message"

        group_of = {leaf: group for group in sheet["groups"] for leaf in group["order"]}
        processes = list(dict.fromkeys(group["process"] for group in sheet["groups"]))
        wide = max(len(name) for name in processes)
        clock = "real time" if self._realtime else "lockstep"
        lines = [f"{top} on {sheet['backend']['name']} ({clock}): {len(group_of)} boxes, {len(processes)} processes, "
                 f"{len(sheet['groups'])} threads"]
        for process in processes:
            for index, group in enumerate(g for g in sheet["groups"] if g["process"] == process):
                where = (process if index == 0 else "") + (f" @{group['host']}" if group["host"] and index == 0 else "")
                extra = "".join(f"  {key} {group[key]}" for key in ("cpus", "fifo") if group[key])
                steps = " -> ".join(short(leaf) for leaf in group["order"])
                lines.append(f"  {where:<{wide}}  {rate(group['hz']):>10}  {steps}{extra}")
        crossing = [edge for edge in sheet["edges"] if edge["crosses"] != "none"]
        # monitor streams (Out(monitor=True): a domain's log, health, metrics) fanned into a reader are one line per
        # reader, not one per box
        def monitored(edge) -> bool:
            leaf, _, port = edge["src"].rpartition(".")
            return bool(sheet["components"].get(leaf, {}).get("ports", {}).get(port, {}).get("monitor"))

        fans: dict[tuple[str, str], int] = {}
        for edge in crossing:
            if monitored(edge):
                key = (edge["src"].rpartition(".")[2], edge["dst"])
                fans[key] = fans.get(key, 0) + 1
        crossing = [edge for edge in crossing if not monitored(edge)]
        if crossing:
            lines.append(f"  between threads ({len(crossing)} edges):")
        names = max((len(short(edge["src"])) + len(short(edge["dst"])) for edge in crossing), default=0) + 4
        for edge in crossing:
            leaf, _, port = edge["dst"].rpartition(".")
            spec = sheet["components"][leaf]["ports"][port]
            policy = f"queue {spec['queue']}" if spec["queue"] else "latest"
            policy += f", stale {spec['stale']:g} s" if spec["stale"] else ""
            writer, reader = group_of[edge["src"].rpartition(".")[0]], group_of[leaf]
            between = (f"{writer['process']} -> {reader['process']}" if edge["crosses"] == "process"
                       else f"inside {reader['process']}")
            lines.append(f"    {short(edge['src']) + ' -> ' + short(edge['dst']):<{names}}  {policy:<22}  {between}  "
                         f"({rate(writer['hz'])} -> {rate(reader['hz'])})")
        for (port, reader), count in fans.items():
            lines.append(f"  {port} of {count} box{'es' if count > 1 else ''} -> {short(reader)}  "
                         f"({group_of[reader.rpartition('.')[0]]['process']})")
        text = "\n".join(lines)
        print(text)
        return text

    def _unlive(self) -> None:
        self._running_plan = None
        for leaf in [*leaves_of(self._system), *leaves_of(self)]:
            leaf._lk.live = None

    def _live_run(self):
        """The backend's run while this deployment runs (a lockstep start() included), else None."""
        if self._running_plan is None:
            return None
        return self._run if self._run is not None else self._running_plan.run

    def _plan(self) -> Plan:
        _apply(self._system, self._swaps)  # this deployment's bindings, whatever another Deployment bound since
        self._declare()  # the System inside may expose otherwise since (live edits)
        found, backend = graph(self._system), self._backend
        if self._bindings or any(child is not self._system for child in self._children.values()):  # A58: outside
            found = self._outside(found)
        failures = [*self._bind_failures, *found.failures]
        groups = self._groups(found, failures)
        group_of = {id(leaf): group for group in groups for leaf in group.leaves}
        for group in groups:
            failures += _check_group(group, found.edges, backend)
        crossing = {}
        for edge in (edge for edge in found.edges if id(edge.src) in group_of and id(edge.dst) in group_of):
            source, target = group_of[id(edge.src)], group_of[id(edge.dst)]
            crossing[edge] = next(
                (
                    kind
                    for kind, differs in (
                        ("language", source.language != target.language),
                        ("process", source.process != target.process),
                        ("group", source is not target),
                    )
                    if differs
                ),
                None,
            )
            failures += _check_edge(edge, crossing[edge])
        failures += _check_processes(groups, backend, self._realtime, self._at)
        if (refused := self._scenario_problem()) is not None:  # again: hardware may be handed over after __init__
            failures.append(refused)
        recordings = [
            (file, self._recorded(found, crossing, [self._moved(port) for port in ports], at, failures))
            for file, ports, at in self._recordings
        ]
        if (sink := self._sink()) is not None:
            if backend is not inproc:
                failures.append(f"{path(self._system)}: the data recorder in the recorder slot runs in this process "
                                f"(inproc), not under {backend.NAME} (Deployment at {self._at}). Fix: attach to the running "
                                "deployment from a viewer of its own: lk.Deployment(lk.System(...) with lk.attach(address), "
                                "recorder=DataRecorder(...))")
            recordings.append((sink, _every_out(found)))
        if failures:
            raise ValueError(
                f"{path(self._system)}: {len(failures)} problem(s) found before start (CONTRACT §4.3):\n"
                + "\n".join(f"- {failure}" for failure in failures)
            )
        plan = Plan(self._system, groups, found, crossing, recordings, self._realtime, shipped=tuple(self._shipped))
        plan.datasheet = _datasheet(plan, backend, None if self._binds is None else self._bound_by, self._world(),
                                    self._asked, self.__dict__.get("_lk_name"))
        plan.datasheet["shipped"] = list(self._shipped)
        return plan

    def _sink(self):
        """The data recorder in the recorder slot (like_keras.data_recorder), or None. WHY subscribed, not wired: it
        records every port of the run, as a bag recorder does, and no box names it (the ROS bag design)."""
        recorder = slot.system_slots(self).get("recorder")
        return recorder if getattr(recorder, "_lk_sink", False) else None

    def _world(self) -> dict[str, Any]:
        """The scene for the datasheet, only when given: without it the sheet (and its hash) is v0's. Never the
        scenario: it is the episode's, not the deployment's (`reset`), so resetting one changes no hash."""
        given = {"scene": self.scene}
        return {key: json.loads(json.dumps(value, default=repr)) for key, value in given.items() if value is not None}

    def _moved(self, ref: PortRef) -> PortRef:
        """A port of a node this deployment bound, as the port of what runs there (P5)."""
        bound = self._bound.get(id(ref.owner))
        return ref if bound is None else PortRef(bound, ref.name)

    def _groups(self, found: Graph, failures: list[str]) -> list[Group]:
        for leaf in found.leaves:  # the logger carries the path its component has in this deployment
            leaf.log.name = path(leaf)
        if not self._places:
            return [Group(list(found.leaves), at="no place() call: one group, no hz", thread="main")]
        known, placed, groups = {id(leaf) for leaf in found.leaves}, {}, []
        named: dict[str, Group] = {}
        spoken: dict[str, tuple[str, str]] = {}  # thread name -> (language, at) of its first place() holding a leaf
        for key, ((components, options, at), name) in enumerate(zip(self._places, _thread_names(self._places))):
            bound = [self._bound.get(id(component), component) for component in components]  # a role: what runs
            leaves = [leaf for component in bound for leaf in leaves_of(component)]
            language = "native" if any(leaf._lk_language == "native" for leaf in leaves) else "python"
            group = named.get(name)
            if group is None:
                group = named[name] = Group([], **{**options, "thread": name}, at=at, key=key)
                groups.append(group)
            else:  # A64: a second place() on a named thread joins it, and must say the same about where and how
                differs = [f"{_WORD.get(word, word)} {getattr(group, word)!r} there, {options.get(word)!r} here"
                           for word in _THREAD_AGREES if getattr(group, word) != options.get(word)]
                if leaves and name in spoken and spoken[name][0] != language:
                    differs.append(f"language {spoken[name][0]} at {spoken[name][1]}, {language} here")
                if differs:
                    failures.append(problem("thread", thread=name, first=group.at, at=at, differs="; ".join(differs)))
            if leaves:
                spoken.setdefault(name, (language, at))
            for leaf in leaves:
                if id(leaf) not in known:
                    failures.append(problem("foreign_leaf", child=path(leaf), system=path(self._system), at=at))
                elif id(leaf) in placed:
                    failures.append(problem("placed_twice", child=path(leaf), first=placed[id(leaf)], at=at))
                else:
                    placed[id(leaf)] = at
                    group.leaves.append(leaf)
        failures += [
            problem("never_placed", child=path(leaf), at=leaf._lk.site)
            for leaf in found.leaves
            if id(leaf) not in placed
        ]
        return [group for group in groups if group.leaves]

    def _recorded(self, found: Graph, crossing: dict, ports: list[PortRef], at: str, failures: list[str]):
        """(leaf, Out port, MCAP topic) per recorded port; the topic is `<path>.<port>` as the user named it."""
        chosen: dict[tuple[int, str], tuple[Component, str, str]] = {}

        def add(ref: PortRef, topic: str, explicit: bool) -> None:
            kind = port_of(ref).type
            if not is_message(kind):
                if explicit:
                    failures.append(problem("record_type", port=ref, got=type_name(kind), at=at))
                return
            for leaf in out_leaves(ref):  # a System's own log/health/metrics: every leaf's, on one topic (§15 A21)
                topic = getattr(type(leaf.owner), "_lk_topics", {}).get(leaf.name, topic)  # a replay keeps its channel
                chosen.setdefault((id(leaf.owner), leaf.name), (leaf.owner, leaf.name, topic))

        for ref in ports:
            if port_of(ref, at).output:
                add(ref, str(ref), True)
            else:
                failures.append(problem("record_input", port=ref, at=at))
        if not ports:
            for name, ref in found.exposed_out.items():
                add(ref, f"{path(self._system)}.{name}", False)
            for edge in (edge for edge, crosses in crossing.items() if crosses):
                add(PortRef(edge.src, edge.src_port), f"{path(edge.src)}.{edge.src_port}", False)
        return list(chosen.values())


def _every_out(found: Graph) -> list[tuple[Component, str, str]]:
    """(leaf, Out port, topic) for every message-typed Out of every leaf, a domain's log and health included: what the
    data recorder subscribes (every edge, same thread or not, and every exposed Out)."""
    channels = []
    for leaf in found.leaves:
        for name in type(leaf)._lk_outs:
            kind = type(leaf)._lk_ports[name].type
            if is_message(kind):
                channels.append((leaf, name, f"{path(leaf)}.{name}"))
    return channels


# ---------------------------------------------------------------- the address and the transport (CONTRACT §15 A64)

_THREAD_AGREES = ("process", "host", "hz", "cpus", "fifo")  # what every place() on one named thread must say alike
_WORD = {"host": "computer"}  # a Group field, as the user says it


def _thread_names(places: list[tuple[tuple[Component, ...], dict[str, Any], str]]) -> list[str]:
    """Each place() call's thread name: the one given, else its first component's name (`camera`), with the call's
    index added when a given name or an earlier made-up one has it (`camera-3`), so an unnamed call never joins
    another thread. WHY the component's name, not a number: the read-back (describe, the viewers' boxes) is read
    by a person, and an unnamed place() of one component is that component's thread."""
    given = {options.get("thread") for _, options, _ in places} - {None}
    taken, names = set(given), []
    for key, (components, options, _) in enumerate(places):
        name = options.get("thread")
        if name is None:
            first = getattr(getattr(components[0], "_lk", None), "name", None) if components else None
            name = first or "thread"
            while name in taken:
                name += f"-{key}"
            taken.add(name)
        names.append(name)
    return names


def _transports() -> list[str]:
    """The backends that carry messages between processes, by module name (every backend but inproc), unimported."""
    return sorted(module.name for module in pkgutil.iter_modules(backends.__path__)
                  if not module.name.startswith("_") and module.name != inproc.NAME)


def _carrier(backend: ModuleType, transport: str | None, one_process: bool | None, at: str) -> ModuleType:
    """The backend module a Deployment runs on: what `transport=` or `one_process=` says, else `backend=` as given.
    WHY `backend=` keeps deciding when neither new word is given: eight open lanes and the frozen kpi ruler use it,
    and the default (inproc) must not flip (A64)."""
    if transport is not None and one_process is not None:
        raise ValueError(f"Deployment(transport={transport!r}, one_process={one_process!r}) (at {at}): give one of "
                         "the two. transport= names what carries messages between processes; one_process=True runs "
                         "every process as a thread of this one, so nothing carries them")
    if transport is None and one_process is None:
        return backend
    if transport is not None:
        known = _transports()
        if transport == inproc.NAME:
            raise ValueError(f"transport={transport!r} (Deployment at {at}): inproc carries nothing between processes"
                             f". Fix: one_process=True runs every process as a thread of this one; known transports: "
                             f"{', '.join(known)}")
        if not isinstance(transport, str) or transport not in known:
            raise ValueError(f"transport={transport!r} (Deployment at {at}) is not a transport like_keras knows. "
                             f"Known: {', '.join(known) or 'none'}. Fix: transport= one of them, or one_process=True "
                             "to run every process as a thread of this one")
        chosen, word = getattr(backends, transport), f"transport={transport!r}"
    else:
        word = f"one_process={one_process!r}"
        if one_process:
            chosen = inproc
        else:  # WHY no default named here: which transport is the backends' business (criterion 6); one known = it
            known = _transports()
            if len(known) != 1:
                raise ValueError(f"Deployment({word}) (at {at}): say which transport carries messages between the "
                                 f"processes. Fix: transport= one of: {', '.join(known) or 'none installed'}")
            chosen = getattr(backends, known[0])
    if backend is not inproc and backend is not chosen:  # backend= given too (its default is inproc), and it differs
        raise ValueError(f"Deployment(backend={getattr(backend, 'NAME', backend)}, {word}) (at {at}): backend= is the "
                         f"old word, and the two say different things. Fix: give {word} alone")
    return chosen


# ---------------------------------------------------------------- bindings (P5: roles and bindings)


def _declared(system: System) -> dict[str, Component]:
    """A System's children as its builder made them, whatever a Deployment has bound in their place since."""
    declared = system.__dict__.get("_lk_declared", {})
    return {name: declared.get(name, child) for name, child in system._children.items()}


def _nodes(system: System, prefix: str = "") -> Iterator[tuple[System, str, str, Component]]:
    """(parent, name, node path below the top, declared node) for every node of the tree, depth first."""
    if not isinstance(system, System):  # v0 refuses a non-System in describe(), as before: nothing to bind here
        return
    for name, node in _declared(system).items():
        yield system, name, prefix + name, node
        if isinstance(node, System):
            yield from _nodes(node, f"{prefix}{name}.")


def _resolve(top: System, bind: dict, at: str):
    """What runs in place of which node: (swaps, {id(node): implementation}, {id(leaf): datasheet rows}, failures).
    A node path wins over a class key, the most specific class key over a wider one, and a bound System is
    replaced whole (class keys inside it are moot, not unmatched)."""
    swaps, bound, rows, failures = [], {}, {}, []
    paths = {key: value for key, value in bind.items() if isinstance(key, str)}
    classes = {key: value for key, value in bind.items() if isinstance(key, type) and issubclass(key, Component)}
    failures += [problem("bind_key", key=repr(key), at=at) for key in bind if key not in paths and key not in classes]
    nodes = list(_nodes(top))
    known = sorted(node_path for _, _, node_path, _ in nodes)
    for key in paths.keys() - set(known):
        failures.append(problem("bind_path", key=key, system=path(top), nodes=", ".join(known), at=at))
    for key in classes:
        if not any(isinstance(node, key) for *_, node in nodes):
            failures.append(problem("bind_class", key=key.__qualname__, system=path(top), at=at))
    replaced: list[str] = []
    for system, name, node_path, node in nodes:
        if any(node_path.startswith(f"{done}.") for done in replaced):
            continue
        key = node_path if node_path in paths else next((k for k in type(node).__mro__ if k in classes), None)
        if key is None:
            continue
        replaced.append(node_path)
        how = f'bind["{key}"]' if isinstance(key, str) else f"bind[{key.__qualname__}]"
        implementation = _implementation(bind[key], how, system, node, node_path, at, failures)
        if implementation is not None:
            swaps.append((system, name, node, implementation))
            bound[id(node)] = implementation
            role = f"System {node._lk.name}" if isinstance(node, System) else _impl(node)
            rows.update({id(leaf): {"role": role, "bound_by": how} for leaf in leaves_of(implementation)})
    return swaps, bound, rows, failures


def _line(language) -> str | dict[str, str] | Any | None:
    """The language line as given, every word checked (A68): None and "python" ask nothing of anyone."""
    if language is None or isinstance(language, str):
        return None if language is None or implementations.word(language) == "python" else language
    if isinstance(language, Mapping):
        return {key: implementations.word(value) for key, value in language.items()}
    if callable(getattr(language, "choose", None)):
        return language
    raise ValueError(f"language={language!r}: a language is a word ({', '.join(map(repr, implementations.WORDS))}), "
                     "a mapping from node path to word, or an object with choose(node_path, \"module:qualname\")")


def _choose(top: System, line, strict: bool, bound: dict, at: str):
    """What the language line runs in place of which node: (swaps, {id(leaf): datasheet rows}, failures). A leaf is a
    part; a box's language is its leaves'. A node bind= bound, and everything under it, is not asked (bind wins)."""
    swaps, rows, failures = [], {}, []
    if line is None:
        return swaps, rows, failures
    nodes = list(_nodes(top))
    if isinstance(line, dict):  # a key that names no node is refused, as bind["typo"] is: never a silent python
        known = sorted(node_path for _, _, node_path, _ in nodes)
        failures += [problem("language_path", key=key, system=path(top), nodes=", ".join(known), at=at)
                     for key in sorted(line.keys() - {"*"} - set(known))]
    installed = None if hasattr(line, "choose") else implementations.finders()  # WHY per Deployment: nothing cached
    skipped: list[str] = []
    for system, name, node_path, node in nodes:
        if id(node) in bound or any(node_path.startswith(f"{done}.") for done in skipped):
            skipped.append(node_path)
            continue
        if isinstance(node, System):
            continue
        reference = _impl(node)
        if installed is None:
            choice = line.choose(node_path, reference)
            asked, target, why = choice.asked, choice.target if choice.language != "python" else "", choice.why
            arguments = dict(getattr(choice, "arguments", None) or {})
        else:
            asked, arguments = implementations.asked(line, node_path), {}
            if asked == "python":
                continue
            target, why = implementations.find(reference, asked, installed)
        if asked == "python" and not target:
            continue  # WHY no row: asked python changes nothing on the sheet (A68)
        implementation = None
        if target:
            implementation, misfit = _language_side(target, node, arguments)
            wrong = misfit or _misfit(node, implementation)
            if wrong:
                implementation, why = None, f"{target} does not fit {node_path}: {'; '.join(wrong)}"
        if implementation is None:
            rows[id(node)] = {"asked": asked, "why": why}
            if strict:  # WHY (Zach, 2026-12-02): strict refuses to start rather than run what was not asked
                failures.append(problem("language_not_run", node=path(node), asked=asked, why=why, at=at))
            continue
        swaps.append((system, name, node, implementation))
        row = {"role": reference, "bound_by": f"language={asked}", "asked": asked, "why": why}
        rows.update({id(leaf): row for leaf in leaves_of(implementation)})
    return swaps, rows, failures


def _language_side(target: str, node: Component, arguments: Mapping[str, Any]) -> tuple[Component | None, list[str]]:
    """The component a row's target builds in `node`'s place, with the declared node's params (and the row's
    arguments): a compiled block by its .so path, a Component class, or a zero-argument function returning one.
    (None, why) when the target cannot take the node's params or is none of those."""
    params = {**node._lk_params(), **arguments}
    if os.path.isabs(target) and target.endswith(".so"):
        return native(target, config=params), []
    module, _, qualname = target.partition(":")
    found: Any = importlib.import_module(module)
    for part in qualname.split("."):
        found = getattr(found, part)
    if isinstance(found, type) and issubclass(found, Component):
        given = {key: getattr(node.params, key, value) for key, value in params.items()}  # nested params as objects
        takes = {field.name for field in dataclasses.fields(found.Params)} if dataclasses.is_dataclass(found.Params) \
            else set()
        if extra := sorted(given.keys() - takes):
            return None, [f"its params take no {', '.join(extra)} (the node's params are {sorted(given)})"]
        return found(**given), []
    if callable(found) and not isinstance(found, type):
        made = found(**arguments)
        if isinstance(made, Component):
            return made, []
        return None, [f"{target}() returned a {type(made).__name__}, not a component"]
    return None, ["it is no Component class, no function returning a component and no .so path"]


def _impl(component: Component) -> str:
    return getattr(type(component), "_lk_impl", f"{type(component).__module__}:{type(component).__qualname__}")


def _implementation(value, how: str, system: System, node: Component, node_path: str, at: str, failures: list[str]):
    """This deployment's own instance of a bound value, checked against the node's ports; None when refused."""
    if isinstance(value, System):
        if value._lk.parent not in (None, system):
            failures.append(problem("bind_parent", how=how, got=value._lk.name, parent=path(value._lk.parent), at=at))
            return None
        implementation = value
    elif isinstance(value, Component):
        # WHY a copy: a profile dict serves many Deployments and tests, as module:qualname(**params) rebuilds a
        # component in another process; nothing is shared but the frozen params (state is made in activate)
        implementation = copy.copy(value)
        implementation._lk = ComponentState(value._lk.name)
        implementation.log = _Log(implementation)
    else:
        failures.append(problem("bind_value", how=how, got=type(value).__name__, at=at))
        return None
    wrong = _misfit(node, implementation)
    if wrong:
        shown = f"System {implementation._lk.name}" if isinstance(implementation, System) else _impl(implementation)
        failures.append(problem("bind_ports", how=how, impl=shown, node=node_path, wrong="; ".join(wrong), at=at))
        return None
    return implementation


def _misfit(node: Component, implementation: Component) -> list[str]:
    """How `implementation`'s ports differ from `node`'s (name, direction, type, schema hash); [] when it fits."""
    want, got = _ports(node), _ports(implementation)
    wrong = []
    for name, port in want.items():
        have = got.get(name)
        if have is None:
            wrong.append(f"no port {name!r} ({_side(port)})")
        elif have.output != port.output or type_name(have.type) != type_name(port.type):
            wrong.append(f"{name} is {_side(have)}, the node's is {_side(port)}")
        elif have.hash is not None:
            from like_keras import codec

            ours = codec.port_hash(have)  # a JSON-text port's name hash (CONTRACT §15 A69)
            if have.hash != ours:
                wrong.append(f"{name} was built with schema hash {have.hash:016x}; this robot_msgs has {ours:016x}")
    for name, port in got.items():
        if name not in want and not port.output and not port.optional:
            wrong.append(f"its input {name!r} ({_side(port)}) is not a port of the node, so nothing could feed it")
    return wrong


def _ports(component: Component) -> dict[str, Any]:
    """The ports another component wires to: a leaf's declared ones, a System's exposed ones."""
    if isinstance(component, System):
        names = list(component._exposed)
    else:
        names = list(type(component)._lk_ports)
    return {name: port_of(PortRef(component, name)) for name in names}


def _side(port) -> str:
    return f"{'Out' if port.output else 'In'}[{type_name(port.type)}]"


def _apply(top: System, swaps: list) -> None:
    """Put every node back as declared, then this deployment's implementations in their places."""
    for system, name, _, node in list(_nodes(top)):
        if system._children[name] is not node:
            _swap(system, name, system._children[name], node)
    for system, name, node, implementation in swaps:
        system.__dict__.setdefault("_lk_declared", {})[name] = node
        _swap(system, name, node, implementation)


def _swap(system: System, name: str, old: Component, new: Component) -> None:
    """`new` takes `old`'s place in `system`: its name, its site, every binding and exposure that named it."""
    system._children[name] = new
    new._lk.name, new._lk.parent, new._lk.site = name, system, old._lk.site
    if name == "log":  # as System._claim does: a child named log takes the System logger's place
        system.__dict__[name] = new

    def moved(ref: PortRef) -> PortRef:
        return PortRef(new, ref.name) if ref.owner is old else ref

    system._bindings = [dataclasses.replace(b, dst=moved(b.dst), src=moved(b.src)) for b in system._bindings]
    system._exposed = {key: (moved(ref), at) for key, (ref, at) in system._exposed.items()}


def _check_group(group: Group, edges: list[Edge], backend: ModuleType) -> list[str]:
    failures, at, children = [], group.at, ", ".join(path(leaf) for leaf in group.leaves)
    natives = [path(leaf) for leaf in group.leaves if leaf._lk_language == "native"]
    group.language = "native" if natives else "python"
    cpu_count = os.cpu_count() or 1
    if natives and len(natives) < len(group.leaves):
        failures.append(problem("language", child=", ".join(natives), at=at))
    if not re.fullmatch(r"[a-zA-Z0-9_.-]+", group.process):
        failures.append(problem("process", process=group.process, at=at))
    elif group.process in {module.name for module in pkgutil.iter_modules(backends.__path__)}:
        failures.append(problem("backend_name", process=group.process, at=at))
    if group.hz is not None and not (isinstance(group.hz, (int, float)) and math.isfinite(group.hz) and group.hz > 0):
        failures.append(problem("hz", child=children, hz=group.hz, at=at))
    if group.host is not None and "host" not in backend.CAPABILITIES:
        failures.append(problem("host", host=group.host, backend=backend.NAME, transports=", ".join(_transports()),
                                at=at))
    if group.fifo is not None and not (isinstance(group.fifo, int) and 1 <= group.fifo <= 99):
        failures.append(problem("fifo", fifo=group.fifo, at=at))
    if group.cpus is not None and set(group.cpus) & set(RESERVED_CPUS):
        failures.append(problem("reserved_cpu", cpus=group.cpus, reserved=RESERVED_CPUS, at=at))
    if group.cpus is not None and any(not 0 <= cpu < cpu_count for cpu in group.cpus):
        failures.append(problem("cpu_count", cpus=group.cpus, last=cpu_count - 1, at=at))
    for leaf in group.leaves:
        live = getattr(type(leaf), "_lk_live", None)  # a step written as a recipe (like_keras.live_io, §15 A63)
        if live is not None:
            failures += live.check(leaf, group.hz is None, at)
        sync = getattr(type(leaf), "_lk_sync", None)  # inputs that belong together in time (like_keras.synced, A65)
        if sync is not None:
            failures += sync.check(leaf)
    return failures + _derive_order(group, edges)


def _derive_order(group: Group, edges: list[Edge]) -> list[str]:
    """Topological order over same-group edges, lagged inputs ignored (CONTRACT §5.3); ties keep place() order.
    A rate-less group may hold no cycle at all, lagged or not, and each of its components must be able to step."""
    index = {id(leaf): position for position, leaf in enumerate(group.leaves)}
    rateless = group.hz is None
    flow = [
        edge for edge in edges if id(edge.src) in index and id(edge.dst) in index and (rateless or not _lagged(edge))
    ]
    waiting = {id(leaf): sum(edge.dst is leaf for edge in flow) for leaf in group.leaves}
    order, ready = [], [leaf for leaf in group.leaves if not waiting[id(leaf)]]
    while ready:
        order.append(min(ready, key=lambda leaf: index[id(leaf)]))
        ready.remove(order[-1])
        for edge in (edge for edge in flow if edge.src is order[-1]):
            waiting[id(edge.dst)] -= 1
            ready += [edge.dst] if not waiting[id(edge.dst)] else []
    stuck = {id(leaf) for leaf in group.leaves} - {id(leaf) for leaf in order}
    group.order = order + [leaf for leaf in group.leaves if id(leaf) in stuck]
    if stuck:
        cycle = [edge for edge in flow if id(edge.src) in stuck and id(edge.dst) in stuck]
        while ends := {id(edge.dst) for edge in cycle} - {id(edge.src) for edge in cycle}:
            cycle = [edge for edge in cycle if id(edge.dst) not in ends]  # keep the cycle, not what hangs below it
        closing = max(cycle, key=lambda edge: edge.order)
        port = f"{path(closing.dst)}.{closing.dst_port}"
        return [problem("rateless_cycle" if rateless else "cycle", port=port, at=closing.at, first=group.at)]
    failures, steppable = [], set()
    for leaf in group.order if rateless else ():
        ports, upstream = (
            type(leaf)._lk_ports,
            {id(edge.src) for edge in flow if edge.dst is leaf and not _lagged(edge)},
        )
        if any(ports[name].queue for name in type(leaf)._lk_ins) or upstream & steppable:
            steppable.add(id(leaf))
        elif leaf._lk_language == "python" and getattr(type(leaf), "_lk_live", None) is None:  # live_io: said above
            kind = "never_steps" if type(leaf)._lk_ins else "source"
            failures.append(problem(kind, child=path(leaf), first=leaf._lk.site, at=group.at))
    return failures


def _lagged(edge: Edge) -> bool:
    return type(edge.dst)._lk_ports[edge.dst_port].lagged


def _check_edge(edge: Edge, crosses: str | None) -> list[str]:
    port, src = f"{path(edge.dst)}.{edge.dst_port}", f"{path(edge.src)}.{edge.src_port}"
    kind = type(edge.src)._lk_ports[edge.src_port].type
    if crosses and _lagged(edge):
        return [problem("lagged", port=port, src=src, at=edge.at)]
    if crosses in ("process", "language") and not is_message(kind):
        return [problem("not_message", port=port, got=type_name(kind), crosses=crosses, at=edge.at)]
    return []


def _check_processes(groups: list[Group], backend: ModuleType, realtime: bool, at: str) -> list[str]:
    capabilities = backend.CAPABILITIES
    failures = [] if realtime or "lockstep" in capabilities else [problem("lockstep", backend=backend.NAME, at=at)]
    for process in dict.fromkeys(group.process for group in groups):
        members = [group for group in groups if group.process == process]
        natives = [path(leaf) for group in members if group.language == "native" for leaf in group.leaves]
        if (
            "mixed_process" not in capabilities
            and natives
            and len(natives) < sum(len(group.leaves) for group in members)
        ):
            places = ", ".join(group.at for group in members)
            failures.append(
                problem("mixed_process", child=", ".join(natives), process=process, backend=backend.NAME, at=places)
            )
    if "processes" in capabilities:  # each process rebuilds its components as module:qualname(**params)
        for leaf in (leaf for group in groups if group.language == "python" for leaf in group.leaves):
            params = leaf._lk_params()
            # WHY repr (CONTRACT §15 A33's Python side): NaN != NaN, so a natural "NaN = off" default never compared
            # equal after its JSON round trip; json writes and reads NaN and +-Infinity as Python's json does
            again = json.loads(json.dumps(params, default=str))
            if "<locals>" in type(leaf).__qualname__ or repr(again) != repr(params):
                failures.append(problem("rebuild", child=path(leaf), at=leaf._lk.site))
    return failures


# ---------------------------------------------------------------- live changes (CONTRACT §15 A56)


@dataclass
class _Batch:
    """One live change being made: the model as it was (to put back on a refusal) and what to do at the boundary."""

    model: dict[str, Any]
    boundary: list[Any] = field(default_factory=list)  # fns run at the step boundary, in the order asked
    replaced: list[tuple[Component, Component]] = field(default_factory=list)
    topology: bool = False
    warm: list[_Warm] = field(default_factory=list)  # replaced components kept activated after the switch (gap 4)


@dataclass
class _Warm:
    """A replaced component kept activated but unwired ("warm") so `live.rollback(new)` is one boundary, not a load."""

    old: Component
    new: Component
    renames: dict[str, str] | None
    keep_warm_s: float
    timer: threading.Timer | None = None


class Live:
    """`deployment.live`: change a deployment, running or not, without stopping it (CONTRACT §15 A56).

        deployment.live.replace(controller, ControllerV2(), renames={"last_error": "error_rad"})   # tier 2: a new node
        with deployment.live as live:                                                             # one atomic change
            live.add(monitor, hz=50)
            live.connect(arm.o.joint_feedback, monitor.i.joint_feedback)

    The update lifecycle's shadow and roll-back steps (CONTRACT §15 A67):

        candidate = deployment.live.shadow(controller, ControllerV2())   # same inputs, outputs to the recorder only
        deployment.live.drop(candidate)                                  # or: it is not good enough
        deployment.live.promote(candidate, keep_warm_s=600)              # its replace(); the old one stays warm
        deployment.live.rollback(candidate)                              # the old one back at one boundary
        deployment.live.release(candidate)                               # or: keep the new one, free the old now

    Each call, or each `with` block of them, is checked as start() checks a graph (CONTRACT §4.3) and applied at
    ONE step boundary: every group between two steps. A refused change leaves the System as it was. Make before
    break (Zach, 2026-11-29: "make sure the new node starts up before you start running the new wires"): new
    components are activated while the old graph still runs; at the boundary the replaced ones' State is migrated
    and the edges are switched; then the components that left are deactivated. Before start() or after stop() the
    same calls edit what the next start() runs. A backend that cannot change a running graph refuses with
    LiveChangeUnsupported (naming the backend's LIVE_REFUSAL), and nothing is changed. Tiers 0 and 1 (Config, State) are
    `like_keras.system.set_config` / `set_state`, which come through here while a deployment runs.

    WHY in like_keras, not in a backend (Zach, 2026-11-29, quoted in CONTRACT §15 A56: "Let's have something in
    like_keras that allows us to do this, and in the backend what is going on is up to the backend implementation"):
    the System is edited and checked here, and the backend only moves its running graph to the new plan."""

    def __init__(self, deployment: Deployment) -> None:
        self._deployment = deployment
        self._lock = threading.RLock()  # one change at a time
        self._batch: _Batch | None = None
        self._depth = 0
        self._warm: dict[int, _Warm] = {}  # id(running replacement) -> its warm predecessor
        self._cold: dict[int, str] = {}  # id(replacement) -> why its predecessor is no longer warm (for the refusal)
        self._shadows: dict[int, Component] = {}  # id(shadow) -> the live component it shadows

    def __enter__(self) -> Self:
        run = self._deployment._live_run()
        if run is not None and getattr(run, "stepping_here", lambda: False)():
            # WHY refused: a graph change waits for every group to finish its step, this one included
            raise RuntimeError(f"a live change to the graph of {path(self._deployment._system)} from inside a step "
                               "would wait for that step to end. Fix: make it from another thread (a supervisor "
                               "thread, the main thread); set_config / set_state from a step are fine")
        self._lock.acquire()
        if self._depth == 0:
            self._batch = _Batch(_model(self._deployment))
        self._depth += 1
        return self

    def __exit__(self, kind, error, trace) -> None:
        self._depth -= 1
        try:
            if self._depth == 0:
                batch, self._batch = self._batch, None
                if kind is None:
                    self._commit(batch)
                else:
                    _put_back(self._deployment, batch.model)
        finally:
            self._lock.release()

    # ------------------------------------------------------------ tier 3: the graph

    def add(self, component: Component, name: str | None = None, *, into: System | None = None,
            hz: float | None = None, place_with: Component | None = None, process: str | None = None,
            **inputs: PortRef) -> Component:
        """Add a component (or a System) and bind its inputs, as System.add does. It runs in a group of its own at
        `hz` (rate-less without it), in `process` (default "main"), or in `place_with`'s group. `into` is the System
        it joins (the top one); the Deployment itself (`into=dep`, implied when an input reads a declared port) for a
        component outside the robot, wired to the deployment's ports (A58). WHY process= (dora 1.x lane): on a
        transport backend a new component joins a running deployment as a process of its own."""
        if not isinstance(component, Component):
            raise TypeError(f"live.add({component!r}): it takes a component (at {site()}). Fix: "
                            "live.add(Monitor(), hz=50, joint_feedback=arm.o.joint_feedback)")
        deployment = self._deployment
        with self:
            self._batch.topology = True
            if not deployment._places and (hz is not None or process is not None):  # the implicit group, explicit
                made_explicit = "the one group, made explicit by live.add"
                deployment._places.append((tuple(leaves_of(deployment._system)), _OPTIONS, made_explicit))
            sources = [src for given in inputs.values() for src in (given if isinstance(given, (list, tuple))
                                                                   else (given,))]
            outside = into is None and any(as_ref(src).owner is deployment for src in sources)
            parent = deployment if outside else deployment._system if into is None else into
            parent.add(component, name, **inputs)
            if place_with is not None:
                entry = next((index for index, (members, _, _) in enumerate(deployment._places)
                              if any(leaf is place_with for member in members for leaf in leaves_of(member))), None)
                if entry is None and deployment._places:
                    raise ValueError(f"live.add(..., place_with={path(place_with)}): it is not placed in "
                                     f"{path(deployment._system)}. Fix: place_with= a component that runs")
                if entry is not None:
                    members, options, at = deployment._places[entry]
                    deployment._places[entry] = ((*members, component), options, at)
            elif deployment._places:
                deployment._places.append(((component,), {**_OPTIONS, "hz": hz, "process": process or "main"},
                                           site()))
        return component

    def remove(self, component: Component) -> None:
        """Take a component out: its bindings go with it, so whatever read its outputs must be connected to
        another writer in the same change (or the change is refused, naming each input left unbound)."""
        deployment = self._deployment
        parent = _parent_in(deployment, component, "remove")
        for system in _systems(deployment._system):
            for name, (ref, _) in system._exposed.items():
                if ref.owner is component or any(leaf is ref.owner for leaf in leaves_of(component)):
                    raise ValueError(f"live.remove({path(component)}): {path(system)} exposes its port as {name!r}. "
                                     "Fix: replace it (live.replace) instead: an exposed port keeps a writer")
        with self:
            self._batch.topology = True
            del parent._children[component._lk.name]
            parent.__dict__.pop(component._lk.name, None)  # a facility-named child (System._claim)
            parent._bindings = [binding for binding in parent._bindings
                                if binding.dst.owner is not component and binding.src.owner is not component]
            component._lk.parent = None
            deployment._places = [(tuple(member for member in members if member is not component), options, at)
                                  for members, options, at in deployment._places]

    def replace(self, old: Component, new: Component, renames: dict[str, str] | None = None, *,
                keep_warm_s: float = 0.0) -> Migration:
        """Tier 2: `new` (another class with the same ports) takes `old`'s place, its name, its group and its
        wires; old's State is migrated into new's by `type(new).migrate(old_state, renames)` (by name, `renames`
        for a field that changed its name). Returns the Migration: what was copied, what kept its default, what
        was dropped. A port that differs is refused, naming it. With `keep_warm_s`, a running `old` stays activated
        but unwired that long, so `rollback(new)` puts it back at one boundary without a second activate() (A67).

        WHY opt-in (0.0, today's behaviour), not a default of minutes: a warm component keeps what its activate()
        opened (a bus, a camera, a model on the GPU), so holding it is the update's decision, not the library's;
        the update recipe that watches the health gate passes its watch window here."""
        _same_ports(old, new, "replace")
        if new._lk.parent is not None:
            raise ValueError(problem("has_parent", child=path(new), parent=path(new._lk.parent), first=new._lk.site,
                                     at=site()))
        if not isinstance(keep_warm_s, (int, float)) or not math.isfinite(keep_warm_s) or keep_warm_s < 0:
            raise ValueError(f"live.replace(..., keep_warm_s={keep_warm_s!r}): seconds, finite and >= 0 (at {site()}). "
                             "Fix: keep_warm_s=600 keeps the old component warm for ten minutes; 0 deactivates it")
        deployment = self._deployment
        parent = _parent_in(deployment, old, "replace")
        old_state = old.state if type(old)._lk_state is not None else None
        migrate_state(copy.deepcopy(old_state), type(new), renames, own=False)  # refuses a bad rename now
        report = Migration(type(old).__qualname__, type(new).__qualname__, "pending", {}, (), ())
        with self:
            self._batch.topology = True
            name = old._lk.name
            _swap(parent, name, old, new)
            old._lk.parent = None
            deployment._places = [(tuple(new if member is old else member for member in members), options, at)
                                  for members, options, at in deployment._places]
            deployment._swaps = [(system, key, node, new if impl is old else impl)
                                 for system, key, node, impl in deployment._swaps]
            deployment._bound = {key: new if impl is old else impl for key, impl in deployment._bound.items()}

            def migrate() -> None:
                state = old.state if type(old)._lk_state is not None else None
                done = migrate_state(state, type(new), renames)
                vars(report).update(vars(done))
                report.state = copy.deepcopy(done.state)  # the report is a value: the new node's steps never reach it
                if done.state is not None:
                    new.__dict__["state"] = done.state
                    if not new.__dict__.get("_lk_sealed"):  # not running yet: land after its activate()
                        new.__dict__["_lk_restore"] = copy.deepcopy(done.state)
                if done.defaulted or done.dropped:
                    new.log.warning("replaced %s: %s", path(new), done)

            self._batch.boundary.append(migrate)
            self._batch.replaced.append((old, new))
            if keep_warm_s > 0:
                self._batch.warm.append(_Warm(old, new, renames, float(keep_warm_s)))
        return report

    # ------------------------------------------------------------ roll back to a warm predecessor (A67)

    def rollback(self, component: Component) -> Migration:
        """Put back the component `component` replaced, kept warm by `replace(..., keep_warm_s=)` or
        `promote(..., keep_warm_s=)`: at ONE step boundary, its State migrated back from `component` (the replace's
        renames inverted), with no second activate(); `component` is then deactivated. Refused once the old one is
        no longer warm (its keep_warm_s ran out, release(), a stop(), or `component` was replaced again)."""
        with self._lock:
            record = self._warm.get(id(component))
            if record is None or record.new is not component:
                why = self._cold.get(id(component), "it was not replaced with keep_warm_s, so nothing is kept warm")
                raise ValueError(f"live.rollback({path(component)}): no warm predecessor ({why}). Fix: "
                                 f"live.replace({path(component)}, OldClass(...)) loads the old version again (a cold "
                                 "rollback); a later update passes keep_warm_s= to replace or promote to roll back in "
                                 "one step")
            renames = None if record.renames is None else {new: old for old, new in record.renames.items()}
            return self.replace(component, record.old, renames)

    def release(self, component: Component) -> None:
        """Keep `component` and deactivate its warm predecessor now, before its keep_warm_s runs out."""
        with self._lock:
            record = self._warm.get(id(component))
            if record is None or record.new is not component:
                raise ValueError(f"live.release({path(component)}): it has no warm predecessor. Fix: release the "
                                 "component a replace(..., keep_warm_s=) or promote(..., keep_warm_s=) put in")
            self._let_go(record, "released by live.release()")

    def _let_go(self, record: _Warm, why: str, deactivate: bool = True) -> None:
        """Deactivate a warm predecessor (called holding the lock): its rollback is refused from now on, saying why.
        `deactivate=False`: it is running again (rolled back), only the record goes."""
        if self._warm.get(id(record.new)) is record:
            del self._warm[id(record.new)]
        if record.timer is not None:
            record.timer.cancel()
        self._cold[id(record.new)] = why
        run = self._deployment._live_run()
        if run is not None and deactivate:
            run.release(record.old)

    def _expire(self, record: _Warm) -> None:
        with self._lock:
            if self._warm.get(id(record.new)) is record:
                self._let_go(record, f"its keep_warm_s={record.keep_warm_s:g} ran out")

    # ------------------------------------------------------------ shadow a live component (A67)

    def shadow(self, component: Component, candidate: Component, name: str | None = None) -> Component:
        """Run `candidate` (same ports as `component`) on the SAME inputs, in the same group and step, with its
        outputs read by nobody: they reach the deployment's data recorder (`<path>.<port>`, beside the live one's,
        stamped with the same step time) and whatever a later `connect` gives them (a comparator), never the live
        component's readers. Returns the candidate; `promote(candidate)` or `drop(candidate)` ends the shadow."""
        _same_ports(component, candidate, "shadow")
        deployment = self._deployment
        parent = _parent_in(deployment, component, "shadow")
        if id(component) in self._shadows:
            raise ValueError(f"live.shadow({path(component)}, ...): it is itself a shadow. Fix: shadow the live "
                             "component it shadows")
        inputs: dict[str, list[PortRef]] = {}
        for system in _all_systems(deployment):
            for binding in system._bindings:
                if binding.dst.owner is component:
                    inputs.setdefault(binding.dst.name, []).append(binding.src)
        with self:
            self.add(candidate, name or f"{component._lk.name}_shadow", into=parent, place_with=component,
                     **{port: sources[0] if len(sources) == 1 else sources for port, sources in inputs.items()})
        self._shadows[id(candidate)] = component
        return candidate

    def promote(self, candidate: Component, renames: dict[str, str] | None = None, *,
                keep_warm_s: float = 0.0) -> Migration:
        """The shadow becomes the live one: `replace(component, candidate, renames, keep_warm_s=)` at ONE boundary,
        make-before-break with nothing left to make (the candidate already runs) and the live one's State migrated
        into it as replace does; its outputs then go to the live one's readers under the live one's name."""
        with self._lock:
            component = self._shadow_of(candidate, "promote")
            with self:
                self.remove(candidate)
                report = self.replace(component, candidate, renames, keep_warm_s=keep_warm_s)
            del self._shadows[id(candidate)]
            return report

    def drop(self, candidate: Component) -> None:
        """End a shadow: the candidate leaves and is deactivated; the live component never noticed it."""
        with self._lock:
            self._shadow_of(candidate, "drop")
            self.remove(candidate)
            del self._shadows[id(candidate)]

    def _shadow_of(self, candidate: Component, what: str) -> Component:
        component = self._shadows.get(id(candidate))
        if component is None or candidate._lk.parent is None:
            raise ValueError(f"live.{what}({path(candidate)}): it is not a running shadow. Fix: "
                             f"candidate = live.shadow(component, Candidate()), then live.{what}(candidate)")
        return component

    def connect(self, out_port: PortRef, in_port: PortRef) -> None:
        """Bind `in_port` to `out_port` (siblings in one System), as System.wire does, with its checks."""
        src, dst = as_ref(out_port), as_ref(in_port)
        parent = _parent_in(self._deployment, dst.owner, "connect")
        with self:
            self._batch.topology = True
            parent.wire(dst.owner, **{dst.name: src})

    def disconnect(self, in_port: PortRef) -> None:
        """Unbind `in_port` from its writer. Unless it is optional, connect it again in the same change."""
        dst = as_ref(in_port)
        parent = self._deployment if dst.owner is self._deployment else dst.owner._lk.parent
        bound = parent is not None and any(binding.dst == dst for binding in parent._bindings)
        if not bound:
            raise ValueError(f"live.disconnect({dst!r}): it is not connected in {path(self._deployment._system)}. "
                             "Fix: disconnect an input that has a writer")
        with self:
            self._batch.topology = True
            parent._bindings = [binding for binding in parent._bindings if binding.dst != dst]

    # ------------------------------------------------------------ tiers 0 and 1: what system.set_config/set_state call

    def _at_boundary(self, apply, what: str, top: Component) -> None:
        run = self._deployment._live_run()
        self._refuse_unless_live(run, what)
        if run is not None and run.stepping_here():
            # WHY not through the batch lock: a change in progress on another thread holds it while it waits for
            # this step to end; the run applies this one after the step instead (never mid-callback)
            run.change(apply)
            return
        with self:
            self._batch.boundary.append(apply)

    def _restart(self, leaf: Component, apply, what: str) -> None:
        """A restart-tier Config change (CONTRACT §15 A80): `apply` restarts `leaf` alone (deactivate, the new
        Config, activate) while only its own group waits, through the backend's `run.restart(leaf, fn)`. WHY not the
        boundary of every group: activate() may open a device for seconds, and "it shouldn't affect the other
        components at all" (Zach, 2026-12-11). At the one boundary instead when the backend has no such seam, when
        asked from inside a step (its group's lock is held there) or inside a `with deployment.live:` batch."""
        run = self._deployment._live_run()
        self._refuse_unless_live(run, what)
        restart = getattr(run, "restart", None)
        if run is None or restart is None or run.stepping_here():
            self._at_boundary(apply, what, leaf)
            return
        with self._lock:  # WHY: one change at a time, in the order a batch takes its locks (this one, then groups')
            if self._depth:
                self._at_boundary(apply, what, leaf)
            else:
                restart(leaf, apply)

    def _read(self, read):
        run = self._deployment._live_run()
        self._refuse_unless_live(run, "get_state")
        return read() if run is None else run.change(read, read=True)

    # ------------------------------------------------------------ the change itself

    def _refuse_unless_live(self, run, what: str) -> None:
        backend = self._deployment._backend
        if run is not None and "live" not in backend.CAPABILITIES:
            # WHY the backend's own words: the refusal says why and what is pending, not only "unsupported"
            why = getattr(backend, "LIVE_REFUSAL", "it declares no 'live' capability")
            raise LiveChangeUnsupported(
                f"{what} on running {path(self._deployment._system)}: not supported on this backend "
                f"({backend.NAME} {backend.VERSION}: {why}). Fix: stop(), change it, start() again; or run on inproc")

    def _commit(self, batch: _Batch) -> None:
        deployment = self._deployment
        run = deployment._live_run()
        try:
            self._refuse_unless_live(run, "a live change")
            plan = deployment._plan() if batch.topology else None  # every check of §4.3, on the changed graph
            if run is None:
                for apply in batch.boundary:
                    apply()
                return
            before = deployment._running_plan
            added, removed = [], []
            if plan is not None:
                old_leaves = {id(leaf): leaf for leaf in before.graph.leaves}
                new_leaves = {id(leaf): leaf for leaf in plan.graph.leaves}
                added = [leaf for key, leaf in new_leaves.items() if key not in old_leaves]
                removed = [leaf for key, leaf in old_leaves.items() if key not in new_leaves]
                natives = [path(leaf) for leaf in (*added, *removed) if leaf._lk_language != "python"]
                natives += [f"{path(edge.dst)}.{edge.dst_port}" for edge in _changed(before, plan)
                            if "native" in (edge.src._lk_language, edge.dst._lk_language)]
                if natives:
                    raise LiveChangeUnsupported(f"a live change touches the native box(es) {', '.join(natives)}: in "
                                                "v0 a running graph changes around Python components only. Fix: stop() "
                                                "and start() again")

            def at_boundary() -> None:
                for apply in batch.boundary:
                    apply()

            keep = [record.old for record in batch.warm if any(leaf is record.old for leaf in removed)]
            # WHY only when there is something to keep: a backend implementing the A56 seam alone runs unchanged
            run.change(at_boundary, plan, added, removed, batch.replaced, **({"keep": keep} if keep else {}))
        except BaseException:
            _put_back(deployment, batch.model)
            raise
        if plan is not None:
            deployment._running_plan = plan
            for leaf in added:
                leaf._lk.live = self
            for leaf in removed:
                leaf._lk.live = None
                record = self._warm.get(id(leaf))
                if record is not None:  # its replacement left: rolled back (the old one came back) or replaced again
                    back = any(came is record.old for came in added)
                    self._let_go(record, "it was rolled back" if back else "it was replaced or removed since",
                                 deactivate=not back)
            for record in batch.warm:
                if any(leaf is record.old for leaf in removed):
                    self._warm[id(record.new)] = record
                    self._cold.pop(id(record.new), None)
                    record.timer = threading.Timer(record.keep_warm_s, self._expire, (record,))
                    record.timer.daemon = True
                    record.timer.start()


_OPTIONS = {"process": "main", "host": None, "thread": None, "hz": None, "cpus": None, "fifo": None}


def _systems(top: System) -> list[System]:
    found, stack = [], [top]
    while stack:
        found.append(stack.pop())
        stack += [child for child in found[-1]._children.values() if isinstance(child, System)]
    return found


def _same_ports(old: Component, new: Component, what: str) -> None:
    """Refuse a replacement (or a shadow) whose ports differ from the running component's, naming each."""
    if not isinstance(old, Component) or not isinstance(new, Component):
        raise TypeError(f"live.{what}({old!r}, {new!r}): it takes the running component and its replacement "
                        f"(at {site()}). Fix: live.{what}(controller, ControllerV2())")
    if isinstance(old, System) or isinstance(new, System):
        raise TypeError(f"live.{what}: a leaf for a leaf; a System is replaced leaf by leaf, or removed and added")
    want, got = _ports(old), _ports(new)
    wrong = []
    for name, port in want.items():
        have = got.get(name)
        if have is None:
            wrong.append(f"no port {name!r} ({_side(port)})")
        elif have.output != port.output or type_name(have.type) != type_name(port.type):
            wrong.append(f"{name} is {_side(have)}, {path(old)}'s is {_side(port)}")
    wrong += [f"{name!r} ({_side(port)}) is not a port of {path(old)}" for name, port in got.items()
              if name not in want]
    if wrong:
        raise ValueError(f"live.{what}({path(old)}, {_impl(new)}): {'; '.join(wrong)}. Fix: a replacement has the "
                         "same ports (a new set of ports is live.remove + live.add)")


def _parent_in(deployment: Deployment, component: Component, what: str) -> System:
    if not isinstance(component, Component):
        raise TypeError(f"live.{what}({component!r}): it takes a component of {path(deployment._system)}")
    if component is deployment and what == "connect":  # A58: a declared input, written from outside
        return deployment
    parent = component._lk.parent
    if parent is None or not any(parent is system for system in _all_systems(deployment)):
        raise ValueError(f"live.{what}: {path(component)} is not in {path(deployment._system)}. Fix: name a "
                         "component of the deployed System")
    return parent


def _all_systems(deployment: Deployment) -> list[System]:
    """The deployed System tree, and the Deployment with what is outside the robot (A58)."""
    found = {id(system): system for system in [*_systems(deployment._system), *_systems(deployment)]}
    return list(found.values())  # A60: the robot is usually a child of the deployment too: once each


def _model(deployment: Deployment) -> dict[str, Any]:
    """The System tree's structure and the deployment's placement, as they are: what a refused change puts back."""
    systems = _all_systems(deployment)
    members = [child for system in systems for child in system._children.values()]
    return {
        "systems": [(system, dict(system._children), list(system._bindings), dict(system._exposed),
                     {name: system.__dict__[name] for name in system._children if name in system.__dict__})
                    for system in systems],
        "members": [(member, member._lk.name, member._lk.parent, member._lk.site) for member in members],
        "places": list(deployment._places), "swaps": list(deployment._swaps), "bound": dict(deployment._bound),
    }


def _put_back(deployment: Deployment, model: dict[str, Any]) -> None:
    known = {id(member) for member, *_ in model["members"]}
    for system in _all_systems(deployment):
        for child in system._children.values():
            if id(child) not in known:  # joined in the refused change: free again, as it was
                child._lk.parent = None
                system.__dict__.pop(child._lk.name, None)
    for system, children, bindings, exposed, attributes in model["systems"]:
        system._children, system._bindings, system._exposed = children, bindings, exposed
        system.__dict__.update(attributes)
    for member, name, parent, at in model["members"]:
        member._lk.name, member._lk.parent, member._lk.site = name, parent, at
    deployment._places, deployment._swaps, deployment._bound = model["places"], model["swaps"], model["bound"]


def _edge_key(edge: Edge) -> tuple:
    return id(edge.src), edge.src_port, id(edge.dst), edge.dst_port


def _changed(before: Plan, after: Plan) -> list[Edge]:
    old, new = {_edge_key(edge): edge for edge in before.graph.edges}, {_edge_key(e): e for e in after.graph.edges}
    return [edge for key, edge in old.items() if key not in new] + [e for key, e in new.items() if key not in old]


# ---------------------------------------------------------------- SIGTERM and SIGHUP (CONTRACT §15 A18)


class _Ended(BaseException):
    """Raised by the signal handler into a start() in progress on the main thread, so it unwinds through the backend,
    which stops what it had started."""

    def __init__(self, number: int) -> None:
        super().__init__(f"signal {number}")
        self.signal = number


class _Ending:
    """SIGTERM and SIGHUP end a deployment the way SIGINT does: every running deployment stops (each component's
    deactivate runs: a controller hands the arm back), then the process ends as the signal would have ended it.
    WHY (consumer-003): systemctl stop, kill and a transport stopping a Python process send SIGTERM, which ended a
    process with no deactivate. Installed by start() only where the application installed nothing (SIG_DFL: never over its
    own handler, nor over nohup's SIG_IGN); put back once no deployment runs. WHY re-raise rather than exit(143):
    systemd counts death by SIGTERM or SIGHUP as a clean stop, and an exit code of 143 as a failure."""

    SIGNALS = (signal.SIGTERM, signal.SIGHUP)

    def __init__(self) -> None:
        self.running: list[Deployment] = []
        self.starting = self.stops = 0  # start()s and stop()s in progress on the main thread
        self.pending: int | None = None  # a signal that came during a stop on the main thread

    def install(self) -> None:
        for number in self.SIGNALS:
            if signal.getsignal(number) == signal.SIG_DFL:
                signal.signal(number, self.handler)

    def handler(self, number: int, frame) -> None:
        if self.stops:
            self.pending = number  # the main thread is stopping a deployment: it ends the process when done
        elif self.starting:
            raise _Ended(number)
        else:
            self.end(number)

    def end(self, number: int) -> None:
        for deployment in reversed(self.running[:]):
            deployment.stop()
        self.restore()
        for stream in (sys.stdout, sys.stderr):
            try:
                stream.flush()
            except (AttributeError, OSError, ValueError):
                pass
        signal.raise_signal(number)  # SIG_DFL again: the process ends as the signal ends it

    def after_stop(self) -> None:
        if self.pending is not None:
            self.end(self.pending)
        elif not self.running:
            self.restore()

    def restore(self) -> None:
        for number in self.SIGNALS:
            if signal.getsignal(number) == self.handler:
                signal.signal(number, signal.SIG_DFL)


_ending = _Ending()


# ---------------------------------------------------------------- the datasheet (CONTRACT §4.4)


def _port_sheet(port) -> dict[str, Any]:
    from like_keras import codec

    if getattr(port, "json", False):  # CONTRACT §15 A69
        hash_value = f"{codec.json_hash(port.type):016x}"
    else:
        hash_value = f"{codec.schema_hash(message_type(port.type)):016x}" if is_message(port.type) else None
    return {
        "dir": "out" if port.output else "in",
        "type": type_name(port.type),
        "hash": hash_value,
        "queue": port.queue,
        "stale": port.stale,
        "lagged": port.lagged,
        "fresh": port.fresh,
        "optional": port.optional,
        **({"monitor": True} if getattr(port, "monitor", False) else {}),  # CONTRACT §15 A75: only when set
    }


def _real_leaves(system: System) -> list[str]:
    """Paths of the leaves that are definitely on real hardware: a `simulated` flag that is False, on the leaf, its
    Config, or an object it holds (a robot_msgs HardwareInterface / backend has `.simulated`).

    WHY only "definitely" (Zach, 2026-11-29: "deployment + Scenario in real life you don't control that though"): a
    scenario is refused on the real robot, never ignored. But neither real time nor the backend says sim or real (a
    sim runs in real time on inproc too), so with no flag set to False the deployment is not refused."""

    def marks(leaf: Component) -> Iterator[object]:
        yield getattr(type(leaf), "simulated", None)
        yield getattr(getattr(leaf, "params", None), "simulated", None)
        for value in vars(leaf).values():
            if not isinstance(value, (Component, type)):
                yield getattr(value, "simulated", None)

    return [path(leaf) for leaf in leaves_of(system) if any(mark is False for mark in marks(leaf))]


def _attach_module():
    import importlib

    return importlib.import_module("like_keras.attach")  # the module: the package attribute `attach` is lk.attach


def _datasheet(
    plan: Plan,
    backend: ModuleType,
    bound: dict[int, dict[str, str]] | None = None,
    world: dict[str, Any] | None = None,
    asked: dict[int, dict[str, str]] | None = None,
    name: str | None = None,
) -> dict[str, Any]:
    group_of = {id(leaf): group for group in plan.groups for leaf in group.leaves}

    def transport(edge: Edge) -> str:  # a call inside a group, a slot inside a process, else the backend's transport
        separate = group_of[id(edge.src)].process != group_of[id(edge.dst)].process
        return (
            "call"
            if not plan.crossing[edge]
            else backend.NAME
            if separate and "processes" in backend.CAPABILITIES
            else "slot"
        )

    def across(edge: Edge) -> str:
        """What the wire crosses, in plain words, as written (A64): the outermost boundary of the two addresses.
        WHY computer only with a process: one process runs on one computer (a backend starts it on its first
        group's), so two computers in one process read as the threads they are. WHY language under process: a
        wire between languages in one process (inproc's mixed_process) is a thread hand-over through the C ABI;
        between processes the transport carries it whatever the languages."""
        source, target = group_of[id(edge.src)], group_of[id(edge.dst)]
        if source is target:
            return "same thread"
        if source.process != target.process:
            return "across computers" if source.host != target.host else "across processes"
        return "across languages" if source.language != target.language else "across threads"

    def leaf_sheet(leaf: Component) -> dict[str, Any]:
        impl = getattr(type(leaf), "_lk_impl", f"{type(leaf).__module__}:{type(leaf).__qualname__}")
        params = json.loads(json.dumps(leaf._lk_params(), default=str))
        ports = {name: _port_sheet(port) for name, port in type(leaf)._lk_ports.items()}
        sync = getattr(type(leaf), "_lk_sync", None)  # each synced input's rule (like_keras.synced, §15 A65)
        for name, rule in (sync.sheet().items() if sync is not None else ()):
            ports[name]["synced"] = rule
        sheet = {"impl": impl, "language": leaf._lk_language, "params": params, "ports": ports}
        if config_marked(type(leaf).Params):  # A80: each field's apply tier; only when marked, so old hashes hold
            sheet["config_apply"] = config_tiers(type(leaf).Params)
        hooks = getattr(type(leaf), "_lk_hooks", frozenset())
        if hooks & set(LIFECYCLE_HOOKS):  # A88: only with a new hook, so every other sheet (and hash) is unchanged
            sheet["lifecycle_hooks"] = sorted(hooks)
        if bound is not None:  # P5: what was bound here and by which key; v0's sheet (no bind=) is unchanged
            sheet.update(bound.get(id(leaf), {"bound_by": "default"}))
        sheet.update((asked or {}).get(id(leaf), {}))  # A68: asked, why (and a swapped node's role, bound_by)
        return sheet

    ignored = [group for group in plan.groups if group.language == "python" and (group.fifo or group.cpus)]
    carrier = {"name": backend.NAME, "version": backend.VERSION, "capabilities": list(backend.CAPABILITIES)}
    sheet = {
        "like_keras": VERSION,
        "abi": ABI,
        "backend": carrier,
        # A64: the same, under the word that says what it is: what carries messages between processes. And whether
        # every process runs as a thread of this one (no "processes" capability: inproc), so no transport carries them
        "transport": {**carrier, "capabilities": list(backend.CAPABILITIES)},
        "one_process": "processes" not in backend.CAPABILITIES,
        "system": path(plan.system),
        "components": {path(leaf): leaf_sheet(leaf) for leaf in plan.graph.leaves},
        "edges": [
            {
                "src": f"{path(edge.src)}.{edge.src_port}",
                "dst": f"{path(edge.dst)}.{edge.dst_port}",
                "crosses": plan.crossing[edge] or "none",
                "across": across(edge),
                "transport": transport(edge),
                "at": edge.at,
            }
            for edge in plan.graph.edges
        ],
        "groups": [
            {
                "process": group.process,
                "host": group.host,
                "computer": group.host,  # A64: `host` is its old word, kept
                "thread": group.thread,
                "language": group.language,
                "hz": group.hz,
                "cpus": group.cpus,
                "fifo": group.fifo,
                "order": [path(leaf) for leaf in group.order],
            }
            for group in plan.groups
        ],
        "exposed": {
            **{name: str(ref) for name, ref in plan.graph.exposed_out.items()},
            **{name: ", ".join(map(str, refs)) for name, refs in plan.graph.exposed_in.items()},
        },
        # A74: the TCP listener only when $LK_ATTACH_TCP asks for one (attach.tcp_listen refuses an unsafe bind)
        # A77: served under a held name (like_keras.names.own / serve_as) instead of the system's, when given
        "attach": {"socket": backend.address(name or path(plan.system)), **(_attach_module().tcp_listen() or {}),
                   **({"name": name} if name else {})},
        "ignored": [
            f"fifo/cpus of the Python group placed at {group.at}: not applied; a GIL-holding thread at "
            "SCHED_FIFO inverts priorities (CONTRACT D7)"
            for group in ignored
        ],
    }
    sheet.update(world or {})  # A55: the scene, only when given (never the scenario: reset)
    sheet["hash"] = hashlib.sha256(json.dumps(sheet, sort_keys=True, default=str).encode()).hexdigest()
    return sheet
