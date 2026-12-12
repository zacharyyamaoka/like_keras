"""Component, In, Out: a black box with typed ports (CONTRACT §4.1); `native`, a C++ box read from its .so (§4.5).

A component names its inputs and outputs and nothing else: never a peer, a transport, a thread or a host. Who
feeds it is a System's business, where it runs a Deployment's. Importing this module imports no message package (lean
core): port types may be registry names of a message catalogue (robot_msgs is the first), resolved when a plan is built.
"""

from __future__ import annotations

import collections
import copy
import dataclasses
import difflib
import functools
import inspect
import logging
import os
import re
import sys
import threading
import typing
import warnings
from collections.abc import Mapping
from typing import Any, Generic, TypeVar

from like_keras import catalogue

T = TypeVar("T")
ABI = 1
STANDARD_METRICS = frozenset({"steps", "step_p50_s", "step_p99_s", "step_max_s", "period_error_p99_s", "overruns"})
PER_PORT_METRICS = ("input_age_s.", "drops.", "refused_writes.")
MATCH_RULES = ("latest", "nearest", "interpolate")  # In(match=...): like_keras.synced (CONTRACT §15 A65)
MEMBERS = frozenset({"forward", "Params", "params", "activate", "deactivate", "now", "period", "metric", "update",
                     "batch_wire", "inputs", "outputs", "i", "o", "config", "Config", "State", "migrate", "send",
                     "runtime_report", "log_record", "forward_raised", "reconfigure", "configure", "cleanup",
                     "shutdown", "on_error"})
# CONTRACT §15 A88: the optional lifecycle hooks, found by name and never defined on Component (Zach, 2026-12-12: "I like
# the 1 optional hooks that feels like what unity does. we keep our fundamental classes pure"): an absent hook costs
# nothing, and §3's surface count is unchanged (the A80 `reconfigure` precedent). activate/deactivate are Component's.
LIFECYCLE_HOOKS = ("configure", "cleanup", "shutdown", "on_error")
LIFECYCLE_STATES = ("unconfigured", "inactive", "active", "finalized", "error_processing")
# WHY refused, not read: `on_configure` would be taken for the callback of an input named `configure` (I1), and
# `on_activate` silently never called; the ROS 2 spelling is the likeliest slip of anyone coming from rclcpp_lifecycle
ROS_SPELLINGS = {"on_configure": "configure", "on_activate": "activate", "on_deactivate": "deactivate",
                 "on_cleanup": "cleanup", "on_shutdown": "shutdown"}
# WHY a native box keeps three streams (CONTRACT §15 A75): the C ABI v1 (cpp/include/like_keras/abi.h) hands the host
# a log, a health and a metrics record per take round, computed in the C++ runtime. Those are the .so's own outputs, so
# its proxy class declares them as ordinary Outs; a Python Component declares none. Moving the C++ rounds onto hooks
# too is a later ABI change (it rebuilds every .so).
NATIVE_STREAMS = {"log": "std/LogRecord", "health": "std/DiagnosticRecord", "metrics": "std/Metrics"}


def site(depth: int = 2) -> str:
    """`file.py:line` of the user's call: every wiring failure names the call that caused it (CONTRACT §4.3)."""
    frame = sys._getframe(depth)
    return f"{frame.f_code.co_filename.rsplit('/', 1)[-1]}:{frame.f_lineno}"


_PACKAGE = os.path.dirname(os.path.abspath(__file__)) + os.sep
_blocks = threading.local()  # the open `with lk.System(...)` blocks of this thread, innermost last


def user_site() -> str:
    """`file.py:line` of the first frame outside like_keras: where a component was made or called, however deep the
    library's own frames go (a System's __init__, lk.native)."""
    frame = sys._getframe(1)
    while frame.f_back is not None and frame.f_code.co_filename.startswith(_PACKAGE):
        frame = frame.f_back
    return f"{frame.f_code.co_filename.rsplit('/', 1)[-1]}:{frame.f_lineno}"


def open_block():
    """The innermost System open as a `with` block on this thread, or None."""
    stack = getattr(_blocks, "stack", None)
    return stack[-1] if stack else None


def is_ref(value) -> bool:
    return isinstance(value, PortRef) or getattr(value, "_lk_ref", None) is not None


def is_ref_list(value, where: str, at: str) -> bool:
    """A list (or tuple) of ports: several writers into one input (CONTRACT §15 A53), `recorder(image=[a.image,
    b.image])`. A list holding anything but ports is refused naming it, never read as a value."""
    if not isinstance(value, (list, tuple)) or not any(is_ref(item) for item in value):
        return False
    for item in value:
        if not is_ref(item):
            raise TypeError(f"{where} holds {item!r}, not a port (at {at}). Fix: a list of writers holds only "
                            "ports, e.g. [overhead.image, front.image]")
    return True


def call_wires(component, args: tuple, inputs: dict) -> bool:
    """P1, the call form: inside `with lk.System(...)` a call with ports is wiring (True); outside, a call with values
    runs the component (False). WHY two hard errors and no silent switch: one call with two meanings must never pick
    the other one quietly, and an agent reading the error must see the fix."""
    at, name = user_site(), component._lk.name
    block = open_block()
    if args and block is None:
        port = next((arg for arg in args if is_ref(arg)), None)
        if port is not None:
            raise TypeError(f"{name}({as_ref(port)!r}) passes a port outside a System (at {at}): a call with ports "
                            f'wires. Fix: call it inside `with lk.System("...") as s:`')
        example = (component._lk_input_names() or ("input",))[0]
        raise TypeError(f"{name}(...) got {len(args)} positional argument(s) (at {at}). Fix: name each input, e.g. "
                        f"{name}({example}=...): a new port must never break a caller")
    if args:
        inputs = {**bind_positional(component, args, inputs, at), **inputs}
    ports = [key for key, value in inputs.items() if is_ref(value) or is_ref_list(value, f"{name}({key}=[...])", at)]
    if block is None:
        if ports:
            raise TypeError(f"{name}({ports[0]}=...) passes a port outside a System (at {at}): a call with ports "
                            f'wires. Fix: call it inside `with lk.System("...") as s:`')
        return False
    values = [key for key in inputs if key not in ports]
    if values:
        raise TypeError(f"{name}({values[0]}=...) passes a value inside `with lk.System(...)` (at {at}), where a "
                        "call wires. Fix: pass a port (e.g. arm.state), or call it outside the block to run it")
    block._lk_call(component, inputs, at)
    return True


def bind_positional(component, args: tuple, inputs: dict, at: str) -> dict:
    """The outside rule (inside-view README §2): in a block, a positional port binds to the input of its own name, so
    `world_model(sensors.obs, actor.action)` wires `obs` and `action`. WHY by name, never by position: reordering the
    arguments never changes the graph, and adding an input never breaks a caller (the two reasons positional binding
    was refused in 2025)."""
    name, names, bound = component._lk.name, component._lk_input_names(), {}
    for arg in args:
        if not is_ref(arg):
            raise TypeError(f"{name}({arg!r}) passes a value inside `with lk.System(...)` (at {at}), where a call "
                            "wires. Fix: pass a port (e.g. arm.state), or call it outside the block to run it")
        ref = as_ref(arg)
        if ref.name not in names:
            raise TypeError(f"{name}({ref!r}): {name} has no input {ref.name!r}; its inputs are "
                            f"{', '.join(names) or 'none'} (at {at}). Fix: name it, {name}(<input>={ref!r})")
        if ref.name in bound or ref.name in inputs:
            raise TypeError(f"{name}({ref!r}, ...) binds input {ref.name!r} twice (at {at}). Fix: pass each input once")
        bound[ref.name] = arg
    return bound


def snake(name: str) -> str:
    return re.sub(r"(?<=[a-z0-9])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])", "_", name).lower()


def message_type(kind):
    """The class behind a port type: a catalogue's registry name ("control/ServoState", "flow/Bale") resolves here,
    lazily (like_keras.catalogue, CONTRACT §15 A61)."""
    if isinstance(kind, str):
        if kind.startswith("python:"):  # CONTRACT §15 A69: a JSON-text port's plain Python type, as type_name writes it
            return _python_type(kind)
        return catalogue.lookup(kind)
    return kind


def _python_type(name: str) -> type:
    """`python:module.Name` (type_name's spelling of a non-catalogue class) back to the class: the longest importable
    module prefix, then attributes."""
    import importlib

    dotted = name.removeprefix("python:").split(".")
    for cut in range(len(dotted) - 1, 0, -1):
        try:
            found: Any = importlib.import_module(".".join(dotted[:cut]))
        except ImportError:
            continue
        for part in dotted[cut:]:
            found = getattr(found, part)
        return found
    raise LookupError(f"{name}: no importable module in it")


def type_name(kind) -> str:
    """`control/ServoState` for a catalogue's message type, `python:module.Name` for any other Python object."""
    if isinstance(kind, str):
        return kind
    return getattr(kind, "type_name", None) or f"python:{kind.__module__}.{kind.__qualname__}"


def is_message(kind) -> bool:
    return isinstance(kind, str) or hasattr(kind, "type_name") and catalogue.is_message(kind)


class _Port(Generic[T]):
    """A port declared as a class attribute; on an instance it reads back as a PortRef, used only for wiring."""

    def __init__(
        self,
        kind,
        output: bool,
        queue: int | None = None,
        stale: float | None = None,
        lagged: bool = False,
        fresh: bool = False,
        monitor: bool = False,
    ) -> None:
        self.type, self.output, self.queue, self.stale, self.lagged = kind, output, queue, stale, lagged
        self.fresh = fresh
        self.monitor = monitor  # an Out for the monitoring tools (Out(monitor=True), CONTRACT §15 A75)
        self.at, self.match, self.within = None, None, None  # a synced input's rule (In(at=...), §15 A65)
        self.name, self.hash = "", None  # hash: what a native .so declared (CONTRACT §6.3), checked against ours
        # WHY optional (CONTRACT §15 A11): an attach proxy mirrors every exposed In before anyone knows whether this
        # client writes; such an input may stay unwired, gets no slot, and forward gets None for it (A32).
        self.optional = False
        self.json = False  # CONTRACT §15 A69: a native .so's JSON-text port (lk::Json<Tag>)

    def __set_name__(self, owner: type, name: str) -> None:
        self.name = name

    def __get__(self, instance, owner=None):
        return self if instance is None else PortRef(instance, self.name)


class In(_Port[T]):
    def __init__(
        self,
        type: type[T],
        *,
        queue: int | None = None,
        stale: float | None = None,
        lagged=False,
        fresh=False,
        optional=False,
        at: str | None = None,
        match: Any = None,
        within: float | None = None,
    ) -> None:
        if queue is not None and (isinstance(queue, bool) or not isinstance(queue, int) or queue < 1):
            raise ValueError(f"In(queue={queue!r}): a queue holds n >= 1 messages; queue=None is latest")
        # WHY at / match / within (CONTRACT §15 A65; Zach, 2026-12-02: "a lead input with the rule written on the
        # port"): the input named by at= leads, and this one is given as it was at that message's stamp. The matching
        # is like_keras.synced's; here the options are only checked and kept. queue= is how many are remembered.
        if at is None and (match is not None or within is not None):
            raise ValueError("In(match=..., within=...) needs at=: the input that leads, e.g. at=\"frame\" (the step "
                             "then runs once per message on it). For inputs that must all be within a tolerance of "
                             "each other, with no lead, write @synced(within=...) on the function")
        if at is not None:
            wrong = "lagged" if lagged else "fresh" if fresh else "stale" if stale is not None else ""
            if wrong:
                raise ValueError(f"In(at={at!r}, {wrong}=...): a synced input is matched at the lead's stamp, so "
                                 f"{wrong} has no meaning on it; within= is how far from that stamp a reading may be")
            match = "latest" if match is None else match
            if not (callable(match) or match in MATCH_RULES):
                raise ValueError(f"In(match={match!r}): the rules are {', '.join(MATCH_RULES)}, or a function "
                                 "rule(lead, readings, within)")
            if within is not None and not within >= 0:
                raise ValueError(f"In(within={within!r}): within is a time in seconds, >= 0")
        if stale is not None and not stale > 0:
            raise ValueError(f"In(stale={stale!r}): stale is an age in seconds, > 0")
        if lagged and queue is not None:
            raise ValueError("In(lagged=True, queue=...): a lagged input reads the previous step's latest value")
        # WHY fresh (CONTRACT §15 A25): forward gets None unless a value arrived since its last step, as C++ take()
        # says, so a plan sent again counts again and a swap counts the same; a queue's messages are each new already
        if fresh and queue is not None:
            raise ValueError("In(fresh=True, queue=...): every queued message is new already; fresh is for a latest input")
        super().__init__(type, False, queue, stale, lagged, bool(fresh))
        # WHY optional= (CONTRACT §15 A32, consumer-015): A23's meaning in Python, so the Python peer of a C++ box with
        # an optional input swaps in one line: it may stay unwired, and forward then gets None for it
        self.optional = bool(optional)
        self.at, self.match, self.within = at, match, within


class Out(_Port[T]):
    """An output. `monitor=True` marks a stream for the monitoring tools (`lk top`, the attach socket's monitor channel,
    a transport backend's gateway): a domain's health, log or metrics port, whatever it names it. WHY a flag, not a name (CONTRACT
    §15 A75; Zach, 2026-12-10: "maybe someone wants to call them something else for example in robotics domain we call
    health like dx"): the tools find these streams by what the component says of them, never by a port name like_keras
    would have to reserve."""

    def __init__(self, type: type[T], *, monitor: bool = False) -> None:
        super().__init__(type, True, monitor=bool(monitor))


class PortRef:
    """`planner.state`: a port of one component instance, named for wiring (never read for data)."""

    __slots__ = ("owner", "name")

    def __init__(self, owner: Component, name: str) -> None:
        self.owner, self.name = owner, name

    def __repr__(self) -> str:
        return f"{path(self.owner)}.{self.name}"

    def __eq__(self, other: object) -> bool:
        return isinstance(other, PortRef) and other.owner is self.owner and other.name == self.name

    def __hash__(self) -> int:
        return hash((id(self.owner), self.name))

    def __getattr__(self, name: str):
        if name in ("publish", "read", "value"):  # the live calls of like_keras.live_io (CONTRACT §15 A63)
            raise AttributeError(f"{self!r}.{name}: a port names itself for wiring; it carries data only as "
                                 "self.i.<port> / self.o.<port> inside a step marked @live_io (like_keras.live_io)")
        raise AttributeError(name)


def as_ref(port) -> PortRef:
    """A PortRef from `planner.state`, or from `component.log` when the component declares a port named `log` (the
    logger then stands for it in wiring)."""
    ref = port if isinstance(port, PortRef) else getattr(port, "_lk_ref", None)
    if ref is None:
        raise TypeError(f"{port!r} is not a port: wire a port of a component, e.g. arm.state")
    return ref


def path(component: Component) -> str:
    names, top = [], component
    while component is not None:
        names.append(component._lk.name)
        top, component = component, component._lk.parent
    # WHY (A60): a Deployment at the top is the machine itself, so it names nothing below it: `cell.desk`, as before the
    # robot became its child (A58's paths, datasheets and hashes stay), and `robot.hw.j1` for a slotted one. Nested in
    # a fleet it is a child like any other and is named: `bam.pilot.site_a.robot.hw.j1`.
    if len(names) > 1 and getattr(type(top), "_lk_unnamed_at_top", False):
        names.pop()
    return ".".join(reversed(names))


class ComponentState:
    """Where a component sits in the tree, and what the runtime saw of it (CONTRACT §8). The runtime writes it; once a
    second, off the step, it is read into a RuntimeReport for the component's `runtime_report` hook (§15 A75)."""

    def __init__(self, name: str) -> None:
        self.name, self.parent, self.site = name, None, ""
        self.live = None  # the running Deployment's `live` while one runs it (CONTRACT §15 A56), else None
        self.block = None  # the open `with lk.System(...)` it joins when that block closes (P1)
        self.reset()

    def reset(self) -> None:
        self.mode, self.now, self.steps, self.started = "initialization", 0.0, 0, 0.0
        # A88: where it sits in the managed lifecycle (unconfigured, inactive, active, finalized, error_processing).
        # WHY a field of its own, never mixed into `mode`: mode is the health word a domain may replace (A75); the
        # lifecycle is the runtime's fact, which a domain projects onto its own words (robot_components, PEP 0007)
        self.lifecycle = "unconfigured"
        self.period = 0.0  # the group's, set before activate (CONTRACT §15 A20)
        self.durations: list[float] = []
        self.period_errors: list[float] = []
        self.overruns = self.overruns_reported = 0
        self.stale: set[str] = set()
        self.ages: dict[str, float] = {}
        self.warning: str | None = None  # the last warning logged this period
        self.logged_error: str | None = None  # the last error logged this period
        self.error: str | None = None  # why forward raised, held for good
        self.custom: dict[str, float] = {}
        self.sinks: dict = {}  # output port -> [sink(value, sent)]: where `send` delivers, set by the runtime
        self.hooking = False  # a log_record hook is running: a line it logs is not handed to it again


@dataclasses.dataclass(frozen=True)
class RuntimeReport:
    """What the runtime saw of one component since its last report, about once a second (CONTRACT §15 A75). Plain
    numbers and words, never a message type: what a domain makes of it (a health record, a metrics record, a status
    line) and which port it goes out on is the domain's.

    `numbers` holds `steps`, `step_p50_s`, `step_p99_s`, `step_max_s`, `period_error_p99_s`, `overruns` (since start),
    `input_age_s.<input>` per latest input, `drops.<input>` per queue input, then the component's own `metric()`s.
    `stale_inputs` are the inputs read stale this period, `overruns` the ticks skipped this period, `warning` and
    `logged_error` the last warning and error `self.log` took this period, `error` why forward raised (held for good)."""

    path: str
    now: float
    mode: str  # initialization, operational, offline; maintenance while inactive (A88)
    uptime_s: float
    numbers: Mapping[str, float]
    stale_inputs: tuple[str, ...] = ()
    overruns: int = 0
    warning: str | None = None
    logged_error: str | None = None
    error: str | None = None
    lifecycle: str = "active"  # A88: unconfigured, inactive, active, finalized, error_processing (last: positions keep)


_hook = threading.local()  # .at: the time a hook running on this thread sends at (the report's, not the last step's)


class Component:
    """A black box: typed `In`/`Out` class attributes, a `forward`, frozen `Params`. It has exactly the ports it
    declares: like_keras gives it none (CONTRACT §15 A75). What the runtime sees of it reaches it through three hooks
    that name no port (`runtime_report`, `log_record`, `forward_raised`), and it sends on its own ports with `send`.

    WHY empty (Zach, 2026-12-10): "the base like keras Component shouldn't declare any ports by default in my view that
    should be completely up to the domain"; "I just want to keep it completely empty though. maybe someone wants to
    call them something else for example in robotics domain we call health like dx"; "yes go fully domain owned get
    rid of facilities". The robotics domain's standard ports are robot_components.RobotComponent's."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        """No parameters. A component with parameters declares a @dataclass(frozen=True) class Params."""

    _lk_language = "python"
    _lk_ports: dict[str, _Port] = {}
    _lk_ins: tuple[str, ...] = ()
    _lk_outs: tuple[str, ...] = ()
    _lk_callbacks: tuple[str, ...] = ()  # the inputs that have an on_<input> callback, in definition order (I1)
    _lk_synced_callbacks: dict[str, tuple[str, ...]] = {}  # a @synced callback's input -> the inputs matched to it
    _lk_config_name = "Params"  # what the author called it: Config (Zach, 2026-11-29) or Params (the old name)
    _lk_state: type | None = None  # the nested State dataclass, when the component declares one (CONTRACT §15 A54)
    _lk_hooks: frozenset[str] = frozenset()  # A88: the lifecycle hooks the class implements (activate/deactivate: overridden)

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        _check_hook_names(cls)
        _read_config_state(cls)
        if cls._lk_language == "python":
            _read_callbacks(cls)
            # inputs that belong together in time (like_keras.synced, CONTRACT §15 A65): a rule on a port (at=), or
            # @synced on forward or on a callback. WHY before the recipe hook: the two do not mix, and it says so.
            if (getattr(cls.forward, "_lk_synced", None) is not None or getattr(cls, "_lk_synced_callbacks", None)
                    or any(getattr(value, "at", None) is not None for klass in cls.__mro__
                           for value in vars(klass).values() if isinstance(value, _Port))):
                from like_keras import synced

                synced.install(cls)
            # a step written as a recipe (like_keras.live_io, CONTRACT §15 A63): its class gets the live calls
            install = getattr(cls.forward, "_lk_install", None)
            if install is not None:
                install(cls)
        ports: dict[str, _Port] = {}
        for klass in reversed(cls.__mro__):
            ports.update({name: value for name, value in vars(klass).items() if isinstance(value, _Port)})
        clashes = [name for name in ports if name in MEMBERS]
        if clashes:
            raise TypeError(f"{cls.__qualname__}: port {clashes[0]!r} collides with a Component member; rename it")
        if cls._lk_state is not None and "state" in ports:
            # WHY refused (Zach, 2026-11-29: "the port names for me should carry their semantic meaning"): with a
            # State, `self.state` is what the component carries, and a port of that name would shadow it
            raise TypeError(f"{cls.__qualname__}: port 'state' collides with self.state ({cls.__qualname__}.State). "
                            "Fix: name the port for what it carries, e.g. joint_feedback or item_estimate")
        cls._lk_ports = ports
        cls._lk_ins = tuple(name for name, port in ports.items() if not port.output)
        cls._lk_outs = tuple(name for name, port in ports.items() if port.output)
        data = [index for index, name in enumerate(cls._lk_outs) if not ports[name].monitor]
        cls._lk_data_outs = data[-1] + 1 if data else 0  # the outputs a forward must return (step_values)
        if "Outputs" not in vars(cls) and (cls._lk_ins or cls._lk_outs):  # what update() returns; a System has none
            cls.Outputs = collections.namedtuple(f"{cls.__name__}Outputs", cls._lk_outs)
        if not (dataclasses.is_dataclass(cls.Params) and cls.Params.__dataclass_params__.frozen):
            named = "Config" if cls._lk_config_name == "Config" else "Params"
            raise TypeError(f"{cls.__qualname__}.{named} must be a @dataclasses.dataclass(frozen=True)")
        if any(field.name == "config" for field in dataclasses.fields(cls.Params)):
            raise TypeError(f"{cls.__qualname__}: a Config field named 'config' would hide {cls.__name__}(config=...). "
                            "Fix: rename the field")
        forward = cls.forward
        if forward is not Component.forward and cls._lk_language == "python":
            code = forward.__code__
            names = set(code.co_varnames[1 : code.co_argcount + code.co_kwonlyargcount])
            if not code.co_flags & 0x08 and names != set(cls._lk_ins):  # 0x08: **kwargs
                raise TypeError(
                    f"{cls.__qualname__}.forward takes ({', '.join(sorted(names))}) but its inputs are "
                    f"({', '.join(cls._lk_ins)}): name forward's arguments after the In ports"
                )
        cls._lk_hooks = _lifecycle_hooks(cls)

    def __init__(self, config: Any = None, **params: Any) -> None:
        """Final: `self.config = type(self).Config(**params)`, or the given `config=` whole (what calibrate returns);
        `self.params` is the same object (the old name). With a nested State, `self.state = State()`. Subclasses
        open resources in `activate`, not here."""
        cls = type(self)
        if config is not None:
            if params:
                raise TypeError(f"{cls.__name__}(config=..., {next(iter(params))}=...): give the whole config or its "
                                f"fields, not both. Fix: {cls.__name__}(config=dataclasses.replace(config, "
                                f"{next(iter(params))}=...))")
            if not isinstance(config, cls.Params):
                raise TypeError(f"{cls.__name__}(config={type(config).__name__}(...)): it takes a "
                                f"{cls.__name__}.{cls._lk_config_name}. Fix: {cls.__name__}.{cls._lk_config_name}(...)")
        else:
            config = cls.Params(**params)
        self.__dict__["config"] = self.__dict__["params"] = config
        if cls._lk_state is not None:
            self.__dict__["state"] = cls._lk_state()
        self._lk = ComponentState(snake(cls.__name__))
        # WHY a logger on every component, and no port behind it (CONTRACT §15 A75): logging is Python's own facility,
        # not a port; a domain that wants its lines on a port hears each one in `log_record` and sends it there
        self.log = _Log(self)
        block = open_block()
        if block is not None:  # P1: made inside `with lk.System(...)`, it joins that System when the block closes
            block._lk_join(self, user_site())

    def forward(self, **inputs: Any) -> Any:
        """One step: inputs by name in; one Out returns its value, several a tuple; None is not sent."""
        raise NotImplementedError(f"{type(self).__qualname__} defines no forward()")

    def activate(self) -> None:
        """Create state, open devices. Raise to refuse: the group never starts (CONTRACT §5.7)."""

    def deactivate(self) -> None:
        """Release devices. Must not raise."""

    def now(self) -> float:
        """This step's scheduled time in seconds: epoch in real time, logical under lockstep, 0.0 when eager."""
        return self._lk.now

    def period(self) -> float:
        """The group's period in seconds (1 / hz), 0.0 in a rate-less group or eager; valid from activate() on.
        WHY (CONTRACT §15 A20): a component refuses in activate a placement it cannot serve (a bus exchange
        longer than the tick), before anything moves, instead of showing it as overruns afterwards."""
        return self._lk.period

    def metric(self, name: str, value: float) -> None:
        """A number of its own, handed to `runtime_report` with the runtime's (which it may not shadow), about once a
        second: `report.numbers[name]`."""
        if name in STANDARD_METRICS or name.startswith(PER_PORT_METRICS):
            raise ValueError(f"metric {name!r} is a standard metric (CONTRACT §8); give yours another name")
        self._lk.custom[name] = float(value)

    def send(self, port: str, value: Any) -> None:
        """Send `value` on one of its own output ports from outside forward: from a hook, a logging handler, another
        thread. It reaches every reader as a value forward returned would; None is not sent. Unplaced (an eager call,
        update()), nothing reads it and it goes nowhere. WHY (CONTRACT §15 A75): with no facility ports, the runtime
        writes nothing on the component's behalf; a domain's health or log port is fed by the component itself."""
        spec = type(self)._lk_ports.get(port)
        if spec is None or not spec.output:
            outs = ", ".join(type(self)._lk_outs) or "none"
            raise ValueError(f"{path(self)}.send({port!r}, ...): {type(self).__name__} has no output {port!r}; its "
                             f"outputs: {outs}. Fix: declare {port} = lk.Out(<type>) on the class")
        if value is None:
            return
        sinks, sent = self._lk.sinks.get(port, ()), getattr(_hook, "at", None)
        for sink in tuple(sinks):
            sink(value, self._lk.now if sent is None else sent)

    def runtime_report(self, report: RuntimeReport) -> None:
        """Hook: what the runtime saw of this component since the last report, about once a second (once a logical
        second under lockstep), off the step, and once more when it stops. The default does nothing. A domain
        overrides it to publish health, metrics or a status on ports it declares (`self.send`)."""

    def log_record(self, record: logging.LogRecord) -> None:
        """Hook: every line `self.log` takes, on the thread that logged it. The default does nothing (warnings and errors
        still reach the `like_keras` logger). A line this hook logs itself is not handed back to it."""

    def forward_raised(self, error: BaseException) -> None:
        """Hook: forward raised `error`, on the group's thread, before the group stops (CONTRACT §5.7). The default does
        nothing; the runtime has already logged it, and every later report carries it in `report.error`."""

    @classmethod
    def migrate(cls, old_state: Any, renames: dict[str, str] | None = None) -> Any:
        """The State this class starts from when it replaces a running component (CONTRACT §15 A56): by default the
        same State type is copied, another one is copied field by field by name (`renames={"old": "new"}` for a
        field that changed its name), and a field nothing maps to keeps its default. Override it to convert by hand.
        WHY a classmethod of the NEW component, not a method of the State: the State stays plain data, and the class
        taking over knows what it needs, as Erlang's code_change lives in the new module, not in the record."""
        return migrate_state(old_state, cls, renames, own=False).state

    def __call__(self, *args: Any, **inputs: Any) -> Any:
        """Eager: forward on plain values, now() = 0.0, no backend, no thread (a component tested alone). Inside
        `with lk.System(...)` the same call with ports is the wiring: `planner(state=arm.state)`, or by name-matched
        position `planner(arm.state)`, all inputs at once or one at a time. It returns ONE object holding every output
        port: `planner_out.trajectory` (the outside rule). Read it by attribute: unpacking works, but a new output port
        shifts it."""
        if call_wires(self, args, inputs):
            result = self.outputs
            open_block()._block.returned.append((result, self))  # names a component nobody holds after its *_out
            return result
        if type(self)._lk_callbacks:
            self._lk_activate_inline()
        self._lk.now = 0.0
        return self.forward(**inputs)

    @property
    def outputs(self) -> Any:
        """Every output port, by name, for wiring (never data): `world_model.outputs.state`; the call returns it too."""
        names = self._lk_output_names()
        return _ports_type(type(self).__name__ + "Out", names)(*(PortRef(self, name) for name in names))

    @property
    def inputs(self) -> Any:
        """Every input port, by name, for wiring one at a time or a DAG: `world_model.inputs.obs`."""
        names = self._lk_input_names()
        return _ports_type(type(self).__name__ + "In", names)(*(PortRef(self, name) for name in names))

    o = outputs  # the short forms: world_model.o.state, world_model.i.obs
    i = inputs

    def update(self, **inputs: Any) -> Any:
        """Inline, as plain Python: one step on this tick's values (an input left out did not arrive), no graph, no
        backend, no thread; activate() runs before the first. Each on_<input> callback whose input arrived runs, in
        definition order (I1), else forward. Returns `type(self).Outputs`, None where nothing was sent."""
        cls = type(self)
        unknown = [name for name in inputs if name not in cls._lk_ins]
        if unknown:
            raise TypeError(f"{path(self)}.update({unknown[0]}=...): no such input; its inputs: "
                            f"{', '.join(cls._lk_ins) or 'none'}")
        self._lk_activate_inline()
        self._lk.now = 0.0
        result = self.forward(**{name: inputs.get(name) for name in cls._lk_ins})
        return cls.Outputs(*step_values(cls, result))

    def batch_wire(self, *how: Any) -> None:
        """Fan one named output of many components into one input of this one, inside a block:
        `logger.batch_wire(".log", [planner, arm, cell])`, or `aggregator.batch_wire([planner, arm], ".diagnostics")`.
        The input is the one of the same name, else this component's only input. A System in the list contributes its
        own port of that name; one it does not expose is that port of every component inside it that has one
        (CONTRACT §15 A21, by name since A75)."""
        at, name = user_site(), self._lk.name
        names = [item for item in how if isinstance(item, str)]
        members = [item for item in how if isinstance(item, (list, tuple))]
        if len(how) != 2 or len(names) != 1 or len(members) != 1:
            raise TypeError(f"{name}.batch_wire{how!r} (at {at}): it takes one port name and one list of components. "
                            f"Fix: {name}.batch_wire('.log', [a, b])")
        port, block = names[0].removeprefix("."), open_block()
        if block is None:
            raise TypeError(f"{name}.batch_wire(...) outside a System (at {at}): it wires. Fix: call it inside "
                            '`with lk.System("...") as s:`')
        ins = self._lk_input_names()
        target = port if port in ins else ins[0] if len(ins) == 1 else None
        if target is None:
            raise TypeError(f"{name}.batch_wire({names[0]!r}, ...) (at {at}): {name} has inputs "
                            f"{', '.join(ins) or 'none'}, none named {port!r}. Fix: give it one input, or one "
                            f"named {port}")
        sources = []
        for member in members[0]:
            if not isinstance(member, Component):
                raise TypeError(f"{name}.batch_wire: {member!r} is not a component (at {at})")
            if port not in member._lk_output_names() and not _fans(member, port):
                raise TypeError(f"{name}.batch_wire({names[0]!r}, ...): {member._lk.name} has no output {port!r}; its "
                                f"outputs: {', '.join(member._lk_output_names()) or 'none'} (at {at}). "
                                "Fix: drop it from the list, or wire it on its own")
            sources.append(PortRef(member, port))
        block._lk_fan(self, target, sources, at)

    def _lk_activate_inline(self) -> None:
        if not self.__dict__.get("_lk_inline_active"):
            self.activate()
            self.__dict__["_lk_inline_active"] = True

    def _lk_input_names(self) -> tuple[str, ...]:
        return type(self)._lk_ins

    def _lk_output_names(self) -> tuple[str, ...]:
        return type(self)._lk_outs

    def __getattr__(self, name: str):
        if name.startswith("_"):
            raise AttributeError(name)
        ports = ", ".join(type(self)._lk_ports) or "none"
        raise AttributeError(f"{path(self)} has no port or member {name!r}; its ports: {ports}")

    def _lk_params(self) -> dict[str, Any]:
        return dataclasses.asdict(self.params)


@dataclasses.dataclass
class Migration:
    """What a replace carried from the old component's State into the new one's (CONTRACT §15 A56). Nothing is
    dropped silently: `defaulted` lists the new fields nothing mapped to (they kept their defaults), `dropped` the
    old fields carried nowhere. `copied` is {new field: the old field it came from}."""

    old: str
    new: str
    how: str  # "same type", "by name", "<Class>.migrate" (the component's own hook), or "no State"
    copied: dict[str, str]
    defaulted: tuple[str, ...]
    dropped: tuple[str, ...]
    state: Any = None

    def __str__(self) -> str:
        moved = ", ".join(new if new == old else f"{old}->{new}" for new, old in self.copied.items()) or "nothing"
        return (f"{self.old} -> {self.new} ({self.how}): copied {moved}; kept default: "
                f"{', '.join(self.defaulted) or 'none'}; dropped: {', '.join(self.dropped) or 'none'}")


def migrate_state(old_state: Any, new_class: type, renames: dict[str, str] | None = None,
                  own: bool = True) -> Migration:
    """`new_class`'s State made from `old_state`, and the report of what moved (CONTRACT §15 A56). Calls the class's
    own `migrate` when it overrides it (`own=False` is the default hook's call, which never recurses)."""
    renames = dict(renames or {})
    old_name = type(old_state).__qualname__ if old_state is not None else "no State"
    old_fields = [field.name for field in dataclasses.fields(old_state)] if dataclasses.is_dataclass(old_state) else []
    state_class = new_class._lk_state
    for old, new in renames.items():
        if old not in old_fields:
            raise ValueError(f"renames: {old!r} is not a field of {old_name}; its fields: "
                             f"{', '.join(old_fields) or 'none'}. Fix: rename a field it has")
        if state_class is None or new not in [field.name for field in dataclasses.fields(state_class)]:
            target = getattr(state_class, "__qualname__", f"{new_class.__qualname__} (no State)")
            raise ValueError(f"renames: {new!r} is not a field of {target}. Fix: name a field of the new State")
    new_name = getattr(state_class, "__qualname__", "no State")
    if state_class is None:
        return Migration(old_name, new_name, "no State", {}, (), tuple(old_fields), None)
    if own and getattr(new_class.migrate, "__func__", None) is not Component.migrate.__func__:
        state = new_class.migrate(old_state, renames)
        if not isinstance(state, state_class):
            raise TypeError(f"{new_class.__qualname__}.migrate returned {type(state).__name__}, not a {new_name}. "
                            f"Fix: return {new_name}(...)")
        return Migration(old_name, new_name, f"{new_class.__name__}.migrate", {}, (), (), state)
    new_fields = [field.name for field in dataclasses.fields(state_class)]
    if type(old_state) is state_class and not renames:
        return Migration(old_name, new_name, "same type", {name: name for name in new_fields}, (), (),
                         copy.deepcopy(old_state))
    copied = {renames.get(old, old): old for old in old_fields if renames.get(old, old) in new_fields}
    state = dataclasses.replace(state_class(), **{new: copy.deepcopy(getattr(old_state, old))
                                                  for new, old in copied.items()})
    copied = {new: copied[new] for new in new_fields if new in copied}  # in the new State's field order
    defaulted = tuple(name for name in new_fields if name not in copied)
    dropped = tuple(old for old in old_fields if renames.get(old, old) not in copied)
    return Migration(old_name, new_name, "by name", copied, defaulted, dropped, state)


def _fans(member: Component, port: str) -> bool:
    """True when `member` is a System with a leaf inside that has an output `port` (CONTRACT §15 A21's fan-in)."""
    children = getattr(member, "_children", None)
    if children is None:
        return False
    return any(port in type(child)._lk_outs or _fans(child, port) for child in children.values())


def step_values(cls: type, result: Any) -> tuple:
    """What a forward returned, as one value per output in declaration order (None: not sent).

    One output: the value itself. Several: a tuple of them. WHY a shorter tuple is allowed (CONTRACT §15 A75): monitor
    streams (Out(monitor=True): a domain's log, health, metrics) are usually fed by `send`, so when they are declared
    after the data outputs a forward may return the data outputs alone, and with one data output the bare value; the
    monitor outputs it leaves out are not sent. A tuple as long as every output is always read as every output."""
    outs = cls._lk_outs
    if result is None:
        return (None,) * len(outs)
    if len(outs) == 1:
        return (result,)
    if isinstance(result, tuple) and len(result) == len(outs):
        return result
    data = getattr(cls, "_lk_data_outs", len(outs))
    if data == 1:
        return (result,) + (None,) * (len(outs) - 1)
    if isinstance(result, tuple) and len(result) == data:
        return result + (None,) * (len(outs) - data)
    if not isinstance(result, tuple):
        raise TypeError(f"{cls.__qualname__}.forward returned one value, but it has {len(outs)} outputs "
                        f"({', '.join(outs)}). Fix: return a tuple, one value (or None) per output")
    raise TypeError(f"{cls.__qualname__}.forward returned {len(result)} values for its {len(outs)} outputs "
                    f"({', '.join(outs)}). Fix: one value (or None) per output, in that order")


@functools.cache
def _ports_type(name: str, fields: tuple[str, ...]) -> type:
    """The NamedTuple of a component's ports (`WorldModelOut`, `WorldModelIn`), one class per name and fields."""
    return collections.namedtuple(name, fields)


def _read_callbacks(cls: type) -> None:
    """I1, the inside view: each `on_<input>(self, <input>: T) -> SomeOut` is an input of type T, and the fields of
    the NamedTuple it returns are the outputs it sends (`-> None` sends nothing). The ports are made here, at class
    creation, so describe(), the viewer and the C++ header read them without running anything. A shared output name
    is one port; a type clash is refused. An `In`/`Out` attribute of the same name stays, for timing (queue, stale,
    lagged). WHY fresh: a callback runs once per arrival, never again on a held latest value."""
    callbacks: dict[str, Any] = {}
    names: dict[str, Any] = {}
    declared: dict[str, _Port] = {}
    for klass in reversed(cls.__mro__):
        names.update(vars(klass))
        # WHY not on_error (A88): it is the lifecycle hook, not the callback of an input named `error`
        callbacks.update({key[3:]: value for key, value in vars(klass).items()
                          if key.startswith("on_") and len(key) > 3 and key != "on_error" and inspect.isfunction(value)})
        declared.update({key: value for key, value in vars(klass).items() if isinstance(value, _Port)})
    if not callbacks:
        return
    owner = cls.__qualname__
    if cls.forward is not Component.forward and not getattr(cls.forward, "_lk_from_callbacks", False):
        raise TypeError(f"{owner} defines forward and on_{next(iter(callbacks))}: forward takes every input once per "
                        "tick, an on_<input> callback one input per arrival. Fix: one or the other")
    outputs: dict[str, Any] = {}
    returns: dict[str, Any] = {}
    matched: dict[str, tuple[str, ...]] = {}  # a @synced callback's input -> the inputs it is given beside it (A65)
    for name, method in callbacks.items():
        where, fix = f"{owner}.on_{name}", f"def on_{name}(self, {name}: <type>) -> <a NamedTuple> | None"
        parameters = list(inspect.signature(method).parameters)[1:]
        rule = getattr(method, "_lk_synced", None)  # like_keras.synced: its other parameters are matched inputs
        if parameters[:1] != [name] or (len(parameters) > 1 and rule is None):
            raise TypeError(f"{where} takes ({', '.join(parameters)}); it must take exactly ({name}). Fix: {fix}")
        try:
            hints = typing.get_type_hints(method, localns=names)
        except Exception as error:
            raise TypeError(f"{where}: its annotations do not resolve ({error}). Fix: define the types at module "
                            "level, or a NamedTuple in the class body") from error
        kind, port = hints.get(name), declared.get(name)
        if port is None:
            if not isinstance(kind, (type, str)):
                raise TypeError(f"{where}: annotate its input with one message type. Fix: {fix}")
            port = In(kind)
            setattr(cls, name, port)
            port.__set_name__(cls, name)
        elif port.output:
            raise TypeError(f"{owner}.{name} is an Out, but on_{name} takes it as an input. Fix: rename one")
        elif kind is not None and type_name(port.type) != type_name(kind):
            raise TypeError(f"{owner}.{name} is In({type_name(port.type)}) but on_{name} takes {type_name(kind)}. "
                            "Fix: make them agree, or drop the In (keep one only for timing: queue, stale, lagged)")
        if port.queue is None and rule is None:
            port.fresh = True
        if rule is not None:
            matched[name] = tuple(parameters[1:])
            for other in parameters[1:]:  # each is an input too: declared as an In, or made from its annotation
                if other in callbacks:
                    raise TypeError(f"{where} is given {other!r}, which has its own on_{other}: an input is either "
                                    "matched by a @synced callback or has a callback of its own. Fix: drop one")
                if declared.get(other) is None:
                    if not isinstance(hints.get(other), (type, str)):
                        raise TypeError(f"{where}: annotate {other} with its message type, or declare {other} = "
                                        "lk.In(<type>)")
                    declared[other] = In(hints[other])
                    setattr(cls, other, declared[other])
                    declared[other].__set_name__(cls, other)
                elif declared[other].output:
                    raise TypeError(f"{owner}.{other} is an Out, but on_{name} is given it as an input")
        if "return" not in hints:
            raise TypeError(f"{where}: annotate what it sends. Fix: {fix}")
        returned = hints["return"]
        if returned is type(None):
            returns[name] = None
            continue
        if not (isinstance(returned, type) and issubclass(returned, tuple) and hasattr(returned, "_fields")):
            shown = getattr(returned, "__name__", repr(returned))
            raise TypeError(f"{where} returns {shown}: a callback returns the outputs it sends. Fix: declare class "
                            f"{name.title().replace('_', '')}Out(NamedTuple) beside it, one typed field per output, "
                            "and return it; or -> None")
        fields = typing.get_type_hints(returned)
        if tuple(fields) != returned._fields:
            raise TypeError(f"{where} returns {returned.__name__}, whose fields are not all typed. Fix: a "
                            "typing.NamedTuple with one annotated field per output")
        returns[name] = returned
        for field, kind in fields.items():
            if field in callbacks:
                raise TypeError(f"{where}: output {field!r} is also an input. Fix: rename one")
            if field in outputs and type_name(outputs[field]) != type_name(kind):
                raise TypeError(f"{owner}: output {field!r} is {getattr(outputs[field], '__name__', outputs[field])} "
                                f"in one callback and {getattr(kind, '__name__', kind)} in on_{name}")
            outputs.setdefault(field, kind)
    for field, kind in outputs.items():
        port = declared.get(field)
        if port is None:
            port = Out(kind)
            setattr(cls, field, port)
            port.__set_name__(cls, field)
        elif not port.output or type_name(port.type) != type_name(kind):
            raise TypeError(f"{owner}.{field} is declared {type(port).__name__}({type_name(port.type)}) but a "
                            f"callback sends it as {type_name(kind)}. Fix: make them agree, or drop the attribute")
    given = {other for others in matched.values() for other in others}
    for field, port in declared.items():
        if not port.output and field not in callbacks and field not in given:
            raise TypeError(f"{owner}.{field} has no on_{field} callback: with callbacks, every input has one. Fix: "
                            f"add def on_{field}(self, {field}: <type>) -> ..., or drop the In")
    cls._lk_callbacks = tuple(callbacks)
    cls._lk_synced_callbacks = matched
    cls._lk_returns = returns  # input -> the NamedTuple its callback returns, None for `-> None`
    cls.forward = _forward_from_callbacks
    _generate_signatures(cls, callbacks, declared, outputs)


def _check_hook_names(cls: type) -> None:
    """A88's typo guard, at class definition: a ROS 2 spelling (`on_configure`) is refused naming the like_keras hook;
    a public method whose name nearly matches a new hook (`configre`) warns, naming it. WHY a warning, not an error:
    `configured` may be deliberate; an error there would make a plain helper method a class-definition failure."""
    for name, value in vars(cls).items():
        if name in ROS_SPELLINGS:
            ours = ROS_SPELLINGS[name]
            raise TypeError(f"{cls.__qualname__}.{name}: that is the ROS 2 spelling; like_keras calls the hook "
                            f"{ours}. Fix: def {ours}(self) -> None (CONTRACT §15 A88)")
        if name.startswith("_") or name in MEMBERS or not inspect.isfunction(value):
            continue
        for hook in LIFECYCLE_HOOKS:
            if difflib.SequenceMatcher(None, name, hook).ratio() >= 0.85:
                warnings.warn(f"{cls.__qualname__}.{name} looks like the lifecycle hook {hook}, which like_keras "
                              f"calls by that exact name; {name} is never called by the runtime. Fix: rename it "
                              f"{hook} (CONTRACT §15 A88), or ignore this if it is a helper of your own",
                              UserWarning, stacklevel=3)
                break


def _unwrapped(method: Any) -> Any:
    """The author's function under the runtime's wrappers (the State seal, a live_io recipe): what the class wrote."""
    while hasattr(method, "__wrapped__"):
        method = method.__wrapped__
    return method


def _lifecycle_hooks(cls: type) -> frozenset[str]:
    """`cls._lk_hooks`: the lifecycle hooks a class implements. activate/deactivate count only when overridden."""
    found = {hook for hook in LIFECYCLE_HOOKS if callable(getattr(cls, hook, None))}
    found |= {hook for hook in ("activate", "deactivate")
              if _unwrapped(getattr(cls, hook)) is not _unwrapped(getattr(Component, hook))}
    return frozenset(found)


def _generate_signatures(cls: type, callbacks: dict[str, Any], declared: dict[str, _Port], outputs: dict) -> None:
    """`__init__` and `__call__`, generated from Params and the callbacks (Zach, 2026-11-28: the author writes only
    Params, activate and on_<input>): the same behaviour as Component's, with signatures and docs that name this
    class's params, inputs and outputs, so help(), the IDE and an agent see them without reading the callbacks."""
    Parameter = inspect.Parameter
    self_parameter = Parameter("self", Parameter.POSITIONAL_ONLY)
    shown = {name: getattr(cls, name).type for name in callbacks}
    outs = ", ".join(outputs)

    def __call__(self, *args: Any, **inputs: Any) -> Any:
        return Component.__call__(self, *args, **inputs)

    __call__.__signature__ = inspect.Signature(
        [self_parameter, *(Parameter(name, Parameter.POSITIONAL_OR_KEYWORD, default=None,
                                     annotation=f"PortRef | {getattr(kind, '__name__', kind)}")
                           for name, kind in shown.items())],
        return_annotation=f"{cls.__name__}Out",
    )
    __call__.__doc__ = (f"Inside `with lk.System(...)`: wire {', '.join(shown)} (ports, by keyword or by name-matched "
                        f"position) and return {cls.__name__}Out({outs}). Outside: one eager step on values.")
    __call__.__qualname__ = f"{cls.__qualname__}.__call__"
    cls.__call__ = __call__
    if "__init__" in vars(cls) or not dataclasses.is_dataclass(cls.Params):
        return

    def __init__(self, config: Any = None, **params: Any) -> None:
        Component.__init__(self, config, **params)

    # WHY config= stays out of the shown signature: the signature lists the Config's fields, as tests pin it;
    # `config=` (a whole Config, what calibrate returns) is accepted all the same, and named in the docstring

    __init__.__signature__ = inspect.Signature([
        self_parameter,
        *(Parameter(field.name, Parameter.KEYWORD_ONLY, annotation=field.type,
                    default=Parameter.empty if field.default is dataclasses.MISSING else field.default)
          for field in dataclasses.fields(cls.Params)),
    ])
    __init__.__doc__ = (f"{cls.__name__}(**{cls._lk_config_name}) or {cls.__name__}(config=...): a frozen config; "
                        "resources are opened in activate()" + (", self.state starts at State()'s defaults."
                                                                  if cls._lk_state is not None else "."))
    __init__.__qualname__ = f"{cls.__qualname__}.__init__"
    cls.__init__ = __init__


def _read_config_state(cls: type) -> None:
    """Config and State, nested in the class (Zach, 2026-11-29: "self.config: WorldModel.Config = ....
    self.state: WorldModel.State = .... so its super clear exactly what are the things we are carying voer").

    - `Config` is the frozen dataclass of what the component is built with; `Params` is its old name and still
      works (both on one class is refused). Either way `cls.Params` holds it, so every reader of Params is unchanged.
    - `State` is a dataclass (frozen or not) of what the component carries from step to step: `self.state`, made
      from its defaults at construction, snapshotted and restored by `like_keras.system.snapshot` / `restore`.
      Everything else on `self` is a resource, made in activate() from the config and never carried. So once
      activate() has run, setting any other public attribute is refused, naming the fix."""
    own = vars(cls)
    if "Config" in own and "Params" in own and own["Config"] is not own["Params"]:
        raise TypeError(f"{cls.__qualname__} declares both Config and Params: they are one thing, Config the new "
                        "name. Fix: keep class Config")
    if "Config" in own:
        cls.Params, cls._lk_config_name = own["Config"], "Config"
    elif "Params" in own:
        cls._lk_config_name = "Params"
    state = own.get("State")
    if state is not None:
        _check_state(cls, state)
    if cls._lk_state is None:
        return
    for name, seal in (("activate", True), ("deactivate", False)):  # a subclass's own activate() seals too
        method = getattr(cls, name)
        if not getattr(method, "_lk_sealing", False) or name in own:
            setattr(cls, name, _sealing(method, seal))


def _check_state(cls: type, state: type) -> None:
    if any(klass.__name__ == "System" and klass.__module__ == "like_keras.system" for klass in cls.__mro__):
        raise TypeError(f"{cls.__qualname__}.State: a System carries no state of its own; its state is its "
                        "components'. Fix: put the State in the component that changes it")
    if not dataclasses.is_dataclass(state):
        raise TypeError(f"{cls.__qualname__}.State must be a @dataclasses.dataclass")
    needed = [field.name for field in dataclasses.fields(state)
              if field.default is dataclasses.MISSING and field.default_factory is dataclasses.MISSING]
    if needed:
        raise TypeError(f"{cls.__qualname__}.State.{needed[0]} has no default: self.state starts at State(). Fix: "
                        f"give it one ({needed[0]}: float = 0.0, or field(default_factory=list))")
    cls._lk_state = state
    cls.__setattr__ = _sealed_setattr


def _sealed_setattr(self, name: str, value: Any) -> None:
    if name != "state" and not name.startswith("_") and self.__dict__.get("_lk_sealed"):
        cls = type(self).__name__
        raise AttributeError(f"{path(self)}: self.{name} = ... after activate(): {cls} declares a State, and "
                             f"{name!r} is not in it, so it would not be carried. Fix: add {name} to {cls}.State and "
                             f"write self.state.{name}, or make it in activate() if it is a resource")
    object.__setattr__(self, name, value)


def _sealing(method: Any, seal: bool) -> Any:
    """activate() (seal=True) or deactivate() (False), wrapped: public attributes may be set while it runs (the
    resources); when the outermost call returns, a restore given before activate() lands, and the seal is set.
    WHY a depth: `super().activate()` inside an activate() must not seal before the subclass's lines run."""
    if getattr(method, "_lk_sealing", False):
        method = method.__wrapped__

    @functools.wraps(method)
    def wrapper(self, *args: Any, **kwargs: Any) -> Any:
        depth = self.__dict__.get("_lk_opening", 0)
        self.__dict__["_lk_opening"], self.__dict__["_lk_sealed"] = depth + 1, False
        try:
            result = method(self, *args, **kwargs)
        finally:
            self.__dict__["_lk_opening"] = depth
        if depth == 0:
            pending = self.__dict__.pop("_lk_restore", None)
            if seal and pending is not None:
                self.__dict__["state"] = copy.deepcopy(pending)
            self.__dict__["_lk_sealed"] = seal
        return result

    wrapper._lk_sealing = True
    return wrapper


def _forward_from_callbacks(self, **inputs: Any) -> Any:
    """The on_<input> callbacks as one step, which is how every backend runs them: each input that arrived goes to
    its callback, in definition order; the fields they return are sent (None is not sent)."""
    return _outputs_of_callbacks(self, [(name, getattr(self, "on_" + name)(inputs[name]))
                                        for name in type(self)._lk_callbacks if inputs.get(name) is not None])


def _outputs_of_callbacks(self, results: list) -> Any:
    """What a step sends, from what its callbacks returned: `results` is (the callback's input, what it returned),
    in the order they ran. Shared with like_keras.synced, whose callbacks run on a matched set."""
    cls, sent = type(self), {}
    for name, result in results:
        declared = cls._lk_returns[name]
        if result is None:
            continue
        if declared is None:
            raise TypeError(f"{path(self)}.on_{name} returned {type(result).__name__} but is annotated -> None. Fix: "
                            "return nothing, or declare the NamedTuple it sends as its return annotation")
        if not isinstance(result, declared):
            raise TypeError(f"{path(self)}.on_{name} returned {type(result).__name__}, not its {declared.__name__}. "
                            f"Fix: return self.{declared.__name__}({declared._fields[0]}=...)")
        sent.update((field, value) for field, value in result._asdict().items() if value is not None)
    outs = cls._lk_outs
    if len(outs) == 1:
        return sent.get(outs[0])
    return tuple(sent.get(name) for name in outs) if sent else None


_forward_from_callbacks._lk_from_callbacks = True


# A coded event's header.meta entries: robot_msgs.std.log_record's spelling, copied so the core stays stdlib-only
# (tests/test_events.py checks the two agree whenever robot_msgs is installed).
EVENT_CODE_KEY, EVENT_ARG_PREFIX = "event.code", "event.arg."
_EVENT_CODE = re.compile(r"[a-z][a-z0-9_]*(\.[a-z][a-z0-9_]*)*")  # fullmatch: `$` would accept a trailing newline
_EVENT_ARG_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_MAX_META_ENTRIES = 32  # a map field's cap on the wire


def _spell_arg(name: str, value: Any) -> str:
    if hasattr(value, "item") and getattr(value, "ndim", None) == 0:  # a numpy scalar
        value = value.item()
    if isinstance(value, str):
        return value
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(int(value))
    if isinstance(value, float) and value == value and value not in (float("inf"), float("-inf")):
        return repr(float(value))
    if isinstance(value, float):
        raise ValueError(f"event arg {name!r} must be finite, got {value!r}")
    raise TypeError(f"event arg {name!r} must be a str, bool, int or float, got {type(value).__name__}: spell it yourself")


def event_meta(code: str, args: dict[str, Any]) -> dict[str, str]:
    """The header.meta of a coded event: its code and each arg as text (str as is, bool true/false, int, float repr)."""
    if not isinstance(code, str) or not _EVENT_CODE.fullmatch(code):
        raise ValueError(f"event code must be lowercase and dotted, e.g. 'jtc.collision', got {code!r}")
    for name in args:
        if not isinstance(name, str) or not _EVENT_ARG_NAME.fullmatch(name):
            raise ValueError(f"event arg name must be an identifier (letters, digits, underscore; no dots), got {name!r}")
    if 1 + len(args) > _MAX_META_ENTRIES:
        raise ValueError(f"event {code!r} has {len(args)} args but a map holds at most {_MAX_META_ENTRIES} entries "
                         f"including the code: send fewer")
    return {EVENT_CODE_KEY: code, **{EVENT_ARG_PREFIX + name: _spell_arg(name, value) for name, value in args.items()}}


class _Log(logging.Logger):
    """`self.log`: a stdlib logger named after the component path; no port behind it (CONTRACT §15 A75).

    Each line goes to the component's `log_record` hook (a domain sends it on its own log port there), and is noted for
    the next RuntimeReport (`warning`, `logged_error`). WHY no propagation: info lines at 100 Hz belong on a domain's
    port, not on a console. Warnings and errors are handed to the `like_keras` logger, so they reach the user's
    handlers (or stderr) as well. When the component declares a port named `log`, this logger stands for it in wiring
    (`reader(lines=arm.log)`)."""

    def __init__(self, component: Component) -> None:
        super().__init__(path(component), logging.INFO)
        self.propagate = False
        self._lk_component = component
        self.addHandler(_LogPort(component))

    @property
    def _lk_ref(self) -> PortRef | None:
        """The `log` port this logger stands for in wiring: the component's own, or for a System every inside
        component's (A21's fan-in); None when there is none."""
        component = self._lk_component
        if "log" in type(component)._lk_ports or getattr(component, "_children", None) is not None:
            return PortRef(component, "log")
        return None

    def event(self, code: str, text: str = "", *, level: int | str = logging.INFO, **args: Any) -> None:
        """A coded event: ``self.log.event("rezero", "J14 re-zeroed at -169.85 deg", joint=14, deg=-169.85)``;
        ``level=logging.ERROR`` (or ``"error"``) for one that should trigger a flight-recorder dump.

        An event is a log line with a code (vault: "C - Logs, Events, Diagnostics, Procedures"): `code` is what a
        machine counts and triggers on (lowercase, dotted: ``jtc.collision``, ``procedure.fail``), `args` the values
        it is about, `text` the sentence for a person (the code when empty). The record carries them as
        ``record.lk_event_meta`` (`event_meta`: ``event.code``, ``event.arg.<name>``), for a domain's `log_record` hook
        to put in its message's header (robot_msgs: ``header.meta``).
        WHY on `self.log`, not a Component member: the log is the one stream events ride in, and a member would be
        one more public name (CONTRACT §3) and one more port name a component could no longer use."""
        if isinstance(level, str):
            named = logging.getLevelNamesMapping()
            if level.upper() not in named:
                raise ValueError(f"event level {level!r} is not a logging level name; use one of "
                                 f"{', '.join(name.lower() for name in named)} or a number")
            level = named[level.upper()]
        self.log(level, text or code, extra={"lk_event_meta": event_meta(code, args)})


class _LogPort(logging.Handler):
    def __init__(self, component: Component) -> None:
        super().__init__()
        self.component = component

    def emit(self, record: logging.LogRecord) -> None:
        component = self.component
        state, message = component._lk, record.getMessage()
        if record.levelno >= logging.ERROR:
            state.logged_error = message  # the next RuntimeReport's logged_error
        elif record.levelno >= logging.WARNING:
            state.warning = message
        if record.levelno >= logging.WARNING:
            logging.getLogger("like_keras").handle(record)
        record.lk_tick = state.steps  # the step it was logged in (a domain's record may carry it)
        if state.hooking or type(component).log_record is Component.log_record:
            return
        state.hooking = True
        try:
            component.log_record(record)
        except Exception as error:  # noqa: BLE001  WHY: a broken hook must not break the line that called log
            logging.getLogger("like_keras").error("%s.log_record raised: %s", path(component), error, exc_info=error)
        finally:
            state.hooking = False


# ---------------------------------------------------------------- native (CONTRACT §4.5, §6.3)


def native(path: str | Any, config: Any = None) -> Component:
    """A C++ System built into a .so, as a component: its ports are the System's exposed ports, read from
    `lk_describe()` (no construction, no I/O). `config` is a TOML path or a mapping, given to `lk_create` as JSON."""
    import ctypes
    import json
    import os

    library = ctypes.CDLL(os.fspath(path))
    library.lk_abi_version.restype = ctypes.c_uint32
    library.lk_describe.restype = ctypes.c_char_p
    description = json.loads(library.lk_describe())
    abi = library.lk_abi_version()
    if abi != ABI or description.get("abi") != ABI:
        raise ValueError(
            f"{os.fspath(path)}: abi {abi} (lk_describe says {description.get('abi')}), this like_keras "
            f"{description.get('like_keras', '?')!r} speaks abi {ABI}: rebuild the .so against it"
        )
    ports = {}
    for name, spec in description["ports"].items():
        port = (
            In(spec["type"], queue=spec["queue"], stale=spec["stale"], lagged=spec["lagged"])
            if spec["dir"] == "in"
            else Out(spec["type"])
        )
        port.hash = int(spec["hash"], 16)
        port.optional = bool(spec.get("optional"))  # a C++ InOpts{.optional = true} may stay unwired (§15 A23)
        port.json = bool(spec.get("json"))  # a lk::Json<Tag> port: its value crosses as its type's JSON (§15 A69)
        ports[name] = port
    for name, kind in NATIVE_STREAMS.items():  # the C ABI v1's own three streams (CONTRACT §15 A75)
        ports.setdefault(name, Out(kind, monitor=True))
    if config is not None and not hasattr(config, "keys"):
        import tomllib

        with open(config, "rb") as file:
            config = tomllib.load(file)
    cls = type(
        description["system"],
        (_Native,),
        {**ports, "__module__": __name__, "_lk_impl": os.fspath(path), "_lk_description": description},
    )
    box = cls()
    # WHY the defaults beneath (CONTRACT §15 A41, consumer-020): the datasheet shows every field the box runs with, as
    # a Python component's does, and lk_create gets that same mapping in both hosts
    box._lk_config = _overlaid(description.get("params", {}), config or {}, description.get("row_defaults", {}))
    return box


def _overlaid(defaults: dict[str, Any], given: Any, rows: dict[str, Any], path: str = "") -> dict[str, Any]:
    """`given` laid over `defaults` as LK_PARAMS fills the box: a nested aggregate given in part keeps its other
    defaults; a row table given replaces the default rows, each given row laid over the row type's member defaults
    (`rows`, lk_describe()'s row defaults by table path: "joints", "bus.joints", "joints[].limits"); any other value
    given replaces its default whole. WHY the member defaults (CONTRACT §15 A44): lk_create fills a given row from
    them, never from the default table's row at its index, and the datasheet must be what the box runs."""
    shown = dict(defaults)
    for key, value in given.items():
        at = path + key
        if isinstance(shown.get(key), dict) and hasattr(value, "keys"):
            shown[key] = _overlaid(shown[key], value, rows, at + ".")
        elif at in rows and isinstance(value, (list, tuple)):
            shown[key] = [_overlaid(rows[at], row, rows, at + "[].") if hasattr(row, "keys") else row for row in value]
        else:
            shown[key] = value
    return shown


class _Native(Component):
    """A C++ box: its steps run on its own RT thread inside the .so, never in Python (CONTRACT §5.1)."""

    _lk_language = "native"

    def _lk_params(self) -> dict[str, Any]:
        return self._lk_config
