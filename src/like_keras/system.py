"""System: components wired from outside, in the subscribe direction (CONTRACT §4.2); and the flat graph of leaves
and edges a Deployment places, with every wiring check of §4.3 catalogued in PROBLEMS.

    s.add(PickPlanner(), "planner", target=targets.target, state=arm.state)   # the child's inputs, named
    s.wire(arm, trajectory=planner.trajectory)                                # inputs of a child added earlier

or, the same wiring as calls (P1, the Keras form), inside a block:

    with lk.System("pick_cell") as s:
        planner = PickPlanner()
        planner(target=targets.target, state=arm.state)   # the call binds inputs; it runs nothing
        arm(trajectory=planner.trajectory)
        recorder(image=[overhead.image, front.image])   # several writers into one input: a list (CONTRACT §15 A53)
        s.expose(arm.state)

A component joins the block it is made in, or the one where it is first called, exposed or named as a source; when
the block closes each child is named after the local variable holding it (else as `add` names it), and the calls
are bound in the order they were written, exactly as `add`/`wire` bind them.

A System is a component: the ports it exposes are its ports when a parent adds it (closure under composition), and
a port it does not expose, named as a source, is that port of every component inside it that has one: `cell.log`,
`cell.diagnostics` (CONTRACT §15 A21, by name since A75).
"""

from __future__ import annotations

import collections
import copy
import dataclasses
import functools
import inspect
import itertools
import sys
import typing
from dataclasses import dataclass, field
from typing import Any, TypeVar

from like_keras.component import (
    Component,
    In,
    PortRef,
    _blocks,
    as_ref,
    call_wires,
    is_ref,
    is_ref_list,
    message_type,
    path,
    site,
    snake,
    step_values,
    type_name,
    user_site,
)
from like_keras.config import ConfigRow, ConfigUpdate, type_problem
from like_keras.config import tiers as config_tiers

C = TypeVar("C", bound=Component)
_ORDER = itertools.count()  # binding order across Systems: a cycle is reported at the binding that closed it

# Every refusal of CONTRACT §4.3 in one place: what is wrong, where (the file:line of the call), then the fix.
PROBLEMS = {
    # wiring calls, refused at the call
    "not_component": "add() takes a Component, got {got} (at {at}). Fix: add an instance, e.g. add(PickPlanner())",
    "has_parent": "{child} is already in {parent} (added at {first}; again at {at}). Fix: a component sits in one System",
    "not_child": "{port}: {child} is not a child of {system} (at {at}). Fix: expose its input in {parent} and wire that port",
    "foreign": "{port} is not a port of a child of {system} (at {at}). Fix: expose a port of one of its children",
    "name": "{name!r} is not a name (at {at}). Fix: use letters, digits and _ (it becomes an attribute)",
    "taken": '{port} is taken (at {first}; again at {at}). Fix: pass another name, e.g. add(component, "{name}_2")',
    "taken_port": "{port} is taken (at {first}; again at {at}). Fix: expose it under another name, expose({name}_out=...)",
    "member": "{port} (at {at}) collides with a System member. Fix: pick another name",
    "no_port": "{port} (at {at}): {owner} has no port {name!r}; its inputs: {ins}; its outputs: {outs}. Fix: use one of them",
    "not_input": "{port} is an output (at {at}). Fix: add()/wire() bind inputs: name one of its In ports",
    "writer": "{port} <- {src} (at {at}): a writer is an Out of a sibling or an input {system} exposes. Fix: expose {src} first",
    "twice": "{port} is already bound to {src} (at {first}; again at {at}): an input has one writer unless it is given several at once. Fix: give every writer in one list, {child}({name}=[{writers}]) (a queue input gets each one's messages in the order sent, a latest one the newest), or merge them in a component of yours",
    "type": "{port} takes {want} but {src} sends {got} (at {at}). Fix: wire an Out of {want}",
    "hash": "{port} <- {src} (at {at}): {side} was built with schema hash {theirs} for {want}; this robot_msgs has {ours}. Fix: rebuild the .so",
    # the graph, refused by describe() and start()
    "no_forward": "{child} (added at {at}) has no forward(). Fix: define forward(self, <its inputs>)",
    "bind_key": "bind key {key} (Deployment at {at}) is neither a node path nor a Component class. Fix: key by a role class, bind={{Arm: ...}}, or by a node path, bind={{\"arm\": ...}}",
    "bind_path": "bind[{key!r}] (Deployment at {at}) names no node of {system}; its nodes: {nodes}. Fix: use one of them",
    "bind_class": "bind[{key}] (Deployment at {at}) matches no node of {system}. Fix: drop it, or key by a class the System uses",
    "bind_value": "{how} = a {got} (Deployment at {at}) is not a component. Fix: bind a component instance (a template: each Deployment builds its own)",
    "bind_parent": "{how} = System {got!r} (Deployment at {at}) is already in {parent}. Fix: bind a System of its own (build one per Deployment)",
    "bind_ports": "{how} = {impl} (Deployment at {at}) does not fit {node}: {wrong}. Fix: bind an implementation with {node}'s ports",
    "language_path": "language[{key!r}] (Deployment at {at}) names no node of {system}; its nodes: {nodes}. Fix: use one of them",
    "language_not_run": "{node} was asked for {asked} and would run Python (strict=True, Deployment at {at}): {why}. Fix: give it a {asked} side that counts, or ask python for it on the line",
    "unbound_role": "{child} is a role ({role}: ports and no forward; added at {at}) and nothing binds it. Fix: bind an implementation, Deployment(..., bind={{{role}: <an implementation>}}) or bind={{\"{node}\": ...}}, or define forward",
    "unbound": "{port} is not bound (added at {at}). Fix: bind it with add(..., {name}=<an Out>) or wire(...), or expose it",
    "exposed_wired": "{port} is exposed by {system} (at {first}) and also wired to {src} (at {at}). Fix: an attach client writes an exposed input; drop the expose or the wire",
    "foreign_leaf": "{child} is not in {system} (placed at {at}). Fix: place components of the deployed System",
    "placed_twice": "{child} is placed twice (at {first} and {at}). Fix: place each component exactly once",
    "never_placed": "{child} is never placed (added at {at}). Fix: place it; once any place() exists, every component is placed exactly once",
    "language": "{child} shares a group with Python components (placed at {at}). Fix: one group holds one language: place {child} on its own",
    "process": "process {process!r} (placed at {at}) is not a valid name. Fix: use only [a-zA-Z0-9_.-]",
    "backend_name": "process {process!r} (placed at {at}) is the name of a backend. Fix: name the process something else",
    "hz": "{child}: hz={hz!r} (placed at {at}) is not a rate. Fix: hz > 0, or no hz for a group stepped by its queue inputs",
    "host": "computer={host!r} (host= is its old word; placed at {at}): the {backend} backend runs every process on this computer. Fix: drop computer=, or name a transport that places computers (transport=, known: {transports})",
    "thread": "thread {thread!r} is placed at {first} and again at {at}, saying another thing about it: {differs}. Fix: every place() on one thread gives the same process, computer, hz, cpus, fifo and language; or give this one another thread= name",
    "fifo": "fifo={fifo!r} (placed at {at}) is outside 1-99. Fix: a SCHED_FIFO priority is 1..99",
    "reserved_cpu": "cpus={cpus} (placed at {at}) holds reserved core {reserved}. Fix: pick cpus without {reserved}",
    "cpu_count": "cpus={cpus} (placed at {at}): this machine has cpus 0-{last}. Fix: pick cpus up to {last}",
    "cycle": "{port} closes a same-group cycle (bound at {at}; group placed at {first}). Fix: mark one input of the cycle lagged=True, or place its components in different groups",
    "rateless_cycle": "{port} closes a cycle in a rate-less group (bound at {at}; placed at {first}). Fix: a cycle needs a rate: give the group hz=...",
    "source": "{child} is a source (no inputs) in a group without hz (placed at {at}). Fix: give its group hz=...",
    "live_io_rateless": "{child} is a @live_io step in a rate-less group (placed at {at}): its sleep, wait_for and publish give the thread back until the component's next step, and a rate-less group steps only when a message arrives, so a sleep or a timeout could never be counted. Fix: give the group hz=...",
    "synced_no_stamp": "{port} is a synced input, matched on when its message happened, and {type} carries no stamp: no header.stamp and no stamp field (added at {at}). Fix: give the type a header or a stamp field, or take the input out of the rule and read it as a plain latest input",
    "synced_no_interpolate": "{port} is matched with match=\"interpolate\", and {type} does not say how: it has no interpolate(self, other, alpha) method (added at {at}). Fix: give the type one, or match it with \"latest\" or \"nearest\"",
    "never_steps": "{child} can never step in its rate-less group (added at {first}; placed at {at}). Fix: give the group hz=..., or make an input a queue (In(..., queue=n))",
    "lagged": "{port} is lagged=True but its writer {src} runs in another group (bound at {at}). Fix: an edge between groups is already delayed: drop lagged=True or place both in one group",
    "not_message": "{port} carries {got} across a {crosses} (bound at {at}). Fix: only robot_msgs types cross a process or a language: send a robot_msgs message",
    "mixed_process": "{child} shares process {process!r} with Python components (placed at {at}). Fix: under {backend} a native .so runs in a process of its own: give it process=...",
    "rebuild": "{child} (added at {at}) cannot be rebuilt in another process. Fix: define its class at module level and give it JSON-able Params",
    "lockstep": "the {backend} backend cannot run lockstep (realtime=False) (at {at}). Fix: realtime=True or another backend",
    "scenario_real": "{system}: a scenario is sim-only, but {children} drive real hardware (simulated=False) (deployed at {at}). Fix: do not reset(scenario) a real robot (the scene still goes in: scene=...), or bind a simulated implementation, Deployment(..., bind={{...}})",
    "record_input": "{port} is an input (recorded at {at}). Fix: record the Out that feeds it",
    "record_type": "{port} carries {got} (recorded at {at}). Fix: record ports of robot_msgs types; only they have a wire layout",
    "exposed_facility": "{port} is exposed by {system} (at {at}), but a System's {name} carries every component inside it that has one, and v0 exposes one leaf's port. Fix: expose each child's {name} under its own name, or wire {port} into a component",
}


def problem(kind: str, **fields: Any) -> str:
    return PROBLEMS[kind].format(**fields)


@dataclass(frozen=True)
class Binding:
    dst: PortRef  # an input of a child (or of a nested System's boundary)
    src: PortRef  # an Out of a sibling, or an input this System exposes
    at: str  # file:line of the add/wire call
    order: int
    fan: bool = False  # one of several writers batch_wire fanned into this one input


@dataclass
class _Block:
    """An open `with lk.System(...)`: who joins it, and the calls and exposes to apply, in order, when it closes."""

    members: dict[int, list] = field(default_factory=dict)  # id -> [component, explicit name or None, file:line]
    wires: list[tuple] = field(default_factory=list)  # (component, inputs, file:line, order)
    exposes: list[tuple] = field(default_factory=list)  # (ports, renamed, file:line)
    returned: list[tuple] = field(default_factory=list)  # (what a wiring call returned, its component)
    fans: list[tuple] = field(default_factory=list)  # batch_wire: (component, input, [sources], file:line, order)
    body: Any = None  # S1: the code of the typed __call__ being traced, else None (a live `with` block)
    frame: Any = None  # S1: that body's frame, found at its first child: its locals name the children


def is_role(component: Component) -> bool:
    """A role (P5): a Python leaf class with ports and no forward, the datasheet without the device. A Deployment's
    `bind=` chooses what runs in its place; unbound, it is refused before start."""
    return (
        not isinstance(component, System)
        and component._lk_language == "python"
        and type(component).forward is Component.forward
        and bool(type(component)._lk_ins or type(component)._lk_outs)
    )


class System(Component):
    """A tree of components and the edges between them, wired from outside. It has no forward: its children run
    in the order the build derives from the edges (CONTRACT §5.3).

    Live, for scratch work: `with lk.System("cell") as s: ...`, the boundary named with `s.expose(...)`. Typed, for a
    system you reuse (S1): subclass it and write one method, `__call__(self, goal: Goal) -> RobotOut`. Its signature
    is the boundary (each parameter an input, the returned NamedTuple's fields the outputs) and its body is the
    inside: it runs ONCE, when the system is made, on placeholder ports, never again when a parent calls it."""

    _lk_body = None  # S1: the author's typed __call__, the body traced once at construction
    _lk_signature: tuple | None = None  # S1: ({input: type}, the *Out NamedTuple), read from the body's annotations

    def __init_subclass__(cls, **kwargs: Any) -> None:
        own = [name for name, value in vars(cls).items()
               if inspect.isfunction(value) and (name == "forward" or name.startswith("on_") and len(name) > 3)]
        if own:  # WHY: "a system doesn't have any like call back functions of its own" (Zach, 2026-11-28)
            raise TypeError(f"{cls.__qualname__}.{own[0]}: a System has no callbacks of its own; it only wires. Fix: "
                            "put it in a Component and wire that component inside")
        super().__init_subclass__(**kwargs)
        body = vars(cls).get("__call__")
        if body is None:
            return
        cls._lk_body, cls._lk_signature = body, None
        _typed_signature(cls, body, lenient=True)  # refuses a malformed boundary now; a forward ref resolves later

        @functools.wraps(body)  # help(Robot.__call__) and inspect show the author's signature and docstring
        def __call__(self, *args: Any, **inputs: Any) -> Any:
            return System.__call__(self, *args, **inputs)

        cls.__call__ = __call__
        if "__init__" not in vars(cls):
            _typed_init(cls)

    def __init__(self, name: str | None = None, **params: Any) -> None:
        cls = type(self)
        if name is None and cls._lk_body is None:
            raise TypeError(f'lk.System() needs a name (at {site()}). Fix: lk.System("cell"), or subclass it with a '
                            "typed __call__")
        from like_keras import slot  # A60: typed slots; slot.py imports this module

        slots = slot.take(cls, params)  # the slot values; the rest are Params
        super().__init__(**params)  # made inside a parent's block (a builder called there), it joins that parent
        name = snake(cls.__name__) if name is None else name
        _identifier(name, site())
        self._lk.name = name
        self._children: dict[str, Component] = {}
        self._bindings: list[Binding] = []
        self._exposed: dict[str, tuple[PortRef, str]] = {}  # boundary name -> (the child's port, file:line)
        self._block: _Block | None = None
        if slot.slots_of(cls):
            self._lk_fill(slots, user_site())
        if cls._lk_body is not None:
            self._lk_trace(user_site())

    def _lk_fill(self, given: dict[str, Any], at: str) -> None:
        """A60: fill this System's slots from its constructor's keywords (each kind checked, a component a child)."""
        from like_keras import slot

        slot.fill_all(self, given, at)

    def _lk_trace(self, at: str) -> None:
        """S1: run the typed body once on placeholder ports (Keras functional's Input, torch.fx's proxies), then
        close it as a `with` block closes. A placeholder wired into a child's input exposes that input under the
        parameter's name (more children read it through the boundary); the returned fields are the outputs."""
        cls = type(self)
        ins, out = _typed_signature(cls, cls._lk_body)
        owner = cls.__qualname__
        block = self._block = _Block(body=cls._lk_body.__code__)
        _blocks.__dict__.setdefault("stack", []).append(self)
        try:
            returned = cls._lk_body(self, **{name: PortRef(self, name) for name in ins})
        finally:
            self._block = None
            _blocks.stack.remove(self)
            for component, _, _ in block.members.values():
                component._lk.block = None
        fields = ", ".join(f"{field_name}=<a child's output>" for field_name in out._fields)
        fix = f"return self.{out.__name__}({fields})"
        if not isinstance(returned, out):
            shown = "None" if returned is None else type(returned).__name__
            raise TypeError(f"{owner}.__call__ returned {shown}, not its {out.__name__} (at {at}). Fix: {fix}")
        exposes: list[tuple] = []
        for name, kind in ins.items():  # the inputs first, in signature order: the boundary reads as the def does
            first = None
            for component, inputs, wire_at, _ in block.wires:
                for input_name, source in list(inputs.items()):
                    src = as_ref(source)
                    if src.owner is not self or src.name != name:
                        continue
                    dst = PortRef(component, input_name)
                    _check_types(dst, port_of(dst, wire_at), src, _placeholder(kind), wire_at)
                    if first is None:  # the first child to read it holds the exposed input; the rest read it
                        first = dst
                        del inputs[input_name]
            if first is None:
                raise TypeError(f"{owner}.__call__ never wires its input {name!r} into a child (at {at}). Fix: pass "
                                f"{name} to the child that reads it, or drop the parameter")
            exposes.append(((), {name: first}, at))
        hints = typing.get_type_hints(out, globalns=cls._lk_body.__globals__, localns=dict(vars(cls)))
        for name, port in returned._asdict().items():
            if not is_ref(port):
                raise TypeError(f"{owner}.__call__ returns {port!r} as output {name!r} (at {at}): an output is a "
                                f"child's port. Fix: {fix}")
            ref = as_ref(port)
            if ref.owner is self:
                raise TypeError(f"{owner}.__call__ returns its input {ref.name!r} as output {name!r} (at {at}): a "
                                f"System has no computation of its own. Fix: return a child's output")
            got = port_of(ref, at)
            if not got.output:
                raise TypeError(f"{owner}.__call__ returns {ref!r}, an input, as output {name!r} (at {at}). Fix: "
                                "return a child's output, e.g. world_model_out.state")
            if not _same_type(hints[name], got.type):
                raise TypeError(f"{owner}.__call__ returns output {name!r} as {type_name(got.type)}, but "
                                f"{out.__name__} declares {type_name(hints[name])} (at {at}). Fix: make them agree")
            exposes.append(((), {name: port}, at))
        block.exposes[:0] = exposes
        self._close(block, block.frame.f_locals if block.frame is not None else {})

    def add(self, component: C, name: str | None = None, **inputs: PortRef) -> C:
        """Add a child and bind its inputs: `input name = the Out that feeds it`. Returns the child. Inside this
        System's open block it names the child explicitly (a for loop's `arm_3`), bound when the block closes."""
        at = site()
        if not isinstance(component, Component):
            raise TypeError(problem("not_component", got=type(component).__name__, at=at))
        if component._lk.parent is not None:
            parent = path(component._lk.parent)
            raise ValueError(
                problem("has_parent", child=path(component), parent=parent, first=component._lk.site, at=at)
            )
        if self._block is not None:
            pending = component._lk.block
            if pending not in (None, self):  # an explicit add() wins over the block it was made in
                del pending._block.members[id(component)]
                component._lk.block = None
            self._lk_join(component, at, name)
            self._lk_call(component, inputs, at)
            return component
        self._adopt(component, name, at)
        self._bind(component, inputs, at)
        return component

    def wire(self, component: Component, **inputs: PortRef) -> None:
        """Bind inputs of a child added earlier: for cycles and forward references."""
        at = site()
        if self._block is not None:
            self._lk_call(component, inputs, at)
            return
        if component._lk.parent is not self:
            port, parent = f"{path(component)}.{next(iter(inputs), '')}", path(component._lk.parent or component)
            raise ValueError(
                problem("not_child", port=port, child=path(component), system=path(self), parent=parent, at=at)
            )
        self._bind(component, inputs, at)

    def expose(self, *ports: PortRef, **renamed: PortRef) -> None:
        """Make children's ports this System's boundary: an exposed Out is readable from outside, an exposed In is
        written from outside (a parent's wiring, or an attach client at the top)."""
        at = site()
        if self._block is not None and self._block.body is not None:
            out = type(self)._lk_signature[1].__name__
            raise TypeError(f"{type(self).__qualname__}.__call__ calls expose(...) (at {at}): a typed System's boundary "
                            f"is its __call__ signature. Fix: take an input as a parameter, return an output in {out}")
        if self._block is not None:
            for port in [*ports, *renamed.values()]:
                self._lk_join(as_ref(port).owner, at)
            self._block.exposes.append((ports, renamed, at))
            return
        self._expose(ports, renamed, at)

    # ------------------------------------------------------------ P1: the call form, inside a `with` block

    def __enter__(self) -> System:
        if self._block is not None:
            raise RuntimeError(f"{path(self)} is open already (at {user_site()}). Fix: one `with` per System at a time")
        self._block = _Block()
        _blocks.__dict__.setdefault("stack", []).append(self)
        return self

    def __exit__(self, kind, error, trace) -> None:
        block, self._block = self._block, None
        _blocks.stack.remove(self)
        for component, _, _ in block.members.values():
            component._lk.block = None
        if kind is None:  # WHY the caller's locals: a child is named after the variable that holds it (P1 §3)
            self._close(block, sys._getframe(1).f_locals)

    def __call__(self, *args: Any, **inputs: Any) -> Any:
        """Inside a parent's block, ports wire this System like any component. Outside, plain values run one step of
        every child in the derived order (one group, now() = 0.0), and the exposed Outs come back as forward's do.
        Wiring returns its *_out, as a component's call does: its exposed outputs and its own log, health, metrics."""
        if call_wires(self, args, inputs):
            result = self.outputs
            _blocks.stack[-1]._block.returned.append((result, self))
            return result
        return self._lk_step(inputs)

    def update(self, **inputs: Any) -> Any:
        """Inline: one eager step of every child (as a call with values), returned as a NamedTuple of the exposed
        outputs, None where nothing was sent; the same shape a leaf's update() returns."""
        names = self._lk_output_names()
        result = self._lk_step(inputs)
        values = (result,) if len(names) == 1 else result if result is not None else (None,) * len(names)
        if type(self)._lk_signature is not None:  # S1: the *Out the author declared, e.g. Robot.RobotOut
            return type(self)._lk_signature[1](*values)
        return collections.namedtuple(f"{snake(self._lk.name).title().replace('_', '')}Outputs", names)(*values)

    def batch_wire(self, *how: Any) -> None:
        raise TypeError(f"{path(self)}.batch_wire(...): a System's inputs belong to the components inside it. Fix: "
                        "batch_wire into the component inside it, and expose that input")

    def _lk_fan(self, component: Component, name: str, sources: list[PortRef], at: str) -> None:
        """Record `component.batch_wire(...)` for the close: several writers into one input."""
        self._lk_join(component, at)
        dst = PortRef(component, name)
        dst_port = port_of(dst, at)
        for src in sources:
            if src.owner is not self:
                self._lk_join(src.owner, at)
                _check_types(dst, dst_port, src, port_of(src, at), at)
        self._block.fans.append((component, name, list(sources), at, next(_ORDER)))

    def _lk_input_names(self) -> tuple[str, ...]:
        return tuple(name for name, (ref, _) in self._exposed.items() if not port_of(ref).output)

    def _lk_output_names(self) -> tuple[str, ...]:
        return tuple(name for name, (ref, _) in self._exposed.items() if port_of(ref).output)

    def _lk_join(self, component: Component, at: str, name: str | None = None) -> None:
        """`component` becomes a child when this block closes, unless it has a parent or an open block already."""
        block = self._block
        if block.body is not None and block.frame is None:  # S1: the typed body's frame; its locals name children
            frame = sys._getframe(1)
            while frame is not None and frame.f_code is not block.body:
                frame = frame.f_back
            block.frame = frame
        if component is self or component._lk.parent is not None or component._lk.block not in (None, self):
            return
        component._lk.block = self
        entry = self._block.members.setdefault(id(component), [component, None, at])
        entry[1] = name or entry[1]

    def _lk_call(self, component: Component, inputs: dict[str, Any], at: str) -> None:
        """Record `component(**inputs)` for the close; refuse at the call what the two ports alone show wrong."""
        self._lk_join(component, at)
        for name, source in list(inputs.items()):
            if isinstance(source, (list, tuple)):  # several writers at once (A53): batch_wire's fan, by its input
                writers = [as_ref(port) for port in source]
                if self._block.body is not None and any(ref.owner is self for ref in writers):
                    raise TypeError(f"{path(component)}({name}=[...]) holds an input of {type(self).__qualname__}"
                                    f".__call__ (at {at}). Fix: wire that input into a component on its own")
                if port_of(PortRef(component, name), at).output:
                    raise ValueError(problem("not_input", port=PortRef(component, name), at=at))
                self._lk_fan(component, name, writers, at)
                del inputs[name]
                continue
            dst, src = PortRef(component, name), as_ref(source)
            dst_port = port_of(dst, at)
            if dst_port.output:
                raise ValueError(problem("not_input", port=dst, at=at))
            if src.owner is not self:  # a boundary input of this block is exposed when it closes
                self._lk_join(src.owner, at)
                src_port = port_of(src, at)
                if src_port.output:
                    _check_types(dst, dst_port, src, src_port, at)
        self._block.wires.append((component, dict(inputs), at, next(_ORDER)))

    def _close(self, block: _Block, local_names: dict[str, Any]) -> None:
        named = {}
        for variable, value in local_names.items():
            if isinstance(value, Component) and id(value) in block.members:
                named.setdefault(id(value), variable)
        for variable, value in local_names.items():  # WHY: `last = Echo()(...)` holds only what the call returned
            for held, component in block.returned:
                if value is held and id(component) in block.members:
                    named.setdefault(id(component), variable)
        for component, name, at in block.members.values():
            if component._lk.parent is None:  # else an explicit add() in another System claimed it meanwhile
                self._adopt(component, name or named.get(id(component)), at)
        for ports, renamed, at in block.exposes:
            self._expose(ports, renamed, at)
        for component, inputs, at, order in block.wires:
            if component._lk.parent is not self:
                port, parent = f"{path(component)}.{next(iter(inputs), '')}", path(component._lk.parent or component)
                raise ValueError(
                    problem("not_child", port=port, child=path(component), system=path(self), parent=parent, at=at)
                )
            self._bind(component, inputs, at, order)
        for component, name, sources, at, order in block.fans:
            for src in sources:
                self._bind(component, {name: src}, at, order, fan=True)

    def _lk_step(self, inputs: dict[str, Any]) -> Any:
        """One eager step: every leaf in the order one group derives, lagged inputs from the previous call, each
        leaf activated at its first step. WHY a convenience, not a runtime: a composite tested alone, like a leaf's
        eager call; nothing here touches a backend or a thread.

        What a leaf reads is what a placed run delivers (CONTRACT §15 A52): one slot per input, however many writers
        feed it (batch_wire, a list of ports); a latest input holds the newest write, a queue input every message
        once, in the order sent, and a leaf with wired queue inputs steps once per message of each (as a rate-less
        group steps), never on a held one. A log record goes to the components wired to read it in the step that
        logs it, as placed, and so does anything else a leaf `send`s in its step. The runtime's reports (the
        `runtime_report` hook) come once a second, and an eager step has no clock (now() is 0.0): none here."""
        from like_keras.deployment import Group, _derive_order

        found = graph(self)
        group = Group(list(found.leaves), hz=1.0, at="one eager step")  # a rate: a lagged cycle is legal, as in hz
        failures = [*found.failures, *_derive_order(group, found.edges)]
        unknown = sorted(set(inputs) - set(found.exposed_in))
        if failures or unknown:
            known = sorted(found.exposed_in)
            failures += [f"{path(self)} exposes no input {name!r}; its inputs: {known}" for name in unknown]
            raise ValueError(f"{path(self)}: cannot step:\n" + "\n".join(f"- {failure}" for failure in failures))
        state = self.__dict__.setdefault(
            "_lk_eager", {"active": set(), "slots": {}, "queues": {}, "read": {}, "outs": {}}
        )
        slots, queues, read, outs = (state[key] for key in ("slots", "queues", "read", "outs"))
        before = {key: tuple(slot) for key, slot in slots.items()}  # what a lagged input reads: the last step's
        routes: dict[tuple[int, str], list[tuple]] = collections.defaultdict(list)
        for edge in found.edges:
            routes[(id(edge.src), edge.src_port)].append((id(edge.dst), edge.dst_port, edge.dst))
        boundary = {(id(ref.owner), ref.name): name for name, refs in found.exposed_in.items() for ref in refs}
        wired = {(dst, port) for targets in routes.values() for dst, port, _ in targets} | set(boundary)

        def deliver(leaf: Component, port: str, value: Any) -> None:
            outs[(id(leaf), port)] = value
            for dst, name, owner in routes.get((id(leaf), port), ()):
                size = type(owner)._lk_ports[name].queue
                if size:  # drop-oldest beyond n, as a placed queue
                    queues.setdefault((dst, name), collections.deque(maxlen=size)).append(value)
                else:
                    slot = slots.setdefault((dst, name), [None, 0])
                    slot[0], slot[1] = value, slot[1] + 1

        for (leaf_id, name), exposed in boundary.items():  # what the caller hands a queue input is one message
            owner = next(leaf for leaf in group.order if id(leaf) == leaf_id)
            size = type(owner)._lk_ports[name].queue
            if size and inputs.get(exposed) is not None:
                queues.setdefault((leaf_id, name), collections.deque(maxlen=size)).append(inputs[exposed])
        for leaf in group.order:
            leaf._lk.now = 0.0
            leaf.log.name = path(leaf)  # as a Deployment names it (its records' path), the tree being built now
            if id(leaf) not in state["active"]:
                leaf.activate()
                state["active"].add(id(leaf))
            ports = type(leaf)._lk_ports
            queued = [name for name in type(leaf)._lk_ins if ports[name].queue and (id(leaf), name) in wired]

            def latest(name: str, leaf: Component = leaf, ports: dict = ports) -> Any:
                key, port = (id(leaf), name), ports[name]
                if key in boundary:
                    return None if port.queue else inputs.get(boundary[key])
                if port.queue:
                    return None  # unwired (optional): no slot, None
                value, count = (before if port.lagged else slots).get(key, (None, 0))
                if port.fresh:  # None unless written since its last read, as inproc (§15 A25)
                    value, read[key] = (value if count != read.get(key, 0) else None), count
                return value

            # WHY (CONTRACT §15 A65): a leaf with synced inputs reads each of its queues whole and steps when any of
            # them holds a message or a matched lead is waiting, as a placed one does (inproc.Box.ready)
            sync = getattr(type(leaf), "_lk_sync", None)
            while (not queued or all(queues.get((id(leaf), name)) for name in queued) if sync is None
                   else any(queues.get((id(leaf), name)) for name in queued) or sync.ready(leaf)):
                values = {name: latest(name) for name in type(leaf)._lk_ins}
                if sync is None:
                    values.update((name, queues[(id(leaf), name)].popleft()) for name in queued)
                else:
                    for name in queued:
                        waiting = queues.setdefault((id(leaf), name), collections.deque())
                        values[name] = list(waiting)
                        waiting.clear()
                # WHY (A52, A75): inline == placed: what the leaf `send`s in its step (a domain's log line from its
                # log_record hook) reaches its readers in this step, as a placed run's sinks deliver it
                held = leaf._lk.sinks
                leaf._lk.sinks = {port: [lambda value, sent, leaf=leaf, port=port: deliver(leaf, port, value)]
                                  for port in type(leaf)._lk_outs if (id(leaf), port) in routes}
                try:
                    result = leaf.forward(**values)
                finally:
                    leaf._lk.sinks = held
                leaf._lk.steps += 1  # a log record's tick, as a placed step counts it
                names = type(leaf)._lk_outs
                for port, value in zip(names, step_values(type(leaf), result)):
                    if value is not None:
                        deliver(leaf, port, value)
                if not queued:
                    break
        # WHY the newest value, not only this step's: callers read update() so (tests/test_system_class.py pins it)
        exposed = [outs.get((id(ref.owner), ref.name)) for ref in found.exposed_out.values()]
        return exposed[0] if len(exposed) == 1 else tuple(exposed) if exposed else None

    def summary(self) -> str:
        """Print and return this System's children, what feeds each input, the exposed ports, and the order one
        group steps the leaves in (CONTRACT §5.3): the wiring an agent reads instead of the builder's code."""
        from like_keras.deployment import Group, _derive_order

        def source(ref: PortRef) -> str:
            return f"[{ref.name}]" if ref.owner is self else f"{ref.owner._lk.name}.{ref.name}"

        lines, width = [], max((len(name) for name in self._children), default=0)
        for name, child in self._children.items():
            count = len(child._children) if isinstance(child, System) else 0
            kind = f"System of {count}" if isinstance(child, System) else type(child).__qualname__
            kind = f"{type(child).__qualname__} ({kind})" if getattr(type(child), "_lk_body", None) else kind
            kind += " (role: the Deployment binds it)" if is_role(child) else ""
            feeds = [
                f"{b.dst.name} <- {source(b.src)}" + (" (lagged)" if port_of(b.dst).lagged else "")
                for b in self._bindings
                if b.dst.owner is child
            ]
            lines.append(f"  {name:<{width}}  {kind}" + (f"   {'; '.join(feeds)}" if feeds else ""))
        for name, (ref, _) in self._exposed.items():
            arrow = "<-" if port_of(ref).output else "->"
            lines.append(f"  exposed: {name} {arrow} {ref.owner._lk.name}.{ref.name}")
        found = graph(self)
        group = Group(list(found.leaves), hz=1.0, at="summary()")
        roles = tuple(f"{path(leaf)} is a role (" for leaf in found.leaves if is_role(leaf))
        problems = [f for f in found.failures if not f.startswith(roles or ("\0",))] + _derive_order(group, found.edges)
        top = path(self)
        order = ", ".join(path(leaf)[len(top) + 1 :] for leaf in group.order)
        head = f"{top}: {len(self._children)} children, {len(found.leaves)} leaves; one group steps: {order}"
        text = "\n".join([head, *lines, *(f"  problem: {problem}" for problem in problems)])
        print(text)
        return text

    def _adopt(self, component: Component, name: str | None, at: str, slot: bool = False) -> None:
        name = name or (component._lk.name if isinstance(component, System) else snake(type(component).__name__))
        if component._lk.parent is not None and slot:
            parent = path(component._lk.parent)
            raise ValueError(problem("has_parent", child=path(component), parent=parent, first=component._lk.site,
                                     at=at))
        if slot:  # A60: the slot (a class attribute) is the child's name; unique, never a port's
            _identifier(name, at)
            if name in self._children or name in self._exposed:
                raise ValueError(problem("taken", port=f"{path(self)}.{name}", name=name, first="a slot", at=at))
        else:
            self._claim(name, at, component)
        component._lk.name, component._lk.parent, component._lk.site = name, self, at
        self._children[name] = component

    def _expose(self, ports: tuple, renamed: dict[str, PortRef], at: str) -> None:
        for name, port in [*((as_ref(port).name, port) for port in ports), *renamed.items()]:
            ref = as_ref(port)
            if ref.owner._lk.parent is not self:
                raise ValueError(problem("foreign", port=ref, system=path(self), at=at))
            port_of(ref, at)
            self._claim(name, at, PortRef(self, name))
            self._exposed[name] = (ref, at)

    def __getattr__(self, name: str):
        if not name.startswith("_"):
            if name in self.__dict__.get("_children", ()):
                return self._children[name]
            if name in self.__dict__.get("_exposed", ()):
                return PortRef(self, name)
            if self.__dict__.get("_children") and _fanned_port(self, name) is not None:
                return PortRef(self, name)  # every inside component's port of that name (A21, by name since A75)
            block = self.__dict__.get("_block")
            if block is not None:  # an open block: a child named by add(), a port expose() has promised
                for component, given, _ in block.members.values():
                    if given == name:
                        return component
                for ports, renamed, _ in block.exposes:
                    if name in renamed or any(as_ref(port).name == name for port in ports):
                        return PortRef(self, name)
            children = self.__dict__.get("_children")
            if children:  # WHY: children are named by their variable, so the guess is often the class's name
                ports = ", ".join(type(self)._lk_ports) or "none"
                raise AttributeError(f"{path(self)} has no child, port or member {name!r}; its children: "
                                     f"{', '.join(children)}; its ports: {ports}")
        return super().__getattr__(name)

    def __dir__(self):
        return [*super().__dir__(), *self._children, *self._exposed]

    def _claim(self, name: str, at: str, value: Component | PortRef) -> None:
        """Reserve `name` for a child or an exposed port: unique, and no System member (they are attributes)."""
        _identifier(name, at)
        if name in self._children or name in self._exposed:
            first = self._children[name]._lk.site if name in self._children else self._exposed[name][1]
            code = "taken_port" if isinstance(value, PortRef) else "taken"  # expose() and add() have different fixes
            raise ValueError(problem(code, port=f"{path(self)}.{name}", name=name, first=first, at=at))
        if name == "log":  # WHY: self.log is the System's logger, an instance attribute; a child or exposed port
            self.__dict__[name] = value  # named log takes its place, or the logger would hide it
        elif hasattr(System, name) or name in ("params", "config"):
            raise ValueError(problem("member", port=f"{path(self)}.{name}", at=at))

    def _bind(
        self, component: Component, inputs: dict[str, Any], at: str, order: int | None = None, fan: bool = False
    ) -> None:
        for name, source in inputs.items():
            if isinstance(source, (list, tuple)):  # add()/wire() outside a block: several writers at once (A53)
                is_ref_list(source, f"{path(component)}({name}=[...])", at)
                fanned = next(_ORDER) if order is None else order  # one call: its writers share its binding order
                for port in source:
                    self._bind(component, {name: port}, at, fanned, fan=True)
                continue
            dst, src = PortRef(component, name), as_ref(source)
            dst_port, src_port = port_of(dst, at), port_of(src, at)
            if dst_port.output:
                raise ValueError(problem("not_input", port=dst, at=at))
            sibling = src.owner is not self and src.owner._lk.parent is self
            if not (sibling and src_port.output or src.owner is self and not src_port.output):
                raise ValueError(problem("writer", port=dst, src=src, system=path(self), at=at))
            for binding in self._bindings:
                if binding.dst == dst and not (fan and binding.fan):
                    writers = ", ".join(f"{ref.owner._lk.name}.{ref.name}" for ref in (binding.src, src))
                    raise ValueError(problem("twice", port=dst, src=binding.src, first=binding.at, at=at,
                                             child=component._lk.name, name=name, writers=writers))
            _check_types(dst, dst_port, src, src_port, at)
            self._bindings.append(Binding(dst, src, at, next(_ORDER) if order is None else order, fan))


def _typed_signature(cls: type, body: Any, lenient: bool = False) -> tuple | None:
    """S1: ({input: type}, the *Out NamedTuple) from a typed System's `__call__`, refusing a malformed boundary with
    the fix. With `lenient`, an annotation that names a class defined later resolves at the first construction."""
    if cls._lk_signature is not None:
        return cls._lk_signature
    owner = cls.__qualname__
    parameters = list(inspect.signature(body).parameters.values())[1:]
    for parameter in parameters:
        if parameter.kind not in (parameter.POSITIONAL_OR_KEYWORD, parameter.KEYWORD_ONLY):
            raise TypeError(f"{owner}.__call__ takes {parameter}: a typed System takes one named parameter per "
                            f"input. Fix: def __call__(self, <input>: <type>, ...) -> {cls.__name__}Out")
        if parameter.default is not parameter.empty:
            raise TypeError(f"{owner}.__call__: input {parameter.name!r} has a default; an input is wired, never "
                            f"defaulted. Fix: drop the default, or make it a field of Params")
        if parameter.annotation is parameter.empty:
            raise TypeError(f"{owner}.__call__: annotate input {parameter.name!r} with its message type. Fix: def "
                            f"__call__(self, {parameter.name}: <type>, ...) -> {cls.__name__}Out")
    if inspect.signature(body).return_annotation is inspect.Signature.empty:
        raise TypeError(f"{owner}.__call__: annotate what it returns. Fix: declare class {cls.__name__}Out(NamedTuple) "
                        f"in the class body, one typed field per output, and def __call__(...) -> {cls.__name__}Out")
    try:  # WHY the body's own globals: its module's names, also for a class exec'd from lk.stub's output
        hints = typing.get_type_hints(body, globalns=body.__globals__, localns=dict(vars(cls)))
    except NameError:
        if lenient:
            return None
        raise
    out = hints["return"]
    namedtuple = isinstance(out, type) and issubclass(out, tuple) and hasattr(out, "_fields")
    if not namedtuple or tuple(typing.get_type_hints(out, globalns=body.__globals__, localns=dict(vars(cls)))) != (
            out._fields):
        shown = getattr(out, "__name__", repr(out))
        raise TypeError(f"{owner}.__call__ returns {shown}: a typed System returns its outputs. Fix: declare class "
                        f"{cls.__name__}Out(NamedTuple) in the class body, one typed field per output, and return it")
    ins = {parameter.name: hints[parameter.name] for parameter in parameters}
    for name, kind in ins.items():
        if not isinstance(kind, type):
            raise TypeError(f"{owner}.__call__: input {name!r} is {kind!r}; annotate it with one message type")
    cls._lk_signature = (ins, out)
    return cls._lk_signature


def _typed_init(cls: type) -> None:
    """S1: `Robot(name=None, *, gain=0.3)`, the signature help() and an agent read, generated from Params as a
    component's is (the behaviour is System's)."""

    def __init__(self, name: str | None = None, **params: Any) -> None:
        System.__init__(self, name, **params)

    Parameter = inspect.Parameter
    __init__.__signature__ = inspect.Signature([
        Parameter("self", Parameter.POSITIONAL_ONLY),
        Parameter("name", Parameter.POSITIONAL_OR_KEYWORD, default=None, annotation="str | None"),
        *(Parameter(item.name, Parameter.KEYWORD_ONLY, annotation=item.type,
                    default=Parameter.empty if item.default is dataclasses.MISSING else item.default)
          for item in dataclasses.fields(cls.Params)),
    ])
    __init__.__doc__ = (f"{cls.__name__}(name=None, **{cls._lk_config_name}) or (config=...): the inside is wired "
                        "now, once, by "
                        f"{cls.__name__}.__call__'s body; the name defaults to {snake(cls.__name__)!r}.")
    __init__.__qualname__ = f"{cls.__qualname__}.__init__"
    cls.__init__ = __init__


@functools.cache
def _placeholder(kind: type) -> In:
    """The port a placeholder stands for, to type-check what it is wired into."""
    return In(kind)


def _same_type(want: Any, got: Any) -> bool:
    if isinstance(want, str) or isinstance(got, str):
        return type_name(want) == type_name(got)
    return isinstance(got, type) and issubclass(got, want)


def _identifier(name: str, at: str) -> None:
    if not isinstance(name, str) or not name.isidentifier():
        raise ValueError(problem("name", name=name, at=at))


def port_of(ref: PortRef, at: str = ""):
    """The declared port behind a PortRef, through a System's exposed ports; a System's port it does not expose is that
    output of the components inside it (CONTRACT §15 A21, by name since A75)."""
    owner = ref.owner
    if isinstance(owner, System) and ref.name in owner._exposed:
        return port_of(owner._exposed[ref.name][0], at)
    # A System's own class ports: a Deployment's declared ports nothing inside backs (A58)
    port = type(owner)._lk_ports.get(ref.name)
    if port is None and isinstance(owner, System):
        port = _fanned_port(owner, ref.name)
    if port is None:
        ports = owner._exposed if isinstance(owner, System) else type(owner)._lk_ports
        ins = [name for name in ports if not port_of(PortRef(owner, name)).output]
        outs = [name for name in ports if name not in ins]
        raise ValueError(
            problem(
                "no_port",
                port=ref,
                owner=path(owner),
                name=ref.name,
                at=at,
                ins=", ".join(ins) or "none",
                outs=", ".join(outs) or "none",
            )
        )
    return port


def _check_types(dst: PortRef, dst_port, src: PortRef, src_port, at: str) -> None:
    want, got = dst_port.type, src_port.type
    same = type_name(want) == type_name(got) if isinstance(want, str) or isinstance(got, str) else issubclass(got, want)
    if not same:
        raise ValueError(problem("type", port=dst, src=src, want=type_name(want), got=type_name(got), at=at))
    if dst_port.hash is not None or src_port.hash is not None:  # a native .so: its compiled schema must be ours
        from like_keras import codec

        for side, port in ((dst, dst_port), (src, src_port)):
            if port.hash is None:
                continue
            # a JSON-text port (CONTRACT §15 A69) carries its type's name hash, any other the layout's
            ours = codec.json_hash(want) if getattr(port, "json", False) else codec.schema_hash(message_type(want))
            if port.hash != ours:
                raise ValueError(
                    problem(
                        "hash",
                        port=dst,
                        src=src,
                        side=side,
                        theirs=f"{port.hash:016x}",
                        want=type_name(want),
                        ours=f"{ours:016x}",
                        at=at,
                    )
                )


# ---------------------------------------------------------------- the flat graph a Deployment places


@dataclass(frozen=True)
class Edge:
    src: Component  # a leaf
    src_port: str
    dst: Component  # a leaf
    dst_port: str
    at: str
    order: int


@dataclass
class Graph:
    leaves: list[Component]
    edges: list[Edge]
    exposed_out: dict[str, PortRef]  # top-level boundary name -> the leaf Out behind it
    exposed_in: dict[str, list[PortRef]]  # top-level boundary name -> the leaf Ins it feeds (attach writes them)
    failures: list[str]


def leaves_of(component: Component) -> list[Component]:
    if not isinstance(component, System):
        return [component]
    return [leaf for child in component._children.values() for leaf in leaves_of(child)]


def _fanned_port(system: Component, name: str):
    """The Out `name` of the first leaf inside `system` that has one, else None (CONTRACT §15 A21's fan-in)."""
    for leaf in leaves_of(system):
        port = type(leaf)._lk_ports.get(name)
        if port is not None and port.output:
            return port
    return None


def out_leaves(ref: PortRef) -> list[PortRef]:
    """The leaf Outs behind an Out, down through exposed Outs. A System's port it does not expose is that port of every
    leaf inside it that has one (CONTRACT §15 A21; by name since A75, so `cell.diagnostics` fans in every robot
    component's diagnostics). WHY: a Python <-> C++ swap must not change how a chain's streams are read; a native box's
    log, health and metrics carry every inner component's records, so a Python System's do too. A boundary input met
    on the way (an exposed In used as a source) is returned as it is."""
    while isinstance(ref.owner, System):
        exposed = ref.owner._exposed.get(ref.name)
        if exposed is None:
            return [PortRef(leaf, ref.name) for leaf in leaves_of(ref.owner)
                    if (port := type(leaf)._lk_ports.get(ref.name)) is not None and port.output]
        if not port_of(exposed[0]).output:
            return [ref]
        ref = exposed[0]
    return [ref]


def graph(top: System) -> Graph:
    """Resolve every binding through the System tree into leaf-to-leaf edges (CONTRACT §4.3 checks 1 and 6)."""
    systems, stack = [], [top]
    while stack:
        systems.append(stack.pop())
        stack += [child for child in systems[-1]._children.values() if isinstance(child, System)]
    writer = {binding.dst: binding for system in systems for binding in system._bindings if not binding.fan}
    fans: dict[PortRef, list[Binding]] = {}  # batch_wire: an input with several writers
    for system in systems:
        for binding in system._bindings:
            if binding.fan:
                fans.setdefault(binding.dst, []).append(binding)
    exposed_as = {
        inner: (PortRef(system, name), at) for system in systems for name, (inner, at) in system._exposed.items()
    }

    def find_writer(ref: PortRef) -> tuple[Binding | None, PortRef]:
        """The binding that feeds an input (the first one up its chain of exposures), and the outermost exposure."""
        chain = [ref]
        while chain[-1] in exposed_as:
            chain.append(exposed_as[chain[-1]][0])
        return next((writer[link] for link in chain if link in writer), None), chain[-1]

    def leaf_outs(ref: PortRef) -> list[PortRef]:
        """Down through exposed Outs (and up through boundary inputs used as sources) to the leaf Outs: one, or
        every leaf's for a System's fanned-in port; none when an attach client writes the top's boundary input."""
        while len(refs := out_leaves(ref)) == 1 and isinstance(refs[0].owner, System):
            binding, ref = find_writer(refs[0])
            if binding is None:
                return []  # fed by a boundary input of the top System: an attach client writes it
            ref = binding.src
        return refs

    leaves, edges, failures = leaves_of(top), [], []
    exposed_in: dict[str, list[PortRef]] = {}
    for leaf in leaves:
        if is_role(leaf):
            role, node = type(leaf).__qualname__, path(leaf).partition(".")[2]
            failures.append(problem("unbound_role", child=path(leaf), role=role, node=node, at=leaf._lk.site))
        elif leaf._lk_language == "python" and type(leaf).forward is Component.forward:
            failures.append(problem("no_forward", child=path(leaf), at=leaf._lk.site))
        for name in type(leaf)._lk_ins:
            ref = PortRef(leaf, name)
            if ref in fans:  # batch_wire: every writer's leaf Outs, fanned in to this one input
                edges += [
                    Edge(src.owner, src.name, leaf, name, b.at, b.order) for b in fans[ref] for src in leaf_outs(b.src)
                ]
                continue
            binding, outermost = find_writer(ref)
            if outermost.owner is top and binding is not None:
                expose_at = exposed_as[ref][1]
                failures.append(
                    problem(
                        "exposed_wired", port=ref, system=path(top), src=binding.src, first=expose_at, at=binding.at
                    )
                )
            elif binding is None and outermost.owner is top:
                exposed_in.setdefault(outermost.name, []).append(ref)
            elif binding is None:
                if not type(leaf)._lk_ports[name].optional:  # an optional In (A11, A32) stays unwired: no slot, None
                    failures.append(problem("unbound", port=ref, name=name, at=leaf._lk.site))
            elif not (sources := leaf_outs(binding.src)):
                exposed_in.setdefault(find_writer(binding.src)[1].name, []).append(ref)
            else:  # several sources only for a System's port fanned in from every leaf that has it (A21)
                edges += [Edge(src.owner, src.name, leaf, name, binding.at, binding.order) for src in sources]
    exposed_out = {}
    for name, (inner, at) in top._exposed.items():
        if port_of(inner).output:
            sources = leaf_outs(PortRef(top, name))
            if len(sources) == 1:
                exposed_out[name] = sources[0]
            else:  # WHY refused, not degraded: one exposed name is one leaf's port on the attach socket in v0
                failures.append(problem("exposed_facility", port=inner, system=path(top), at=at, name=inner.name))
    return Graph(leaves, edges, exposed_out, exposed_in, failures)


# ---------------------------------------------------------------- what a tree carries (CONTRACT §15 A54)


def _relative(leaf: Component, top: Component) -> str:
    return path(leaf).removeprefix(path(top)).removeprefix(".") or path(leaf)


def _live(top: Component):
    """The running deployment's `live` that owns `top`'s leaves, or None when nothing runs them."""
    return next((leaf._lk.live for leaf in leaves_of(top) if leaf._lk.live is not None), None)


def _python_leaves(top: Component) -> dict[str, Component]:
    return {_relative(leaf, top): leaf for leaf in leaves_of(top) if leaf._lk_language == "python"}


def get_config(top: Component) -> Any:
    """What `top` is built with: a component's frozen Config, or for a System `{leaf path below it: Config}` of every
    Python leaf (CONTRACT §15 A56). Frozen, so it is a value already: no copy."""
    if not isinstance(top, System):
        return top.config
    return {where: leaf.config for where, leaf in _python_leaves(top).items()}


def set_config(top: Component, changes: Any, *, atomic: bool = True, dry_run: bool = False) -> Any:
    """Change `top`'s Config, at any time, one field or many (CONTRACT §15 A80; A56 before it).

    `changes` is a whole frozen Config of its class, or `{field: value}` with one or many fields; for a System,
    `{leaf path: Config or {field: value}}` (the leaves it does not name keep theirs). Each field lands as its
    component declares (like_keras.config): `live` is swapped in at the next step boundary and the next step reads it
    by reference (`self.config.gain`), then the component's `reconfigure(old, new, changed)` runs if it defines one;
    `restart` (also an unmarked field) restarts that component alone, deactivate() then activate(), under its own
    group's lock, so no other group waits and it sends nothing until activate() returns; `fixed` is refused once it
    has been activated. A field the Config lacks, a value of the wrong type, one its __post_init__ refuses: refused.

    `atomic=True` (the default): every field is validated first (a new Config made with dataclasses.replace, so the
    Config's own checks run) and all are applied or none. `atomic=False`: each field that validates is applied, the
    rest refused one by one. `dry_run=True`: validate only, change nothing (Kubernetes dryRun, V4L2 TRY_FMT).

    Returns a `like_keras.config.ConfigUpdate` (for a System, `{leaf path: ConfigUpdate}`): a row per field
    (applied, restarted, refused, unchanged, and why), the generation, the Config in effect. On a running deployment
    it returns once the change has been applied; asked from inside a step it lands right after that step (`landed`
    False). A refusal leaves the last good Config in effect. A malformed request (not a Config or a mapping, an
    unknown leaf) raises, naming the fix. WHY (Zach, 2026-12-11): "you should basically be able to set at any time";
    "it shouldn't affect the other components at all"; "set one or many configurations ... whether it's like atomic
    ... of course we want feedback"; "just do it by reference"."""
    if isinstance(top, System):
        if not isinstance(changes, dict):
            raise TypeError(f"set_config({path(top)}, {type(changes).__name__}): a System takes {{leaf path: Config}}"
                            f' or {{leaf path: {{field: value}}}}, e.g. {{"controller": {{"stiffness": 8.0}}}}. Fix: '
                            "key each change by its leaf's path")
        leaves = _python_leaves(top)
        given = {}
        for where, value in changes.items():
            if where not in leaves:
                raise KeyError(f"set_config({path(top)}, ...): it has no leaf {where!r}; its leaves: "
                               f"{', '.join(sorted(leaves)) or 'none'}. Fix: use one of them")
            given[where] = (leaves[where], value)
    else:
        given = {"": (top, changes)}
    asked = {where: (leaf, _fields_asked(leaf, value)) for where, (leaf, value) in given.items()}
    plans = {where: _validate(leaf, fields, atomic) for where, (leaf, fields) in asked.items()}
    refused = [f"{where + '.' if where else ''}{row[0]}" for where, plan in plans.items() for row in plan.rows
               if row[1] == "refused"]
    if atomic and refused:
        for plan in plans.values():
            plan.refuse_all(f"atomic: {', '.join(refused)} refused, so nothing was applied")
    for plan in plans.values():
        if plan.refusals():
            plan.leaf.log.warning("config change refused: %s", "; ".join(plan.refusals()))
    todo = [] if dry_run else [plan for plan in plans.values() if plan.changed]
    live = _live(top) if todo else None
    if todo and live is None:
        for plan in todo:
            plan.apply()
    elif todo:
        swaps = [plan for plan in todo if not plan.restart]
        if swaps:
            live._at_boundary(lambda: [plan.apply() for plan in swaps], "set_config", top)
        for plan in todo:
            if plan.restart:
                live._restart(plan.leaf, plan.apply, "set_config")
    results = {where: plan.result(dry_run) for where, plan in plans.items()}
    return results if isinstance(top, System) else results[""]


def _fields_asked(leaf: Component, value: Any) -> dict[str, Any]:
    """A change as {field: value} in the asked order: a whole Config gives every field."""
    cls = type(leaf)
    if isinstance(value, cls.Params):
        return {field.name: getattr(value, field.name) for field in dataclasses.fields(value)}
    if isinstance(value, dict) and all(isinstance(name, str) for name in value):
        return dict(value)
    raise TypeError(f"set_config({path(leaf)}, {type(value).__name__}): it takes a {cls.__name__}."
                    f"{cls._lk_config_name} or {{field: value}}. Fix: {cls.__name__}.{cls._lk_config_name}(...), "
                    f'or {{"field": value}} for one or many of its fields')


def _same(a: Any, b: Any) -> bool:
    try:
        return a is b or bool(a == b)
    except Exception:  # noqa: BLE001  (an array's ambiguous truth value: treat as changed)
        return False


class _ConfigPlan:
    """One component's validated change: its rows, the Config it becomes, whether it restarts; `apply` lands it."""

    def __init__(self, leaf: Component) -> None:
        self.leaf, self.rows, self.new, self.restart, self.landed = leaf, [], leaf.config, False, False
        self.generation = leaf.__dict__.get("_lk_config_generation", 0)

    @property
    def changed(self) -> frozenset[str]:
        return frozenset(row[0] for row in self.rows if row[1] in ("applied", "restarted"))

    def refusals(self) -> list[str]:
        return [f"{row[0]}: {row[2]}" for row in self.rows if row[1] == "refused"]

    def refuse_all(self, reason: str) -> None:
        self.rows = [row if row[1] == "refused" else (row[0], "refused", reason) for row in self.rows]
        self.new, self.restart = self.leaf.config, False

    def apply(self) -> None:
        """At the boundary (live) or under the component's group lock (restart): put the new Config in; restart the
        component or call its reconfigure. If either raises, the old Config goes back and every row is refused."""
        leaf, old, new, changed = self.leaf, self.leaf.config, self.new, self.changed
        running = leaf._lk.mode == "operational"
        try:
            if running and self.restart:
                leaf._lk.mode = "offline"
                _deactivate_quietly(leaf)
                _put_config(leaf, new)
                try:
                    leaf.activate()
                except Exception:
                    _put_config(leaf, old)
                    # the last good Config, opened again. If this raises too, the component stays offline and the
                    # refusal names that error: its forward then runs without what activate() opens (§5.7)
                    leaf.activate()
                    leaf._lk.mode = "operational"
                    raise
                leaf._lk.mode = "operational"
            else:
                _put_config(leaf, new)
                hook = getattr(leaf, "reconfigure", None)
                if running and hook is not None:
                    try:
                        hook(old, new, changed)
                    except Exception:
                        _put_config(leaf, old)
                        raise
        except Exception as error:  # noqa: BLE001  (a refusal, fed back; the last good Config stays)
            self.refuse_all(f"{'activate()' if running and self.restart else 'reconfigure()'} raised "
                            f"{type(error).__name__}: {error}; the last good Config is back")
            leaf.log.warning("config change refused: %s", "; ".join(self.refusals()))
            self.landed = True
            return
        self.generation = leaf.__dict__["_lk_config_generation"] = self.generation + 1
        self.landed = True
        leaf.log.info("config generation %d: %s", self.generation,
                      ", ".join(f"{row[0]} {row[1]}" for row in self.rows if row[1] != "unchanged"))

    def result(self, dry_run: bool) -> ConfigUpdate:
        landed = self.landed and not dry_run
        generation = self.generation if landed or dry_run or not self.changed else self.generation + 1
        return ConfigUpdate(path(self.leaf), tuple(ConfigRow(*row) for row in self.rows), self.leaf.config,
                            generation, dry_run, landed)


def _put_config(leaf: Component, config: Any) -> None:
    leaf.__dict__["config"] = leaf.__dict__["params"] = config


def _deactivate_quietly(leaf: Component) -> None:
    try:
        leaf.deactivate()
    except Exception as error:  # deactivate must not raise (§5.7): say so and go on
        leaf.log.error("deactivate raised: %s", error, exc_info=error)


def _validate(leaf: Component, fields: dict[str, Any], atomic: bool) -> _ConfigPlan:
    """Each asked field's row, in the asked order, and the Config they make (CONTRACT §15 A80)."""
    plan, cls = _ConfigPlan(leaf), type(leaf).Params
    tiers = config_tiers(cls)
    active = leaf._lk.mode != "initialization"  # activated at least once (operational, or offline after a stop)
    running = leaf._lk.mode == "operational"
    current, ok = leaf.config, {}
    for name, value in fields.items():
        tier = tiers.get(name)
        if tier is None:
            fields_there = ", ".join(tiers)
            plan.rows.append((name, "refused", f"{cls.__qualname__} has no field {name!r}; its fields: {fields_there}"))
        elif _same(value, getattr(current, name)):
            plan.rows.append((name, "unchanged", ""))
        elif (problem := type_problem(cls, name, value)) is not None:
            plan.rows.append((name, "refused", problem))
        elif tier == "fixed" and active:
            why = (f"{name} is fixed: it is what {path(leaf)} is, set before its first activate(). Fix: "
                   f"deployment.live.replace(component, {type(leaf).__name__}(config=...)) with the new {name}, a new "
                   "node")
            plan.rows.append((name, "refused", why))
        else:
            plan.rows.append((name, "restarted" if tier != "live" and running else "applied", ""))
            ok[name] = value
    if atomic:
        try:
            new = dataclasses.replace(current, **ok)
        except Exception as together:  # noqa: BLE001  (the Config's own check: name the field(s) it refuses)
            blamed = _blame(current, ok)
            plan.rows = [(row[0], "refused", blamed.get(row[0], f"{type(together).__name__}: {together}"))
                         if row[0] in ok and (row[0] in blamed or not blamed) else row for row in plan.rows]
            new = current
    else:
        new = current
        for name in list(ok):
            try:
                new = dataclasses.replace(new, **{name: ok[name]})
            except Exception as error:  # noqa: BLE001
                plan.rows = [(row[0], "refused", f"{type(error).__name__}: {error}") if row[0] == name else row
                             for row in plan.rows]
    plan.new = new
    plan.restart = running and any(tiers.get(row[0]) != "live" for row in plan.rows
                                   if row[1] in ("applied", "restarted"))
    if plan.restart:  # a live field asked beside a restart field is applied by the same restart
        plan.rows = [(row[0], "restarted") + row[2:] if row[1] == "applied" else row for row in plan.rows]
    return plan


def _blame(current: Any, ok: dict[str, Any]) -> dict[str, str]:
    """The fields whose value alone the Config refuses, with why."""
    blamed = {}
    for name, value in ok.items():
        try:
            dataclasses.replace(current, **{name: value})
        except Exception as error:  # noqa: BLE001
            blamed[name] = f"{type(error).__name__}: {error}"
    return blamed


def get_state(top: Component) -> Any:
    """What `top` carries, deep-copied so the next step never reaches it: a component's `State`, or for a System
    `{leaf path below it: State}` of every leaf that declares one. Resources (what activate() opened) are never in
    it. WHY a deep copy: State is changed in place by its callbacks; a snapshot is a value. On a running deployment
    it is read between two steps (a consistent cut across groups), unless called from inside a step."""
    live = _live(top)
    if live is not None:
        return live._read(lambda: _get_state(top))
    return _get_state(top)


def _get_state(top: Component) -> Any:
    if not isinstance(top, System):
        if type(top)._lk_state is None:
            raise TypeError(f"{path(top)} declares no State, so it carries nothing. Fix: declare "
                            f"@dataclasses.dataclass class State inside {type(top).__name__}")
        return copy.deepcopy(top.state)
    return {_relative(leaf, top): copy.deepcopy(leaf.state) for leaf in leaves_of(top) if type(leaf)._lk_state}


def set_state(top: Component, saved: Any) -> None:
    """Put `saved` (from `get_state`) back: into this component, or by leaf path into a System, which may be another
    copy of the same System bound to other hardware (twin -> real). A leaf not yet activated gets it after its
    activate() runs, so a resource opened there never overwrites it. A path the System lacks, or a State of another
    type, is refused naming it; leaves the snapshot does not name keep their own state. On a running deployment it
    lands at the next step boundary (CONTRACT §15 A56; Zach: "you can restart the system at any given state")."""
    targets = {"": top} if not isinstance(top, System) else {
        _relative(leaf, top): leaf for leaf in leaves_of(top) if type(leaf)._lk_state}
    given = {"": saved} if not isinstance(top, System) else dict(saved)
    for where, state in given.items():
        leaf = targets.get(where)
        if leaf is None:
            raise KeyError(f"restore({path(top)}, ...): it has no leaf {where!r} with a State; its leaves with one: "
                           f"{', '.join(sorted(targets)) or 'none'}. Fix: drop that entry from the snapshot")
        kind = type(leaf)._lk_state
        if kind is None or not isinstance(state, kind):
            raise TypeError(f"restore: {path(leaf)} carries {getattr(kind, '__qualname__', 'nothing')}, not "
                            f"{type(state).__qualname__}. Fix: restore a snapshot of the same component class")
    landing = {targets[where]: copy.deepcopy(state) for where, state in given.items()}

    def apply() -> None:
        for leaf, state in landing.items():
            leaf.__dict__["state"] = state
            if not leaf.__dict__.get("_lk_sealed"):  # not active yet: land it after activate(), whatever that sets
                leaf.__dict__["_lk_restore"] = copy.deepcopy(state)

    live = _live(top)
    if live is None:
        apply()
    else:
        live._at_boundary(apply, "set_state", top)


snapshot, restore = get_state, set_state  # the A54 names, kept: one function each
