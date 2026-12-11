"""A robot part as a like_keras component, and the hardware interface as a System tree of parts (CONTRACT §15 A59).

    from like_keras.part import hardware, serve_hardware, attach_hardware, place_parts

    hw = hardware(rd, {"s1": servo, "front_camera": camera})   # robot_models parts -> a System shaped like rd
    with lk.System("cell") as cell:
        planner = Planner()
        j1_out = hw.arm.j1(command=planner.command)       # a part, called like any component
        planner(joint_state=j1_out.read)
        arm_out = hw.arm(j2__command=planner.other)       # a subtree too: its ports are its parts' ports, `j2__read`
    dep = lk.Deployment(cell)
    place_parts(dep, cell.hw)                             # each part in its own group, at its own rate

    core = serve_hardware(hw); core.start()               # the same tree on an attach socket (a core, up all day)
    hw = attach_hardware(core.describe()["attach"]["socket"], rd)   # ... and the same tree in a script: same ports

WHY (Zach, Daily Note 2026-11-29 19:16): "agreed we need to be able to wire to each component... like arm_out =
hw.arm(...) so we call it just like a normal component basically"; "particularly like if its remote and stuff right!";
"Ok maybe it should just be a component? as first class thing.. because we almost always want to be able to do like
async comms..."; "The component then wraps the robot_model of it type thing I guess..."; "Remember the components are
super light weight basically zero functional code in them. all they do is add the call backs, buffers, etc they just
deal with communication and wiring."

So, and nothing more:
- **One component class per robot_models `Contract`**, generated from it (`part_class`). Its ports are the contract's
  surfaces: `read` (Out, the read type), `command` (In, actuators only; latest: the newest command is applied every
  step, as a bus stream is), `settings` (Out, as they read back) and `configure` (In, a settings value: applied once),
  `diagnostics` (Out; `diagnostics.mode` is the part's `status()`, robot_msgs MODES), and the utilities as a request
  stream: `utility_request` (In, robot_msgs `CommandRequest`: `verb` = the utility's name, `args=(1.0,)` = a dry run) ->
  `utility_response` (Out, robot_msgs `UserResponse`: "done" with `utility_result(response)`, or "refused").
- **No part logic here.** Every value a part port sends is the wrapped part's own answer, untouched; the buffers are
  like_keras's slots (latest, fresh) and the attach socket's. The part is pure and synchronous (robot_models PEP 0005),
  so a call that blocks (a 3 s identify) blocks only its own group: `place_parts` gives each part its own.
- **The tree is the description's** (`hardware`): every component of a part type is a leaf (a servo named by the joint
  it binds, as `hw.arm.j1`); every component with parts under it is a `PartTree` (a System) whose ports are its
  descendants' ports, `<child>__<port>` all the way up (replay's naming). Inside a `with lk.System(...)` block,
  `hw.arm.j1` and `hw.arm` read as views of those exposed ports, so a part deep in the tree wires like a sibling.
- **Remote reuses attach** (attach.py: the socket, the per-input write lease, the cached latest value) and the
  description fingerprint of like_keras.hardware_interface. Only ports whose type has a wire layout go on the socket
  (`off_the_socket` names the rest and why); the attached tree keeps every port, so a script wires it unchanged.

Importing this module loads the standard library only; robot_msgs (and robot_models.interfaces, to find a part's
contract) load when a part is wrapped. This module and `like_keras.hardware_interface` are the robot adapter: the
rest of like_keras names no domain (CONTRACT §15 A61), and these two need the `robot` extra (like_keras[robot]).
"""

from __future__ import annotations

import collections
import dataclasses
import json
import re
from collections.abc import Callable, Mapping
from typing import Any

from like_keras.component import Component, In, Out, PortRef, call_wires, is_ref, open_block, path, type_name
from like_keras.system import System, leaves_of, port_of

DEFAULT_HZ = 30.0  # a part that states no period_s (a camera) steps at this rate unless hardware(hz=...) says otherwise
SEP = "__"  # <child>__<port>: an exposed name one level up (replay's `<child>__<port>`)
WRITE_DRY_RUN = (1.0,)  # CommandRequest.args of a dry run

# The description types that are parts, by robot_models part type. WHY a table: the description names sim2real types
# (integrated_servo, depth_camera); the contracts name part types. A camera's kind comes from the part itself.
RD_PART_TYPES = {
    "integrated_servo": "servo", "servo": "servo", "encoder": "encoder", "gripper": "gripper", "claw": "gripper",
    "conveyor": "conveyor", "belt": "conveyor", "camera": "camera", "depth_camera": "camera", "rgb_camera": "camera",
    "rgbd_camera": "camera", "hyperspectral_camera": "camera", "line_scan_camera": "camera",
}

# Types robot_msgs has but like_keras's codec cannot carry faithfully yet (CONTRACT §7): kept off the attach socket.
WIRE_GAPS = {
    "sensor/Image": "the codec sends Image.data as float64 and drops its shape (a dtype- and shape-carrying array is a "
                    "like_keras codec change, CONTRACT §7.1)",
}


# ---------------------------------------------------------------------------------------------------- the component


@dataclasses.dataclass(frozen=True)
class PartParams:
    """What the datasheet says about a part (JSON, so an attached tree rebuilds the same ports from it)."""

    part: str = ""  # the part's own name (a servo's joint)
    contract: str = ""  # robot_models Contract.key: servo, camera/rgb, ...
    robot: str = ""  # the description's name
    read_type: str = ""
    command_type: str = ""  # "" for a sensor
    settings_type: str = ""
    utilities: tuple[tuple[str, str, str, str], ...] = ()  # (name, title, summary, side_effect), RobotDx's vocabulary
    hz: float = DEFAULT_HZ  # the rate place_parts steps it at


def _ports(read_type: Any, command_type: Any, settings_type: Any) -> dict[str, Any]:
    """The contract's surfaces as ports, in one order (outputs: read, settings, diagnostics, utility_response)."""
    ports: dict[str, Any] = {"read": Out(read_type)}
    if command_type:
        ports["command"] = In(command_type, optional=True)
    ports["settings"] = Out(settings_type)
    ports["configure"] = In(settings_type, optional=True, fresh=True)
    ports["diagnostics"] = Out("std/DiagnosticRecord")
    ports["utility_request"] = In("interaction/CommandRequest", optional=True, fresh=True)
    ports["utility_response"] = Out("interaction/UserResponse")
    return ports


def _class_name(key: str, prefix: str = "") -> str:
    return prefix + "".join(word.title() for word in re.split(r"[/_]", key)) + "Part"


def _register(cls: type) -> type:
    cls.__module__, cls.__qualname__ = __name__, cls.__name__
    globals()[cls.__name__] = cls  # module:qualname resolves (the datasheet's impl)
    return cls


class _Refused:
    """What PartComponent._call returns when the part raised (None is a part's own answer: command() returns it)."""

    def __repr__(self) -> str:
        return "_REFUSED"


_REFUSED = _Refused()


def _given(value: Any) -> Any:
    return None if value is _REFUSED else value


def _hold_for(command: Any, reading: Any, stamp: float) -> Any:
    """The retract rule's command (PartComponent._retract): hold where `reading` says the part is, or the last command."""
    if command is None:
        return None
    if type_name(type(command)) != "control/ServoCommand":
        return command
    if reading is None or getattr(reading, "position", None) is None:
        return None
    from robot_msgs.control import ServoCommand
    from robot_msgs.std import Header

    position = [float(value) for value in reading.position]  # WHY lists: this file imports no numpy (A59's test)
    return ServoCommand(name=tuple(reading.name), position=position, velocity=[0.0] * len(position),
                        header=Header(stamp=stamp))


class PartComponent(Component):
    """One robot_models part on ports. Generated per contract by `part_class`; built by `part_component(part)`.

    WHY the part is handed over, not a param (as like_keras.hardware_interface.ServedHardwareInterface): params are data
    in the datasheet; a part owns a bus or a simulator in this process."""

    Params = PartParams

    def activate(self) -> None:
        if self.__dict__.get("part") is None:
            raise RuntimeError(f"{path(self)} has no part: build it with like_keras.part.part_component(part)")
        self.__dict__["_lk_said"] = None
        self.__dict__["_lk_settled"] = False  # the settings have not been published yet
        self.__dict__["_lk_commanded"] = None  # the last command the part accepted
        self.__dict__["_lk_holding"] = None  # the retract rule's command while no writer commands (R5)
        self.__dict__["_lk_reading"] = None  # the last read, where a hold holds

    def forward(self, **inputs: Any) -> Any:
        part, ran = self.part, None
        request = inputs.get("utility_request")
        if request is not None:
            ran = self._run(request)
        settings = _given(self._call("configure", part.configure, inputs.get("configure")))
        command = inputs.get("command")
        if command is not None:
            self.__dict__["_lk_holding"] = None
            if self._call("command", part.command, command) is not _REFUSED:
                self.__dict__["_lk_commanded"] = command
        elif self._lk_commanded is not None:
            self._retract()
        reading = self._call("read", part.read)
        if reading is not _REFUSED:
            self.__dict__["_lk_reading"] = reading
        if settings is None and (ran is not None or not self._lk_settled or inputs.get("configure") is not None):
            settings = _given(self._call("settings", part.settings))  # a refused configure: what reads back now
        self.__dict__["_lk_settled"] = True
        diagnostics = part.diagnostics()
        if diagnostics.level in ("ok", "warn", "error"):
            self.health(diagnostics.level, diagnostics.code or ("" if diagnostics.level == "ok" else "PartFault"))
        return _given(reading), settings, diagnostics, ran

    def _call(self, what: str, call: Callable[..., Any], *args: Any) -> Any:
        """One call of the part; a refusal (ValueError, TypeError) or a fault is logged once per value, never raised:
        the part's own diagnostics say what state it is in, and the group keeps serving the other ports. Returns
        `_REFUSED` when the call raised.

        WHY once per value, not once per text (CONTRACT §15 A72, proposed): a held command is re-applied every step,
        so its refusal is said once; but a NEW command refused for the same reason is a new answer a writer waits for
        (`lk send` hears a command's refusal on this log), and saying it only once left the second one unanswered."""
        if args and args[0] is None:
            return None
        try:
            return call(*args)
        except Exception as error:  # noqa: BLE001  WHY: one bad command must not deactivate the part's group
            said = (f"{what} refused: {type(error).__name__}: {error}", args[0] if args else None)
            last = self._lk_said
            if last is None or said[0] != last[0] or said[1] is not last[1]:
                self.__dict__["_lk_said"] = said
                self.log.error(said[0])
            return _REFUSED

    def _retract(self) -> None:
        """The command input reads None after the part was commanded: its writer's lease lapsed or it left (attach
        retracts the input, CONTRACT §9.3). The part's retract rule then commands it (R5, as the served
        HardwareInterface does): a ServoCommand part (servo, belt) holds at the measured position with zero
        velocity, re-sent every step so a board's watchdog keeps being fed; any other actuator (a gripper) keeps its
        last accepted command. WHY (report part-cli-2026-12-10, gap 2): a part that just stopped calling command()
        left the safe stop to each board's watchdog timeout_mode, which may be limp."""
        hold = self._lk_holding
        if hold is None:
            hold = _hold_for(self._lk_commanded, self._lk_reading, self.now())
            if hold is None:
                return
            self.__dict__["_lk_holding"] = hold
            self.log.warning("command retracted (its writer left): "
                             + ("holding at the measured position" if hold is not self._lk_commanded
                                else "keeping the last command"))
        self._call("command", self.part.command, hold)

    def _run(self, request: Any) -> Any:
        from robot_msgs.interaction import UserResponse
        from robot_msgs.std import Header

        name, dry_run = request.verb, tuple(request.args[:1]) == WRITE_DRY_RUN
        header = {"stamp": self.now(), "frame_id": self.part.name}
        try:
            result = self.part.run(name, dry_run=dry_run)
        except (KeyError, ValueError, TypeError) as error:  # robot_models: an unknown utility is a KeyError
            reason = error.args[0] if error.args else type(error).__name__
            return UserResponse(header=Header(**header, meta={"utility": name}), request_id=request.request_id,
                                status="refused", text=str(reason))
        meta = {"utility": result.name, "ok": json.dumps(result.ok), "dry_run": json.dumps(result.dry_run),
                **{f"value.{key}": json.dumps(value) for key, value in result.values.items()}}
        return UserResponse(header=Header(**header, meta=meta), request_id=request.request_id, status="done",
                            text=result.message)

    def __repr__(self) -> str:
        return f"{type(self).__name__}({path(self)!r}, part={self.__dict__.get('part')!r})"


_CLASSES: dict[str, type] = {}


def part_class(contract: Any) -> type[PartComponent]:
    """The component class of one robot_models `Contract`, generated once from it: `ServoPart`, `CameraRgbPart`, ..."""
    cls = _CLASSES.get(contract.key)
    if cls is None:
        ports = _ports(contract.read_type, contract.command_type, contract.settings_type)
        cls = _register(type(_class_name(contract.key), (PartComponent,), {**ports, "_lk_contract": contract}))
        _CLASSES[contract.key] = cls
    return cls


def contract_of(part: Any) -> Any:
    """The robot_models Contract a part implements, read from its settings type (and a camera's kind)."""
    from robot_models.interfaces import CONTRACTS

    settings, kind = getattr(part, "settings_type", None), getattr(part, "kind", "")
    found = [c for c in CONTRACTS.values() if c.settings_type is settings and (not c.kind or c.kind == kind)]
    if len(found) != 1:
        raise TypeError(f"{part!r}: cannot tell which part contract it implements (settings_type {settings!r}, kind "
                        f"{kind!r}). Fix: pass it, part_component(part, robot_models.interfaces.SERVO)")
    return found[0]


def part_component(part: Any, contract: Any = None, *, robot: str = "", hz: float | None = None) -> PartComponent:
    """`part` (any robot_models part) as a component of its contract's class. `hz` defaults to 1 / part.period_s.

    WHY the old path, kept (2026-12-10): Zach's outside contract is now one hand-written Component subclass per part
    type with the driver inside (`robot_components`: ServoComponent(driver=...), CameraComponent,
    RgbdCameraComponent, on RobotComponent's standard ports), which forwards, holds state and computes diagnostics
    itself; this generated wrapper only passes the part's own answers on. `hardware()`, `serve_hardware()`,
    pendulum_bringup and the driver repos' examples still build on it, so it stays until A75 moves it (CONTRACT §15
    A73, which superseded A71)."""
    contract = contract_of(part) if contract is None else contract
    period = getattr(part, "period_s", None)
    rate = float(hz) if hz is not None else 1.0 / float(period) if period else DEFAULT_HZ
    utilities = tuple((u.name, u.title, u.summary, u.side_effect) for u in part.utilities())
    leaf = part_class(contract)(
        part=str(part.name), contract=contract.key, robot=robot, read_type=type_name(contract.read_type),
        command_type=type_name(contract.command_type) if contract.command_type else "",
        settings_type=type_name(contract.settings_type), utilities=utilities, hz=rate)
    leaf.__dict__["part"] = part
    return leaf


def utility_result(response: Any) -> Any:
    """The robot_models `UtilityResult` a `utility_response` carries ("done"), or a refusal as ok=False."""
    from robot_models.interfaces import UtilityResult

    meta = response.header.meta
    if response.status != "done":
        return UtilityResult(meta.get("utility", ""), False, response.text)
    values = {key[len("value."):]: json.loads(value) for key, value in meta.items() if key.startswith("value.")}
    return UtilityResult(meta["utility"], json.loads(meta["ok"]), response.text, dry_run=json.loads(meta["dry_run"]),
                         values=values)


# ---------------------------------------------------------------------------------------------------- the tree


class PartTree(System):
    """A System whose children are parts and part trees, with every descendant port exposed as `<child>__<port>`.

    Inside an open `with lk.System(...)` block, a child read from it (`hw.arm`, `hw.arm.j1`) is a `PartView`: calling
    it wires the matching exposed inputs of the outermost tree, and its ports are that tree's exposed ports, so a part
    deep in the tree wires like a sibling (a System's inputs have one writer from outside: CONTRACT §4.2)."""

    def __getattr__(self, name: str):
        children = self.__dict__.get("_children", {})
        if name in children:
            top, trail = self, [name]
            while isinstance(top._lk.parent, PartTree):
                trail.insert(0, top._lk.name)
                top = top._lk.parent
            block = open_block()
            if block is not None and block is not top and not _inside(block, top):
                return PartView(top, tuple(trail))
        return super().__getattr__(name)


def _inside(block: System, top: System) -> bool:
    node = block
    while node is not None:
        if node is top:
            return True
        node = node._lk.parent
    return False


class PartView:
    """`hw.arm.j1` while a block is open: the ports of one tree node, as exposed by the outermost tree `top`."""

    __slots__ = ("_top", "_trail")

    def __init__(self, top: PartTree, trail: tuple[str, ...]) -> None:
        self._top, self._trail = top, trail

    def _node(self) -> Component:
        node: Component = self._top
        for name in self._trail:
            node = node._children[name]
        return node

    def _names(self) -> tuple[tuple[str, ...], tuple[str, ...]]:
        node = self._node()
        if isinstance(node, System):
            ports = list(node._exposed)
            ins = tuple(name for name in ports if not port_of(PortRef(node, name)).output)
            return ins, tuple(name for name in ports if name not in ins)
        return type(node)._lk_ins, type(node)._lk_outs

    def _ref(self, name: str) -> PortRef:
        return PortRef(self._top, SEP.join((*self._trail, name)))

    def __getattr__(self, name: str):
        node = self._node()
        if isinstance(node, System) and name in node._children:
            return PartView(self._top, (*self._trail, name))
        ins, outs = self._names()
        if name in ins or name in outs:
            return self._ref(name)
        raise AttributeError(f"{path(node)} has no part or port {name!r}; its inputs: {', '.join(ins) or 'none'}; its "
                             f"outputs: {', '.join(outs) or 'none'}")

    def __call__(self, *args: Any, **inputs: Any) -> Any:
        ins, outs = self._names()
        for arg in args:  # the outside rule: a positional port binds to the input of its own name
            name = arg.name if isinstance(arg, PortRef) else None
            if not is_ref(arg) or name not in ins or name in inputs:
                raise TypeError(f"{self!r}({arg!r}): name each input, e.g. {self!r}({(ins or ('input',))[0]}=...)")
            inputs[name] = arg
        unknown = [name for name in inputs if name not in ins]
        if unknown:
            raise ValueError(f"{self!r}.{unknown[0]}: no such input; its inputs: {', '.join(ins) or 'none'}")
        if not call_wires(self._top, (), {SEP.join((*self._trail, name)): value for name, value in inputs.items()}):
            raise TypeError(f"{self!r}(...) outside a block: call the part itself to run it, {self!r}.part")
        label = "".join(word.title() for word in self._trail[-1].split("_"))
        return collections.namedtuple(f"{label}Out", outs)(*(self._ref(name) for name in outs))

    def __repr__(self) -> str:
        return ".".join((path(self._top), *self._trail))


def _expose_all(tree: PartTree, name: str, child: Component) -> None:
    """Expose every port of `child` (a part, or a tree's exposed ports) on `tree` as `<name>__<port>`."""
    names = list(child._exposed) if isinstance(child, System) else [*type(child)._lk_ins, *type(child)._lk_outs]
    tree.expose(**{f"{name}{SEP}{port}": PortRef(child, port) for port in names})


def _identifier(text: str) -> str:
    name = re.sub(r"\W+", "_", str(text)).strip("_") or "hw"
    return name if not name[0].isdigit() else f"hw_{name}"


@dataclasses.dataclass(frozen=True)
class _Node:
    """One node of a description's part layout: a part (`part_type` set) or a group with parts under it."""

    id: str
    name: str
    part_type: str = ""
    children: tuple[_Node, ...] = ()


def layout(rd: Any) -> list[_Node]:
    """The part tree a description implies: every component of a part type (RD_PART_TYPES) is a part, unless another
    part holds it (a servo's own encoder is inside the servo); every other component with parts under it is a group.
    Components with no part under them (a motor, a lamp) are not in the tree. A servo is named by the joint it binds."""
    components = list(rd.components)
    under: dict[str | None, list[Any]] = collections.defaultdict(list)
    for component in components:
        under[component.parent].append(component)

    def build(component: Any) -> _Node | None:
        kind = RD_PART_TYPES.get(component.type, "")
        if kind:
            joint = (component.binds or {}).get("joint") if kind == "servo" else None
            return _Node(component.id, _identifier(joint or component.id), kind)
        children = tuple(node for child in under[component.id] if (node := build(child)) is not None)
        return _Node(component.id, _identifier(component.id), "", children) if children else None

    roots = [node for root in under[None] if (node := build(root)) is not None]
    return list(roots[0].children) if len(roots) == 1 and not roots[0].part_type else roots


def _parts_inside(rd: Any) -> dict[str, str]:
    """component id -> the part that holds it, for every component of a part type inside another part."""
    by_id = {component.id: component for component in rd.components}
    held = {}
    for component in rd.components:
        parent = by_id.get(component.parent) if component.parent else None
        while parent is not None:
            if RD_PART_TYPES.get(parent.type):
                held[component.id] = parent.id
                break
            parent = by_id.get(parent.parent) if parent.parent else None
    return held


def _leaves(nodes: list[_Node], trail: tuple[str, ...] = ()) -> list[tuple[tuple[str, ...], _Node]]:
    out = []
    for node in nodes:
        here = (*trail, node.name)
        out += [(here, node)] if node.part_type else _leaves(list(node.children), here)
    return out


def hardware(rd: Any, parts: Mapping[str, Any], *, name: str | None = None, hz: float = DEFAULT_HZ) -> PartTree:
    """The hardware interface of `rd` as a System of part components: `hw.arm.j1`, `hw.front_camera`.

    `parts` maps a description component id to its robot_models part, or to a function returning one (built in
    description order; on a refusal every part built so far is closed). Every part the description has needs one (no
    hole in the tree), and a key that names no part component is refused. `hz` is the rate of a part with no period_s.
    `name` defaults to the description's name as an identifier (it names the attach socket when served alone)."""
    nodes, by_id = layout(rd), {component.id: component for component in rd.components}
    leaves, held = _leaves(nodes), _parts_inside(rd)
    wanted = {node.id for _, node in leaves}
    robot = str(getattr(rd, "name", ""))
    for key in parts:
        if key not in by_id:
            raise KeyError(f"parts[{key!r}]: no such component in {robot!r}; its parts: {sorted(wanted)}")
        if key in held:
            raise ValueError(f"parts[{key!r}]: {key} is inside part {held[key]} (its {by_id[key].type}). Fix: bind "
                             f"one or the other; the part's own driver answers for what is inside it")
        if key not in wanted:
            raise KeyError(f"parts[{key!r}]: {key} ({by_id[key].type}) is no part type; its parts: {sorted(wanted)}")
    holes = [f"{node.id} ({by_id[node.id].type})" for _, node in leaves if node.id not in parts]
    if holes:
        raise KeyError(f"{robot!r}: {', '.join(holes)} has no part. Fix: give parts[...] for every part: "
                       f"{sorted(wanted)}")
    built: dict[str, Component] = {}
    try:
        for trail, node in leaves:
            given = parts[node.id]
            part = given() if callable(given) and not hasattr(given, "read") else given
            contract = contract_of(part)
            if contract.part_type != node.part_type:
                raise TypeError(f"parts[{node.id!r}] is a {contract.part_type} part, but {robot!r} says {node.id} is a "
                                f"{by_id[node.id].type} ({node.part_type})")
            if contract.command_type is not None and part.name != node.name:
                raise ValueError(f"{'.'.join(trail)}: its part names {part.name!r}; an actuator's commands name the "
                                 f"joint, so the part must be named {node.name!r}")
            built[node.id] = part_component(part, contract, robot=robot,
                                            hz=None if getattr(part, "period_s", None) else hz)
    except BaseException:
        for leaf in built.values():
            leaf.part.close()
        raise
    return _tree(name or _identifier(robot), nodes, built)


def _tree(name: str, nodes: list[_Node], leaves: Mapping[str, Component]) -> PartTree:
    tree = PartTree(name)
    for node in nodes:
        child = leaves[node.id] if node.part_type else _tree(node.name, list(node.children), leaves)
        tree.add(child, node.name)
        _expose_all(tree, node.name, child)
    return tree


def place_parts(dep: Any, system: System) -> Any:
    """Place every part under `system` in a group of its own at the part's rate (PartParams.hz). WHY one group per
    part: a part is synchronous, so a blocking call (a camera frame, a 3 s identify) holds only its own group."""
    for leaf in leaves_of(system):
        dep.place(leaf, hz=leaf.params.hz)
    return dep


def close_parts(system: System) -> None:
    """Close every part in a tree. A Deployment's stop leaves parts open: whoever built them closes them."""
    for leaf in leaves_of(system):
        part = leaf.__dict__.get("part")
        if part is not None:
            part.close()


# ---------------------------------------------------------------------------------------------------- remote


def wire_gap(kind: Any) -> str | None:
    """Why a port of this type cannot go on the attach socket, or None when it can (CONTRACT §7)."""
    name = type_name(kind)
    if name.startswith("python:"):
        return f"{name.removeprefix('python:').rsplit('.', 1)[-1]} is not a robot_msgs message, so it has no wire layout"
    if name in WIRE_GAPS:
        return f"{name.split('/')[-1]}: {WIRE_GAPS[name]}"
    from like_keras import codec
    from like_keras.component import message_type

    try:
        codec.schema(message_type(kind))
    except TypeError as error:
        return str(error)
    return None


def fingerprint(robot: str, leaves: Mapping[str, str]) -> str:
    """The tree's description fingerprint: like_keras.hardware_interface's sha256 over the robot's name and its parts
    (`<path>:<part type>`, sorted), what a core and an attached script compare before anything is written."""
    from like_keras.hardware_interface import description_fingerprint

    return description_fingerprint(robot, sorted(f"{trail}:{kind}" for trail, kind in leaves.items()))


def serve_hardware(hw: PartTree, *, name: str | None = None) -> Any:
    """A core: `hw` in a Deployment of its own (each part in its own group, `place_parts`) whose attach socket carries
    every exposed port of `hw` that has a wire layout. Returns it not started; `stop()` leaves the parts open."""
    from like_keras.deployment import Deployment

    served = System(name or hw._lk.name)
    served.add(hw, "hw")
    off = {}
    for exposed in list(hw._exposed):
        gap = wire_gap(port_of(PortRef(hw, exposed)).type)
        if gap is None:
            served.expose(**{exposed: PortRef(hw, exposed)})
        else:
            off[exposed] = gap
    dep = place_parts(Deployment(served), served)
    dep.__dict__["_lk_off_socket"] = off
    return dep


def off_the_socket(dep: Any) -> dict[str, str]:
    """The ports `serve_hardware` kept off the socket, each with why (a robot_msgs or codec stock change)."""
    return dict(dep.__dict__.get("_lk_off_socket", {}))


class AttachedPart(Component):
    """One part of a served tree, in a script: the same ports as the core's part component, each written to or read
    from the core's attach socket (attach.py's `_Link`: per-input write lease, heartbeat, latest values, reconnect).
    A port the core keeps off the socket (no wire layout) is still a port: nothing arrives on it, and a write to it is
    refused once in the log with the reason, as a refused lease is."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        address: str
        prefix: str
        on_socket: tuple[str, ...] = ()
        lease_s: float = 0.25
        contract: str = ""
        part: str = ""
        utilities: tuple[tuple[str, str, str, str], ...] = ()
        hz: float = DEFAULT_HZ

    def activate(self) -> None:
        from like_keras.attach import _Link

        wired = set(self.params.on_socket)
        outs = tuple(self.params.prefix + name for name in type(self)._lk_outs if self.params.prefix + name in wired)
        self.__dict__["_link"] = _Link(self.params.address, self.params.lease_s, path(self), outs)
        self.__dict__["_lk_said"] = set()

    def forward(self, **inputs: Any) -> Any:
        link, prefix, wired = self._link, self.params.prefix, set(self.params.on_socket)
        for name, value in inputs.items():
            remote = prefix + name
            if value is None:
                continue
            if remote not in wired:
                if remote not in self._lk_said:
                    self._lk_said.add(remote)
                    self.log.error(f"{name} is not on the core's socket: {type_name(type(value))} has no wire layout")
                    self.health("error", "NoWireLayout")
            elif value is not link.sent.get(remote):
                link.write(remote, value)
        if link.refusals:
            refusal = link.refusals.popleft()
            self.log.error(f"write refused: the lease is held by {refusal.get('holder')} ({refusal.get('reason')})")
            self.health("error", "LeaseHeld")
        return tuple(link.take(prefix + name) if prefix + name in wired else None for name in type(self)._lk_outs)

    def deactivate(self) -> None:
        link = self.__dict__.get("_link")
        if link is not None:
            link.close()

    def _lk_params(self) -> dict[str, Any]:
        return dataclasses.asdict(self.params)

    def __repr__(self) -> str:
        return f"{type(self).__name__}({path(self)!r}, part={self.params.part!r} at {self.params.address})"


_ATTACHED: dict[tuple[str, str, str, str], type] = {}


def _port_type(name: str) -> Any:
    """A datasheet type name as a port type: a robot_msgs name as it is; `python:module.Name` as that class when this
    process can import it (so a port of the script's own ServoSettings wires to it), else a stand-in that only names
    it. WHY not refuse: a script without robot_models still drives the robot_msgs ports."""
    if not name.startswith("python:"):
        return name
    module, _, qualname = name.removeprefix("python:").rpartition(".")
    try:
        import importlib

        return getattr(importlib.import_module(module), qualname)
    except (ImportError, AttributeError):
        return type(qualname, (), {"type_name": name, "__module__": __name__})


def _attached_class(params: Mapping[str, Any]) -> type:
    key = (params["contract"], params["read_type"], params["command_type"], params["settings_type"])
    cls = _ATTACHED.get(key)
    if cls is None:
        ports = _ports(*(_port_type(params[k]) if params[k] else "" for k in ("read_type", "command_type", "settings_type")))
        cls = _register(type(_class_name(params["contract"], "Attached"), (AttachedPart,), ports))
        _ATTACHED[key] = cls
    return cls


def attach_hardware(address: str, rd: Any = None, *, lease_s: float = 0.25, name: str | None = None) -> PartTree:
    """The tree a core serves at `address` (`serve_hardware`), as a tree of `AttachedPart`s with the same paths and
    ports: `hw.arm.j1(command=...)` wires exactly as in-process. With `rd`, the core must serve that description's parts
    (fingerprint), else `DescriptionMismatch` before anything is written. Place it with `place_parts`."""
    from like_keras.attach import request
    from like_keras.hardware_interface import DescriptionMismatch

    _, sheet, connection = request(address)
    connection.close()
    root = f"{sheet['system']}.hw."
    served = {key.removeprefix(root): value["params"] for key, value in sheet["components"].items()
              if key.startswith(root) and value["impl"].startswith(f"{__name__}:")}
    if not served:
        raise TypeError(f"{address} ({sheet['system']!r}) serves no part tree. Fix: serve it with "
                        "like_keras.part.serve_hardware(hw)")
    robot = next(iter(served.values()))["robot"]
    theirs = {trail: params["contract"].split("/")[0] for trail, params in served.items()}
    if rd is not None:
        ours = {".".join(trail): node.part_type for trail, node in _leaves(layout(rd))}
        mine, core = fingerprint(str(getattr(rd, "name", "")), ours), fingerprint(robot, theirs)
        if mine != core:
            missing, extra = sorted(set(theirs.items()) - set(ours.items())), sorted(set(ours.items()) - set(theirs.items()))
            raise DescriptionMismatch(
                f"{address} serves another robot than this description ({getattr(rd, 'name', '')!r} here, {robot!r} "
                f"there): the core has {[f'{t} ({k})' for t, k in missing]} that it does not, it has "
                f"{[f'{t} ({k})' for t, k in extra]} that the core does not; fingerprint {mine[:12]} != the core's "
                f"{core[:12]}; nothing written")
    on_socket = tuple(sheet["exposed"])
    leaves = {}
    for trail, params in served.items():
        cls = _attached_class(params)
        leaves[trail] = cls(address=address, prefix=trail.replace(".", SEP) + SEP, on_socket=on_socket,
                            lease_s=lease_s, contract=params["contract"], part=params["part"],
                            utilities=tuple(tuple(u) for u in params["utilities"]), hz=params["hz"])

    def nodes(prefix: str) -> list[_Node]:
        names = list(dict.fromkeys(trail.removeprefix(prefix).split(".")[0] for trail in served if trail.startswith(prefix)))
        return [_Node(prefix + n, n, theirs[prefix + n]) if prefix + n in served else _Node(prefix + n, n, "",
                                                                                              tuple(nodes(f"{prefix}{n}.")))
                for n in names]

    return _tree(name or _identifier(robot), nodes(""), leaves)


__all__ = [
    "AttachedPart", "PartComponent", "PartParams", "PartTree", "PartView", "attach_hardware", "close_parts",
    "contract_of", "fingerprint", "hardware", "layout", "off_the_socket", "part_class", "part_component",
    "place_parts", "serve_hardware", "utility_result", "wire_gap",
]
