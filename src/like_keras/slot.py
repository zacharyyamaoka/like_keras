"""Typed slots: a semantic composite is a plain nested System whose children are checked by kind (CONTRACT §15 A60).

    class Robot(lk.System):
        hw = Slot(lk.Component)          # the body: a hardware interface, a twin, a PartTree
        mind = Slot(lk.Component)        # the software

    class Fleet(lk.System):
        members = Slot.many(lk.Deployment, "Fleet")   # named members: fleet.pilot.site_a

A slot names the kind it takes; the System is made with it filled (`Robot(hw=..., mind=...)`), and a wrong kind is
refused there, naming the slot and the kind. A component in a slot is a real child under the slot's name, so
`dep.robot.hw.j1` is attribute access down one tree; any other value (a scene description) is kept as given.
"""

from __future__ import annotations

import sys
from collections.abc import Iterator, Mapping
from typing import Any

from like_keras.component import Component, site
from like_keras.system import System

MISSING = object()


# WHY slots (Zach, 2026-11-30, vault "The Outside View ... (2026-11-30)" §5, way 3 of five): "yes a deployment should
# 100% be a like_keras system... Basically everything now in this stack is almost like a system... so you can continue
# to nest", and "Nested fleets are just like nested hardware interfaces... parent_fleet.child_fleet". A slot keeps the
# semantic types (Robot, Deployment, Fleet) checked by the builder, the way a PC part picker refuses a CPU in the RAM
# slot, while the tree stays one plain System tree: nesting needs no special case.
class Slot:
    """A typed place in a System subclass: `Slot(Kind)` (required) or `Slot(Kind, default=None)`. Kinds are classes, or
    a class's name as a string for one defined later (the owner itself, `Slot.many(Deployment, "Fleet")`)."""

    def __init__(self, *kinds: type | str, default: Any = MISSING, many: bool = False) -> None:
        if not kinds:
            raise TypeError("Slot() needs the kind it takes, e.g. Slot(Robot) or Slot(lk.Component, default=None)")
        self.kinds, self.default, self.many = kinds, default, many
        self.name, self.owner = "", None

    def __class_getitem__(cls, kind: Any) -> Slot:
        """`Slot[Robot]` is `Slot(Robot)`; `Slot[A | B]` takes either."""
        return cls(*getattr(kind, "__args__", (kind,)))

    @classmethod
    def many(cls, *kinds: type | str) -> Slot:
        """Any number of named members of these kinds: `Fleet("bam", members={"pilot": child})`, then
        `fleet.members.add(dep, "site_b")`. Each member is a child of its own name (`fleet.pilot`)."""
        return cls(*kinds, default={}, many=True)

    def __set_name__(self, owner: type, name: str) -> None:
        self.name, self.owner = name, owner

    def __repr__(self) -> str:
        return f"Slot({self.kind_names()}{', many' if self.many else ''})"

    # ------------------------------------------------------------ the kind

    def resolved(self) -> tuple[type, ...]:
        found = []
        for kind in self.kinds:
            if isinstance(kind, str):  # the owner itself, or a name in the owner's module
                module = getattr(sys.modules.get(getattr(self.owner, "__module__", "")), "__dict__", {})
                kind = self.owner if self.owner is not None and kind == self.owner.__name__ else module.get(kind)
                if kind is None:
                    raise TypeError(f"{self.where()}: kind {self.kinds!r} names no class of {self.owner.__module__}")
            found.append(kind)
        return tuple(found)

    def kind_names(self) -> str:
        return " or ".join(kind if isinstance(kind, str) else kind.__name__ for kind in self.kinds)

    def where(self) -> str:
        return f"{getattr(self.owner, '__qualname__', '?')}.{self.name}"

    def check(self, value: Any, at: str, member: str | None = None) -> None:
        if self.default is not MISSING and not self.many and value is self.default:
            return
        if not isinstance(value, self.resolved()):
            what = f"member {member!r} of slot" if member is not None else "slot"
            raise TypeError(f"{self.owner.__qualname__}: {what} {self.name!r} takes a {self.kind_names()}, got "
                            f"{type(value).__name__} {_named(value)}(at {at}). Fix: put a {self.kind_names()} there")

    # ------------------------------------------------------------ the value on an instance

    def __get__(self, instance: Any, owner: type) -> Any:
        if instance is None:
            return self
        if self.many:
            return Members(instance, self)
        return instance.__dict__.get("_lk_slots", {}).get(self.name, None if self.default is MISSING else self.default)

    def __set__(self, instance: Any, value: Any) -> None:
        if self.many:
            raise AttributeError(f"{self.where()} is a many-slot: add members with .members.add(component, name)")
        held = instance.__dict__.get("_lk_slots", {}).get(self.name)
        if isinstance(held, Component):
            raise TypeError(f"{self.where()} holds a component already (it is a child). Fix: dep.live.replace "
                                 "one of its leaves, or make a new one")
        fill(instance, self, value, site())


class Members(Mapping):
    """A many-slot on one System: name -> member, in the order added; `add(component, name)` checks the kind."""

    def __init__(self, system: Any, slot: Slot) -> None:
        self._system, self._slot = system, slot

    def _names(self) -> list[str]:
        return system_slots(self._system).setdefault(self._slot.name, [])

    def __getitem__(self, name: str) -> Any:
        if name not in self._names():
            raise KeyError(name)
        return self._system._children[name]

    def __iter__(self) -> Iterator[str]:
        return iter(list(self._names()))

    def __len__(self) -> int:
        return len(self._names())

    def add(self, component: Component, name: str) -> Component:
        at = site()
        self._slot.check(component, at, name)
        self._system.add(component, name)
        self._names().append(name)
        return component


def _named(value: Any) -> str:
    name = getattr(getattr(value, "_lk", None), "name", None)
    return f"{name!r} " if name else ""


def system_slots(system: Any) -> dict[str, Any]:
    return system.__dict__.setdefault("_lk_slots", {})


def slots_of(cls: type) -> dict[str, Slot]:
    found: dict[str, Slot] = {}
    for klass in reversed(cls.__mro__):
        found.update({name: value for name, value in vars(klass).items() if isinstance(value, Slot)})
    return found


def take(cls: type, given: dict[str, Any]) -> dict[str, Any]:
    """Pop the slot values out of a System's constructor keywords (the rest are its Params)."""
    return {name: given.pop(name) for name in slots_of(cls) if name in given}


def fill(system: Any, slot: Slot, value: Any, at: str, legacy: bool = False) -> None:
    """Check `value` and put it in `slot`: a component becomes a child under the slot's name, any other value is kept
    as given. `legacy` (the old `Deployment(system)` form, A60): unchecked, and the child keeps its own name."""
    if not legacy:
        slot.check(value, at)
    if isinstance(value, Component):
        system._adopt(value, value._lk.name if legacy else slot.name, at, slot=True)
    system_slots(system)[slot.name] = value


def fill_all(system: Any, given: dict[str, Any], at: str) -> None:
    """Fill every slot of `system`'s class from `given` (popped by `take`): refuse a missing required one by name."""
    for name, slot in slots_of(type(system)).items():
        if name in system_slots(system):  # filled already (the Deployment fills its own robot first)
            continue
        if slot.many:
            members = given.get(name, {})
            if not isinstance(members, Mapping):
                raise TypeError(f"{slot.where()} takes named members: {name}={{'site_a': ...}} (at {at})")
            for member, value in members.items():
                Members(system, slot).add(value, member)
            continue
        if name in given:
            fill(system, slot, given[name], at)
        elif slot.default is MISSING:
            raise TypeError(f"{type(system).__qualname__}: slot {name!r} needs a {slot.kind_names()} (at {at}). Fix: "
                            f"{type(system).__name__}(..., {name}=<a {slot.kind_names()}>)")
        elif isinstance(slot.default, Component):
            raise TypeError(f"{slot.where()}: a component default would be shared by every instance; default None")


# WHY hw and mind (vault "The Outside View ... (2026-11-30)" §5): "Robot = System(hw=..., mind=...)", so sim <-> real is
# swapping the one `hw` slot, and what runs on it is the other. How the two are wired is the robot's own business:
# `bot.wire(bot.mind, joint_feedback=bot.hw.joint_feedback)`, `bot.expose(...)` for what the deployment's ports need.
class Robot(System):
    """A robot: its body (`hw`: a hardware interface, a twin, a PartTree) and its software (`mind`), two children
    wired like any siblings. `Robot(hw=..., mind=...)`; named `robot` unless given a name."""

    hw = Slot(Component)
    mind = Slot(Component)

    def __init__(self, name: str | None = None, **given: Any) -> None:
        super().__init__(name or "robot", **given)
