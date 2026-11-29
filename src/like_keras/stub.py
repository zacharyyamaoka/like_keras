"""`lk.stub(system)`: the S1 class for a live System, as source to paste (proposals/system README §6, step 3).

A system tried live, in a `with lk.System("robot") as s:` block or a builder `def`, becomes the typed class once it is
reused: the exposed inputs become `__call__`'s parameters, the exposed outputs its `*Out` NamedTuple, and the
children and bindings its body. Printed, never written: the author pastes it and owns it from then on.

    lk stub examples.world_model.cell:estimator
"""

from __future__ import annotations

import dataclasses
from typing import Any

from like_keras.component import Component
from like_keras.system import System, port_of


def _type(kind: Any) -> str:
    return kind if isinstance(kind, str) else kind.__name__


def _made(child: Component) -> str:
    """`WorldModel(gain=0.4)`: the class and every param that differs from its default."""
    params = child.params
    given = [f"{item.name}={getattr(params, item.name)!r}" for item in dataclasses.fields(params)
             if item.default is dataclasses.MISSING or getattr(params, item.name) != item.default]
    return f"{type(child).__name__}({', '.join(given)})"


def stub(system: System) -> str:
    """The `class <Name>(lk.System)` whose `__call__` builds the same graph as `system` (a live System)."""
    name = "".join(part.title() for part in system._lk.name.split("_"))
    out = f"{name}Out"
    ins = {key: ref for key, (ref, _) in system._exposed.items() if not port_of(ref).output}
    outs = {key: ref for key, (ref, _) in system._exposed.items() if port_of(ref).output}

    def source(ref) -> str:
        return ref.name if ref.owner is system else f"{ref.owner._lk.name}.o.{ref.name}"

    lines = [f"class {name}(lk.System):", f'    """{name}: stubbed from the live System {system._lk.name!r}."""', ""]
    lines += [f"    class {out}(NamedTuple):"]
    lines += [f"        {key}: {_type(port_of(ref).type)}" for key, ref in outs.items()] or ["        pass"]
    signature = ", ".join(f"{key}: {_type(port_of(ref).type)}" for key, ref in ins.items())
    lines += ["", f"    def __call__(self, {signature}) -> {out}:" if signature else f"    def __call__(self) -> {out}:"]
    for child_name, child in system._children.items():
        if isinstance(child, System) and type(child)._lk_body is None:
            lines.append(f"        {child_name} = ...  # a live System: lk.stub(it) too")
        else:
            lines.append(f"        {child_name} = {_made(child)}")
    calls: dict[str, list[str]] = {}
    for key, ref in ins.items():
        calls.setdefault(ref.owner._lk.name, []).append(f"{ref.name}={key}")
    fans: dict[tuple, list[str]] = {}
    for binding in system._bindings:
        dst = binding.dst.owner._lk.name
        if binding.fan:
            fans.setdefault((dst, binding.src.name, binding.order), []).append(binding.src.owner._lk.name)
        else:
            calls.setdefault(dst, []).append(f"{binding.dst.name}={source(binding.src)}")
    for child_name in system._children:
        if child_name in calls:
            lines.append(f"        {child_name}({', '.join(calls[child_name])})")
    for (dst, port, _), members in fans.items():
        lines.append(f"        {dst}.batch_wire('.{port}', [{', '.join(members)}])")
    lines.append(f"        return self.{out}({', '.join(f'{key}={source(ref)}' for key, ref in outs.items())})")
    return "\n".join(lines) + "\n"
