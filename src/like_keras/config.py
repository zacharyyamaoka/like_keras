"""How each Config field takes a change while the component runs, and what `set_config` answers (CONTRACT §15 A80).

A component says, field by field, how a new value lands:

    from like_keras.config import fixed, live, restart

    class Camera(lk.Component):
        @dataclasses.dataclass(frozen=True)
        class Config:
            exposure_us: float = live(8000.0)  # swapped in at the next step boundary, nothing restarts
            width: int = restart(1280)         # this component alone restarts: deactivate(), then activate()
            serial: str = fixed("130523071221")  # what it IS: set before the first activate(), refused after
            fps: float = 30.0                  # unmarked: restart (always correct; opt a field into live)

`like_keras.system.set_config(component, {"exposure_us": 4000.0})` then answers with a `ConfigUpdate`: one row per
field asked (applied, restarted, refused or unchanged, and why), the generation and the Config now in effect.

WHY a tier per field (Zach, 2026-12-11: "the component should probably say which ... configurations ... can be
tuned live versus require like the component to stop ... show that as like kind of like metadata"): only the
component knows whether a value is read each step (live) or opened once in activate() (restart). The tiers are
dataclasses field metadata, so a Config stays a plain frozen dataclass; the deployment's datasheet shows them.
WHY restart is the default: a field read only in activate() would silently not take effect as live; a restart is
always correct, and costs a component that opens nothing almost nothing.
"""

from __future__ import annotations

import dataclasses
import typing
from typing import Any

TIERS = ("live", "restart", "fixed")
KEY = "lk_apply"  # the field-metadata key: field(default=..., metadata={"lk_apply": "live"}) is the same as live(...)
DEFAULT = "restart"
OUTCOMES = ("applied", "restarted", "refused", "unchanged")


def _field(tier: str, default: Any, default_factory: Any, metadata: dict | None) -> Any:
    marked = {**(metadata or {}), KEY: tier}
    if default_factory is not dataclasses.MISSING:
        return dataclasses.field(default_factory=default_factory, metadata=marked)
    return dataclasses.field(default=default, metadata=marked)


def live(default: Any = dataclasses.MISSING, *, default_factory: Any = dataclasses.MISSING,
         metadata: dict | None = None) -> Any:
    """A field read by reference (`self.config.<field>` inside forward): a new value is swapped in at the next step
    boundary, the next step sees it, nothing restarts. The component's `reconfigure(old, new, changed)` runs then,
    when it defines one (to rebuild what it derived from the field)."""
    return _field("live", default, default_factory, metadata)


def restart(default: Any = dataclasses.MISSING, *, default_factory: Any = dataclasses.MISSING,
            metadata: dict | None = None) -> Any:
    """A field used to open something in activate(): a new value restarts this component alone (deactivate(), the
    new Config, activate()) under its own group's lock; no other group waits. The default for an unmarked field."""
    return _field("restart", default, default_factory, metadata)


def fixed(default: Any = dataclasses.MISSING, *, default_factory: Any = dataclasses.MISSING,
          metadata: dict | None = None) -> Any:
    """A field that is what the component IS (which device, which robot): settable until the first activate(),
    refused after it. Changing it is a new node: `deployment.live.replace(old, Cls(config=...))`."""
    return _field("fixed", default, default_factory, metadata)


def tier_of(field: dataclasses.Field) -> str:
    tier = field.metadata.get(KEY, DEFAULT)
    if tier not in TIERS:
        raise ValueError(f"Config field {field.name!r}: metadata {KEY}={tier!r} is not a tier. Fix: one of "
                         f"{', '.join(TIERS)} (like_keras.config.live / restart / fixed)")
    return tier


def tiers(config_class: type) -> dict[str, str]:
    """Each field's tier, in field order: what `describe()` shows as a component's `config_apply`."""
    return {field.name: tier_of(field) for field in dataclasses.fields(config_class)}


def marked(config_class: type) -> bool:
    """Whether the Config marks any field. WHY asked: an unmarked component's datasheet (and hash) stays as before."""
    return any(KEY in field.metadata for field in dataclasses.fields(config_class))


def type_problem(config_class: type, name: str, value: Any) -> str | None:
    """Why `value` cannot be field `name` by its annotation, or None. Only plain classes are checked (float takes an
    int); a generic, a union or an annotation that does not resolve is left to the Config's own __post_init__."""
    try:
        want = typing.get_type_hints(config_class).get(name)
    except Exception:  # noqa: BLE001  (a forward reference that does not resolve here: not checked)
        return None
    if not isinstance(want, type) or typing.get_origin(want) is not None or want is object:
        return None
    if isinstance(value, want) or (want is float and isinstance(value, int) and not isinstance(value, bool)):
        return None
    return f"{value!r} is a {type(value).__name__}; {config_class.__qualname__}.{name} is a {want.__name__}"


@dataclasses.dataclass(frozen=True)
class ConfigRow:
    """One field of a change: `outcome` is applied, restarted (applied by restarting the component), refused (the
    last good value stays) or unchanged (the value it already had); `reason` says why when refused."""

    field: str
    outcome: str
    reason: str = ""


@dataclasses.dataclass(frozen=True)
class ConfigUpdate:
    """What `set_config` did to one component (CONTRACT §15 A80).

    `rows` follow the request's order. `config` is the Config in effect when the call returned: after a refusal the
    last good one (an Envoy NACK). `generation` counts the changes applied to this component (0: never changed).
    `landed` is True when the change was applied by the time the call returned; False for a dry run, or when asked
    from inside a step or a `with deployment.live:` batch, where it lands right after that step or batch and the rows
    are what validation predicts (a restart whose activate() then raises is logged as refused)."""

    path: str
    rows: tuple[ConfigRow, ...]
    config: Any
    generation: int
    dry_run: bool = False
    landed: bool = False

    @property
    def ok(self) -> bool:
        """No field was refused."""
        return all(row.outcome != "refused" for row in self.rows)

    def __str__(self) -> str:
        fields = ", ".join(f"{row.field} {row.outcome}" + (f" ({row.reason})" if row.reason else "")
                           for row in self.rows)
        return f"{self.path} config generation {self.generation}{' (dry run)' if self.dry_run else ''}: {fields}"
