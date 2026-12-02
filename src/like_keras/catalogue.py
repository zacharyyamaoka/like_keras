"""Message catalogues (CONTRACT §15 A61): where like_keras finds the types its ports carry.

like_keras names no domain. A catalogue is one package's set of message types, each under a registry name
(`control/ServoState`, `flow/Bale`); a port type is a class or such a name, and the wire, the recorder and the
facilities ask here for the class behind it. robot_msgs is the first catalogue, not the only one.

    from like_keras.catalogue import Catalogue, register

    flow = register(Catalogue("flow_msgs", version="0.1"))

    @flow.message("flow/Bale")
    @dataclasses.dataclass(frozen=True)
    class Bale:
        mass_kg: float
        material: str

A catalogue is found in one of three ways:
- `register(catalogue)`, as above (plain frozen dataclasses, no base class, no dependency);
- an installed package's entry point in the group `like_keras.catalogues`. What it names is a Catalogue, a spec, or a
  function returning either. A spec is a plain dict, so the package never imports like_keras:
      {"name": "robot_msgs", "version": "0.12.0", "types": callable -> {registry name: class},
       "base": the class every message subclasses (or "owns": callable(class) -> bool),
       "to_dict": callable(message) -> dict with "_type", "from_dict": callable(dict) -> message,
       "adopt": callable(numpy array) -> the array the package keeps without a copy,
       "int64_arrays": [(registry name, field), ...]}       # every key but name and types is optional
- robot_msgs, when it is importable and no catalogue of that name was found above (the built-in adapter below).

The facility types (`std/Header`, `std/LogRecord`, `std/DiagnosticRecord`, `std/Metrics`) come from whichever
catalogue supplies those names; with none installed, from like_keras's own copies (`like_keras._std`, the same
wire layout). Two catalogues claiming one registry name are refused, naming both.

Importing this module loads the standard library only; a catalogue's package loads when a name is first looked up.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Callable, Iterable, Mapping
from typing import Any

GROUP = "like_keras.catalogues"
STD = ("std/Header", "std/LogRecord", "std/DiagnosticRecord", "std/Metrics")  # the facility types


def _same(value):
    return value


class Catalogue:
    """One package's message types by registry name, and how its messages are told apart, written as JSON and
    handed received arrays. Every argument but `name` is optional: a bare Catalogue takes plain dataclasses."""

    def __init__(
        self,
        name: str,
        version: str = "0",
        *,
        types: Callable[[], Mapping[str, type]] | None = None,
        owns: Callable[[type], bool] | None = None,
        to_dict: Callable[[Any], dict] | None = None,
        from_dict: Callable[[dict], Any] | None = None,
        adopt: Callable[[Any], Any] = _same,
        int64_arrays: Iterable[tuple[str, str]] = (),
    ) -> None:
        self.name, self.version = name, str(version)
        self._declared: dict[str, type] = {}
        self._types, self._owns, self._to_dict, self._from_dict = types, owns, to_dict, from_dict
        self.adopt = adopt
        # WHY a table: a field annotated as a plain array that the type keeps as int64 would go on the wire as
        # float64 from the annotation alone (docs/friction/contract-002.md, item 5).
        self.int64_arrays = frozenset(tuple(pair) for pair in int64_arrays)

    @classmethod
    def of(cls, spec, name: str | None = None) -> Catalogue:
        """A Catalogue from what an entry point names: a Catalogue, a spec dict, or a function returning either."""
        if callable(spec) and not isinstance(spec, Catalogue):
            spec = spec()
        if isinstance(spec, Catalogue):
            return spec
        if not isinstance(spec, Mapping) or "types" not in spec:
            raise TypeError(f"catalogue {name or '?'}: an entry point in {GROUP!r} names a Catalogue, a spec dict "
                            f"with 'types', or a function returning one; got {type(spec).__name__}")
        base = spec.get("base")
        owns = spec.get("owns") or (base and (lambda kind: isinstance(kind, type) and issubclass(kind, base)))
        return cls(spec.get("name") or name, spec.get("version", "0"), types=spec["types"], owns=owns or None,
                   to_dict=spec.get("to_dict"), from_dict=spec.get("from_dict"), adopt=spec.get("adopt") or _same,
                   int64_arrays=spec.get("int64_arrays", ()))

    def message(self, type_name: str) -> Callable[[type], type]:
        """Declare a dataclass as this catalogue's message `type_name` (`<domain>/<Name>`); the class is returned
        with `type_name` set on it, as every message class carries."""

        def declare(cls: type) -> type:
            if not dataclasses.is_dataclass(cls):
                raise TypeError(f"{type_name}: {cls.__qualname__} is not a dataclass. Fix: put @dataclass(frozen=True) "
                                "under @catalogue.message(...)")
            cls.type_name = type_name
            self._declared[type_name] = cls
            _changed()
            return cls

        return declare

    def types(self) -> Mapping[str, type]:
        """Registry name -> class, for every type of this catalogue."""
        return {**self._types(), **self._declared} if self._types else self._declared

    def owns(self, kind: type) -> bool:
        if self._owns is not None and self._owns(kind):
            return True
        name = getattr(kind, "type_name", None)
        return isinstance(name, str) and (self._declared.get(name) is kind or self._owns is None and
                                          self._types is not None and self._types().get(name) is kind)

    def to_dict(self, value) -> dict:
        """The message as JSON-ready data with its registry name under "_type" (a JSON child on the wire, A51)."""
        if self._to_dict is not None:
            return self._to_dict(value)
        return {"_type": type(value).type_name,
                **{field.name: _plain(getattr(value, field.name)) for field in dataclasses.fields(value)}}

    def from_dict(self, data: dict):
        if self._from_dict is not None:
            return self._from_dict(data)
        cls = self.types()[data["_type"]]
        return cls(**{name: _unplain(value) for name, value in data.items() if name != "_type"})

    def __repr__(self) -> str:
        return f"Catalogue({self.name!r}, version={self.version!r})"


def _plain(value):
    if is_message(value):
        return to_dict(value)
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_plain(item) for item in value]
    return value.tolist() if hasattr(value, "tolist") else value  # a numpy array as nested lists


def _unplain(value):
    if isinstance(value, Mapping):
        return from_dict(value) if "_type" in value else {key: _unplain(item) for key, item in value.items()}
    return tuple(_unplain(item) for item in value) if isinstance(value, list) else value


# ---------------------------------------------------------------- the registered catalogues

_catalogues: dict[str, Catalogue] = {}
_discovered = False
_found: dict[str, type] = {}  # registry name -> class, once looked up (cleared when a catalogue or a type is added)
_owners: dict[type, Catalogue] = {}
unloaded: dict[str, str] = {}  # an installed catalogue (its entry point's name) that did not import here -> why


def _changed(discovered: bool | None = None) -> None:
    """Forget what was looked up; `discovered=False` also looks for installed catalogues again (the tests)."""
    global _discovered
    _found.clear()
    _owners.clear()
    if discovered is not None:
        _discovered = discovered
        if not discovered:
            unloaded.clear()


def register(catalogue: Catalogue) -> Catalogue:
    """Add `catalogue` (one of the same name is replaced: a module imported twice registers twice). Returned, so
    `flow = register(Catalogue("flow_msgs"))` reads in one line."""
    _catalogues[catalogue.name] = catalogue
    _changed()
    return catalogue


def _robot_msgs() -> Catalogue | None:
    """The built-in adapter: robot_msgs as a catalogue when it is importable and declared no entry point."""
    try:
        import robot_msgs
    except ImportError:
        return None
    return Catalogue(
        "robot_msgs",
        robot_msgs.__version__,
        types=robot_msgs.message_types,
        owns=lambda kind: isinstance(kind, type) and issubclass(kind, robot_msgs.Msg),
        to_dict=lambda value: value.to_dict(),
        from_dict=robot_msgs.from_dict,
        adopt=robot_msgs.adopt,
        # WHY: robot_msgs annotates ServoState.fault as a plain Array and coerces it to int64 in __post_init__.
        int64_arrays=[("control/ServoState", "fault")],
    )


def _discover() -> None:
    global _discovered
    if _discovered:
        return
    _discovered = True
    import importlib.metadata

    for point in importlib.metadata.entry_points(group=GROUP):
        if point.name in _catalogues:  # one registered by hand wins over an installed one of the same name
            continue
        try:
            _catalogues[point.name] = Catalogue.of(point.load(), point.name)
        except ImportError as error:
            # WHY skipped, not raised: an installed catalogue whose package does not import here (a broken or
            # half-removed install) must not stop a System that never names one of its types; a lookup of a name
            # nobody has then says which catalogues did not load (`unloaded`)
            unloaded[point.name] = f"{type(error).__name__}: {error}"
    if "robot_msgs" not in _catalogues:
        robot = _robot_msgs()
        if robot is not None:
            _catalogues["robot_msgs"] = robot
    _changed()


def _facility_types() -> Mapping[str, type]:
    from like_keras import _std

    return _std.TYPES


# like_keras's own facility types: used only for a `std/*` name no registered catalogue supplies.
FALLBACK = Catalogue("like_keras", "0", types=_facility_types)


def catalogues() -> dict[str, Catalogue]:
    """Every catalogue found, by name (like_keras's own facility fallback is `FALLBACK`, not listed)."""
    _discover()
    return dict(_catalogues)


def lookup(name: str) -> type:
    """The class behind a registry name. KeyError when no catalogue has it; LookupError naming both when two do."""
    found = _found.get(name)
    if found is not None:
        return found
    _discover()
    hits = [(catalogue, catalogue.types().get(name)) for catalogue in _catalogues.values()]
    hits = [(catalogue, cls) for catalogue, cls in hits if cls is not None]
    if len({id(cls) for _, cls in hits}) > 1:
        owners = " and ".join(catalogue.name for catalogue, _ in hits)
        raise LookupError(f"{name} is claimed by two catalogues, {owners}. Fix: rename the type in one of them; "
                          "a registry name means one class")
    if not hits and name in STD:
        hits = [(FALLBACK, FALLBACK.types()[name])]
    if not hits:
        if unloaded:  # the name may belong to a catalogue that is installed and did not import
            failed = "; ".join(f"{catalogue} ({why})" for catalogue, why in unloaded.items())
            raise KeyError(f"{name} (installed catalogues that did not load here: {failed})")
        raise KeyError(name)
    _found[name] = hits[0][1]
    return hits[0][1]


def message_types() -> dict[str, type]:
    """Registry name -> class over every catalogue (like_keras's own `std/*` only where no catalogue has the name)."""
    _discover()
    merged: dict[str, type] = {}
    for catalogue in _catalogues.values():
        for name, cls in catalogue.types().items():
            if merged.setdefault(name, cls) is not cls:
                lookup(name)  # raises, naming both
    for name in STD:
        if name not in merged:
            merged[name] = FALLBACK.types()[name]
    return merged


def owner(kind: type) -> Catalogue | None:
    """The catalogue a message class belongs to; None for anything that is not a message class."""
    try:
        found = _owners.get(kind)
    except TypeError:  # unhashable: not a class
        return None
    if found is not None:
        return found
    if not isinstance(kind, type):
        return None
    _discover()
    for catalogue in _catalogues.values():
        if catalogue.owns(kind):
            _owners[kind] = catalogue
            return catalogue
    if getattr(kind, "__module__", "") == "like_keras._std" and FALLBACK.owns(kind):
        _owners[kind] = FALLBACK
        return FALLBACK
    return None


def is_message(kind) -> bool:
    """True for a message class of some catalogue, or an instance of one."""
    return owner(kind if isinstance(kind, type) else type(kind)) is not None


def to_dict(value) -> dict:
    return _owner_of(type(value)).to_dict(value)


def from_dict(data: Mapping):
    return _owner_of(lookup(data["_type"])).from_dict(data)


def adopter(kind: type) -> Callable[[Any], Any]:
    """How a received numpy array is handed to `kind`'s catalogue (robot_msgs keeps an adopted array without a copy)."""
    found = owner(kind)
    return found.adopt if found is not None else _same


def int64_array(kind: type, field: str) -> bool:
    found = owner(kind)
    return found is not None and (kind.type_name, field) in found.int64_arrays


def _owner_of(kind: type) -> Catalogue:
    found = owner(kind)
    if found is None:
        raise TypeError(f"{kind.__qualname__} is not a message of any registered catalogue ({', '.join(_catalogues)})")
    return found
