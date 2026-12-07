"""like_keras's own facility types (CONTRACT §15 A61): the header, log line, health record and metrics every
component sends, for a deployment whose catalogues supply no `std/*`.

WHY copies: the facility types live in robot_msgs (CONTRACT §2.3), and a model of another domain must log and report
health without it. They are used only when no registered catalogue has the name, so with robot_msgs installed its
classes are the ones on every port. The field names, order and kinds are robot_msgs', so the schema hashes are equal
and either side reads the other's frames; tests/test_catalogue.py checks that against robot_msgs itself. They go
away when the facility types move to a domain-free base package both sit on.

Imported only through `like_keras.catalogue.FALLBACK` (it brings numpy).
"""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping

import numpy as np

from like_keras.catalogue import FALLBACK


@FALLBACK.message("std/Header")
@dataclasses.dataclass(frozen=True)
class Header:
    stamp: float = 0.0  # seconds since the Unix epoch, or logical seconds under lockstep
    frame_id: str = ""
    meta: Mapping[str, str] = dataclasses.field(default_factory=dict)


@FALLBACK.message("std/LogRecord")
@dataclasses.dataclass(frozen=True, kw_only=True)
class LogRecord:
    header: Header
    path: str  # the component that logged, dotted
    tick: int  # its step count when it logged
    level: int  # the stdlib logging number
    message: str

    # a coded event rides in header.meta (robot_msgs' LogRecord.code / .args): properties, never fields (the layout)
    @property
    def code(self) -> str:
        return self.header.meta.get("event.code", "")

    @property
    def args(self) -> dict[str, str]:
        return {key[10:]: value for key, value in self.header.meta.items() if key.startswith("event.arg.")}


@FALLBACK.message("std/DiagnosticRecord")
@dataclasses.dataclass(frozen=True, kw_only=True)
class DiagnosticRecord:
    header: Header
    path: str
    level: str = "unknown"  # unknown, ok, warn, error
    code: str = ""
    message: str = ""
    mode: str = "initialization"
    expected_period_s: float = 1.0
    uptime_s: float = 0.0
    stale_inputs: tuple[str, ...] = ()


@FALLBACK.message("std/Metrics")
@dataclasses.dataclass(frozen=True, kw_only=True, eq=False)
class Metrics:
    header: Header
    path: str
    names: tuple[str, ...]
    values: np.ndarray  # float64, one per name; NaN is "not measured this period"

    def __post_init__(self) -> None:
        values = np.array(self.values, dtype=np.float64)
        values.flags.writeable = False
        object.__setattr__(self, "names", tuple(self.names))
        object.__setattr__(self, "values", values)

    def __eq__(self, other: object) -> bool:
        if type(other) is not type(self):
            return NotImplemented
        return (self.header, self.path, self.names) == (other.header, other.path, other.names) and np.array_equal(
            self.values, other.values, equal_nan=True
        )

    __hash__ = None


TYPES: dict[str, type] = {cls.type_name: cls for cls in (Header, LogRecord, DiagnosticRecord, Metrics)}
