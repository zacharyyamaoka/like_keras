"""A plain dataclass a JSON-text port carries (tests/test_native_json.py, CONTRACT §15 A69): no catalogue type, no
wire layout; its name `python:native_json_parts.Status` is what the C++ box's Tag says."""

from __future__ import annotations

import dataclasses


@dataclasses.dataclass(frozen=True)
class Status:
    mode: str
    plans: int
    length: int
