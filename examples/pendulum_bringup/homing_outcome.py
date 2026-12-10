"""``HomingOutcome``: what one homing run found (SI; the summary prints degrees)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class HomingOutcome:
    """``zero_rad``: where the bottom read BEFORE the define (the plant's frame), None when not homed. ``cycles``: host
    cycles the run took; ``duration_s`` = cycles x period (the twin's time)."""

    homed: bool
    zero_rad: float | None
    status: str
    detail: str
    cycles: int
    duration_s: float
