"""``RungOutcome``: the hold rung through a HardwareInterface, judged on the joint encoder (degrees: a person reads them)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RungOutcome:
    """``track_p95_deg``: the 95th percentile of |encoder - reference| over every move cycle. ``hold_errors_deg``: per hold,
    the largest |encoder - pose| over its last ``steady_s``. ``passed``: both under their gates (``track_gate_deg``,
    ``hold_gate_deg``). ``feedforward``: whether the moves and holds sent their feed-forward (False is the mutant)."""

    moves: int
    track_p95_deg: float
    hold_errors_deg: tuple[float, ...]
    track_gate_deg: float
    hold_gate_deg: float
    feedforward: bool
    cycles: int
    passed: bool
