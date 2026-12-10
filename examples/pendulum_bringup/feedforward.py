"""``PendulumFeedforward``: the pendulum's feed-forward torque ff(q, qd, qdd) -> tau, a pure function in the homed frame.

robot_controllers' controllers take any such function. WHY one built from ``PendulumTwinValues`` and not robot_controllers'
own ``bench.pendulum.pendulum_feedforward``: that one is frozen on its 2026-11-19 identification (gravity 4.11 N.m, bottom
at 0.253 rad in the board's frame), while this bring-up's model is the calibrated one of record, in the frame homing just
defined (the bottom reads 0). Calibrating feeds this; homing gives its frame.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from pendulum_bringup.twin_values import PendulumTwinValues

TERMS = ("gravity", "rigid_body_coulomb")


@dataclass(frozen=True)
class PendulumFeedforward:
    """``gravity``: G sin(q - bottom). ``rigid_body_coulomb``: plus J qdd + b qd + Fc tanh(qd / band)."""

    gravity_nm: float
    inertia_kg_m2: float
    damping_nm_s_rad: float
    coulomb_nm: float
    terms: str = "gravity"
    bottom_rad: float = 0.0
    band_rad_s: float = 0.05  # robot_controllers' PendulumModel.band_rad_s

    def __post_init__(self) -> None:
        if self.terms not in TERMS:
            raise ValueError(f"terms must be one of {TERMS}, got {self.terms!r}")

    @classmethod
    def of(cls, values: PendulumTwinValues, terms: str = "gravity") -> PendulumFeedforward:
        return cls(values.gravity_nm, values.inertia_kg_m2, values.damping_nm_s_rad, values.coulomb_nm, terms)

    def __call__(self, q: Any, qd: Any, qdd: Any) -> np.ndarray:
        q = np.asarray(q, dtype=np.float64)
        tau = self.gravity_nm * np.sin(q - self.bottom_rad)
        if self.terms == "gravity":
            return tau
        qd = np.asarray(qd, dtype=np.float64)
        return (tau + self.inertia_kg_m2 * np.asarray(qdd, dtype=np.float64) + self.damping_nm_s_rad * qd
                + self.coulomb_nm * np.tanh(qd / self.band_rad_s))
