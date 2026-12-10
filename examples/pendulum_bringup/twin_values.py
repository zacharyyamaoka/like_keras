"""``PendulumTwinValues``: the CAN 11 pendulum's numbers, as both twins of this example run them (SI)."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class PendulumTwinValues:
    """One set of numbers for both plants, so the two paths differ only in their code, never in their values.

    - The joint (bam_ws origin/main 9a1e6694c, ``bam_robot_descriptions.pendulum_twin_of_record``: the twin of record's
      fitted overlay on the parts-derived description): gravity torque amplitude, Coulomb (frictionloss), viscous
      damping and output inertia (the scene's armature).
    - The board: a 4.0 N.m torque cap (CAN 11's board cap, 2026-12-10) and the hold gains of robot_controllers v0.1
      (``bench.pendulum.HOLD_STIFFNESS_NM_RAD`` / ``HOLD_DAMPING_NM_S_RAD``: 2 x Coulomb over the 0.1 deg gate, damping
      critical on the axis). WHY these are the twin board's own gains and not sent as a scale of CAN 11's flashed 400
      N.m/rev: moteus takes per-command gains only as kp/kd scales of the configured ones, and driver_moteus clamps a
      scale to [0, 1], so a stiffness above the configured gain can never reach the board. See README "Left".
    - No integrator anywhere (Milestone 2: PD + feed-forward only, ki = 0).
    - ``period_s``: one host cycle (CAN 11's 100 Hz loop).
    """

    gravity_nm: float = 4.66
    coulomb_nm: float = 0.8331
    damping_nm_s_rad: float = 0.15
    inertia_kg_m2: float = 0.060962821876382745
    cap_nm: float = 4.0
    stiffness_nm_rad: float = 700.0
    damping_gain_nm_s_rad: float = 17.2
    period_s: float = 0.01

    @property
    def kp_nm_rev(self) -> float:
        """The board's position gain in moteus units (N.m per output rev)."""
        return self.stiffness_nm_rad * 2.0 * math.pi

    @property
    def kd_nm_s_rev(self) -> float:
        return self.damping_gain_nm_s_rad * 2.0 * math.pi
