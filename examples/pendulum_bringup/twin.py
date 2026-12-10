"""The two twins of the bring-up, each behind a robot_msgs ``HardwareInterface`` on the same ``JointTable``:

    hw = open_interface(plain_backend(values, bottom_rad, start_rad))                       # sim2real's analytical pendulum
    part, model = firmware_twin_part(values, bottom_rad, start_rad)                         # driver_moteus' firmware twin
    hw = open_interface(PartComponentBackend(part, key=KEY))                                # ... served by a like_keras part component

``bottom_rad`` is the plant's HIDDEN bottom: the skill never sees it. ``start_rad`` is where the joint starts, in the plant's
frame. The switch between the two paths is the backend, one word; everything above (``bringup.home``, ``bringup.track_and_hold``)
runs unchanged on either.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from types import SimpleNamespace
from typing import Any

from driver_moteus import MoteusConfig, MoteusPidConfig
from driver_moteus.part import MoteusServoPart
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import HardwareInterface, JointTable, Servo, ServoCommand, ServoState
from robot_msgs.robot import RobotConfig
from sim2real.hardware.simple import AnalyticalBackend, AnalyticalConfig

from pendulum_bringup.twin_values import PendulumTwinValues

JOINT = "hinge"
TABLE = JointTable(bus="can", joints={JOINT: Servo(can_id=11)})
KEY = TABLE.key(JOINT)  # "can#11"
ROBOT_CONFIG = RobotConfig.for_hardware("pendulum_can11", TABLE)
# The board's torque per amp on the twin's default motor (max_effort = max_current x Kt / ratio: 4.0 A reads 2.928 N.m).
TWIN_NM_PER_A = 2.9278763494342943 / 4.0


def open_interface(backend: Any) -> HardwareInterface:
    """A HardwareInterface on the pendulum's table in front of ``backend``."""
    return HardwareInterface(TABLE, backend=backend)


# ---------------------------------------------------------------------------------------------------- the firmware twin


def firmware_twin_part(values: PendulumTwinValues, bottom_rad: float, start_rad: float, *,
                       part_class: type = MoteusServoPart, **part_options: Any) -> tuple[Any, TwinTruth]:
    """driver_moteus' ``MoteusServoPart`` on its firmware-twin backend (the board's own position loop) over robot_models'
    rigid pendulum, and the twin's truth (for a test to read; the adapter never does). Never the real-board backend:
    nothing here opens a device."""
    model = RigidJointModel(inertia_kg_m2=values.inertia_kg_m2, damping_nm_s_rad=values.damping_nm_s_rad,
                            coulomb_nm=values.coulomb_nm, gravity_nm=values.gravity_nm, gravity_bottom_rad=bottom_rad,
                            position_rad=start_rad)
    config = MoteusConfig(max_current_a=values.cap_nm / TWIN_NM_PER_A,
                          pid=MoteusPidConfig(kp=values.kp_nm_rev, ki=0.0, kd=values.kd_nm_s_rev, ilimit=0.0))
    part = part_class(JOINT, config, can_id=11, period_s=values.period_s, model=model, **part_options)
    return part, TwinTruth(part)


class TwinTruth:
    """The firmware twin's model as it is now: ``snapshot()`` (position, velocity). WHY not the model handed in: the twin
    forks its state on every call (driver_moteus firmware_twin: a state is a value, its model copied before it changes),
    so the model it pushes on now is ``part.twin.model``, never the one it was built with."""

    def __init__(self, part: Any) -> None:
        self.part = part

    def snapshot(self) -> Any:
        return self.part.twin.model.snapshot()


# ---------------------------------------------------------------------------------------------------- the plain twin


def plain_backend(values: PendulumTwinValues, bottom_rad: float, start_rad: float) -> EncoderDefines:
    """sim2real's analytical pendulum (closed form, RK4, the board as an ideal PD) with the same values, plus the encoder
    define every real board and sim2real's MuJoCo backend honour."""
    config = AnalyticalConfig(period_s=values.period_s, initial_rad=start_rad, cap_nm=values.cap_nm,
                              pid=SimpleNamespace(kp=values.kp_nm_rev, kd=values.kd_nm_s_rev))
    plant = {"gravity_nm": values.gravity_nm, "bottom_rad": bottom_rad, "inertia_kg_m2": values.inertia_kg_m2,
             "damping_nm_s_rad": values.damping_nm_s_rad, "coulomb_nm": values.coulomb_nm,
             "kp_nm_rad": values.stiffness_nm_rad, "kd_nm_s_rad": values.damping_gain_nm_s_rad}
    return EncoderDefines(AnalyticalBackend(config, KEY, JOINT, plant))


class EncoderDefines:
    """A backend's encoder made definable: a define shifts what the servo reads (and where a command points) so the
    current position reads the defined value; the plant does not move.

    WHY here: sim2real's ``AnalyticalBackend.write`` takes ``defines`` and drops them (simple.py), while a real board and
    sim2real's MuJoCo backend shift the encoder (mujoco.py ``_encoder_shift``). Without it the plain twin's frame would
    never move, and the bring-up after homing would run in another frame than the component path's."""

    def __init__(self, inner: Any) -> None:
        self.inner, self.shift_rad, self._raw = inner, 0.0, None
        self.simulated, self.period_s = inner.simulated, inner.period_s

    def read(self) -> ServoState:
        state = self.inner.read()
        self._raw = float(state.position[0])
        return state.replace(position=state.position + self.shift_rad)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> Any:
        if defines:
            [(key, value)] = defines.items()
            if key != self.inner.key or not math.isfinite(float(value)) or self._raw is None:
                raise ValueError(f"a define names this servo ({self.inner.key!r}) after a read, got {dict(defines)}")
            self.shift_rad = float(value) - self._raw
        if command.position is not None:
            command = command.replace(position=command.position - self.shift_rad)
        return self.inner.write(command, None)

    def close(self) -> None:
        self.inner.close()
