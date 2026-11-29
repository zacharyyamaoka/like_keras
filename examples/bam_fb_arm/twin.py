"""bam_fb_v2 in MuJoCo behind a robot_msgs HardwareInterface: the description, this copy's RobotConfig, and a
multi-joint BackendConfig, so the example opens the servos exactly as the rig code does:

    hw = HardwareInterface.from_robot_description(DESCRIPTION, BamFBMujocoConfig(), parameters=TwinParameters(...))

What is real and what is a stand-in here:

- REAL: the MJCF is the bam_fb_v2 cad2robot bundle (cad-exporter 09374d7, the one sim2real's full-arm homing plant
  loads; sim2real.sim.homing.fullarm_home.V2_REF), with its five-bar loop constraint and hard-stop contact pairs. The
  joint names, CAN ids and the board gains of record are sim2real.sim.homing.fullarm_plant's (copied below, cited).
  READY is the description's named pose (sim2real.named_poses "ready_to_pick"). The command semantics (stop / brake /
  position, the cap) are sim2real.hardware.commands'. `HardwareInterface`, `RobotConfig`, `JointTable`, `Servo`,
  `ServoState`, `GroundTruth` are robot_msgs'.
- STAND-IN: `BamFBMujocoConfig` itself. sim2real's MujocoConfig / MjcfConfig drive one joint (the rack twin's hinge;
  both refuse a 7-joint RobotConfig), and fullarm_plant's FullArmHomingPlant is a homing bench, not a BackendConfig.
  WHY not imported from sim2real: this lane may not edit sim2real; the gap belongs there (a multi-joint MjcfConfig).
  The board is a host PD per joint at 1 kHz plus the model's gravity/Coriolis feed-forward solved through the loop
  constraint (`_gravity_feedforward`; the rig's fitted gravity comp plays that part on the real arm), capped at the board's torque.
- STAND-IN: `BamFBDescription`. robot_msgs has no description type; bam_robot_descriptions (bam_ws) builds URDFs, not
  this bundle. It carries what `build` reads: the name, the joints, the MJCF, and the copy's `robot_config()`.

`TwinParameters.j2_damping_nm_s` is the one value calibrate() fits (viscous damping at the J2 output, N.m.s/rad); None
is the description's own (the MJCF's dof_damping).

SIM ONLY: nothing in this module opens a device. There is no real BackendConfig here at all.
"""

from __future__ import annotations

import math
import os
import subprocess
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from robot_msgs.control import BackendUnavailable, GroundTruth, JointTable, Servo, ServoCommand, ServoState
from robot_msgs.robot import RobotConfig
from robot_msgs.std import Header

TAU = 2.0 * math.pi

# The bam_fb_v2 joints (sim2real.sim.homing.fullarm_plant JOINTS / CAN): J1, J2, C1 the five-bar's drives, W1-W3 the
# wrist, the claw. CAN ids 11-17 as on the rack; here they only name servo keys on the "twin" bus.
J1, J2, C1 = "revolute_3", "revolute_6", "revolute_7"
W1, W2, W3 = "revolute_11", "revolute_14", "revolute_17"
CLAW = "revolute_5"
JOINTS = (J1, J2, C1, W1, W2, W3, CLAW)
CAN = {J1: 11, J2: 12, C1: 13, W1: 14, W2: 15, W3: 16, CLAW: 17}

# The boards of record, as N.m/rad and N.m.s/rad at the output (fullarm_plant / mujoco_plant REAL_BOARD_RECORD, moteus
# per output rev / 2 pi): J1 / C1 kp 200 kd 4, J2 kp 144 kd 8; the wrist 75 / 0.75 (WRIST_GAINS_NOW); the claw 6 / 0.05
# (CLAW_KP_NM_PER_RAD). Caps: BOARD_MAX_NM (five-bar 12, wrist 1.02, claw 0.5).
KP = {J1: 200 / TAU, J2: 144 / TAU, C1: 200 / TAU, W1: 75 / TAU, W2: 75 / TAU, W3: 75 / TAU, CLAW: 6.0}
KD = {J1: 4 / TAU, J2: 8 / TAU, C1: 4 / TAU, W1: 0.75 / TAU, W2: 0.75 / TAU, W3: 0.75 / TAU, CLAW: 0.05}
CAP_NM = {J1: 12.0, J2: 12.0, C1: 12.0, W1: 1.02, W2: 1.02, W3: 1.02, CLAW: 0.5}
BRAKE_NM_S = 0.64**2 / 0.0871  # a shorted 60ASM400 + 10:1 (fullarm_home.FIVEBAR_BRAKE_NM_S); used for every joint here

# The claw (MJCF range 0 .. 1.3455 rad). ASSUMPTION: open / closed as fractions of that range; no board record names them.
CLAW_OPEN = 0.9
CLAW_CLOSED = 0.05

BUNDLE_REF = "09374d7"  # sim2real.sim.homing.fullarm_home.V2_REF: cad-exporter's bam_fb_v2 fixture, stops.json all-pass
BUNDLE_SUBDIR = "fixtures/cad2robot/bam_fb_v2"
BUNDLE_CACHE = Path(os.environ.get("CAD2ROBOT_BUNDLE_CACHE", Path.home() / ".cache" / "cad2robot-build" / "bundles"))
CAD_EXPORTER = Path(os.environ.get("SIM2REAL_CAD_EXPORTER", "/home/bam/cad-exporter"))


def bundle_root(build: bool = True) -> Path | None:
    """The bam_fb_v2 bundle in the shared cache (sim2real's and bam_ws's), git-archived from the cad-exporter clone once
    when `build` and the clone has the ref (as fullarm_home.v2_root does); None when neither is here."""
    root = BUNDLE_CACHE / BUNDLE_REF / BUNDLE_SUBDIR
    if (root / "mjcf" / "scene.xml").is_file():
        return root
    if not build or not (CAD_EXPORTER / ".git").exists():
        return None
    target = BUNDLE_CACHE / BUNDLE_REF
    target.mkdir(parents=True, exist_ok=True)
    archive = subprocess.run(["git", "-C", str(CAD_EXPORTER), "archive", BUNDLE_REF, BUNDLE_SUBDIR], check=True,
                             capture_output=True)
    subprocess.run(["tar", "-x", "-C", str(target)], input=archive.stdout, check=True)
    return root if (root / "mjcf" / "scene.xml").is_file() else None


def ready() -> tuple[float, ...]:
    """READY for every joint: the description's named pose "ready_to_pick" (the arm's six), the claw open."""
    from sim2real.named_poses import named_pose

    pose = named_pose("ready_to_pick")
    by_name = dict(zip(pose.joint_names, (float(x) for x in pose.positions)))
    return tuple(by_name.get(joint, CLAW_OPEN) for joint in JOINTS)


@dataclass(frozen=True)
class TwinParameters:
    """A twin's values on top of the description's (None = the description's own)."""

    j2_damping_nm_s: float | None = None


@dataclass(frozen=True)
class BamFBDescription:
    """STAND-IN for the bam_fb_v2 robot description (module docstring): name, joints, MJCF, this copy's config."""

    name: str = "bam_fb_v2"
    joints: tuple[str, ...] = JOINTS

    @property
    def mjcf(self) -> Path:
        root = bundle_root()
        if root is None:
            raise BackendUnavailable(f"the {self.name} cad2robot bundle ({BUNDLE_REF}) is not in {BUNDLE_CACHE} and "
                                     f"{CAD_EXPORTER} cannot archive it")
        return root / "mjcf" / "scene.xml"

    def robot_config(self) -> RobotConfig:
        """The twin copy: every servo on the "twin" bus at its rack CAN id, sign +1, offset 0 (a twin is its own zero)."""
        table = JointTable(joints={joint: Servo(can_id=CAN[joint]) for joint in self.joints}, bus="twin")
        return RobotConfig.for_hardware(f"{self.name}_twin", table)


DESCRIPTION = BamFBDescription()


@dataclass(frozen=True)
class BamFBMujocoConfig:
    """How a MuJoCo run of bam_fb_v2 happens (a robot_msgs BackendConfig): each write steps `period_s` of plant time,
    the board PD re-evaluated every physics step. `initial` None = the model's qpos0 (where a run starts)."""

    period_s: float = 0.01  # fullarm_plant.CONTROL_DT
    gravity_feedforward: bool = True
    initial: tuple[float, ...] | None = None

    def build(self, rd: Any, config: RobotConfig, parameters: Any = None) -> BamFBMujocoBackend:
        names = tuple(config.joints.names)
        unknown = sorted(set(names) - set(rd.joints))
        if unknown:
            raise BackendUnavailable(f"BamFBMujocoConfig drives {list(rd.joints)}; {config.name!r} names {unknown}")
        values = parameters if parameters is not None else TwinParameters()
        return BamFBMujocoBackend(rd.mjcf, config.joints, values, self)


class BamFBMujocoBackend:
    """A robot_msgs HardwareBackend: servo-keyed `read()` / `write()`; truth joint-named (simulated)."""

    simulated = True

    def __init__(self, mjcf: Path, table: JointTable, parameters: TwinParameters, config: BamFBMujocoConfig) -> None:
        import mujoco

        self._mj, self.config, self.parameters = mujoco, config, parameters
        self.model = mujoco.MjModel.from_xml_path(str(mjcf))
        self.data = mujoco.MjData(self.model)
        self.joints = tuple(table.names)
        self.keys = tuple(table.key(joint) for joint in self.joints)
        self._qpos = np.array([int(self.model.joint(j).qposadr[0]) for j in self.joints])
        self._dof = np.array([int(self.model.joint(j).dofadr[0]) for j in self.joints])
        if parameters.j2_damping_nm_s is not None and J2 in self.joints:
            self.model.dof_damping[self._dof[self.joints.index(J2)]] = float(parameters.j2_damping_nm_s)
        if config.initial is not None:
            self.data.qpos[self._qpos] = np.asarray(config.initial, dtype=float)
        mujoco.mj_forward(self.model, self.data)
        self._steps = max(1, round(float(config.period_s) / self.model.opt.timestep))
        self.period_s = self._steps * float(self.model.opt.timestep)
        self._kp = np.array([KP[j] for j in self.joints])
        self._kd = np.array([KD[j] for j in self.joints])
        self._cap = np.array([CAP_NM[j] for j in self.joints])
        self._mode = np.zeros(len(self.joints), dtype=int)  # 0 limp (power-on), 1 position, 2 brake
        self._target = np.zeros(len(self.joints))
        self._target_v = np.zeros(len(self.joints))
        self._ff = np.zeros(len(self.joints))
        self._stiff, self._damp, self._limit = self._kp.copy(), self._kd.copy(), self._cap.copy()
        self._tau = np.zeros(len(self.joints))
        self._seq = 0

    def read(self) -> ServoState:
        q = self.data.qpos[self._qpos].copy()
        qd = self.data.qvel[self._dof].copy()
        stamp = float(self.data.time)
        self._seq += 1
        truth = GroundTruth(name=self.joints, position=q.copy(), velocity=qd.copy(), effort=self._tau.copy(),
                            source="mujoco", header=Header(stamp=stamp))
        return ServoState(name=self.keys, position=q, velocity=qd, effort=self._tau.copy(), seq=self._seq,
                          header=Header(stamp=stamp), truth=truth)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        from sim2real.hardware.commands import capped, optional, servo_mode

        index = {key: i for i, key in enumerate(command.name)}
        for i, key in enumerate(self.keys):
            k = index.get(key)
            if k is None:
                continue  # a servo the command does not name keeps its last command (a board holds its mode)
            mode = servo_mode(command, k)
            target = float(command.position[k])
            if mode == "stop" or not math.isfinite(target):
                self._mode[i] = 0
                continue
            if mode == "brake":
                self._mode[i] = 2
                continue
            self._mode[i] = 1
            self._target[i] = target
            self._target_v[i] = optional(command.velocity, k)
            self._ff[i] = optional(command.feedforward_effort, k)
            self._stiff[i] = optional(command.stiffness, k, self._kp[i])
            self._damp[i] = optional(command.damping, k, self._kd[i])
            self._limit[i] = capped(command, float(self._cap[i]), k)
        mj, model, data = self._mj, self.model, self.data
        for _ in range(self._steps):  # WHY per physics step: the board's PD runs far faster than the host's 100 Hz
            q, qd = data.qpos[self._qpos], data.qvel[self._dof]
            pd = self._stiff * (self._target - q) + self._damp * (self._target_v - qd) + self._ff
            if self.config.gravity_feedforward:
                pd = pd + self._gravity_feedforward()
            tau = np.where(self._mode == 1, np.clip(pd, -self._limit, self._limit),
                           np.where(self._mode == 2, -BRAKE_NM_S * qd, 0.0))
            data.qfrc_applied[:] = 0.0
            data.qfrc_applied[self._dof] = tau
            mj.mj_step(model, data)
        self._tau = tau

    def _gravity_feedforward(self) -> np.ndarray:
        """The drive torques that hold the closed five-bar against gravity and Coriolis where it is now. WHY a solve and
        not qfrc_bias on the drives alone: the passive joints' share of the load reaches the drives through the loop's
        constraint force, so bias = S' tau + J' lambda is solved for tau and lambda (least squares)."""
        data, nv = self.data, self.model.nv
        rows = data.efc_type[: data.nefc] == self._mj.mjtConstraint.mjCNSTR_EQUALITY
        jac = data.efc_J[: data.nefc * nv].reshape(data.nefc, nv)[rows]
        drives = len(self._dof)
        system = np.zeros((nv, drives + len(jac)))
        system[self._dof, np.arange(drives)] = 1.0
        system[:, drives:] = jac.T
        return np.linalg.lstsq(system, data.qfrc_bias, rcond=None)[0][:drives]

    def close(self) -> None:
        pass


def hardware(parameters: TwinParameters | None = None, config: BamFBMujocoConfig | None = None):
    """The twin's HardwareInterface, opened the rig's way."""
    from robot_msgs.control import HardwareInterface

    return HardwareInterface.from_robot_description(DESCRIPTION, config or BamFBMujocoConfig(), parameters=parameters)


__all__ = [
    "C1",
    "CLAW",
    "CLAW_CLOSED",
    "CLAW_OPEN",
    "DESCRIPTION",
    "J1",
    "J2",
    "JOINTS",
    "W1",
    "W2",
    "W3",
    "BamFBDescription",
    "BamFBMujocoBackend",
    "BamFBMujocoConfig",
    "TwinParameters",
    "bundle_root",
    "hardware",
    "ready",
]
