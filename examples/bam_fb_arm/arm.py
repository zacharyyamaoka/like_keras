"""The BAM five-bar arm (bam_fb_v2) at the top level, on like_keras: seven blocks wired once, run inline or placed.

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/like_keras uv run --directory /home/bam/like_keras/examples/bam_fb_arm python -m examples.bam_fb_arm.arm

`BamFBArm(lk.System)` (S1: the `__call__` signature is the boundary, the body the wiring, traced once) holds hardware,
detector, policy, controller, recorder, trace and logger. The hardware is itself a system whose three slots (servos, overhead
camera, front camera) a `Binding` fills with a twin or a real part; twin, real and mixed flatten to one graph. Skills
are pure functions that return a robot_msgs JointCommandSequence or JointTrajectory; the controller (robot_msgs'
ControllerManager over a JointCommandController and robot_controllers' JointTrajectoryController) is the one writer to
the servos. `calibrate()` is a skill (the excitation plan) + the same runner + robot_skills' `identify` with a pure
fit, returning a new Binding. The proposal: ~/like_keras_agent/proposals/top-level-wiring/ (sketches/bam_fb_arm.py).

Real vs stand-in:
- REAL: HardwareInterface.from_robot_description (robot_msgs) over the bam_fb_v2 MJCF in MuJoCo (twin.py);
  ServoCommand / ServoState / JointCommandSequence / JointTrajectory / Image / Detection3DArray / SequenceRun /
  LogRecord (robot_msgs); ControllerManager + JointCommandController (robot_msgs) + JointTrajectoryController
  (robot_controllers), a trajectory handed over by `helpers.follow(..., via="jtc")`; READY = the description's named
  pose (sim2real); identify (robot_skills); run_sequence (robot_msgs) for the fit's replays.
- STAND-IN (labelled at each): the multi-joint MuJoCo BackendConfig and the description record (twin.py); the
  behaviour tree (robot_bt is the real one); the home skill (robot_skills' Home.for_robot homes a pendulum today); the
  excitation plan (robot_skills' calibration_sequence plans the pendulum tracer); the approach IK; the cameras' pixels
  and the detector (a blob in a rendered stub image, back-projected onto the table).
- REAL HARDWARE: none. `RealServos`, `RealSenseCamera` and `ObsbotCamera` refuse in activate() with
  BackendUnavailable; nothing here opens a serial port, a CAN bus or a camera.
"""

from __future__ import annotations

import dataclasses
import hashlib
import math
from typing import NamedTuple

import numpy as np
from robot_msgs.control import (
    BackendUnavailable,
    ControllerManager,
    JointCommandController,
    JointCommandSequence,
    SequenceRun,
    ServoCommand,
    ServoState,
    run_sequence,
)
from robot_msgs.control import helpers as h
from robot_msgs.geometry import Point, Pose, Vector3
from robot_msgs.sensor import Image
from robot_msgs.std import Header, LogRecord
from robot_msgs.trajectory import JointTrajectory
from robot_msgs.vision import BoundingBox3D, Detection3D, Detection3DArray, ObjectHypothesis, ObjectHypothesisWithPose

import like_keras as lk

from examples.log_port import LOG, LogPort
from like_keras.system import graph, leaves_of, path

from . import twin
from .twin import CLAW, CLAW_CLOSED, J1, J2, JOINTS, TwinParameters

DT = 0.01  # s per tick: bam_fb_v2's control period (fullarm_plant.CONTROL_DT), the twin's write period
DEG = 180.0 / math.pi
SCENE = (("vial", 0.30, 0.05),)  # what is on the table in the twin world: (label, x, y) metres in the arm's base frame

# ---------------------------------------------------------------- example-local messages (no robot_msgs type fits)


@dataclasses.dataclass(frozen=True)
class Tick:
    """The clock: inline, each `update(tick=...)` is one; placed, a source (or `dora/timer/millis/10`)."""

    t: float


@dataclasses.dataclass(frozen=True)
class Task:
    """What the arm is asked to do: `pick`, `home`, or `run` a given plan (how calibrate gets in)."""

    kind: str
    plan: JointCommandSequence | None = None


@dataclasses.dataclass(frozen=True)
class SkillCall:
    """What the behaviour tree picked: which skill, with what."""

    skill: str
    detection: Detection3D | None = None
    plan: JointCommandSequence | None = None


@dataclasses.dataclass(frozen=True)
class ControllerStatus:
    mode: str  # idle | executing
    plan: str


# ---------------------------------------------------------------- the binding: which backend fills each hardware slot


@dataclasses.dataclass(frozen=True)
class Binding:
    """Which backend fills each part, and the twin's values (None = the description's own, else what calibrate fit)."""

    servos: str = "twin"
    overhead_cam: str = "twin"
    front_cam: str = "twin"
    j2_damping_nm_s: float | None = None


TWIN = Binding()
REAL = Binding(servos="real", overhead_cam="real", front_cam="real")
MIXED = Binding(servos="real")  # the real arm with twin cameras (the workcell lights are off)
TRUTH = Binding(j2_damping_nm_s=0.8)  # a twin with a HIDDEN J2 damping: the real arm's stand-in for calibrate (sim first)


def nominal_of(binding: Binding) -> Binding:
    """`binding` with the description's own values: what a twin is before calibrate()."""
    return dataclasses.replace(binding, j2_damping_nm_s=nominal_j2_damping())


def nominal_j2_damping() -> float:
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(twin.DESCRIPTION.mjcf))
    return float(model.dof_damping[model.joint(J2).dofadr[0]])


def refused(part: str, what: str) -> BackendUnavailable:
    return BackendUnavailable(f"hw.{part} is real ({what}): this example opens no device. It is SIM ONLY: bind "
                              f"{part}='twin' (TWIN), or run the rig's own guarded stack for real hardware")


# ---------------------------------------------------------------- the skills: pure functions, a plan out

# WHY speeds and caps here: a skill's plan carries them (data, never a call); the board caps are the twin's of record.
HOME_SPEED = 2.0  # rad/s of setpoint ramp
REACHED = 0.5 / DEG  # every move is done within half a degree


def home(rd) -> JointCommandSequence:
    """STAND-IN for robot_skills `Home.for_robot(rd, config)(...)` (which homes a pendulum today): every joint to READY
    together. The real full-arm home ends with a zero crossing that defines the zero; a twin is its own zero."""
    goal = twin.ready()
    moves = (h.move_to(j, goal[i], HOME_SPEED, twin.CAP_NM[j], tolerance=REACHED) for i, j in enumerate(JOINTS))
    return JointCommandSequence(name="home", steps=[h.at_once(*moves, timeout=8.0, name="to READY")])


def calibration_sequence(rd) -> tuple[JointCommandSequence, ...]:
    """STAND-IN for robot_skills `calibration_sequence(rd)` (which plans the pendulum tracer's runs): one excitation
    run, a J2 step train from READY at two ramp speeds, so a viscous term shows as a lag that scales with speed."""
    ready = twin.ready()[JOINTS.index(J2)]
    steps = []
    for offset_deg, speed in ((15, 1.0), (-15, 1.0), (25, 2.0), (-25, 2.0), (0, 1.0)):
        steps.append(h.move_to(J2, ready + offset_deg / DEG, speed, twin.CAP_NM[J2], tolerance=REACHED, timeout=4.0,
                               name=f"J2 {offset_deg:+d} deg at {speed:g} rad/s"))
    return (JointCommandSequence(name="j2_step_train", steps=steps),)


def approach(rd, start: tuple[float, ...], detection: Detection3D) -> JointTrajectory:
    """A pick approach as a JointTrajectory for the JTC: a 1 s minimum-jerk move to hover over the detection.
    STAND-IN IK: x, y -> J1 = atan2(y, x), J2 shifted with reach (robot_reach / the five-bar's IK is the real one)."""
    centre = detection.bbox.center.position
    goal = list(twin.ready())
    goal[JOINTS.index(J1)] = math.atan2(centre.y, centre.x)
    goal[JOINTS.index(J2)] -= (centre.x - 0.25) * 2.0
    t = np.linspace(0.0, 1.0, 51)
    s = 10 * t**3 - 15 * t**4 + 6 * t**5
    positions = np.asarray(start)[None, :] + (np.asarray(goal) - np.asarray(start))[None, :] * s[:, None]
    return JointTrajectory(t=t, joint_names=JOINTS, positions=positions, header=Header(meta={"name": "pick.approach"}))


def grasp(rd, start: tuple[float, ...]) -> JointCommandSequence:
    """Close the claw where the arm is (the real one closes until an EffortStall on the item)."""
    return JointCommandSequence(name="pick.grasp", steps=[
        h.move_to(CLAW, CLAW_CLOSED, 2.0, twin.CAP_NM[CLAW], tolerance=REACHED, timeout=3.0, name="close claw")])


# ---------------------------------------------------------------- hardware parts: one component per part


class TwinServos(lk.Component):
    """The seven servos in MuJoCo, opened the rig's way: HardwareInterface.from_robot_description(rd, BamFBMujocoConfig()).
    Each tick: the last command is written (the plant steps one period), then the servos are read."""

    command = lk.In(ServoCommand, lagged=True)  # WHY lagged: the hw -> controller -> hw loop closes on one thread

    @dataclasses.dataclass(frozen=True)
    class Params:
        j2_damping_nm_s: float | None = None

    def activate(self) -> None:
        self.hw = twin.hardware(TwinParameters(j2_damping_nm_s=self.params.j2_damping_nm_s))

    def deactivate(self) -> None:
        self.hw.close()

    def on_command(self, command: ServoCommand) -> None:
        self.hw.write(command)

    class StateOut(NamedTuple):
        state: ServoState

    def on_tick(self, tick: Tick) -> StateOut:
        return self.StateOut(state=self.hw.read())


class RealServos(lk.Component):
    """The real servos: moteus CAN 11-17 on the rack. Refuses: this example never opens a device."""

    command = lk.In(ServoCommand, lagged=True)

    @dataclasses.dataclass(frozen=True)
    class Params:
        j2_damping_nm_s: float | None = None

    def activate(self) -> None:
        raise refused("servos", "moteus CAN 11-17 on the rack")

    def on_command(self, command: ServoCommand) -> None:
        raise refused("servos", "moteus CAN 11-17 on the rack")

    class StateOut(NamedTuple):
        state: ServoState

    def on_tick(self, tick: Tick) -> StateOut:
        raise refused("servos", "moteus CAN 11-17 on the rack")


# STAND-IN camera model: a pinhole looking straight down from CAMERA_HEIGHT_M over the base frame's origin.
IMAGE_SHAPE = (48, 64)
FOCAL_PX = 60.0
CAMERA_HEIGHT_M = 0.88  # the overhead camera's height over the table (realsense-camera-placement: z = 0.881 m)


class TwinCamera(lk.Component):
    """A camera in the twin world. STAND-IN pixels: a dark frame with one bright blob per item where the pinhole sees it."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        camera: str = "overhead_d435"

    class ImageOut(NamedTuple):
        image: Image

    def on_tick(self, tick: Tick) -> ImageOut:
        frame = np.full(IMAGE_SHAPE, 20, dtype=np.uint8)
        if self.params.camera.startswith("overhead"):
            for _, x, y in SCENE:
                u = round(IMAGE_SHAPE[1] / 2 + FOCAL_PX * x / CAMERA_HEIGHT_M)
                v = round(IMAGE_SHAPE[0] / 2 + FOCAL_PX * y / CAMERA_HEIGHT_M)
                frame[max(v - 1, 0): v + 2, max(u - 1, 0): u + 2] = 250
        return self.ImageOut(image=Image(data=frame, encoding="mono8",
                                         header=Header(stamp=tick.t, frame_id=self.params.camera)))


class RealSenseCamera(lk.Component):
    """The overhead D435 (bam_ws src/core/sensors/intel_rgbd). Refuses: never opened here."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        camera: str = "overhead_d435"

    def activate(self) -> None:
        raise refused("overhead_cam", "the overhead RealSense D435")

    class ImageOut(NamedTuple):
        image: Image

    def on_tick(self, tick: Tick) -> ImageOut:
        raise refused("overhead_cam", "the overhead RealSense D435")


class ObsbotCamera(lk.Component):
    """The OBSBOT Tiny 4K front camera (bam_ws src/core/sensors/obsbot_ptz_camera). Refuses: never opened here."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        camera: str = "front_obsbot"

    def activate(self) -> None:
        raise refused("front_cam", "the OBSBOT Tiny 4K")

    class ImageOut(NamedTuple):
        image: Image

    def on_tick(self, tick: Tick) -> ImageOut:
        raise refused("front_cam", "the OBSBOT Tiny 4K")


# WHY a table, not a base class (Zach, 2026-11-28: "instead of all of these abstract base clases we just compose
# exactly what we want"): a part's slot is its ports; anything with the same ports fills it.
PARTS = {
    "servos": {"twin": TwinServos, "real": RealServos},
    "overhead_cam": {"twin": TwinCamera, "real": RealSenseCamera},
    "front_cam": {"twin": TwinCamera, "real": ObsbotCamera},
}


class BamFBHardware(lk.System):
    """Every part of one bam_fb_v2 copy, each its own component; the binding says which backend fills each slot."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        binding: Binding = TWIN

    class HardwareOut(NamedTuple):
        state: ServoState
        overhead_image: Image
        front_image: Image

    def __call__(self, command: ServoCommand, tick: Tick) -> HardwareOut:
        bind = self.params.binding
        servos = PARTS["servos"][bind.servos](j2_damping_nm_s=bind.j2_damping_nm_s)
        overhead_cam = PARTS["overhead_cam"][bind.overhead_cam](camera="overhead_d435")
        front_cam = PARTS["front_cam"][bind.front_cam](camera="front_obsbot")
        servos_out = servos(command, tick)
        overhead_out = overhead_cam(tick)
        front_out = front_cam(tick)
        return self.HardwareOut(state=servos_out.state, overhead_image=overhead_out.image,
                                front_image=front_out.image)


# ---------------------------------------------------------------- perception, the mind, the controller


class ItemDetector(lk.Component):
    """Image -> Detection3DArray. STAND-IN: the bright blobs of the overhead frame, back-projected onto the table
    through the twin camera's pinhole (the real one: the overhead belt_look detector)."""

    class DetectionsOut(NamedTuple):
        detections: Detection3DArray

    def on_image(self, image: Image) -> DetectionsOut:
        rows, cols = np.nonzero(image.data > 128)
        if not len(rows):
            return self.DetectionsOut(detections=Detection3DArray(header=image.header))
        x = (cols.mean() - IMAGE_SHAPE[1] / 2) * CAMERA_HEIGHT_M / FOCAL_PX
        y = (rows.mean() - IMAGE_SHAPE[0] / 2) * CAMERA_HEIGHT_M / FOCAL_PX
        pose = Pose(position=Point(x=float(x), y=float(y), z=0.0))
        found = Detection3D(header=image.header, id="vial", bbox=BoundingBox3D(center=pose, size=Vector3(x=0.02, y=0.02, z=0.06)),
                            results=(ObjectHypothesisWithPose(hypothesis=ObjectHypothesis(class_id="vial", score=1.0), pose=pose),))
        return self.DetectionsOut(detections=Detection3DArray(header=image.header, detections=(found,)))


class BehaviorTree(lk.Component):
    """STAND-IN for robot_bt: picks the next skill. Behaviour changes live here and only here."""

    result = lk.In(SequenceRun, lagged=True)  # WHY lagged: the tree -> skills -> controller -> tree loop

    def activate(self) -> None:
        self.task, self.homed, self.stage, self.seen = None, False, "idle", ()

    class SkillOut(NamedTuple):
        skill: SkillCall

    def decide(self) -> SkillOut | None:
        if self.task is None or self.stage != "idle":
            return None
        if self.task.kind == "run":
            self.stage = "run"
            return self.SkillOut(skill=SkillCall("run", plan=self.task.plan))
        if not self.homed:
            self.stage = "home"
            return self.SkillOut(skill=SkillCall("home"))
        if self.task.kind == "pick" and self.seen:
            self.stage = "approach"
            return self.SkillOut(skill=SkillCall("approach", detection=self.seen[0]))
        if self.task.kind == "home":
            self.task = None
        return None

    def on_task(self, task: Task) -> SkillOut:
        self.task, self.stage = task, "idle"
        return self.decide()

    def on_detections(self, detections: Detection3DArray) -> SkillOut:
        self.seen = detections.detections
        return self.decide()

    def on_result(self, result: SequenceRun) -> SkillOut:
        if result.status != "done":
            self.task, self.stage = None, "idle"
            return None
        if self.stage == "home":
            self.homed, self.stage = True, "idle"
            return self.decide()
        if self.stage == "approach":
            self.stage = "grasp"
            return self.SkillOut(skill=SkillCall("grasp"))
        self.task, self.stage = None, "idle"  # grasp or run finished: the task is done
        return None


class Skills(LogPort, lk.Component):
    """Calls the pure skill the tree picked and sends its plan out: a JointCommandSequence (jcs) or a JointTrajectory
    (jtc), however complex the skill is inside."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Params:
        rd: str = "bam_fb_v2"

    def activate(self) -> None:
        self.position = twin.ready()

    def on_state(self, state: ServoState) -> None:
        self.position = tuple(float(x) for x in state.position)

    class PlanOut(NamedTuple):
        jcs: JointCommandSequence  # a robot_msgs port type like any other (its steps travel as JSON, CONTRACT A51)
        jtc: JointTrajectory

    def on_skill(self, skill: SkillCall) -> PlanOut:
        rd = twin.DESCRIPTION
        self.log.info("skill %s", skill.skill)
        if skill.skill == "home":
            return self.PlanOut(jcs=home(rd), jtc=None)
        if skill.skill == "approach":
            return self.PlanOut(jcs=None, jtc=approach(rd, self.position, skill.detection))
        if skill.skill == "grasp":
            return self.PlanOut(jcs=grasp(rd, self.position), jtc=None)
        return self.PlanOut(jcs=skill.plan, jtc=None)  # "run": a plan made outside, e.g. calibration_sequence


class Policy(lk.System):
    """The mind's decision part: a behaviour tree over pure skills. Its outputs are the two plan types, nothing else."""

    class PolicyOut(NamedTuple):
        jcs: JointCommandSequence
        jtc: JointTrajectory

    def __call__(self, task: Task, state: ServoState, detections: Detection3DArray,
                 result: SequenceRun) -> PolicyOut:
        bt, skills = BehaviorTree(), Skills()
        bt_out = bt(task, detections, result)
        skills_out = skills(state, bt_out.skill)
        return self.PolicyOut(jcs=skills_out.jcs, jtc=skills_out.jtc)


class Controller(LogPort, lk.Component):
    """robot_msgs ControllerManager with a JointCommandController ("jcc") and robot_controllers' JointTrajectoryController
    ("jtc"): the one writer to the servos. A trajectory is played as a jcc goal `follow(trajectory, via="jtc")`, so both
    plan types end in one JointCommandResult. Reports each plan as a robot_msgs SequenceRun with the states it read.

    `language` is the language line (robot_msgs.language) for the parts built inside this node: "python", "cpp", or a
    mapping by part name ({"*": "cpp", "jtc": "python"}). Asked "cpp", the JTC is robot_controllers' C++ twin and the
    jcc robot_msgs' JointCommandControllerCpp, each when its row in its package's robot-sdk.toml counts (a parity test,
    a compiler here); otherwise that part's Python runs and `language_report` says why. WHY inside the node and not only on the Deployment: the C++ that exists today is the
    controller law, a part of this node, not a whole node (Zach, 2026-11-25: "at the level you do that one line switch
    it needs to be switchable")."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Params:
        language: str = "python"

    def activate(self) -> None:
        from robot_controllers.controllers.joint_trajectory import JointTrajectoryController
        from robot_msgs.language import Language

        ready = np.asarray(twin.ready())
        placeholder = JointTrajectory(t=np.array([0.0, 1.0]), joint_names=JOINTS, positions=np.stack([ready, ready]))
        self.language = Language.of(self.params.language)
        # WHY through the line like the jtc: robot_msgs' JointCommandControllerCpp (C++ owns the tick-path state, the same
        # outside, a JointCommandController subclass the manager recognizes) runs when its row counts (2026-12-04)
        self.jcc = self.language.build("jcc", JointCommandController, JOINTS)
        self.manager = ControllerManager(JOINTS)
        self.manager.add("jcc", self.jcc, joints=JOINTS, priority=10)
        self.manager.add("jtc", self.language.build("jtc", JointTrajectoryController, placeholder), joints=JOINTS, priority=5)
        # WHY kept, not logged: core.py's ready line reads it, and a log in activate() would differ inline vs wired
        self.language_report = self.language.report()
        self.goal, self.plan, self.recorded = None, "", []

    def start(self, sequence: JointCommandSequence) -> None:
        self.goal = self.manager.send_goal("jcc", sequence)
        self.plan, self.recorded = sequence.name, []
        self.log.info("plan %s", sequence.name)

    def on_jcs(self, jcs: JointCommandSequence) -> None:
        self.start(jcs)

    def on_jtc(self, jtc: JointTrajectory) -> None:
        name = jtc.header.meta.get("name", "follow")
        self.start(JointCommandSequence(name=name, steps=[h.follow(jtc, via="jtc", timeout=float(jtc.duration) + 2.0)]))

    class CommandOut(NamedTuple):
        command: ServoCommand
        result: SequenceRun
        status: ControllerStatus

    def on_state(self, state: ServoState) -> CommandOut:
        tick = self.manager.tick(state, DT)
        if self.goal is None:
            return self.CommandOut(command=tick.command, result=None, status=ControllerStatus("idle", self.plan))
        self.recorded.append(state)
        ended = self.jcc.result(self.goal)
        if ended is None:
            return self.CommandOut(command=tick.command, result=None, status=ControllerStatus("executing", self.plan))
        status = "done" if ended.status == "done" else "fault"
        run = SequenceRun(name=self.plan, status=status, result=ended, states=list(self.recorded))
        self.log.info("plan %s %s", self.plan, ended.status)
        self.goal = None
        return self.CommandOut(command=tick.command, result=run, status=ControllerStatus("idle", self.plan))


class Recorder(lk.Component):
    """Keeps the camera frames it is fed, every camera into one input (the real one: like_keras records -> Rerun /
    the run ledger). Several writers into one queue input: each one's frames, in the order they were sent."""

    image = lk.In(Image, queue=8)  # WHY a queue: placed rate-less, it steps once per frame, none dropped

    def activate(self) -> None:
        self.images: dict[str, int] = {}

    def on_image(self, image: Image) -> None:
        self.images[image.header.frame_id] = self.images.get(image.header.frame_id, 0) + 1


class Trace(lk.Component):
    """Keeps the joint positions of every servo state. WHY apart from the Recorder: a component steps when every
    queue input it has holds a message, and two frames arrive per state, so one component would starve its frames."""

    state = lk.In(ServoState, queue=8)

    def activate(self) -> None:
        self.positions: list[tuple[float, ...]] = []

    def on_state(self, state: ServoState) -> None:
        self.positions.append(tuple(round(float(x), 12) for x in state.position))


class Logger(lk.Component):
    """Keeps (path, tick, level, message) of every log record fanned into it, the path below the arm's own."""

    record = lk.In(LogRecord, queue=64)

    def activate(self) -> None:
        self.lines: list[tuple[str, int, int, str]] = []

    def on_record(self, record: LogRecord) -> None:
        self.lines.append((record.path, record.tick, record.level, record.message))


# ---------------------------------------------------------------- the top level


class BamFBArm(lk.System):
    """One bam_fb_v2 arm, top level: hardware, perception, policy, controller. Swap the binding, not the wiring."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        binding: Binding = TWIN

    def __init__(self, name: str = "bam_fb_arm", **params: object) -> None:
        super().__init__(name, **params)

    class BamFBArmOut(NamedTuple):
        state: ServoState
        detections: Detection3DArray
        status: ControllerStatus
        result: SequenceRun

    def __call__(self, task: Task, tick: Tick) -> BamFBArmOut:
        hw = BamFBHardware(name="hw", binding=self.params.binding)
        detector, policy, controller = ItemDetector(), Policy(), Controller()
        recorder, trace, logger = Recorder(), Trace(), Logger()

        hw_out = hw(controller.o.command, tick)
        detector_out = detector(image=hw_out.overhead_image)
        policy_out = policy(task, hw_out.state, detector_out.detections, controller.o.result)
        controller_out = controller(policy_out.jcs, policy_out.jtc, hw_out.state)

        recorder(image=[hw_out.overhead_image, hw_out.front_image])  # two writers, one input
        trace(hw_out.state)
        # WHY no hw, no detector (CONTRACT §15 A75): a log port is a component's own; only the skills and the
        # controller declare one, so only they (and the Policy, which brings its skills') have a log to fan in
        logger.batch_wire(".log", [policy, controller])
        return self.BamFBArmOut(state=hw_out.state, detections=detector_out.detections,
                                status=controller_out.status, result=controller_out.result)


def fingerprint(arm: lk.System) -> str:
    """The flattened graph by leaf path and port: what twin, real and mixed must share."""
    found = graph(arm)
    edges = sorted(f"{path(e.src)}.{e.src_port}->{path(e.dst)}.{e.dst_port}" for e in found.edges)
    leaves = sorted(path(leaf) for leaf in found.leaves)
    return hashlib.sha256("\n".join(leaves + edges).encode()).hexdigest()[:10]


def leaf(arm: lk.System, kind: type) -> lk.Component:
    return next(x for x in leaves_of(arm) if isinstance(x, kind))


# ---------------------------------------------------------------- runs: inline, wired, the one runner, calibrate()


def pick_inline(ticks: int = 900) -> dict:
    """Inline, plain Python, twin: task=pick, ticked until the grasp reports (or `ticks` run out)."""
    arm = BamFBArm(binding=TWIN)
    out = arm.update(task=Task("pick"), tick=Tick(0.0))
    first, results, k = tuple(float(x) for x in out.state.position), [], 1
    for k in range(1, ticks):
        # WHY by identity: update() returns each output's latest value, so a finished plan's result repeats
        if out.result is not None and (not results or out.result is not results[-1]):
            results.append(out.result)
            if out.result.name == "pick.grasp" or out.result.status != "done":
                break
        out = arm.update(tick=Tick(k * DT))
    recorder = leaf(arm, Recorder)
    return {"results": results, "first": first, "last": tuple(float(x) for x in out.state.position), "ticks": k,
            "frames": dict(recorder.images), "arm": arm}


def kept(arm: lk.System, top: str) -> dict:
    """What the arm's recorder, trace and logger kept; log paths below `top`, the arm's path in its run."""
    lines = [(p.removeprefix(top + "."), *rest) for p, *rest in leaf(arm, Logger).lines]
    return {"trace": list(leaf(arm, Trace).positions), "frames": dict(leaf(arm, Recorder).images), "log": lines}


def trace_inline(ticks: int) -> dict:
    """`ticks` inline steps of a pick on the twin: the joint positions, frames and log records the arm kept."""
    arm = BamFBArm(binding=TWIN)
    arm.update(task=Task("pick"), tick=Tick(0.0))
    for k in range(1, ticks):
        arm.update(tick=Tick(k * DT))
    return kept(arm, path(arm))


class TickSource(lk.Component):
    """What writes the arm's `tick` when it is placed: one Tick per step at the group's rate."""

    tick = lk.Out(Tick)

    def activate(self) -> None:
        self.k = 0

    def forward(self):
        self.k += 1
        return Tick((self.k - 1) * DT)


class TaskOnce(lk.Component):
    """Sends one task on its first step: what writes the arm's `task` when it is placed."""

    task = lk.Out(Task)

    def activate(self) -> None:
        self.sent = False

    def forward(self):
        if self.sent:
            return None
        self.sent = True
        return Task("pick")


def trace_wired(ticks: int) -> dict:
    """The same arm on inproc in lockstep under a live bench that sends the task and the ticks: every leaf in one group
    at 100 Hz for `ticks` steps; the recorder, the trace and the logger rate-less (one step per message)."""
    with lk.System("bench") as bench:
        clock, orders, arm = TickSource(), TaskOnce(), BamFBArm(binding=TWIN)
        arm(orders.o.task, clock.o.tick)
    keepers = [leaf(arm, kind) for kind in (Recorder, Trace, Logger)]
    dep = lk.Deployment(bench, realtime=False)
    dep.place(*(x for x in leaves_of(bench) if x not in keepers), hz=1 / DT)
    for keeper in keepers:
        dep.place(keeper)
    try:
        dep.start(until=(ticks - 0.5) * DT)
    finally:
        dep.stop()
    return kept(arm, path(arm))


def run_plan(arm: BamFBArm, plan: JointCommandSequence, start: int = 0) -> tuple[SequenceRun, int]:
    """The one generic runner, inline: hand the arm a plan through its normal task port, tick until it reports."""
    out = arm.update(task=Task("run", plan), tick=Tick(start * DT))
    stale = out.result  # update() returns the latest value: a result already there belongs to an earlier plan
    for k in range(start + 1, start + 3000):
        if out.result is not None and out.result is not stale and out.result.name == plan.name:
            return out.result, k
        out = arm.update(tick=Tick(k * DT))
    raise TimeoutError(plan.name)


def replay(rd, j2_damping_nm_s: float | None, plans: tuple[JointCommandSequence, ...]) -> dict[str, list[ServoState]]:
    """A twin with this J2 damping plays `plans` from power-on through robot_msgs' run_sequence: what the fit compares.
    WHY one JointCommandController across the plans: as on the arm, a joint the next plan does not name stays held where
    the last one left it (hold, don't drop); a fresh controller per plan would let it go limp."""
    hw = twin.hardware(TwinParameters(j2_damping_nm_s=j2_damping_nm_s))
    controller = JointCommandController(JOINTS)
    try:
        return {plan.name: run_sequence(hw, plan, controller=controller).states for plan in plans}
    finally:
        hw.close()


def j2_gap(a: list[ServoState], b: list[ServoState]) -> np.ndarray:
    n = min(len(a), len(b))
    index = JOINTS.index(J2)
    return np.array([float(a[i].position[index]) - float(b[i].position[index]) for i in range(n)])


def replay_fit(rd, plans: tuple[JointCommandSequence, ...]):
    """The fit robot_skills.identify is handed: the J2 damping whose replay of the same plans (home first) matches the
    recorded J2 positions best, by a golden-section search on log damping. Pure: it runs twins, never the robot."""
    schedule = (home(rd), *plans)

    def mismatch(log_c: float, records) -> float:
        replayed = replay(rd, math.exp(log_c), schedule)
        return float(sum(np.sum(j2_gap(replayed[p.name], list(records[p.name])) ** 2) for p in plans))

    def fit(records) -> dict[str, float]:
        lo, hi = math.log(1e-2), math.log(3.0)
        ratio = (math.sqrt(5.0) - 1.0) / 2.0
        a, b = hi - ratio * (hi - lo), lo + ratio * (hi - lo)
        fa, fb = mismatch(a, records), mismatch(b, records)
        while hi - lo > 0.03:  # the bracket's width: 3 % in damping
            if fa < fb:
                hi, b, fb = b, a, fa
                a = hi - ratio * (hi - lo)
                fa = mismatch(a, records)
            else:
                lo, a, fa = a, b, fb
                b = lo + ratio * (hi - lo)
                fb = mismatch(b, records)
        return {"j2_damping_nm_s": round(math.exp((lo + hi) / 2.0), 4)}

    return fit


def replay_score(rd, plans: tuple[JointCommandSequence, ...], gate_deg: float = 0.2):
    """Score a fitted value: its replay's worst J2 gap to the recording, passed under `gate_deg`."""
    schedule = (home(rd), *plans)

    def score(parameters, records) -> dict:
        replayed = replay(rd, parameters["j2_damping_nm_s"], schedule)
        worst = max(float(np.max(np.abs(j2_gap(replayed[p.name], list(records[p.name]))))) for p in plans) * DEG
        return {"max_j2_gap_deg": round(worst, 4), "passed": worst < gate_deg}

    return score


def calibrate(rd, binding: Binding):
    """What `BamFB.calibrate()` is: a pure skill (the plans), the same runner (the arm's own task port), a pure fit
    (robot_skills.identify), and a new binding. Not a verb on the System, not a mode inside it."""
    from robot_skills import identify

    arm = BamFBArm(binding=binding)
    _, k = run_plan(arm, home(rd))  # from a known pose
    plans, runs = calibration_sequence(rd), {}
    for plan in plans:
        run, k = run_plan(arm, plan, k)
        runs[plan.name] = run.states  # data in, data out
    result = identify(rd, runs, fit=replay_fit(rd, plans), score=replay_score(rd, plans))  # pure: touches no robot
    return dataclasses.replace(binding, **result.parameters), result  # save this to disk, load it next time


def tracking_gap_deg(binding: Binding, truth: Binding) -> float:
    """The worst J2 gap between a twin with `binding`'s values and the truth twin over the excitation run, degrees."""
    plans = (home(twin.DESCRIPTION), *calibration_sequence(twin.DESCRIPTION))
    a, b = replay(twin.DESCRIPTION, binding.j2_damping_nm_s, plans), replay(twin.DESCRIPTION, truth.j2_damping_nm_s, plans)
    name = plans[-1].name
    return float(np.max(np.abs(j2_gap(a[name], b[name])))) * DEG


# ---------------------------------------------------------------- what it prints


def main() -> None:
    arm = BamFBArm()
    arm.summary()
    print("== swap the binding, not the wiring")
    for label, binding in (("twin", TWIN), ("real", REAL), ("mixed", MIXED)):
        built = BamFBArm(binding=binding)
        parts = ", ".join(f"{x._lk.name}={type(x).__name__}" for x in built.hw._children.values())
        print(f"  {label:<5} {parts}; {len(graph(built).leaves)} leaves, {len(graph(built).edges)} edges, "
              f"fingerprint {fingerprint(built)}")
    print("== inline, MuJoCo twin: task=pick")
    run = pick_inline()
    for result in run["results"]:
        print(f"  {result.name:<14} {result.status:<5} {len(result.states)} states, "
              f"ended at t={float(result.states[-1].header.stamp):.2f} s")
    shown = {"J1": J1, "J2": J2, "claw": CLAW}
    print("  joints, deg:", ", ".join(f"{label} {run['first'][JOINTS.index(j)] * DEG:+.1f} -> "
                                     f"{run['last'][JOINTS.index(j)] * DEG:+.1f}" for label, j in shown.items()))
    print(f"  recorder frames {run['frames']} over {run['ticks']} ticks")
    print("== inline, real binding")
    try:
        BamFBArm(binding=REAL).update(task=Task("pick"), tick=Tick(0.0))
    except BackendUnavailable as error:
        print(f"  refused: {error}")
    wired, inline = trace_wired(60), trace_inline(60)
    print("== inline == wired (inproc lockstep, 60 ticks): trace", inline["trace"] == wired["trace"],
          "frames", inline["frames"] == wired["frames"], "log", inline["log"] == wired["log"])
    print(f"  recorder frames {wired['frames']}; {len(wired['log'])} log records from "
          f"{sorted({p for p, *_ in wired['log']})}")
    print(f"== calibrate(): skill -> runner -> fit -> new binding (TRUTH hides J2 damping {TRUTH.j2_damping_nm_s})")
    nominal = nominal_of(TRUTH)
    fitted, result = calibrate(twin.DESCRIPTION, TRUTH)
    print(f"  nominal {nominal.j2_damping_nm_s}, hidden {TRUTH.j2_damping_nm_s}, fitted {fitted.j2_damping_nm_s}; "
          f"score {result.score}")
    for label, binding in (("nominal", nominal), ("fitted", fitted)):
        print(f"  {label:<7} twin vs truth on the step train: max J2 gap {tracking_gap_deg(binding, TRUTH):.3f} deg")


if __name__ == "__main__":
    main()
