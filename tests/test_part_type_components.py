"""One like_keras component per part type, a driver inside it: the outside contract from the outside in.

Zach, 2026-12-10: "for the outside contract, 100%, just working from the outside in as simple as possible, we should
just have the like keras component. And for each component, we should define like a camera component. And that's a
class that is subclassing component ... internally, you're now going to put the [moteus] driver basically within that.
... maybe you just make the ... drivers interchangeable. So if you just give it the [moteus] driver, it already
conforms ... And then internally, you're basically just forwarding ... the messages to and from the driver. And then
the component also does things like hold state. And ... we calculate the diagnostics in the component ... So the driver
kind of just provides the state, and then within the component, we can calculate diagnostics and stuff."

What these tests hold `like_keras.part_types` to (written before it, committed red):
- `ServoComponent`, `CameraComponent` and `RgbdCameraComponent` subclass `lk.Component`, with typed robot_msgs ports
  that are exactly robot_models' SERVO / CAMERA_RGB / CAMERA_RGBD types (the conformance surface), and take `driver=`;
- drivers are interchangeable: the same class, identical port types, the same script, on robot_models' generic driver
  (GenericServo, GenericCamera: the reference), the moteus firmware twin, the RealSense twin and the OBSBOT twin;
- the driver's own calls still pass robot_models' conformance suite when every read, command and configure goes
  THROUGH the component (`ThroughServo`);
- diagnostics are computed in the component from the driver's state: a driver with no `diagnostics()` at all gets
  them, and the rules are pure functions callable from a script;
- like_keras imports no driver package and no robot_models; `part_component` (the old path) keeps working.

Twins only: no device is opened (BAM_LANE_NO_DEVICES=1). Driver sources go on sys.path here, as robot_models does in
tests/test_part_components.py; a driver checkout that is missing skips its rows.

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- \
        /home/bam/like_keras/.venv/bin/python -m pytest -q tests/test_part_type_components.py
"""

from __future__ import annotations

import ast
import importlib.util
import math
import os
import pathlib
import subprocess
import sys
import uuid

import numpy as np
import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
HOME = pathlib.Path.home()
SOURCES = {
    "robot_models": pathlib.Path(os.environ.get("ROBOT_MODELS_SRC", HOME / "robot_models")) / "src",
    "driver_moteus": pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", HOME / "driver_moteus")) / "src",
    "driver_realsense": pathlib.Path(os.environ.get("DRIVER_REALSENSE_SRC", HOME / "driver_realsense")) / "src",
    "driver_obsbot": pathlib.Path(os.environ.get("DRIVER_OBSBOT_SRC", HOME / "driver_obsbot")) / "src",
}
for source in SOURCES.values():
    if source.is_dir() and str(source) not in sys.path:
        sys.path.insert(0, str(source))

import robot_models.interfaces as rm  # noqa: E402
from robot_models.interfaces.camera_model import camera_model_part  # noqa: E402
from robot_models.interfaces.conformance import Case, run_case  # noqa: E402
from robot_models.interfaces.generic import GenericCamera, GenericServo  # noqa: E402
from robot_models.interfaces.joint_model import joint_model_part  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel  # noqa: E402
from robot_msgs.control import ServoCommand, ServoSettings, ServoState  # noqa: E402
from robot_msgs.sensor import CameraInfo, CameraSettings, Image, RgbdFrame  # noqa: E402
from robot_msgs.interaction import CommandRequest  # noqa: E402
from robot_msgs.std import DiagnosticRecord, Header  # noqa: E402

import like_keras as lk  # noqa: E402
from like_keras import part as lkp  # noqa: E402
from like_keras import part_types as pt  # noqa: E402
from like_keras.component import type_name  # noqa: E402

MODULE_FILE = pathlib.Path(pt.__file__)
FACILITY = ("log", "health", "metrics")


def unique(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


def needs(package: str):
    return pytest.mark.skipif(importlib.util.find_spec(package) is None, reason=f"{package} is not on this machine")


# ---------------------------------------------------------------------------------------------------- the drivers


def generic_servo(name: str = "hinge") -> GenericServo:
    """robot_models' generic driver (the reference): an ideal firmware on a rigid joint model."""
    return GenericServo(name, model=joint_model_part(RigidJointModel(), name=name))


def moteus_twin(name: str = "hinge"):
    """driver_moteus' firmware twin, exactly as its own rulers build it (tests/test_driver_rulers.py)."""
    from driver_moteus import MoteusConfig, MoteusPidConfig
    from driver_moteus import RigidJointModel as MoteusRigid
    from driver_moteus.part import MoteusServoPart

    pid = MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)
    return MoteusServoPart(name, MoteusConfig(pid=pid), model=MoteusRigid(inertia_kg_m2=0.01, damping_nm_s_rad=0.05))


def generic_camera(kind: str = "rgbd", name: str = "front_camera") -> GenericCamera:
    """robot_models' generic driver for a camera, over the ideal pinhole and the test card."""
    return GenericCamera(name, model=camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name=name), kind=kind)


def realsense_twin(name: str = "front_camera"):
    from driver_realsense import FirmwareTwin
    from driver_realsense import IdealScene as RealsenseScene
    from driver_realsense.part import RealSenseCameraPart

    return RealSenseCameraPart(name, FirmwareTwin(RealsenseScene(depth_m=0.5)))


def obsbot_twin():
    from driver_obsbot.spec import twin_part

    return twin_part()


def obsbot_spec_case():
    from driver_obsbot.spec import SPEC

    return SPEC.case()


SERVO_DRIVERS = [
    pytest.param(generic_servo, id="generic"),
    pytest.param(moteus_twin, id="moteus_twin", marks=needs("driver_moteus")),
]
CAMERA_DRIVERS = [
    pytest.param(lambda: generic_camera("rgbd"), id="generic_rgbd"),
    pytest.param(lambda: generic_camera("rgb"), id="generic_rgb"),
    pytest.param(realsense_twin, id="realsense_twin", marks=needs("driver_realsense")),
    pytest.param(obsbot_twin, id="obsbot_twin", marks=needs("driver_obsbot")),
]
RGBD_DRIVERS = [
    pytest.param(lambda: generic_camera("rgbd"), id="generic_rgbd"),
    pytest.param(realsense_twin, id="realsense_twin", marks=needs("driver_realsense")),
]


def ports_of(cls: type) -> dict[str, tuple[bool, str]]:
    return {name: (port.output, type_name(port.type)) for name, port in cls._lk_ports.items() if name not in FACILITY}


# ---------------------------------------------------------------------------------------------------- the classes


def test_each_part_type_is_a_component_subclass_with_typed_robot_msgs_ports():
    assert issubclass(pt.ServoComponent, lk.Component)
    assert issubclass(pt.CameraComponent, lk.Component)
    assert issubclass(pt.RgbdCameraComponent, pt.CameraComponent)
    assert ports_of(pt.ServoComponent) == {
        "command": (False, "control/ServoCommand"),
        "configure": (False, "control/ServoSettings"),
        "servo_state": (True, "control/ServoState"),
        "settings": (True, "control/ServoSettings"),
        "diagnostics": (True, "std/DiagnosticRecord"),
        "utility_request": (False, "interaction/CommandRequest"),
        "utility_response": (True, "interaction/UserResponse"),
    }
    camera = {
        "configure": (False, "sensor/CameraSettings"),
        "image": (True, "sensor/Image"),
        "camera_info": (True, "sensor/CameraInfo"),
        "settings": (True, "sensor/CameraSettings"),
        "diagnostics": (True, "std/DiagnosticRecord"),
        "utility_request": (False, "interaction/CommandRequest"),
        "utility_response": (True, "interaction/UserResponse"),
    }
    assert ports_of(pt.CameraComponent) == camera
    assert ports_of(pt.RgbdCameraComponent) == {**camera, "depth": (True, "sensor/Image")}


def test_the_ports_are_robot_models_outside_contract_types():
    """The conformance surface: each port carries exactly the type robot_models' contract names for that surface."""
    servo = pt.ServoComponent._lk_ports
    assert type_name(servo["command"].type) == type_name(rm.SERVO.command_type)
    assert type_name(servo["servo_state"].type) == type_name(rm.SERVO.read_type)
    assert type_name(servo["settings"].type) == type_name(rm.SERVO.settings_type)
    assert type_name(servo["configure"].type) == type_name(rm.SERVO.settings_type)
    camera = pt.RgbdCameraComponent._lk_ports
    assert type_name(camera["image"].type) == type_name(rm.CAMERA_RGB.read_type)
    assert type_name(camera["settings"].type) == type_name(rm.CAMERA_RGBD.settings_type)
    assert rm.CAMERA_RGBD.read_type is RgbdFrame  # an RGBD read is split into its two Images, both robot_msgs Image
    assert pt.CameraComponent._lk_ports.keys() <= camera.keys()


def test_the_driver_protocol_is_the_part_outside_minus_diagnostics():
    """The driver protocol is robot_models' PEP 0005 part surface (read / command / settings / configure), and leaves
    diagnostics out on purpose: the component computes them."""
    for call in ("read", "command", "settings", "configure"):
        assert hasattr(pt.ServoDriver, call)
    for call in ("read", "camera_info", "settings", "configure"):
        assert hasattr(pt.CameraDriver, call)
    assert not hasattr(pt.ServoDriver, "diagnostics") and not hasattr(pt.CameraDriver, "diagnostics")
    assert isinstance(generic_servo(), pt.ServoDriver)
    assert isinstance(generic_camera(), pt.CameraDriver)


def test_a_driver_missing_a_call_is_refused_at_activate_naming_the_call():
    class NoCommand:
        name = "j1"

        def read(self): ...

        def settings(self): ...

        def configure(self, changes): ...

    servo = pt.ServoComponent(driver=NoCommand())
    with pytest.raises(TypeError, match="command"):
        servo.update()


def test_a_component_without_a_driver_is_refused_at_activate():
    with pytest.raises(RuntimeError, match="driver="):
        pt.ServoComponent().update()


# ---------------------------------------------------------------------------------------------------- conformance


class ThroughServo:
    """robot_models' servo outside, answered THROUGH a ServoComponent: every read, command, configure and utility is
    one `update()` of the component, never a call on the driver. Only `status` and `close` (lifecycle, no port) go to
    the driver. A refusal the component held is raised again, as robot_models' outside does (ValueError, TypeError,
    KeyError for an unknown utility)."""

    def __init__(self, component):
        self.component, self.driver = component, component.driver
        self.name, self.simulated = self.driver.name, getattr(self.driver, "simulated", True)
        self.settings_type = getattr(self.driver, "settings_type", None)
        self.period_s = getattr(self.driver, "period_s", None)

    def _step(self, **inputs):
        out = self.component.update(**inputs)
        refusal = self.component.state.refusal
        if refusal:
            kind = refusal.split(":", 2)[1].strip() if refusal.count(":") >= 2 else "ValueError"
            raise {"TypeError": TypeError, "KeyError": KeyError}.get(kind, ValueError)(refusal)
        return out

    def _held(self, name):
        if getattr(self.component.state, name) is None:
            self._step()
        return getattr(self.component.state, name)

    def read(self):
        return self._step().servo_state

    def command(self, command):
        self._step(command=command)

    def settings(self):
        return self._held("settings")

    def configure(self, changes):
        self._step(configure=changes)
        return self.component.state.settings

    def diagnostics(self):
        return self._held("diagnostics")

    def utilities(self):
        return self.driver.utilities()

    def run(self, name, *, dry_run=False):
        response = self._step(utility_request=request(name, dry_run=dry_run)).utility_response
        if response.status != "done":
            raise KeyError(response.text)
        return lkp.utility_result(response)

    def status(self):
        return self.driver.status()

    def close(self):
        self.driver.close()


class ThroughCamera(ThroughServo):
    """The same, for a camera: no command(), a `kind`, camera_info(); an RGBD read is put back together."""

    command = None

    def __init__(self, component):
        super().__init__(component)
        self.kind = self.driver.kind

    def read(self):
        out = self._step()
        if isinstance(self.component, pt.RgbdCameraComponent):
            return RgbdFrame(color=out.image, depth=out.depth, header=out.image.header)
        return out.image

    def camera_info(self):
        return self._held("camera_info")


def request(verb: str, *, dry_run: bool = False, request_id: str = "r1") -> CommandRequest:
    return CommandRequest(header=Header(stamp=0.0), request_id=request_id, source="test", text=verb, verb=verb,
                          args=(1.0,) if dry_run else ())


def conformance_failures(case: Case) -> list[str]:
    return [f"{o.check}: {o.detail}" for o in run_case(case) if o.result == "fail"]


@pytest.mark.parametrize("make", SERVO_DRIVERS)
def test_a_servo_driver_passes_conformance_through_the_component(make):
    """The existing ruler (robot_models' conformance suite) on the servo, every read/command/configure through the
    component: the component forwards and changes nothing a driver answers."""
    assert not conformance_failures(Case("driver alone", rm.SERVO, make=make))
    through = Case("through ServoComponent", rm.SERVO, make=lambda: ThroughServo(pt.ServoComponent(driver=make())))
    assert not conformance_failures(through)


@pytest.mark.parametrize("make", CAMERA_DRIVERS)
def test_a_camera_driver_passes_conformance_through_the_component(make):
    driver = make()
    contract = rm.CAMERA_RGBD if driver.kind == "rgbd" else rm.CAMERA_RGB
    driver.close()
    component = pt.RgbdCameraComponent if driver.kind == "rgbd" else pt.CameraComponent
    # WHY the driver's own change/refused when it ships a spec: the OBSBOT's exposure is inactive under auto exposure,
    # so the suite's derived change is refused by the real camera too (driver_obsbot.spec names the one it accepts)
    spec = obsbot_spec_case() if make is obsbot_twin else None
    extra = {"change": spec.change, "refused": spec.refused} if spec is not None else {}
    assert not conformance_failures(Case("driver alone", contract, make=make, **extra))
    through = Case(f"through {component.__name__}", contract, make=lambda: ThroughCamera(component(driver=make())),
                   **extra)
    assert not conformance_failures(through)


# ---------------------------------------------------------------------------------------------------- swapping drivers


TARGET_RAD = 0.05


def drive_to_target(servo: pt.ServoComponent, steps: int = 300) -> ServoState:
    out = None
    for _ in range(steps):
        name = servo.driver.name
        out = servo.update(command=ServoCommand(name=(name,), position=np.array([TARGET_RAD]), velocity=np.zeros(1)))
    return out.servo_state


@needs("driver_moteus")
def test_the_same_servo_component_runs_the_generic_driver_and_the_moteus_twin():
    components = [pt.ServoComponent(driver=generic_servo()), pt.ServoComponent(driver=moteus_twin())]
    assert type(components[0]) is type(components[1]) is pt.ServoComponent
    for component in components:
        state = drive_to_target(component)
        assert isinstance(state, ServoState) and state.name == ("hinge",)
        assert float(state.position[0]) == pytest.approx(TARGET_RAD, abs=2e-3), type(component.driver).__name__
        assert component.state.servo_state is state, "the component holds the last state it forwarded"
        assert component.state.diagnostics.level == "ok", component.state.diagnostics


@pytest.mark.parametrize("make", CAMERA_DRIVERS)
def test_the_same_camera_component_runs_every_camera_driver(make):
    camera = pt.CameraComponent(driver=make())
    out = camera.update()
    assert isinstance(out.image, Image) and out.image.data.ndim == 3 and out.image.data.shape[2] == 3
    assert isinstance(out.camera_info, CameraInfo) and isinstance(out.settings, CameraSettings)
    assert isinstance(out.diagnostics, DiagnosticRecord) and out.diagnostics.level == "ok", out.diagnostics
    out = camera.update()
    assert out.camera_info is None and out.settings is None, "optics and settings publish when they may have changed"
    assert camera.state.image is out.image


@pytest.mark.parametrize("make", RGBD_DRIVERS)
def test_the_rgbd_camera_component_adds_depth(make):
    camera = pt.RgbdCameraComponent(driver=make())
    out = camera.update()
    assert isinstance(out.depth, Image) and out.depth.encoding in ("32FC1", "16UC1") and out.depth.data.ndim == 2


@needs("driver_obsbot")
def test_an_rgb_only_driver_is_refused_by_the_rgbd_component():
    with pytest.raises(TypeError, match="rgbd"):
        pt.RgbdCameraComponent(driver=obsbot_twin()).update()


def test_drivers_swap_with_identical_port_types_in_a_running_system():
    """The wiring is the same whatever driver is inside: one System per driver, the same lines, the same port types."""

    class Commander(lk.Component):
        servo_state = lk.In(ServoState)
        command = lk.Out(ServoCommand)

        def activate(self):
            self.seen = []

        def forward(self, servo_state):
            if servo_state is not None:
                self.seen.append(servo_state)
            return ServoCommand(name=("hinge",), position=np.array([TARGET_RAD]), velocity=np.zeros(1))

    makers = [generic_servo] + ([moteus_twin] if importlib.util.find_spec("driver_moteus") else [])
    port_types = []
    for make in makers:
        with lk.System(unique("cell")) as cell:
            commander, servo = Commander(), pt.ServoComponent(driver=make())
            servo_out = servo(command=commander.command)
            commander(servo_state=servo_out.servo_state)
        port_types.append(ports_of(type(cell.servo)))
        deployment = lk.Deployment(cell)
        deployment.place(cell.commander, hz=100)  # a group each: the loop between them crosses a group boundary
        deployment.place(cell.servo, hz=200)
        deployment.start(until=1.0)
        deployment.stop()
        assert commander.seen and float(commander.seen[-1].position[0]) == pytest.approx(TARGET_RAD, abs=5e-3)
    assert all(types == port_types[0] for types in port_types)


# ---------------------------------------------------------------------------------------------------- diagnostics


class StateOnlyServo:
    """A driver that only provides state: no diagnostics(), no status(). Its next read is whatever the test sets."""

    simulated = True

    def __init__(self, name="j1"):
        self.name, self.commands, self.stamp = name, [], 0.0
        self.next = dict(position=0.0, velocity=0.0, effort=0.0, temperature=30.0, fault=0)
        self._settings = ServoSettings(max_effort=2.0, max_velocity=3.0, watchdog_timeout=0.1)

    def read(self):
        self.stamp += 0.01
        values = self.next
        return ServoState(name=(self.name,), position=np.array([values["position"]]),
                          velocity=np.array([values["velocity"]]), effort=np.array([values["effort"]]),
                          temperature=np.array([values["temperature"]]), fault=np.array([values["fault"]]),
                          header=Header(stamp=self.stamp))

    def command(self, command):
        self.commands.append(command)

    def settings(self):
        return self._settings

    def configure(self, changes):
        if changes.max_effort is not None and changes.max_effort > 5.0:
            raise ValueError(f"max_effort={changes.max_effort} is above its limit 5.0")
        self._settings = ServoSettings(max_effort=changes.max_effort or self._settings.max_effort,
                                       max_velocity=self._settings.max_velocity,
                                       watchdog_timeout=self._settings.watchdog_timeout)
        return self._settings


def test_diagnostics_are_computed_in_the_component_from_the_drivers_state():
    driver = StateOnlyServo()
    assert not hasattr(driver, "diagnostics")
    servo = pt.ServoComponent(driver=driver)
    out = servo.update()
    assert out.diagnostics.level == "ok" and out.diagnostics.path == driver.name
    driver.next["fault"] = 33
    assert (servo.update().diagnostics.level, servo.state.diagnostics.code) == ("error", "ServoFault.33")
    driver.next.update(fault=0, temperature=95.0)
    assert servo.update().diagnostics.code == "OverTemperature"
    driver.next.update(temperature=30.0, effort=1.99)
    assert servo.update().diagnostics.code == "EffortSaturated"
    driver.next.update(effort=0.0, velocity=4.0)
    assert servo.update().diagnostics.code == "OverSpeed"
    driver.next.update(velocity=0.0)
    assert servo.update().diagnostics.level == "ok"


def test_a_stale_state_is_diagnosed_by_the_component():
    driver = StateOnlyServo()
    servo = pt.ServoComponent(driver=driver, stale_steps=3)
    driver.read = lambda: ServoState(name=("j1",), position=np.zeros(1), header=Header(stamp=1.0))
    codes = [servo.update().diagnostics.code for _ in range(5)]
    assert codes[:3] == ["", "", ""] and codes[-1] == "StateStale", codes


def test_the_component_health_mirrors_its_diagnostics():
    driver = StateOnlyServo()
    servo = pt.ServoComponent(driver=driver)
    driver.next["fault"] = 7
    servo.update()
    assert servo.state.diagnostics.level == "error"


def test_a_refused_configure_is_held_and_logged_never_raised():
    driver = StateOnlyServo()
    servo = pt.ServoComponent(driver=driver)
    out = servo.update(configure=ServoSettings(max_effort=9.0))
    assert "above its limit" in servo.state.refusal
    assert out.settings.max_effort == 2.0, "a refused configure publishes what reads back now"
    out = servo.update(configure=ServoSettings(max_effort=1.0))
    assert servo.state.refusal == "" and out.settings.max_effort == 1.0


def test_the_diagnostic_rules_are_pure_functions():
    config = pt.ServoComponent.Config()
    settings = ServoSettings(max_effort=2.0, max_velocity=3.0)

    def state(**values):
        return ServoState(name=("j1",), position=np.zeros(1), velocity=np.array([values.get("velocity", 0.0)]),
                          effort=np.array([values.get("effort", 0.0)]), header=Header(stamp=values.get("stamp", 1.0)))

    assert pt.servo_finding(state(), settings, config, unchanged_steps=0) is None
    assert pt.servo_finding(state(effort=-1.99), settings, config, unchanged_steps=0)[1] == "EffortSaturated"
    assert pt.servo_finding(state(), settings, config, unchanged_steps=config.stale_steps)[1] == "StateStale"
    assert pt.servo_finding(None, settings, config, unchanged_steps=0)[1] == "NoState"
    blank = Image(data=np.zeros((4, 4, 3), dtype=np.uint8), encoding="rgb8", header=Header(stamp=1.0))
    assert pt.camera_finding(blank, None, pt.CameraComponent.Config(), unchanged_steps=0)[1] == "BlankImage"


def test_a_driver_that_raises_on_read_is_an_error_diagnostic_not_a_crash():
    driver = StateOnlyServo()

    def broken():
        raise OSError("bus gone")

    driver.read = broken
    out = pt.ServoComponent(driver=driver).update()
    assert out.servo_state is None and out.diagnostics.level == "error" and out.diagnostics.code == "ReadFailed"
    assert "bus gone" in out.diagnostics.message


# ---------------------------------------------------------------------------------------------------- boundaries


def test_like_keras_imports_no_driver_package_and_no_robot_models():
    tree = ast.parse(MODULE_FILE.read_text())
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            imported.add(node.module)
    allowed_roots = {"like_keras", "robot_msgs", "__future__"} | set(sys.stdlib_module_names)
    assert not sorted(name for name in imported if name.split(".")[0] not in allowed_roots), imported
    source_root = MODULE_FILE.parents[0]
    for path in source_root.rglob("*.py"):
        text = path.read_text()
        for forbidden in ("import driver_", "from driver_"):
            assert forbidden not in text, f"{path.name} imports a driver package"


def test_importing_part_types_loads_no_robot_msgs_until_a_component_is_built():
    code = ("import sys, like_keras, like_keras.part_types; "
            "print(sorted(m for m in ('robot_msgs', 'numpy', 'robot_models') if m in sys.modules))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True,
                         env={**os.environ, "PYTHONPATH": str(MODULE_FILE.parents[1])}).stdout.strip()
    assert out == "[]", "the lean core: like_keras.part_types loads robot_msgs only when it runs"


def test_part_component_the_old_path_keeps_working_and_says_so():
    leaf = lkp.part_component(rm.IdealServo("j1"))
    out = leaf.update(command=ServoCommand(name=("j1",), position=np.array([0.0]), velocity=np.zeros(1)))
    assert isinstance(out.read, ServoState) and out.diagnostics.level == "ok"
    source = pathlib.Path(lkp.__file__).read_text()
    assert "WHY the old path" in source and "like_keras.part_types" in source


def test_the_diagnostic_thresholds_are_config_not_constants():
    servo = pt.ServoComponent(driver=StateOnlyServo(), max_temperature_c=50.0)
    assert servo.config.max_temperature_c == 50.0
    assert math.isfinite(pt.ServoComponent.Config().saturation_fraction)


def test_a_component_that_drops_commands_fails_the_conformance_suite():
    """The ruler can say no: a ServoComponent that never forwards its command fails robot_models' `command` check."""

    class Deaf(pt.ServoComponent):
        def forward(self, command, configure, utility_request):
            return super().forward(None, configure, utility_request)

    failed = {o.check for o in run_case(Case("deaf", rm.SERVO, make=lambda: ThroughServo(Deaf(driver=generic_servo()))))
              if o.result == "fail"}
    assert "command" in failed
