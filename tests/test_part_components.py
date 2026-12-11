"""A robot part is a first-class like_keras component, and the hardware interface is a System tree of them (A59).

Zach, Daily Note 2026-11-29 (19:16): "agreed we need to be able to wire to each component... like arm_out = hw.arm(...)
so we call it just like a normal component basically"; "particularly like if its remote and stuff right!"; "Ok maybe it
should just be a component? as first class thing.. because we almost always want to be able to do like async comms...";
"The component then wraps the robot_model of it type thing I guess..."; "Remember the components are super light weight
basically zero functional code in them. all they do is add the call backs, buffers, etc they just deal with
communication and wiring."

What these tests hold the implementation to (written before it, committed red):
- one component class per robot_models Contract, generated from it: ports = the contract's surfaces;
- no part logic in the component: every output is the very object the wrapped part returned, the file imports no
  backend, and an ideal part and a HardwareInterface-adapted one sit in the same class with no change;
- `hardware(rd, parts)` is a System mirroring the description: `hw.arm`, `hw.arm.j1`, `hw.front_camera`, and
  `arm_out = hw.arm(...)` / `hw.arm.j1(...)` wire inside a larger System like any component;
- remote: the same tree served by a core and attached from a script (attach.py's socket, lease and fingerprint), and
  one script runs unchanged in-process and attached.

robot_models is not a like_keras dependency (lean core): its source is put on sys.path here, as the
hardware_interface_agent probes do. No device is opened (BAM_LANE_NO_DEVICES=1).

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_part_components.py
"""

from __future__ import annotations

import ast
import dataclasses
import math
import os
import pathlib
import sys
import uuid

import numpy as np
import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
ROBOT_MODELS = pathlib.Path(os.environ.get("ROBOT_MODELS_SRC", pathlib.Path.home() / "robot_models"))
# WHY robot_drivers too (robot_drivers PEP 0001, 2026-12-10): the part outsides moved there; robot_models.interfaces'
# outside names are aliases of it.
ROBOT_DRIVERS = pathlib.Path(os.environ.get("ROBOT_DRIVERS_SRC", pathlib.Path.home() / "robot_drivers"))
for extra in (ROBOT_MODELS / "src", ROBOT_MODELS / "tests", ROBOT_DRIVERS / "src", ROBOT_DRIVERS / "tests"):
    if str(extra) not in sys.path:
        sys.path.insert(0, str(extra))

import robot_models.interfaces as rm  # noqa: E402
from robot_msgs.control import ServoCommand, ServoState  # noqa: E402
from robot_msgs.interaction import CommandRequest, UserResponse  # noqa: E402
from robot_msgs.sensor import CameraSettings, Image  # noqa: E402
from robot_msgs.std import DiagnosticRecord, Header  # noqa: E402

import like_keras as lk  # noqa: E402
from like_keras import part as lkp  # noqa: E402
from like_keras.component import type_name  # noqa: E402
from like_keras.hardware_interface import DescriptionMismatch  # noqa: E402

PART_FILE = pathlib.Path(lkp.__file__)


# ---------------------------------------------------------------------------------------------------- a description


@dataclasses.dataclass(frozen=True)
class Comp:
    """The fields of a description component the builder reads (bam_rack_twin's Component has these and more)."""

    id: str
    type: str
    parent: str | None
    binds: dict = dataclasses.field(default_factory=dict)


@dataclasses.dataclass(frozen=True)
class Desc:
    name: str
    components: tuple


RD = Desc("two-joint/cell", (
    Comp("cell", "deployment", None),
    Comp("arm", "arm", "cell"),
    Comp("s1", "integrated_servo", "arm", {"joint": "j1"}),
    Comp("s1_encoder", "encoder", "s1", {"joint": "j1"}),  # inside the servo part: not a node of its own
    Comp("s1_motor", "bldc_motor", "s1"),
    Comp("s2", "integrated_servo", "arm", {"joint": "j2"}),
    Comp("front_camera", "camera", "cell"),
    Comp("lamp", "light", "cell"),  # no part type, no parts under it: not in the tree
))


def ideal_parts():
    return {"s1": lambda: rm.IdealServo("j1"), "s2": lambda: rm.IdealServo("j2", initial_rad=0.2),
            "front_camera": lambda: rm.IdealCamera("front_camera", "rgb")}


def unique(prefix: str) -> str:
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


# ---------------------------------------------------------------------------------------------------- one class per contract


def test_one_component_class_per_contract_with_the_contracts_surfaces_as_ports():
    for key, contract in rm.CONTRACTS.items():
        cls = lkp.part_class(contract)
        assert cls is lkp.part_class(contract), "generated once per contract, then reused"
        assert issubclass(cls, lk.Component) and cls.__module__ == "like_keras.part"
        assert getattr(lkp, cls.__name__) is cls, "importable as module:qualname (the datasheet's impl)"
        ports = {name: (port.output, type_name(port.type)) for name, port in cls._lk_ports.items()
                 if name not in ("log", "health", "metrics")}
        expected = {
            "read": (True, type_name(contract.read_type)),
            "settings": (True, type_name(contract.settings_type)),
            "configure": (False, type_name(contract.settings_type)),
            "diagnostics": (True, "std/DiagnosticRecord"),
            "utility_request": (False, "interaction/CommandRequest"),
            "utility_response": (True, "interaction/UserResponse"),
        }
        if contract.command_type is not None:
            expected["command"] = (False, type_name(contract.command_type))
        assert ports == expected, key
        for name in ("configure", "utility_request", *(("command",) if contract.command_type else ())):
            assert cls._lk_ports[name].optional, f"{key}.{name}: a part nobody drives still steps"
        assert cls._lk_ports["configure"].fresh and cls._lk_ports["utility_request"].fresh, "one request, one call"
        assert not cls._lk_ports.get("command") or not cls._lk_ports["command"].fresh, "a command is a held stream"


def test_a_sensor_has_no_command_port():
    camera = lkp.part_class(rm.CAMERA_RGB)
    assert "command" not in camera._lk_ports and "configure" in camera._lk_ports


# ---------------------------------------------------------------------------------------------------- zero part logic


class Spy:
    """A part that answers every call with a fresh sentinel object and records each call, so the test can tell
    whether the component passed the part's own answers on untouched."""

    simulated = True
    settings_type = rm.ServoSettings
    command_type = ServoCommand

    def __init__(self, name="j1"):
        self.name, self.calls = name, []

    def _note(self, call, *args, **kwargs):
        self.calls.append((call, args, kwargs))

    def read(self):
        self._note("read")
        self.last_read = ServoState(name=(self.name,), position=np.array([0.1]), velocity=np.zeros(1), effort=np.zeros(1))
        return self.last_read

    def command(self, command):
        self._note("command", command)

    def status(self):
        return "operational"

    def diagnostics(self):
        self._note("diagnostics")
        self.last_diag = DiagnosticRecord(header=Header(stamp=1.0), path=self.name, level="ok", mode="operational")
        return self.last_diag

    def settings(self):
        self._note("settings")
        self.last_settings = rm.ServoSettings(max_effort=3.0)
        return self.last_settings

    def configure(self, changes):
        self._note("configure", changes)
        self.last_settings = rm.ServoSettings(max_effort=changes.max_effort)
        return self.last_settings

    def utilities(self):
        return rm.servo.UTILITIES

    def run(self, name, *, dry_run=False):
        self._note("run", name, dry_run=dry_run)
        if name not in {u.name for u in rm.servo.UTILITIES}:
            raise KeyError(f"{self.name!r} offers no utility {name!r}")
        return rm.UtilityResult(name, True, "spy ran it", dry_run=dry_run, values={"ticks": 3, "label": "x"})

    def close(self):
        self._note("close")


def request(verb: str, *, dry_run: bool = False, request_id: str = "r1") -> CommandRequest:
    return CommandRequest(header=Header(stamp=0.0), request_id=request_id, source="test", text=verb, verb=verb,
                          args=(1.0,) if dry_run else ())


def test_every_output_is_the_parts_own_answer_untouched():
    spy = Spy()
    leaf = lkp.part_component(spy, rm.SERVO)
    command = ServoCommand(name=("j1",), position=np.array([0.3]), velocity=np.zeros(1))
    out = leaf.update(command=command)
    assert ("command", (command,), {}) in spy.calls and out.read is spy.last_read and out.diagnostics is spy.last_diag
    assert out.settings is spy.last_settings, "the first step publishes the settings as they read"
    changes = rm.ServoSettings(max_effort=2.0)
    out = leaf.update(configure=changes)
    assert ("configure", (changes,), {}) in spy.calls and out.settings is spy.last_settings
    assert out.settings.max_effort == 2.0
    out = leaf.update()
    assert out.settings is None, "settings are published when they may have changed, not every tick"


def test_a_utility_request_is_a_call_of_run_and_its_result_streams_back_as_a_user_response():
    spy = Spy()
    leaf = lkp.part_component(spy, rm.SERVO)
    out = leaf.update(utility_request=request("identify", dry_run=True, request_id="id-7"))
    assert ("run", ("identify",), {"dry_run": True}) in spy.calls
    response = out.utility_response
    assert isinstance(response, UserResponse) and response.request_id == "id-7" and response.status == "done"
    assert response.text == "spy ran it"
    result = lkp.utility_result(response)
    assert result == rm.UtilityResult("identify", True, "spy ran it", dry_run=True, values={"ticks": 3, "label": "x"})
    refused = leaf.update(utility_request=request("dance", request_id="id-8")).utility_response
    assert refused.status == "refused" and "dance" in refused.text and refused.request_id == "id-8"


def test_the_component_file_imports_no_backend():
    tree = ast.parse(PART_FILE.read_text())
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            imported.add(node.module)
    allowed_roots = {"like_keras", "robot_msgs", "__future__"} | set(sys.stdlib_module_names)
    foreign = sorted(name for name in imported if name.split(".")[0] not in allowed_roots
                     and name != "robot_models.interfaces")
    assert not foreign, f"part.py imports a backend or an implementation: {foreign}"
    assert not any(name.startswith(("robot_models.interfaces.", "sim2real", "mujoco", "moteus", "bam_"))
                   for name in imported)
    for forbidden in ("Ideal", "HardwareInterfaceServo", "HardwareInterfaceCamera", "Mujoco", "Analytical"):
        assert forbidden not in PART_FILE.read_text(), f"part.py names an implementation: {forbidden}"


def test_importing_like_keras_still_loads_no_robot_msgs():
    import subprocess

    code = "import sys, like_keras, like_keras.part; print(sorted(m for m in ('robot_msgs', 'numpy', 'robot_models') if m in sys.modules))"
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True,
                         env={**os.environ, "PYTHONPATH": str(PART_FILE.parents[1])}).stdout.strip()
    assert out == "[]", "the lean core: the part module loads robot_msgs only when a part is wrapped"


def test_an_ideal_part_and_a_hardware_interface_adapted_part_need_no_component_change():
    from test_part_conformance import loopback_servo  # robot_models' own robot_msgs-loopback HardwareInterface servo

    ideal, adapted = rm.IdealServo("hinge"), loopback_servo()
    leaves = [lkp.part_component(part, rm.SERVO) for part in (ideal, adapted)]
    assert type(leaves[0]) is type(leaves[1]) is lkp.part_class(rm.SERVO)
    command = ServoCommand(name=("hinge",), position=np.array([0.05]), velocity=np.zeros(1))
    for leaf in leaves:
        for _ in range(20):
            out = leaf.update(command=command)
        assert out.read.name == ("hinge",) and float(out.read.position[0]) == pytest.approx(0.05, abs=1e-6)


def test_the_contract_is_found_from_the_part_when_not_given():
    assert type(lkp.part_component(rm.IdealServo("j1"))) is lkp.part_class(rm.SERVO)
    assert type(lkp.part_component(rm.IdealCamera("c", "rgbd"))) is lkp.part_class(rm.CAMERA_RGBD)
    assert type(lkp.part_component(rm.IdealGripper("claw"))) is lkp.part_class(rm.GRIPPER)


# ---------------------------------------------------------------------------------------------------- the tree


def test_the_tree_mirrors_the_description():
    hw = lkp.hardware(RD, ideal_parts())
    assert isinstance(hw, lk.System) and hw._lk.name == "two_joint_cell"
    assert sorted(hw._children) == ["arm", "front_camera"]
    assert isinstance(hw.arm, lk.System) and sorted(hw.arm._children) == ["j1", "j2"]
    assert type(hw.arm.j1) is lkp.part_class(rm.SERVO) and type(hw.front_camera) is lkp.part_class(rm.CAMERA_RGB)
    assert hw.arm.j1.part.name == "j1" and hw.front_camera.part.kind == "rgb"
    assert "arm__j1__read" in hw._exposed and "arm__j1__command" in hw._exposed and "front_camera__read" in hw._exposed
    assert "j2__utility_request" in hw.arm._exposed


def test_the_tree_refuses_a_hole_and_a_stray_part():
    parts = ideal_parts()
    del parts["s2"]
    with pytest.raises(KeyError, match=r"s2.*no part"):
        lkp.hardware(RD, parts)
    with pytest.raises(KeyError, match=r"wrist.*no such component"):
        lkp.hardware(RD, {**ideal_parts(), "wrist": lambda: rm.IdealServo("wrist")})
    with pytest.raises(ValueError, match=r"s1_encoder.*inside part s1"):
        lkp.hardware(RD, {**ideal_parts(), "s1_encoder": lambda: rm.IdealEncoder("j1")})
    with pytest.raises(ValueError, match=r"j1.*names 'hinge'"):
        lkp.hardware(RD, {**ideal_parts(), "s1": lambda: rm.IdealServo("hinge")})


# ---------------------------------------------------------------------------------------------------- the script


class Driver(lk.Component):
    """Drives one joint to TARGET, asks it to identify itself once, and keeps what it saw (read after stop)."""

    TARGET = 0.25

    joint_state = lk.In(ServoState)
    response = lk.In(UserResponse, fresh=True)
    command = lk.Out(ServoCommand)
    request = lk.Out(CommandRequest)

    def activate(self):
        self.states, self.responses, self.asked = [], [], False

    def forward(self, joint_state, response):
        if response is not None:
            self.responses.append(response)
        ask = None
        if joint_state is not None:
            self.states.append(joint_state)
            if not self.asked and abs(float(joint_state.position[0]) - self.TARGET) < 0.01:
                self.asked = True
                ask = request("check_comms", request_id="drv-1")
        name = joint_state.name if joint_state is not None else ("j1",)
        return ServoCommand(name=name, position=np.array([self.TARGET]), velocity=np.zeros(1)), ask


class Tuner(lk.Component):
    """Sets the camera's exposure once and keeps the settings it reads back."""

    settings = lk.In(CameraSettings, fresh=True)
    configure = lk.Out(CameraSettings)

    def activate(self):
        self.seen, self.sent = [], False

    def forward(self, settings):
        if settings is not None:
            self.seen.append(settings)
        if self.sent:
            return None
        self.sent = True
        return CameraSettings(exposure_time=0.004)


def script(hw, seconds: float = 1.5):
    """THE script: the same lines whether `hw` is the in-process tree or a tree attached to a core."""
    with lk.System(unique("cell")) as cell:
        driver, tuner = Driver(), Tuner()
        j1_out = hw.arm.j1(command=driver.command, utility_request=driver.request)  # a part, called like a component
        driver(joint_state=j1_out.read, response=j1_out.utility_response)
        camera_out = hw.front_camera(configure=tuner.configure)
        tuner(settings=camera_out.settings)
    dep = lk.Deployment(cell)
    dep.place(cell.driver, cell.tuner, hz=50)
    dep.place(cell.hw, hz=100)
    dep.start(until=seconds)
    dep.stop()
    return driver, tuner


def check_script(driver, tuner):
    final = float(driver.states[-1].position[0])
    assert final == pytest.approx(Driver.TARGET, abs=0.01), final
    done = [r for r in driver.responses if r.request_id == "drv-1"]
    assert done and done[-1].status == "done", [(r.status, r.text) for r in driver.responses]
    assert lkp.utility_result(done[-1]).name == "check_comms" and lkp.utility_result(done[-1]).ok
    assert tuner.seen and tuner.seen[-1].exposure_time == pytest.approx(0.004)


def test_a_part_and_a_subtree_wire_inside_a_larger_system_like_any_component():
    hw = lkp.hardware(RD, ideal_parts(), name=unique("hw"))
    with lk.System(unique("cell")) as cell:
        driver, tuner = Driver(), Tuner()
        arm_out = hw.arm(j1__command=driver.command, j1__utility_request=driver.request)  # a subtree, called
        driver(joint_state=arm_out.j1__read, response=hw.arm.j1.utility_response)  # or the part's port, addressed
        tuner(settings=hw.front_camera.settings)
        hw.front_camera(configure=tuner.configure)
    assert cell.hw is hw and hw._lk.parent is cell
    dep = lk.Deployment(cell)
    dep.place(cell.driver, cell.tuner, hz=50)
    dep.place(cell.hw, hz=100)
    dep.start(until=1.5)
    dep.stop()
    check_script(driver, tuner)


def test_the_script_runs_in_process():
    check_script(*script(lkp.hardware(RD, ideal_parts(), name=unique("hw"))))


def test_the_same_script_runs_attached_to_a_core():
    core = lkp.serve_hardware(lkp.hardware(RD, ideal_parts(), name=unique("core")))
    core.start()
    try:
        address = core.describe()["attach"]["socket"]
        hw = lkp.attach_hardware(address, RD)
        assert sorted(hw._children) == ["arm", "front_camera"] and sorted(hw.arm._children) == ["j1", "j2"]
        assert type(hw.arm.j1)._lk_ports.keys() == lkp.part_class(rm.SERVO)._lk_ports.keys()
        check_script(*script(hw))
    finally:
        core.stop()


def test_attaching_with_another_description_is_refused_before_anything_is_written():
    core = lkp.serve_hardware(lkp.hardware(RD, ideal_parts(), name=unique("core")))
    core.start()
    try:
        address = core.describe()["attach"]["socket"]
        other = Desc("two-joint/cell", tuple(c for c in RD.components if c.id != "front_camera"))
        with pytest.raises(DescriptionMismatch, match="front_camera"):
            lkp.attach_hardware(address, other)
    finally:
        core.stop()


def test_ports_without_a_wire_layout_stay_off_the_socket_and_are_named():
    core = lkp.serve_hardware(lkp.hardware(RD, ideal_parts(), name=unique("core")))
    try:
        sheet = core.describe()
        assert "arm__j1__read" in sheet["exposed"] and "front_camera__settings" in sheet["exposed"]
        assert "arm__j1__settings" not in sheet["exposed"], "ServoSettings is not a robot_msgs message yet"
        assert "front_camera__read" not in sheet["exposed"], "the codec drops an Image's dtype and shape"
        left = lkp.off_the_socket(core)
        assert "arm__j1__settings" in left and "ServoSettings" in left["arm__j1__settings"]
        assert "Image" in left["front_camera__read"]
    finally:
        core.stop()


def test_a_long_utility_on_one_part_does_not_stall_another_part_served_beside_it():
    core = lkp.serve_hardware(lkp.hardware(RD, ideal_parts(), name=unique("core")))
    groups = core.describe()["groups"]
    assert all(len(group["order"]) == 1 for group in groups), "each part steps in its own group"
    assert {group["hz"] for group in groups if group["order"][0].endswith((".j1", ".j2"))} == {100.0}
    core.stop()


def test_an_identify_moves_the_joint_and_reports_the_wiggle():
    servo = rm.IdealServo("j1")
    leaf = lkp.part_component(servo, rm.SERVO)
    response = leaf.update(utility_request=request("identify")).utility_response
    result = lkp.utility_result(response)
    assert response.status == "done" and result.ok and result.values["ticks"] == 300
    assert result.values["peak_to_peak_deg"] == pytest.approx(10.0, abs=0.5) and math.isfinite(result.values["end_error_deg"])
