"""The part command line's shared parser, `like_keras.console` (report reports/part-cli-2026-12-10.html, proposal C).

One grammar for every front end: `lk send <part> <line>`, the `lk attach <part>` session, and RobotDx's console, which
imports the same module, so a line copied from the console runs unchanged in a shell. What these tests hold it to
(written before it):
- degrees in, SI out: every physical value carries its unit (`10deg`, `30deg/s`, `0.5Nm`, `8ms`); a bare number is
  refused with the fix, never guessed;
- verbs come from the part's contract (servo: pos, vel, effort, stop, brake; set -> configure; run -> a utility);
- vendor verbs are aliases that name their source and expand to the generic line, which the reply shows;
- `--hold` is capped (HOLD_MAX_S); a refusal says why and what to type instead;
- pure: no socket, no file, no clock; `parse` needs no message package (RobotDx imports it in its server).

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_console.py
"""

from __future__ import annotations

import ast
import math
import pathlib

import pytest

from like_keras import console

SERVO = console.Part(name="j1", contract="servo", command_type="control/ServoCommand",
                     settings_type="control/ServoSettings", utilities=("check_comms", "reset", "identify"))
BELT = console.Part(name="belt", contract="conveyor", command_type="control/ServoCommand",
                    settings_type="python:robot_models.interfaces.conveyor.ConveyorSettings",
                    utilities=("check_comms", "reset", "identify"))
CAMERA = console.Part(name="front_camera", contract="camera/rgb", command_type="",
                      settings_type="sensor/CameraSettings", utilities=("check_comms", "reset"))


def refused(line: str, part: console.Part = SERVO) -> str:
    with pytest.raises(console.Refused) as caught:
        console.parse(line, part)
    return caught.value.reason


# ---------------------------------------------------------------------------------------------------- units


def test_degrees_in_si_out():
    parsed = console.parse("pos 10deg", SERVO)
    assert parsed.port == "command" and parsed.type_name == "control/ServoCommand"
    assert parsed.fields["name"] == ("j1",)
    assert parsed.fields["position"] == [pytest.approx(math.radians(10.0))]
    assert parsed.fields["velocity"] == [0.0], "a position target holds still there unless vel= says otherwise"
    assert parsed.shown == {"position_deg": pytest.approx(10.0), "velocity_deg_s": 0.0}


@pytest.mark.parametrize(("token", "radians"), [("10deg", math.radians(10)), ("0.1745rad", 0.1745),
                                                ("-0.25rev", -math.pi / 2), ("1e1deg", math.radians(10))])
def test_every_angle_unit_lands_in_radians(token, radians):
    assert console.parse(f"pos {token}", SERVO).fields["position"] == [pytest.approx(radians)]


def test_a_bare_number_is_refused_with_the_fix():
    assert refused("pos 10") == "10 has no unit: say 10deg or 10rad"
    assert "30deg/s" in refused("vel 30")


def test_a_wrong_kind_of_unit_is_refused():
    reason = refused("pos 10Nm")
    assert "Nm" in reason and "deg" in reason, reason


def test_vel_effort_and_the_gains():
    vel = console.parse("vel 30deg/s max=2Nm", SERVO)
    assert math.isnan(vel.fields["position"][0]), "velocity mode: no position target (NaN, as moteus)"
    assert vel.fields["velocity"] == [pytest.approx(math.radians(30))] and vel.fields["max_effort"] == [2.0]
    effort = console.parse("effort 0.5Nm", SERVO)
    assert effort.fields["feedforward_effort"] == [0.5] and effort.fields["stiffness"] == [0.0]
    gains = console.parse("pos 5deg vel=10deg/s kp=20Nm/rad kd=0.5Nms/rad", SERVO)
    assert gains.fields["stiffness"] == [20.0] and gains.fields["damping"] == [0.5]
    assert gains.fields["velocity"] == [pytest.approx(math.radians(10))]


def test_stop_and_brake_are_modes():
    assert console.parse("stop", SERVO).fields["mode"] == ("stop",)
    assert console.parse("brake", SERVO).fields["mode"] == ("brake",)


def test_a_belt_speaks_metres():
    parsed = console.parse("vel 20mm/s", BELT)
    assert parsed.fields["velocity"] == [pytest.approx(0.02)] and parsed.shown == {"velocity_mm_s": pytest.approx(20.0)}
    assert "mm" in refused("vel 20deg/s", BELT)


# ---------------------------------------------------------------------------------------------------- settings, utilities, reads


def test_set_is_configure_with_units():
    parsed = console.parse("set max_effort 2Nm max_velocity 90deg/s", SERVO)
    assert parsed.port == "configure" and parsed.type_name == "control/ServoSettings"
    assert parsed.fields == {"max_effort": 2.0, "max_velocity": pytest.approx(math.pi / 2)}
    camera = console.parse("set exposure 8ms gain 6dB", CAMERA)
    assert camera.fields == {"exposure_time": pytest.approx(0.008), "gain": 6.0}, "exposure: the short name"
    assert "max_effort" in refused("set torque 2Nm")


def test_run_is_a_utility_request_and_names_the_offered_ones():
    parsed = console.parse("run identify --dry-run", SERVO)
    assert parsed.port == "utility_request" and parsed.type_name == "interaction/CommandRequest"
    assert parsed.fields["verb"] == "identify" and parsed.fields["args"] == (1.0,)
    assert console.parse("run identify", SERVO).fields["args"] == ()
    assert "check_comms" in refused("run dance")


def test_read_and_get_write_nothing():
    for line in ("read", "get"):
        parsed = console.parse(line, SERVO)
        assert parsed.port is None and parsed.fields == {}


def test_a_sensor_takes_no_command():
    assert "front_camera" in refused("pos 10deg", CAMERA) and "set" in refused("pos 10deg", CAMERA)


def test_an_unknown_verb_lists_the_verbs():
    reason = refused("jump 3deg")
    assert all(verb in reason for verb in ("pos", "vel", "stop", "set", "run")), reason


# ---------------------------------------------------------------------------------------------------- options


def test_hold_wait_and_timeout():
    parsed = console.parse("pos 10deg --hold 3s --wait --timeout 2s", SERVO)
    assert parsed.hold_s == 3.0 and parsed.wait and parsed.timeout_s == 2.0
    assert console.parse("pos 10deg --hold 500ms", SERVO).hold_s == pytest.approx(0.5)
    assert console.parse("pos 10deg --hold 2", SERVO).hold_s == 2.0, "a flag's number is in seconds by its name"
    assert console.parse("pos 10deg", SERVO).hold_s is None


def test_the_hold_is_capped():
    reason = refused(f"pos 10deg --hold {console.HOLD_MAX_S * 2:g}s")
    assert f"{console.HOLD_MAX_S:g} s cap" in reason and "lk attach" in reason, reason
    assert "hold" in refused("pos 10deg --hold 0s")
    assert "hold" in refused("set max_effort 2Nm --hold 3s"), "a hold keeps a command; settings persist anyway"


# ---------------------------------------------------------------------------------------------------- vendor aliases


def test_a_tview_line_is_an_alias_that_shows_its_generic_line():
    parsed = console.parse("d pos 0.0278 0 nan", SERVO)
    assert parsed.alias_of and "tview" in parsed.alias_of
    assert parsed.verb == "pos" and parsed.generic.startswith("pos 10.008deg")
    assert parsed.fields["position"] == [pytest.approx(0.0278 * 2 * math.pi)]
    assert "max_effort" not in parsed.fields, "nan max torque: the board's own limit"
    assert console.parse("d stop", SERVO).fields["mode"] == ("stop",)
    assert console.parse("d pos nan 0.5 1", SERVO).verb == "vel", "no position target: a velocity line"


# ---------------------------------------------------------------------------------------------------- the message, and purity


def test_message_builds_the_robot_msgs_command():
    pytest.importorskip("robot_msgs")
    from robot_msgs.control import ServoCommand
    from robot_msgs.interaction import CommandRequest

    command = console.message(console.parse("pos 10deg", SERVO), stamp=1.5)
    assert isinstance(command, ServoCommand) and command.name == ("j1",)
    assert float(command.position[0]) == pytest.approx(math.radians(10)) and command.header.stamp == 1.5
    request = console.message(console.parse("run identify --dry-run", SERVO), request_id="r7")
    assert isinstance(request, CommandRequest) and request.request_id == "r7" and request.args == (1.0,)


def test_a_value_reads_back_in_display_units():
    np = pytest.importorskip("numpy")
    pytest.importorskip("robot_msgs")
    from robot_msgs.control import ServoState

    state = ServoState(name=("j1",), position=np.array([math.radians(9.96)]), velocity=np.array([math.radians(0.1)]),
                       effort=np.array([0.25]))
    assert console.shown(state, SERVO) == {"position_deg": pytest.approx(9.96), "velocity_deg_s": pytest.approx(0.1),
                                           "effort_nm": 0.25}


def test_console_is_pure():
    """No I/O and no robot package: RobotDx imports it in its server (A61: only the adapter names robot packages)."""
    tree = ast.parse(pathlib.Path(console.__file__).read_text())
    imported = {alias.name.split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.Import) for alias in node.names}
    imported |= {(node.module or "").split(".")[0] for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)}
    assert imported <= {"__future__", "dataclasses", "math", "re", "shlex", "typing", "collections", "like_keras"}, imported
    calls = {node.func.id for node in ast.walk(tree) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)}
    assert not calls & {"open", "print", "input"}, calls & {"open", "print", "input"}
