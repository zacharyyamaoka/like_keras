"""`lk send <part> <line>` and `lk attach <part>`: typing commands at a served part (report part-cli-2026-12-10, C + D's
hold rule), against a twin core only (robot_models' IdealServo behind like_keras.part.serve_hardware). No device.

What these tests hold the build to (written before it):
- one JSON object per command, always with `ok`, `line`, `at`; exit codes 0 ok, 2 refused, 3 no gateway or no answer,
  4 lease held, 5 stale; a hard deadline kills a CLI that hears nothing;
- a command gets an answer: a line the parser refuses is never written, and a command the PART refuses comes back as
  `refused` with the part's own reason, every time (today it is one log line nobody reads);
- `--hold <s>` (capped) keeps a one-shot command acting after the CLI exits, then the hold expires into a safe stop;
- a part is safe on writer loss: when its writer's lease lapses (a session SIGKILLed, a CLI gone), the part holds at
  the measured position (CONTRACT §9.3 R5, extended from the HardwareInterface to parts) instead of going silent and
  leaving the board's watchdog to decide;
- `lk attach <part>` reads stdin lines and answers each with one JSON line, holding the lease while it lives.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_part_cli.py
"""

from __future__ import annotations

import dataclasses
import json
import math
import os
import pathlib
import signal
import socket
import subprocess
import sys
import time
import uuid

import numpy as np
import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
ROBOT_MODELS = pathlib.Path(os.environ.get("ROBOT_MODELS_SRC", pathlib.Path.home() / "robot_models"))
# WHY robot_drivers too (robot_drivers PEP 0001, 2026-12-10): the part outsides moved there from robot_models.
ROBOT_DRIVERS = pathlib.Path(os.environ.get("ROBOT_DRIVERS_SRC", pathlib.Path.home() / "robot_drivers"))
for extra in (ROBOT_MODELS / "src", ROBOT_DRIVERS / "src"):
    if str(extra) not in sys.path:
        sys.path.insert(0, str(extra))

import robot_models.interfaces as rm  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402

import importlib  # noqa: E402

lk_attach = importlib.import_module("like_keras.attach")  # the module (the package attribute is lk.attach)
from like_keras import cli, console  # noqa: E402
from like_keras import part as lkp  # noqa: E402

SRC = pathlib.Path(lkp.__file__).resolve().parents[1]
LIMIT_DEG = 170.0
SLOW_RAD_S = 0.2  # 10° takes ~0.9 s, so "where it was when the hold expired" is far from the target


@dataclasses.dataclass(frozen=True)
class Comp:
    id: str
    type: str
    parent: str | None
    binds: dict = dataclasses.field(default_factory=dict)


@dataclasses.dataclass(frozen=True)
class Desc:
    name: str
    components: tuple


RD = Desc("one-joint/cell", (Comp("cell", "deployment", None), Comp("arm", "arm", "cell"),
                             Comp("s1", "integrated_servo", "arm", {"joint": "j1"})))


class LimitedServo(rm.IdealServo):
    """The twin servo, slowed, with a joint limit it refuses past (as a board's position limit), recording every
    command it accepted so a test can see what the part was told after its writer left."""

    def __init__(self, name: str, max_velocity: float = SLOW_RAD_S) -> None:
        super().__init__(name, max_velocity=max_velocity)
        self.commands: list[ServoCommand] = []

    def _command(self, command: ServoCommand) -> None:
        position = float(command.position[0])
        if math.isfinite(position) and abs(position) > math.radians(LIMIT_DEG):
            raise ValueError(f"position {math.degrees(position):g}° is past the joint's max {LIMIT_DEG:g}°")
        self.commands.append(command)
        super()._command(command)


@pytest.fixture
def core(request):
    servo = LimitedServo("j1", getattr(request, "param", SLOW_RAD_S))
    deployment = lkp.serve_hardware(lkp.hardware(RD, {"s1": servo}, name=f"cli_{uuid.uuid4().hex[:8]}"))
    deployment.start()
    try:
        yield deployment.describe()["attach"]["socket"], servo
    finally:
        deployment.stop()
        servo.close()


def send(capsys, address: str, *line: str) -> tuple[int, dict]:
    code = cli.main(["send", "arm.j1", *line, "--at", address])
    out = capsys.readouterr().out.strip().splitlines()
    assert len(out) == 1, f"one JSON object per command, got {out}"
    reply = json.loads(out[0])
    assert {"ok", "line", "at"} <= reply.keys() and reply["at"] == address, reply
    return code, reply


def lk(*arguments: str, **kwargs) -> subprocess.Popen:
    env = {**os.environ, "PYTHONPATH": os.pathsep.join([str(SRC), str(ROBOT_MODELS / "src"), str(ROBOT_DRIVERS / "src")])}
    return subprocess.Popen([sys.executable, "-m", "like_keras.cli", *arguments], env=env, text=True,
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, **kwargs)


def position_deg(servo: LimitedServo) -> float:
    return math.degrees(float(servo.read().position[0]))


def wait_for(predicate, timeout_s: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


def is_hold(command: ServoCommand, servo: LimitedServo) -> bool:
    """A hold at the measured position: zero velocity, position where the joint is, not a typed target."""
    return (command.velocity is not None and float(command.velocity[0]) == 0.0 and command.mode is None
            and abs(float(command.position[0]) - float(servo.read().position[0])) < math.radians(0.05))


# ---------------------------------------------------------------------------------------------------- answers


def test_send_moves_and_answers_in_one_json_line(capsys, core):
    address, servo = core
    code, reply = send(capsys, address, "pos", "10deg", "--hold", "10s", "--wait", "--timeout", "10s")
    assert code == 0 and reply["ok"], reply
    assert reply["line"] == "pos 10deg --hold 10s --wait --timeout 10s" and reply["part"] == "arm.j1"
    assert reply["sent"]["position_deg"] == pytest.approx(10.0)
    assert reply["read"]["position_deg"] == pytest.approx(10.0, abs=0.5), "--wait returns once read settles"
    assert reply["held_until_s"] == 10.0 and reply["ms"] > 0


def test_a_bad_line_is_refused_before_anything_is_written(capsys, core):
    address, servo = core
    code, reply = send(capsys, address, "pos", "10")
    assert code == 2 and not reply["ok"] and reply["exit"] == 2
    assert reply["refused"] == "10 has no unit: say 10deg or 10rad"
    time.sleep(0.1)
    assert servo.commands == [], "a refused line is never written"


def test_a_command_the_part_refuses_is_answered_every_time(capsys, core):
    address, servo = core
    for _ in range(2):  # WHY twice: the part logged a repeated refusal once, so the second went unheard
        code, reply = send(capsys, address, "pos", "200deg")
        assert code == 2 and not reply["ok"], reply
        assert "past the joint's max 170°" in reply["refused"], reply
    assert servo.commands == []


def test_a_refused_utility_and_a_done_one(capsys, core):
    address, _ = core
    code, reply = send(capsys, address, "run", "check_comms")
    assert code == 0 and reply["ok"] and reply["status"] == "done", reply
    code, reply = send(capsys, address, "set", "max_effort", "50Nm")
    assert code == 2 and "max_effort" in reply["refused"], reply


def test_no_gateway_is_exit_3(capsys):
    code = cli.main(["send", "arm.j1", "pos", "10deg", "--at", "unix:/nonexistent/lk-nobody.sock"])
    reply = json.loads(capsys.readouterr().out)
    assert code == 3 and reply["exit"] == 3 and "no gateway" in reply["refused"]


def test_a_gateway_that_never_answers_is_exit_3_within_the_deadline(tmp_path):
    path = tmp_path / "mute.sock"
    mute = socket.socket(socket.AF_UNIX)
    mute.bind(str(path))
    mute.listen(1)
    try:
        started = time.monotonic()
        process = lk("send", "arm.j1", "pos", "10deg", "--at", f"unix:{path}", "--timeout", "0.5s")
        out, _ = process.communicate(timeout=15)
        assert process.returncode == 3 and json.loads(out)["exit"] == 3
        assert time.monotonic() - started < 0.5 * 2 + 5 + 2, "killed by its own hard deadline at the latest"
    finally:
        mute.close()


# ---------------------------------------------------------------------------------------------------- hold, and writer loss


def test_the_hello_offers_the_hold_and_its_cap(core):
    address, _ = core
    hello, _, connection = lk_attach.request(address)
    connection.close()
    assert hello["hold_max_s"] == console.HOLD_MAX_S


@pytest.mark.parametrize("core", [0.05], indirect=True)  # 10° takes 3.5 s: the 2 s hold ends well short of it
def test_the_hold_expires_into_a_safe_stop(capsys, core):
    """WHY a 2 s hold on a slower servo (not 0.4 s): on a loaded host (load 60, nice 19) `lk send` takes up to 0.7 s
    to hear its answer, and the hold runs from when the gateway got it, so a short one could end before the CLI did."""
    address, servo = core
    started = time.monotonic()
    code, reply = send(capsys, address, "pos", "10deg", "--hold", "2s")
    assert code == 0 and reply["held_until_s"] == 2.0
    left = time.monotonic()  # the CLI has exited: only the hold keeps the command
    assert left - started < 1.5, "the CLI answered well inside the hold"
    time.sleep(0.15)
    assert float(servo.commands[-1].position[0]) == pytest.approx(math.radians(10.0)), "held after the CLI left"
    assert wait_for(lambda: is_hold(servo.commands[-1], servo), 5.0), "the hold expired into a hold at measured"
    assert time.monotonic() - started >= 2.0 - 0.05
    stopped_at = position_deg(servo)
    assert stopped_at < 9.0, "stopped where it was, not carried on to the target"
    count = len(servo.commands)
    time.sleep(0.5)
    assert len(servo.commands) > count, "the safe stop is a command stream (it feeds the board's watchdog)"
    assert position_deg(servo) == pytest.approx(stopped_at, abs=0.05) and is_hold(servo.commands[-1], servo)


def test_without_a_hold_the_command_ends_with_the_cli(capsys, core):
    address, servo = core
    code, _ = send(capsys, address, "pos", "10deg")
    assert code == 0
    assert wait_for(lambda: servo.commands and is_hold(servo.commands[-1], servo), 1.0)
    assert position_deg(servo) < 5.0


def test_a_part_holds_at_the_measured_position_when_its_writer_is_killed(core):
    address, servo = core
    session = lk("attach", "arm.j1", "--at", address)
    try:
        session.stdin.write("pos 10deg\n")
        session.stdin.flush()
        assert json.loads(session.stdout.readline())["ok"]
        time.sleep(0.2)
        assert float(servo.commands[-1].position[0]) == pytest.approx(math.radians(10.0))
        session.send_signal(signal.SIGKILL)  # no clean close: the lease lapses after lease_s
        session.wait(timeout=5)
        assert wait_for(lambda: is_hold(servo.commands[-1], servo), 2.0), "R5: hold where measured on writer loss"
        held = position_deg(servo)
        assert held < 9.0
        count = len(servo.commands)
        time.sleep(0.3)
        assert len(servo.commands) > count and position_deg(servo) == pytest.approx(held, abs=0.05)
    finally:
        if session.poll() is None:
            session.kill()
        session.wait(timeout=5)


def test_the_part_component_retracts_to_a_hold_at_the_measured_position():
    servo = LimitedServo("j1")
    leaf = lkp.part_component(servo, rm.SERVO)
    leaf.update(command=ServoCommand(name=("j1",), position=np.array([0.1]), velocity=np.zeros(1)))
    accepted = len(servo.commands)
    leaf.update()  # the writer's lease lapsed: the command input reads None
    assert len(servo.commands) == accepted + 1 and is_hold(servo.commands[-1], servo)
    hold = servo.commands[-1]
    leaf.update()
    assert servo.commands[-1] is hold, "one hold, re-sent each step, until the next command"
    fresh = LimitedServo("j1")
    lkp.part_component(fresh, rm.SERVO).update()
    assert fresh.commands == [], "a part never commanded is never commanded by its retract rule"


# ---------------------------------------------------------------------------------------------------- the session


def test_a_session_reads_stdin_and_answers_each_line_with_one_json_object(core):
    address, servo = core
    session = lk("attach", "arm.j1", "--at", address)
    out, err = session.communicate("pos 5deg\npos 10\nread\nrun check_comms\npos 200deg\n", timeout=30)
    replies = [json.loads(line) for line in out.splitlines()]
    assert session.returncode == 0, err
    assert [reply["ok"] for reply in replies] == [True, False, True, True, False], replies
    assert replies[1]["refused"] == "10 has no unit: say 10deg or 10rad" and replies[1]["exit"] == 2
    assert "position_deg" in replies[2]["read"] and replies[3]["status"] == "done"
    assert "170°" in replies[4]["refused"]
    assert all(reply["line"] for reply in replies) and all(reply["at"] == address for reply in replies)
    assert wait_for(lambda: is_hold(servo.commands[-1], servo), 1.0), "leaving released the lease: hold at measured"


def test_a_second_writer_is_told_who_holds_the_lease(capsys, core):
    address, _ = core
    # WHY --lease 1: the session must keep its lease while this test sends; a 0.25 s lease lapses when a starved
    # session (load 60, nice 19) misses its heartbeats, which is the lease working, not what this test is about
    session = lk("attach", "arm.j1", "--at", address, "--lease", "1")
    try:
        session.stdin.write("pos 5deg\n")
        session.stdin.flush()
        assert json.loads(session.stdout.readline())["ok"]
        code, reply = send(capsys, address, "pos", "20deg")
        assert code == 4 and reply["refused"] == "lease held" and "lk attach" in reply["holder"], reply
    finally:
        session.stdin.close()
        session.wait(timeout=10)
