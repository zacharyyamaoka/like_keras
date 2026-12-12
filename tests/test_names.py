"""CONTRACT §15 A77 + A79: name ownership for any deployment. Holding a name is an flock on `<name>.lock` for the
process's life plus serving `<name>.sock`; a name may hold `:`. A79 (2026-12-11): there is no hand-over: a second
starter is refused while the name is held, CONTROL replace is refused and the running deployment keeps serving; to take
a name, stop its holder first (`lk stop`). Real processes (tests/names_support/owner.py), real sockets.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_names.py
"""

from __future__ import annotations

import json
import os
import pathlib
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest
from robot_msgs.std import Header

import like_keras as lk
from like_keras import names
from like_keras.attach import CONTROL, HELLO, REFUSED, frame, frames, request

OWNER = pathlib.Path(__file__).resolve().parent / "names_support" / "owner.py"
NAME = "usb:0483:5740:TEST01"  # a device-shaped name: like_keras gives the ':' no meaning


@pytest.fixture
def runtime(tmp_path, monkeypatch):
    directory = tmp_path / "rt"
    directory.mkdir()
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(directory))
    return directory


class Owner:
    """One owner process: its "ready"/"taken" lines are read on a thread."""

    def __init__(self, rows: pathlib.Path, *flags: str, name: str = NAME) -> None:
        self.process = subprocess.Popen([sys.executable, str(OWNER), name, str(rows), *flags], stdout=subprocess.PIPE,
                                        text=True, env=os.environ.copy())
        self.lines: list[str] = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self.process.stdout:
            self.lines.append(line.strip())

    def wait_line(self, prefix: str, count: int = 1, timeout_s: float = 20.0) -> str:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            found = [line for line in self.lines if line.startswith(prefix)]
            if len(found) >= count:
                return found[count - 1]
            if self.process.poll() is not None and len(found) < count:
                time.sleep(0.1)
                found = [line for line in self.lines if line.startswith(prefix)]
                if len(found) >= count:
                    return found[count - 1]
                raise AssertionError(f"owner {self.process.pid} exited {self.process.returncode}: {self.lines}")
            time.sleep(0.02)
        raise AssertionError(f"owner {self.process.pid} printed no {prefix!r} #{count}: {self.lines}")

    def stop(self) -> int:
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        return self.process.wait(timeout=20)


def served_pid(name: str = NAME) -> int:
    hello, _, connection = request(names.address(name))
    connection.close()
    return hello["pid"]


def test_a_name_may_hold_colons_and_is_refused_with_a_slash(runtime):
    assert names.address(NAME).endswith(f"/like_keras/{NAME}.sock")
    assert names.address("usb:0483:5740@1-3").endswith("usb:0483:5740@1-3.sock")
    for bad in ("a/b", "", ".hidden", "with space"):
        with pytest.raises(ValueError):
            names.check(bad)


def test_two_starters_racing_exactly_one_wins(runtime, tmp_path):
    owners = [Owner(tmp_path / f"rows{index}.jsonl") for index in range(4)]
    try:
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and sum(1 for o in owners if any(
                line.startswith(("ready", "taken")) for line in o.lines)) < 4:
            time.sleep(0.05)
        ready = [o for o in owners if any(line.startswith("ready") for line in o.lines)]
        taken = [o for o in owners if any(line.startswith("taken") for line in o.lines)]
        assert len(ready) == 1 and len(taken) == 3, [o.lines for o in owners]
        assert served_pid() == ready[0].process.pid
        assert names.holder(NAME)["pid"] == ready[0].process.pid
        assert all(o.process.wait(timeout=10) == 3 for o in taken)
    finally:
        for owner in owners:
            owner.stop()


def test_a_dead_owner_leaves_a_socket_file_that_the_next_owner_takes_over(runtime, tmp_path):
    first = Owner(tmp_path / "rows.jsonl")
    first.wait_line("ready")
    first.process.kill()  # SIGKILL: no stop runs, the socket file stays; the kernel drops the lock
    first.process.wait(timeout=10)
    assert (runtime / "like_keras" / f"{NAME}.sock").exists()
    assert names.holder(NAME) is None
    second = Owner(tmp_path / "rows.jsonl")
    try:
        second.wait_line("ready")
        assert served_pid() == second.process.pid
    finally:
        assert second.stop() in (0, -signal.SIGTERM)
    assert not (runtime / "like_keras" / f"{NAME}.sock").exists(), "a stopped owner removes its socket"


def test_a_plain_deployment_takes_its_system_name_with_the_same_lock(runtime):
    import importlib.util

    spec = importlib.util.spec_from_file_location("names_owner", OWNER)
    module = importlib.util.module_from_spec(spec)
    sys.modules["names_owner"] = module
    spec.loader.exec_module(module)
    first, second = module.build("/dev/null"), module.build("/dev/null")
    first.start()
    try:
        held = names.holder("echo_owner")
        assert held is not None and held["pid"] == os.getpid()
        with pytest.raises(RuntimeError, match="served by another running deployment"):
            second.start()
        with pytest.raises(names.NameTaken, match="held by pid"):
            names.Name.take("echo_owner")
    finally:
        first.stop()
    assert names.holder("echo_owner") is None


def test_v1_has_no_hand_over_api():
    """A79: replace / queue / EXIT_REPLACED are gone, so no caller can come to depend on a transfer again."""
    import inspect

    assert not hasattr(names, "EXIT_REPLACED") and not hasattr(names.Name, "wait_turn")
    assert set(inspect.signature(names.own).parameters) == {"name", "build", "ready", "stop", "by"}
    assert "replace" not in inspect.signature(names.Name.take).parameters


def _refusals(connection: socket.socket, timeout_s: float = 2.0) -> list[dict]:
    connection.settimeout(timeout_s)
    buffer, found = bytearray(), []
    try:
        while not found and (chunk := connection.recv(65536)):
            buffer += chunk
            found += [json.loads(payload) for kind, payload in frames(buffer) if kind == REFUSED]
    except (TimeoutError, OSError):
        pass
    return found


def test_control_replace_is_refused_and_the_running_deployment_keeps_serving(runtime, tmp_path):
    rows = tmp_path / "rows.jsonl"
    first = Owner(rows)
    first.wait_line("ready")
    try:
        connection = socket.socket(socket.AF_UNIX)
        connection.connect(names.socket_of(NAME))
        connection.sendall(frame(HELLO, b"{}") + frame(CONTROL, json.dumps({"replace": True, "by": "test"}).encode()))
        refused = _refusals(connection)
        connection.close()
        assert refused and "stop" in refused[0]["reason"], refused
        assert served_pid() == first.process.pid and first.process.poll() is None
        second = Owner(rows)  # a second starter: refused, never a hand-over
        second.wait_line("taken")
        assert second.process.wait(timeout=20) == 3
        assert served_pid() == first.process.pid
    finally:
        first.stop()


def test_a_stopped_name_is_free_for_the_next_starter(runtime, tmp_path):
    first = Owner(tmp_path / "rows.jsonl")
    first.wait_line("ready")
    assert first.stop() in (0, -signal.SIGTERM)
    second = Owner(tmp_path / "rows.jsonl")
    try:
        second.wait_line("ready")
        assert served_pid() == second.process.pid
    finally:
        second.stop()


def test_control_without_replace_is_refused(runtime, tmp_path):
    first = Owner(tmp_path / "rows.jsonl")
    first.wait_line("ready")
    try:
        connection = socket.socket(socket.AF_UNIX)
        connection.connect(names.socket_of(NAME))
        connection.sendall(frame(HELLO, b"{}") + frame(CONTROL, b"{}"))
        connection.settimeout(2.0)
        buffer, kinds = bytearray(), []
        while REFUSED not in kinds:
            buffer += connection.recv(65536)
            kinds += [kind for kind, _ in frames(buffer)]
        connection.close()
        assert served_pid() == first.process.pid
    finally:
        first.stop()
