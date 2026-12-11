"""CONTRACT §15 A76: name ownership for any deployment (robot_drivers PEP 0006). Holding a name is an flock on
`<name>.lock` for the process's life plus serving `<name>.sock`; a replace request hands it over; the replaced owner
waits in line and takes it back; a name may hold `:`. Real processes (tests/names_support/owner.py), real sockets.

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
        # a plain deployment refuses replacement (D-Bus's default): nothing could rebuild it afterwards
        with pytest.raises(names.NameTaken, match="plain deployment"):
            names.Name.take("echo_owner", replace=True, timeout_s=2)
    finally:
        first.stop()
    assert names.holder("echo_owner") is None


class Counter(lk.Component):
    value = lk.Out(Header)

    def activate(self) -> None:
        self.count = 0

    def forward(self):
        self.count += 1
        return Header(stamp=float(self.count))


def test_replace_hands_over_a_writing_client_reconnects_and_the_queued_owner_takes_it_back(runtime, tmp_path):
    rows = tmp_path / "rows.jsonl"
    first = Owner(rows)
    first.wait_line("ready")
    client_system = lk.System("writer")
    arm = client_system.add(lk.attach(names.address(NAME)), "arm")
    counter = client_system.add(Counter(), "counter")
    client_system.wire(arm, command=counter.value)
    client = lk.Deployment(client_system)
    client.place(client_system.counter, client_system.arm, hz=50)
    client.start()
    second = None
    try:
        time.sleep(1.0)
        before = [json.loads(line) for line in rows.read_text().splitlines()]
        assert before and {row["pid"] for row in before} == {first.process.pid}, "the client writes to the first owner"
        second = Owner(rows, "--replace")
        second.wait_line("ready")
        assert served_pid() == second.process.pid
        time.sleep(2.0)
        after = [json.loads(line) for line in rows.read_text().splitlines()]
        assert any(row["pid"] == second.process.pid for row in after), (
            "the client reconnected and took its lease again at the new owner")
        assert first.process.poll() is None, "the replaced owner waits in line; it does not exit"
        # the new owner leaves: the queued one takes the name back, and the client follows it
        assert second.stop() in (0, -signal.SIGTERM)
        first.wait_line("ready", count=2)
        assert served_pid() == first.process.pid
        mark = len(rows.read_text().splitlines())
        time.sleep(2.0)
        back = [json.loads(line) for line in rows.read_text().splitlines()[mark:]]
        assert back and {row["pid"] for row in back} == {first.process.pid}
    finally:
        client.stop()
        if second is not None:
            second.stop()
        first.stop()


def test_a_writer_reads_replaced_not_silence(runtime, tmp_path):
    first = Owner(tmp_path / "rows.jsonl")
    first.wait_line("ready")
    try:
        _, sheet, connection = request(names.address(NAME))
        index = list(sheet["exposed"]).index("command")
        from like_keras import codec
        import struct

        connection.sendall(frame(HELLO, json.dumps({"client": "writer", "lease_s": 5.0}).encode())
                           + frame(5, struct.pack("<H", index) + codec.lkf(Header(stamp=1.0))))  # WRITE: takes it
        time.sleep(0.3)
        second = Owner(tmp_path / "rows.jsonl", "--replace")
        second.wait_line("ready")
        connection.settimeout(2.0)
        buffer, refused = bytearray(), []
        try:
            while chunk := connection.recv(65536):
                buffer += chunk
                refused += [json.loads(payload) for kind, payload in frames(buffer) if kind == REFUSED]
        except (TimeoutError, OSError):
            pass
        connection.close()
        assert any("replaced" in refusal["reason"] for refusal in refused), refused
        second.stop()
    finally:
        first.stop()


def test_without_a_queue_the_replaced_owner_exits_with_the_replaced_code(runtime, tmp_path):
    first = Owner(tmp_path / "rows.jsonl", "--no-queue")
    first.wait_line("ready")
    second = Owner(tmp_path / "rows.jsonl", "--replace")
    try:
        second.wait_line("ready")
        assert first.process.wait(timeout=20) == names.EXIT_REPLACED
    finally:
        second.stop()
        first.stop()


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
