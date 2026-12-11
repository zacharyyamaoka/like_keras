"""An output whose value has no wire layout (CONTRACT §7.1; since A78 primitives travel, so: an opaque object) must not
kill the attach socket.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_attach_unwired_port.py

WHY (2026-12-11, the real D405 owner): robot_components declares `status = Out(str)` on every standard component (its
WHY: robot_msgs has no status message). A client subscribing to `status` made codec.lkf raise inside the attach thread,
which died, and every client of that owner lost every port. A port that cannot travel is skipped (warned once); the
others keep flowing.
"""

from __future__ import annotations

import os
import socket
import struct
import tempfile
import time

import pytest
from robot_msgs.sensor import JointState

import like_keras as lk
from like_keras import codec
from like_keras.attach import DATA, SUB, frame, frames, request
from like_keras.component import In, Out


class Opaque:
    """No wire layout: not a message, not a primitive (A78), not an array."""


class Mixed(lk.Component):
    value = In(JointState, optional=True)
    status = Out(object)
    echo = Out(JointState)

    def forward(self, value):
        return Opaque(), JointState(name=("v",), position=[2.5])


@pytest.fixture
def runtime_dir(monkeypatch):
    with tempfile.TemporaryDirectory(prefix="lk-unwired-") as path:
        monkeypatch.setenv("XDG_RUNTIME_DIR", path)
        yield path


def echoes(connection: socket.socket, index: int, seconds: float) -> int:
    connection.settimeout(0.1)
    buffer, count, deadline = bytearray(), 0, time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            chunk = connection.recv(1 << 20)
        except (TimeoutError, socket.timeout):
            continue
        if not chunk:
            break
        buffer += chunk
        count += sum(1 for kind, payload in frames(buffer)
                     if kind == DATA and struct.unpack_from("<H", payload)[0] == index)
    return count


def test_an_unwired_port_is_skipped_and_the_other_ports_keep_flowing(runtime_dir, caplog):
    name = f"unwired_{os.getpid()}"
    s = lk.System(name)
    s.add(Mixed(), "box")
    s.expose(s.box.status, s.box.echo)
    deployment = lk.Deployment(s)
    deployment.place(s.box, hz=50)
    address = deployment.describe()["attach"]["socket"]
    deployment.start()
    _, sheet, reader = request(address)
    try:
        time.sleep(0.3)  # both ports have a cached value: the SUB path encodes at once
        reader.sendall(frame(SUB, b'["status", "echo"]'))
        index = list(sheet["exposed"]).index("echo")
        first = echoes(reader, index, 1.0)
        later = echoes(reader, index, 1.0)
        _, _, again = request(address)  # the socket still accepts a new client
        again.close()
    finally:
        reader.close()
        deployment.stop()
    assert first > 0 and later > 0, (first, later)
    assert sum("status" in r.getMessage() and "no wire layout" in r.getMessage() for r in caplog.records) == 1
