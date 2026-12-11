"""The attach socket carries `log` beside `health` and `metrics` (CONTRACT §8; §15 A30: log lines reach attach): every
component's LogRecord, and the socket's own (a lease granted / released), on lk.facilities.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_attach_log.py

WHY (Zach, 2026-11-28, hardware_interface_agent): a remote client of an always-on core must find the core's logs where it finds
its health and metrics; before this, lk.facilities carried health and metrics only, so a remote client got no LogRecord.
"""

from __future__ import annotations

import json
import os
import socket
import struct
import tempfile
import time

import pytest
from robot_msgs.sensor import JointState

import like_keras as lk
from like_keras import codec
from like_keras.attach import DATA, FACILITIES, FACILITY_PORT, HELLO, SUB, WRITE, frame, frames, request
from like_keras.component import In, Out, message_type

from kpi.support.reporting import Reporting, ports  # A75: a component's log port is its domain's (the ruler's here)


class Talker(Reporting, lk.Component):
    """Logs a warning every time a new value arrives. Its log is a monitor port it declares (A75): lk.facilities
    carries every component's monitor streams."""

    value = In(JointState)
    echo = Out(JointState)
    log, health, metrics = ports()

    def activate(self) -> None:
        self._last = None

    def forward(self, value):
        if value is not None and value is not self._last:
            self._last = value
            self.log.warning("got %s", float(value.position[0]))
        return value, None, None, None


@pytest.fixture
def runtime_dir(monkeypatch):
    with tempfile.TemporaryDirectory(prefix="lk-log-") as path:
        monkeypatch.setenv("XDG_RUNTIME_DIR", path)
        yield path


def logs_from(connection: socket.socket, seconds: float, want) -> list:
    kind = message_type("std/LogRecord")
    wanted = codec.schema_hash(kind)
    connection.settimeout(0.1)
    buffer, found, deadline = bytearray(), [], time.monotonic() + seconds
    while time.monotonic() < deadline and not want(found):
        try:
            chunk = connection.recv(1 << 20)
        except (TimeoutError, socket.timeout):
            continue
        buffer += chunk
        for k, payload in frames(buffer):
            if k == DATA and struct.unpack_from("<H", payload)[0] == FACILITY_PORT and struct.unpack_from("<Q", payload, 10)[0] == wanted:
                found.append(codec.decode(payload[2:], kind))
    return found


def test_component_logs_and_the_sockets_own_reach_a_facilities_subscriber(runtime_dir):
    name = f"talk_{os.getpid()}"
    s = lk.System(name)
    s.add(Talker(), "box")
    s.expose(s.box.value, s.box.echo)
    dep = lk.Deployment(s)
    dep.place(s.box, hz=100)
    address = dep.describe()["attach"]["socket"]
    dep.start()
    _, sheet, reader = request(address)
    try:
        reader.sendall(frame(SUB, b'["' + FACILITIES.encode() + b'"]'))
        time.sleep(0.2)  # the SUB lands before the write below
        # a raw WRITE takes the lease (the socket logs it) and the component logs the value it got
        client = socket.socket(socket.AF_UNIX)
        client.connect(address.removeprefix("unix:"))
        client.sendall(frame(HELLO, json.dumps({"client": "test writer", "lease_s": 0.25}).encode()))
        index = list(sheet["exposed"]).index("value")
        client.sendall(frame(WRITE, struct.pack("<H", index) + codec.lkf(JointState(name=("v",), position=[1.5]))))
        records = logs_from(reader, 5.0, lambda found: any("granted" in r.message for r in found)
                            and any(r.message == "got 1.5" for r in found))
        client.close()
        records += logs_from(reader, 3.0, lambda found: any("released" in r.message for r in found))
    finally:
        reader.close()
        dep.stop()
    paths = {r.path for r in records}
    assert f"{name}.box" in paths and name in paths, paths
    mine = [r for r in records if r.path == f"{name}.box"]
    assert "got 1.5" in {r.message for r in mine}
    assert any(r.level == 30 for r in mine)  # stdlib numbers cross the socket as sent
    own = [r.message for r in records if r.path == name]
    assert any("lease on 'value' granted to test writer" in m for m in own), own
    assert any("lease on 'value' released" in m for m in own), own
