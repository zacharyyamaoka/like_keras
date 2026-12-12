"""A reader that falls behind gets each port's NEWEST value; it is not dropped (CONTRACT §9.3 Readers, A81).

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_attach_keep_last.py

WHY (2026-12-11, io-monitor's stream latency, the real D405): a camera deployment publishes a 848x480 colour and depth Image
every tick (~80 frames a second, ~1.4 MB each); a Python reader that decodes them cannot keep up, its 16-frame send queue
filled within a second or two, and the deployment dropped it, so a viewer froze ~2 s, reconnected, and froze again. A reader
behind on a port now has its queued, not yet started frame of that port replaced by the newer one (ROS 2 KEEP_LAST depth 1,
Foxglove's server dropping old messages for a slow client): it never waits for the deployment, the deployment never waits for
it, and what it reads next is the newest value.
"""

from __future__ import annotations

import os
import struct
import tempfile
import time

import numpy as np
import pytest
from robot_msgs.sensor import Image
from robot_msgs.std import Header

import like_keras as lk
from like_keras import codec
from like_keras.attach import DATA, SUB, frame, frames, request
from like_keras.component import Out


class BigCamera(lk.Component):
    """A 600x600 RGB picture every step, its step count in the stamp."""

    image = Out(Image)

    def activate(self) -> None:
        self.count = 0
        self.pixels = np.zeros((600, 600, 3), np.uint8)

    def forward(self):
        self.count += 1
        return Image(data=self.pixels, encoding="rgb8", header=Header(stamp=float(self.count)))


@pytest.fixture
def runtime_dir(monkeypatch):
    with tempfile.TemporaryDirectory(prefix="lk-keeplast-") as path:
        monkeypatch.setenv("XDG_RUNTIME_DIR", path)
        yield path


def test_a_slow_reader_is_kept_and_reads_the_newest_value(runtime_dir):
    s = lk.System(f"keeplast_{os.getpid()}")
    s.add(BigCamera(), "camera")
    s.expose(s.camera.image)
    deployment = lk.Deployment(s)
    deployment.place(s.camera, hz=100)
    address = deployment.describe()["attach"]["socket"]
    deployment.start()
    _, sheet, reader = request(address)
    index = list(sheet["exposed"]).index("image")
    stamps: list[float] = []
    try:
        reader.sendall(frame(SUB, b'["image"]'))
        reader.settimeout(1.0)
        buffer = bytearray()
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            time.sleep(0.25)  # a slow reader: four reads a second against 100 published
            chunk = reader.recv(1 << 22)
            assert chunk, "the deployment dropped the slow reader"
            buffer += chunk
            for kind, payload in frames(buffer):
                if kind == DATA and struct.unpack_from("<H", payload)[0] == index:
                    stamps.append(codec.decode(payload[2:], Image).header.stamp)
        # still connected: it reads on at full speed
        reader.settimeout(0.5)
        start = time.monotonic()
        while time.monotonic() - start < 1.0:
            try:
                chunk = reader.recv(1 << 22)
            except TimeoutError:
                break
            assert chunk, "the deployment dropped the slow reader"
            buffer += chunk
            for kind, payload in frames(buffer):
                if kind == DATA and struct.unpack_from("<H", payload)[0] == index:
                    stamps.append(codec.decode(payload[2:], Image).header.stamp)
    finally:
        reader.close()
        deployment.stop()
    assert stamps == sorted(stamps), "a port's values arrive in order"
    assert len(stamps) >= 5
    # the newest it read is recent: far fewer frames behind than a full queue of every value would leave it
    assert stamps[-1] - stamps[0] > 200, (stamps[0], stamps[-1])
