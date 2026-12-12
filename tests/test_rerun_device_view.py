"""The Rerun backend draws a device: its pictures, its depth as a point cloud, and every field of its state as a plot.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras pytest -q tests/test_rerun_device_view.py

What is pinned (Zach, 2026-12-11, RobotDx: "open this driver or whatever it is within rerun ... the standard viewer basically for
it"): an Image message (by its fields `data` + `encoding`, never by port name) is a picture at `images/<port>`, a depth encoding a
DepthImage; a frame the proxy hands again (same stamp) is one row, an empty (idle camera, 0 x 0) one is none; a CameraInfo
(`width`, `height`, `k`) puts the depth under a Pinhole at `scene/<component>` so a 3D view shows it as a point cloud; the
`layout="device"` blueprint has one Spatial2DView per picture, a Spatial3DView when there is a cloud, and one TimeSeriesView per
field of the state; `focus="can14"` keeps only the ports of that one part. An attached reader survives a value it cannot decode
(a deployment built against an older message): that port goes quiet with a log line, the others keep flowing.
Rows are read back with `rerun rrd print` (an oracle outside like_keras), as tests/test_data_recorder.py does.
"""

from __future__ import annotations

import pathlib
import re
import subprocess
import sys
import time

import numpy as np
import pytest
from robot_msgs.control import ServoState
from robot_msgs.sensor import CameraInfo, Image
from robot_msgs.std import Header

import like_keras as lk
from like_keras.data_recorder import DataRecorder

from test_data_recorder import Memory, rows_per_entity

rr = pytest.importorskip("rerun")
from like_keras.data_recorder import Rerun  # noqa: E402

H, W = 6, 8


class Camera(lk.Component):
    """An RGBD camera's ports (robot_components' RgbdCameraComponent names): a new frame every other step."""

    current_state = lk.Out(Image)
    depth = lk.Out(Image)
    camera_info = lk.Out(CameraInfo)

    def activate(self):
        self._step = 0

    def forward(self):
        self._step += 1
        if self._step == 1:  # an idle camera's first read: no pixels
            return Image(data=np.zeros((0, 0, 3), np.uint8), encoding="bgr8"), None, None
        stamp = 100.0 + self._step // 2  # WHY //2: each frame is handed twice, as an attach proxy re-sends its latest
        colour = np.full((H, W, 3), self._step % 255, np.uint8)
        depth = np.full((H, W), 0.5, np.float32)
        info = CameraInfo(width=W, height=H, k=np.array([[4.0, 0, W / 2], [0, 4.0, H / 2], [0, 0, 1]]))
        return (Image(data=colour, encoding="bgr8", header=Header(stamp=stamp)),
                Image(data=depth, encoding="32FC1", header=Header(stamp=stamp)), info)


class Bus(lk.Component):
    """A CAN bus deployment's shape: one ServoState Out per board."""

    can1 = lk.Out(ServoState)
    can14 = lk.Out(ServoState)

    def forward(self):
        def state(name, q):
            return ServoState(name=(name,), position=np.array([q]), velocity=np.array([0.1]), effort=np.array([0.2]),
                              temperature=np.array([21.0]), voltage=np.array([23.5]), fault=np.array([0]))
        return state("CAN 1", 0.1), state("CAN 14", 0.2)


def run(component, name, recorder, seconds=0.4):
    s = lk.System(name)
    s.add(component, "part")
    deployment = lk.Deployment(s, realtime=False, recorder=recorder)
    deployment.place(s.part, hz=50)
    deployment.start(until=seconds)
    return deployment


def views(blueprint):
    """(kind, origin) of every view in a blueprint, depth first."""
    found = []

    def walk(item):
        if hasattr(item, "contents") and not hasattr(item, "origin"):
            for child in item.contents:
                walk(child)
        else:
            found.append((type(item).__name__, str(item.origin)))

    walk(blueprint.root_container)
    return found


def test_a_camera_is_its_pictures_and_its_point_cloud(tmp_path):
    rrd = tmp_path / "camera.rrd"
    memory, backend = Memory(), Rerun(save=str(rrd), layout="device", application_id="lk_test", recording_id="cam", image_hz=1000)
    run(Camera(), "cam", DataRecorder(backend, memory))
    frames = {getattr(value.header, "stamp", None) for topic, value, _ in memory.messages
              if topic == "cam.part.current_state" and value.data.size}
    rows = rows_per_entity(rrd)
    assert rows["/images/part.current_state"] == len(frames) > 5, rows  # one row per new frame, none for the idle one
    assert rows["/images/part.depth"] == len(frames), rows
    # the same depth under the camera's Pinhole: a point cloud (from the frame after the first CameraInfo; the first
    # frame's depth reaches the recorder just before its CameraInfo in the same step)
    assert len(frames) - 1 <= rows["/scene/part/depth"] <= len(frames), rows
    assert rows["/scene/part"] >= 1, rows  # the Pinhole
    assert not [path for path in rows if path.startswith("/values/") and "current_state" in path], rows  # no width/height plots
    kinds = views(backend.view.blueprint())
    assert ("Spatial2DView", "/images/part.current_state") in kinds, kinds
    assert ("Spatial2DView", "/images/part.depth") in kinds, kinds
    assert ("Spatial3DView", "/scene") in kinds, kinds
    assert not [origin for kind, origin in kinds if kind == "TimeSeriesView" and origin.startswith("/values/")], kinds


def test_pictures_are_at_most_image_hz_and_depth_is_millimetres(tmp_path):
    rrd = tmp_path / "slow.rrd"
    run(Camera(), "slow", DataRecorder(Rerun(save=str(rrd), layout="device", application_id="lk_test", image_hz=10)), seconds=1.0)
    rows = rows_per_entity(rrd)
    # 50 steps a second, a new frame every other step (25/s) for 1 s: at most 10 a second reach the view (WHY: IMAGE_HZ)
    assert 9 <= rows["/images/part.current_state"] <= 11, rows
    printed = subprocess.run([str(pathlib.Path(sys.executable).with_name("rerun")), "rrd", "print", "-vvv", str(rrd)],
                             capture_output=True, text=True, timeout=120).stdout
    datatypes = set(re.findall(r"channel_datatype: (\d+)", printed))
    assert datatypes == {"8"}, datatypes  # Rerun's ChannelDatatype U16 (8): the float metres went in as uint16 millimetres


def test_a_board_is_every_field_of_its_state(tmp_path):
    rrd = tmp_path / "bus.rrd"
    backend = Rerun(save=str(rrd), layout="device", application_id="lk_test", recording_id="bus")
    run(Bus(), "bus", DataRecorder(backend))
    rows = rows_per_entity(rrd)
    for field in ("position_deg", "velocity_deg_s", "effort", "temperature", "voltage", "fault"):
        assert rows[f"/values/{field}/CAN_14/part.can14"] > 10, (field, rows)
    kinds = views(backend.view.blueprint())
    plots = {origin for kind, origin in kinds if kind == "TimeSeriesView"}
    assert {"/values/position_deg", "/values/velocity_deg_s", "/values/effort", "/values/temperature", "/values/voltage",
            "/values/fault"} <= plots, kinds
    assert not [kind for kind, _ in kinds if kind.startswith("Spatial")], kinds  # no picture panel for a board


def test_focus_keeps_one_part(tmp_path):
    rrd = tmp_path / "focus.rrd"
    run(Bus(), "bus", DataRecorder(Rerun(save=str(rrd), layout="device", focus="can14", application_id="lk_test")))
    rows = rows_per_entity(rrd)
    assert rows["/values/position_deg/CAN_14/part.can14"] > 10, rows
    assert not [path for path in rows if "CAN_1/" in path], rows


def test_the_system_layout_is_unchanged_by_default(tmp_path):
    backend = Rerun(save=str(tmp_path / "s.rrd"), application_id="lk_test")
    run(Bus(), "bus", DataRecorder(backend))
    kinds = views(backend.view.blueprint())
    assert kinds[0] == ("GraphView", "/system/graph"), kinds


class Pair(lk.Component):
    good = lk.Out(ServoState)
    skewed = lk.Out(ServoState)

    def forward(self):
        state = ServoState(name=("j",), position=np.array([0.1]))
        return state, state


@pytest.fixture
def runtime_dir(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    return tmp_path


def test_an_attached_reader_survives_a_value_it_cannot_decode(monkeypatch, runtime_dir):
    import importlib

    from like_keras import codec

    attach = importlib.import_module("like_keras.attach")  # the module (the package attribute is lk.attach)

    s = lk.System("skew")
    s.add(Pair(), "pair")
    s.expose(s.pair.good, s.pair.skewed)
    deployment = lk.Deployment(s)
    deployment.place(s.pair, hz=50)
    address = deployment.describe()["attach"]["socket"]
    deployment.start()
    decode = codec.decode
    turn = {"n": 0}

    def skewed_decode(payload, kind):  # every other value fails, as a value from an older robot_msgs does
        turn["n"] += 1
        if turn["n"] % 2:
            raise ValueError("schema hash 0000 is not control/ServoState's 1111: the sender's robot_msgs differs from this one")
        return decode(payload, kind)

    try:
        monkeypatch.setattr(codec, "decode", skewed_decode)
        link = attach._Link(address, 0.25, "reader", ("good", "skewed"))
        try:
            got, deadline = 0, time.monotonic() + 3.0
            while time.monotonic() < deadline and got < 20:
                for name in ("good", "skewed"):
                    got += link.take(name) is not None
                time.sleep(0.02)
            assert got >= 20, got  # the link kept reading after the values it could not decode
            assert link.thread.is_alive()
            assert link.undecodable and "robot_msgs differs" in next(iter(link.undecodable.values()))
        finally:
            link.close()
    finally:
        deployment.stop()
