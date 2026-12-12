"""The data recorder's backends carry what a per-component view needs (CONTRACT §15 A83-A86).

    env -u VIRTUAL_ENV uv run --frozen --extra rerun --extra foxglove --extra test --directory /home/bam/like_keras pytest -q tests/test_recorder_component_views.py

robot_component_viz (/home/bam/robot_component_viz) draws one view per component, tabs Overview, State, Config, Logs,
Dx (+ Command), in Rerun and Foxglove, from a technology-free description. Its report (2026-12-11, "What the backends
need") found four gaps in these backends; each is pinned here, committed failing first:

1. Rerun: health, logs, metrics and text under each component's own entity path (`components/<path>/...`), and the
   numbers of a nested message (an IMU's Vector3) as values, so a component's tab shows only its own.
2. Rerun: views injected from outside (`Rerun(views=callable)`) are in every blueprint the backend sends, active, so
   its own re-sent blueprint (a new field, a new picture) never takes the viewer back from them.
3. Foxglove: a picture as foxglove.RawImage, a log record as foxglove.Log, so Foxglove's stock Image and Log panels
   draw them.
4. Foxglove: client publish, opt-in only (off by default): a client message on an exposed In reaches that In.

Dependency direction: like_keras never imports robot_component_viz; the views are a callable handed in from outside
(the tests' own stand-in here, robot_component_viz's in its own tests and in the pendulum example).
"""

from __future__ import annotations

import collections
import json
import time

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.geometry import Quaternion, Vector3
from robot_msgs.sensor import Image, Imu
from robot_msgs.std import Header

import like_keras as lk
from kpi.support.reporting import Reporting, ports
from like_keras.data_recorder import DataRecorder
from tests.test_data_recorder import loop, rows_per_entity, run_lockstep

rr = pytest.importorskip("rerun")
rrb = pytest.importorskip("rerun.blueprint")
from like_keras.data_recorder import Rerun


class Inertial(lk.Component):
    """An IMU's state: numbers nested one message deep (Vector3, Quaternion)."""

    imu = lk.Out(Imu)

    def forward(self):
        t = self.now()
        return Imu(orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                   angular_velocity=Vector3(x=0.1, y=0.2, z=0.3),
                   linear_acceleration=Vector3(x=0.0, y=0.0, z=9.81 + t))


def _run(component, name, recorder, seconds=0.4):
    s = lk.System(name)
    s.add(component, "part")
    deployment = lk.Deployment(s, realtime=False, recorder=recorder)
    deployment.place(s.part, hz=50)
    deployment.start(until=seconds)
    return deployment


# ---- 1. Rerun: per-component entity paths


def test_health_logs_metrics_and_text_are_under_each_components_own_path(tmp_path):
    rrd = tmp_path / "parts.rrd"
    memory = _Memory()
    recorder = DataRecorder(Rerun(save=str(rrd), application_id="lk_test", recording_id="parts"), memory)
    run_lockstep(loop("parts"), recorder)
    seen = collections.Counter(topic for topic, _, _ in memory.messages)
    rows = rows_per_entity(rrd)
    # logs: one stream per component (the shared system/log stays, as before)
    assert rows["/components/hold/log"] == seen["parts.hold.log"] > 10, rows
    assert rows["/components/board/log"] == seen["parts.board.log"], rows
    assert rows["/system/log"] == seen["parts.hold.log"] + seen["parts.board.log"], rows
    # health: each record as text (level, code) and its level as a number, per component
    assert rows["/components/hold/health"] == seen["parts.hold.health"] >= 1, rows
    assert rows["/components/hold/health_level"] == seen["parts.hold.health"], rows
    assert rows["/components/board/health"] == seen["parts.board.health"] >= 1, rows
    # metrics: one series per metric name, per component
    metrics = [value for topic, value, _ in memory.messages if topic == "parts.hold.metrics"]
    assert metrics, seen
    for name in metrics[-1].names:
        part = "".join(c if c.isalnum() or c in "_.-" else "_" for c in name)
        assert rows[f"/components/hold/metrics/{part}"] >= 1, (name, sorted(p for p in rows if "metrics" in p))
    # text: a low-rate port's messages, per component
    assert rows["/components/hold/messages"] + rows["/components/board/messages"] >= 1, rows


def test_numbers_nested_one_message_deep_are_values(tmp_path):
    rrd = tmp_path / "imu.rrd"
    memory = _Memory()
    _run(Inertial(), "imu", DataRecorder(Rerun(save=str(rrd), application_id="lk_test", recording_id="imu"), memory))
    sent = sum(1 for topic, _, _ in memory.messages if topic == "imu.part.imu")
    rows = rows_per_entity(rrd)
    for field, columns in (("linear_acceleration", "xyz"), ("angular_velocity", "xyz"), ("orientation", "xyzw")):
        for column in columns:
            assert rows[f"/values/{field}/{column}/part.imu"] == sent > 10, (field, column, rows)


# ---- 2. Rerun: injected views own the blueprint


MARK = "component view (injected)"


def _names(item) -> list[str]:
    found = [str(getattr(item, "name", "") or "")]
    for child in getattr(item, "contents", None) or []:
        found += _names(child)
    return found


def test_injected_views_are_in_every_blueprint_sent_and_active(tmp_path, monkeypatch):
    calls, sent = [], []

    def views(graph):
        calls.append(sorted(graph.ports))
        assert graph.sheet["system"] == "owned"  # the datasheet the views are drawn from
        view = rrb.TextDocumentView(origin="/notes/owned", name=MARK)
        return [rrb.Tabs(view, name="owned views")], {"/notes/owned": rr.TextDocument("drawn from outside")}

    real_send, real_sinks = rr.RecordingStream.send_blueprint, rr.RecordingStream.set_sinks

    def send(self, blueprint, *args, **kwargs):
        sent.append((blueprint, kwargs))
        return real_send(self, blueprint, *args, **kwargs)

    def sinks(self, *args, default_blueprint=None, **kwargs):
        if default_blueprint is not None:
            sent.append((default_blueprint, {"default": True}))
        return real_sinks(self, *args, default_blueprint=default_blueprint, **kwargs)

    monkeypatch.setattr(rr.RecordingStream, "send_blueprint", send)
    monkeypatch.setattr(rr.RecordingStream, "set_sinks", sinks)
    rrd = tmp_path / "owned.rrd"
    backend = Rerun(save=str(rrd), application_id="lk_test", recording_id="owned", views=views)
    run_lockstep(loop("owned"), DataRecorder(backend))
    assert calls, "the views callable was never called"
    # the backend re-sends its blueprint as fields appear (position, velocity, ...): every one carries the views
    assert len(sent) >= 2, sent
    for blueprint, kwargs in sent:
        names = _names(blueprint.root_container)
        assert MARK in names, names
        # the views come first, so they are the tab the viewer opens on; the backend's own graph is a tab beside them
        root = blueprint.root_container
        assert type(root).__name__ == "Tabs" and _names(root.contents[0])[0] == "owned views", names
        assert kwargs.get("make_active", True) is not False, kwargs
    rows = rows_per_entity(rrd)
    assert rows["/notes/owned"] >= 1, rows  # the views' own static entities, logged by the backend


def test_without_views_the_blueprint_is_the_backends_own(tmp_path):
    backend = Rerun(save=str(tmp_path / "plain.rrd"), application_id="lk_test")
    run_lockstep(loop("plain"), DataRecorder(backend))
    assert type(backend.view.blueprint().root_container).__name__ != "Tabs"


# ---- 3 + 4. Foxglove, through a raw protocol client (websocket-client, not foxglove-sdk)

try:
    import websocket
except ImportError:
    websocket = None
needs_foxglove = pytest.mark.skipif(
    websocket is None or not __import__("importlib.util").util.find_spec("foxglove"),
    reason="needs the `foxglove` extra and websocket-client")


class _Memory:
    def __init__(self):
        self.messages = []

    def open(self, graph):
        self.graph = graph

    def write(self, topic, value, t):
        self.messages.append((topic, value, t))

    def frame(self, t, stats):
        pass

    def close(self):
        pass


class Camera(Reporting, lk.Component):
    """A colour picture and a 16-bit depth picture each step, and a log line."""

    current_state = lk.Out(Image)
    depth = lk.Out(Image)
    log, health, metrics = ports()

    def forward(self):
        self.log.warning("frame at %.2f", self.now())
        colour = np.full((4, 6, 3), 7, np.uint8)
        depth = np.full((4, 6), 500, np.uint16)
        return (Image(data=colour, encoding="rgb8", header=Header(stamp=self.now(), frame_id="cam")),
                Image(data=depth, encoding="16UC1", header=Header(stamp=self.now(), frame_id="cam")))


class Echo(lk.Component):
    """Holds the last command it was given and says it on `seen`."""

    target = lk.In(ServoCommand)
    seen = lk.Out(ServoState)

    def activate(self):
        self._q = None

    def forward(self, target):
        if target is not None:
            self._q = float(target.position[0])
        return None if self._q is None else ServoState(name=("j",), position=np.array([self._q]))


def _live(s: lk.System, recorder: DataRecorder, part: str = "part") -> lk.Deployment:
    deployment = lk.Deployment(s, recorder=recorder)
    deployment.place(getattr(s, part), hz=50)
    deployment.start()
    return deployment


def _connect(url: str):
    return websocket.create_connection(url, subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"], timeout=1)


def _read(client, until, timeout_s: float = 10.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            frame = client.recv()
        except websocket.WebSocketTimeoutException:
            continue
        if until(frame):
            return
    raise AssertionError("timed out reading the foxglove websocket")


def _hello_and_channels(client, topics: set[str]) -> tuple[dict, dict[str, dict]]:
    hello, channels = {}, {}

    def done(frame) -> bool:
        if isinstance(frame, str):
            message = json.loads(frame)
            if message.get("op") == "serverInfo":
                hello.update(message)
            if message.get("op") == "advertise":
                channels.update({channel["topic"]: channel for channel in message["channels"]})
        return bool(hello) and topics <= set(channels)

    _read(client, done)
    return hello, channels


def _subscribe_and_read(client, channel: dict, count: int = 2) -> list[bytes]:
    client.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": channel["id"], "channelId": channel["id"]}]}))
    got: list[bytes] = []

    def data(frame) -> bool:
        if isinstance(frame, bytes) and frame[0] == 0x01 and int.from_bytes(frame[1:5], "little") == channel["id"]:
            got.append(bytes(frame[13:]))
        return len(got) >= count

    _read(client, data)
    return got


def _fields(payload: bytes) -> dict[int, object]:
    """A protobuf message's fields by number (the wire format, decoded here: an oracle outside like_keras and outside
    foxglove-sdk). Numbers are Foxglove's published schemas': RawImage 2 width, 3 height, 4 encoding, 5 step, 6 data,
    7 frame_id; Log 2 level, 3 message, 4 name."""
    fields, at = {}, 0

    def varint():
        nonlocal at
        value = shift = 0
        while True:
            byte = payload[at]
            at += 1
            value |= (byte & 0x7F) << shift
            shift += 7
            if byte < 0x80:
                return value

    while at < len(payload):
        key = varint()
        number, wire = key >> 3, key & 7
        if wire == 0:
            fields[number] = varint()
        elif wire == 1:
            fields[number], at = int.from_bytes(payload[at:at + 8], "little"), at + 8
        elif wire == 2:
            size = varint()
            fields[number], at = payload[at:at + size], at + size
        elif wire == 5:
            fields[number], at = int.from_bytes(payload[at:at + 4], "little"), at + 4
        else:
            raise AssertionError(f"wire type {wire}")
    return fields


@needs_foxglove
def test_pictures_are_foxglove_raw_images_and_logs_are_foxglove_logs():
    from like_keras.data_recorder import Foxglove

    backend = Foxglove()
    s = lk.System("foxcam")
    s.add(Camera(), "part")
    deployment = _live(s, DataRecorder(backend, hz=50))
    client = None
    try:
        client = _connect(backend.url)
        _, channels = _hello_and_channels(client, {"foxcam.part.current_state", "foxcam.part.depth", "foxcam.part.log"})
        colour, depth, log = (channels[f"foxcam.part.{n}"] for n in ("current_state", "depth", "log"))
        assert colour["schemaName"] == depth["schemaName"] == "foxglove.RawImage", channels
        assert colour["encoding"] == "protobuf" and colour["schemaEncoding"] == "protobuf", colour
        assert log["schemaName"] == "foxglove.Log", log
        image = _fields(_subscribe_and_read(client, colour)[-1])
        assert (image[2], image[3], image[4], image[5]) == (6, 4, b"rgb8", 18), image
        assert image[7] == b"cam" and image[6] == bytes([7]) * 72, image
        image = _fields(_subscribe_and_read(client, depth)[-1])
        assert (image[2], image[3], image[4], image[5]) == (6, 4, b"16UC1", 12), image
        assert np.frombuffer(image[6], np.uint16).tolist() == [500] * 24
        record = _fields(_subscribe_and_read(client, log)[-1])
        assert record[3].startswith(b"frame at "), record
        assert record[2] == 3 and record[4] == b"foxcam.part", record  # foxglove.Log WARNING
    finally:
        if client is not None:
            client.close()
        deployment.stop()


def _echo_system(name: str) -> lk.System:
    s = lk.System(name)
    echo = s.add(Echo(), "part")
    s.expose(echo.target, echo.seen)
    return s


def _publish(client, topic: str, value) -> None:
    from like_keras import codec

    client.send(json.dumps({"op": "advertise", "channels": [
        {"id": 5, "topic": topic, "encoding": "json", "schemaName": "control/ServoCommand"}]}))
    time.sleep(0.2)
    client.send_binary(b"\x01" + (5).to_bytes(4, "little") + codec.to_json(value).encode())


@needs_foxglove
def test_client_publish_is_off_by_default():
    from like_keras.data_recorder import Foxglove

    backend = Foxglove()
    recorder = DataRecorder(backend, hz=50)
    deployment = _live(_echo_system("foxquiet"), recorder)
    client = None
    try:
        client = _connect(backend.url)
        hello, _ = _hello_and_channels(client, set())
        assert "clientPublish" not in hello.get("capabilities", []), hello
        _publish(client, "outside.target", ServoCommand(name=("j",), position=np.array([0.7])))
        time.sleep(0.6)
        assert "foxquiet.part.seen" not in recorder.stats, recorder.stats.keys()  # never reached the In
    finally:
        if client is not None:
            client.close()
        deployment.stop()


@needs_foxglove
@pytest.mark.parametrize("topic", ["outside.target", "target"])
def test_with_client_publish_a_client_message_on_an_exposed_in_reaches_it(topic):
    from like_keras.data_recorder import Foxglove

    backend = Foxglove(client_publish=True)
    recorder = DataRecorder(backend, hz=50)
    deployment = _live(_echo_system("foxpub"), recorder)
    client = None
    try:
        client = _connect(backend.url)
        hello, channels = _hello_and_channels(client, {"outside.target"})
        assert "clientPublish" in hello["capabilities"] and "json" in hello.get("supportedEncodings", []), hello
        # the writable input is advertised too, with its type, so a Publish panel knows the schema to send
        assert channels["outside.target"]["schemaName"].endswith("ServoCommand"), channels
        _publish(client, topic, ServoCommand(name=("j",), position=np.array([0.7])))
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            stats = recorder.stats.get("foxpub.part.seen")
            if stats is not None and stats.latest is not None and float(stats.latest.position[0]) == 0.7:
                break
            time.sleep(0.05)
        else:
            raise AssertionError(f"the client's command never reached part.target: {recorder.stats.keys()}")
    finally:
        if client is not None:
            client.close()
        deployment.stop()


@needs_foxglove
def test_a_client_message_on_anything_but_an_exposed_in_is_ignored():
    from like_keras.data_recorder import Foxglove

    backend = Foxglove(client_publish=True)
    recorder = DataRecorder(backend, hz=50)
    deployment = _live(_echo_system("foxother"), recorder)
    client = None
    try:
        client = _connect(backend.url)
        _hello_and_channels(client, set())
        _publish(client, "foxother.part.seen", ServoCommand(name=("j",), position=np.array([0.7])))  # an Out
        _publish(client, "nowhere", ServoCommand(name=("j",), position=np.array([0.7])))
        time.sleep(0.6)
        assert "foxother.part.seen" not in recorder.stats
    finally:
        if client is not None:
            client.close()
        deployment.stop()


def _shape(item) -> tuple:
    """A blueprint part's structure: kind, name, origin and contents, depth first (what a viewer would draw)."""
    children = getattr(item, "contents", None)
    nested = tuple(_shape(child) for child in children) if children and not hasattr(item, "origin") else str(children)
    return (type(item).__name__, str(getattr(item, "name", "")), str(getattr(item, "origin", "")),
            str(getattr(item, "active_tab", "")), nested)


def test_a_blueprint_is_never_re_sent_unchanged(tmp_path, monkeypatch):
    """Each send makes the blueprint active again, so the viewer jumps back to its first tab: seen 2026-12-11 on the
    pendulum, a click on pendulum.jtc's Logs tab undone by the views redrawn, identical, when a late port spoke."""
    sent = []
    real_send = rr.RecordingStream.send_blueprint

    def send(self, blueprint, *args, **kwargs):
        sent.append(_shape(blueprint.root_container))
        return real_send(self, blueprint, *args, **kwargs)

    monkeypatch.setattr(rr.RecordingStream, "send_blueprint", send)

    def views(graph):  # the same views whatever the samples say
        return [rrb.Tabs(rrb.TextDocumentView(origin="/notes/same", name=MARK), name="same views")]

    backend = Rerun(save=str(tmp_path / "same.rrd"), application_id="lk_test", recording_id="same", views=views)
    run_lockstep(loop("same"), DataRecorder(backend))
    assert all(a != b for a, b in zip(sent, sent[1:], strict=False)), [i for i, (a, b) in enumerate(zip(sent, sent[1:], strict=False)) if a == b]
