"""The data recorder's Foxglove backend, and lazy backends: a port nobody watches costs (almost) nothing.

    env -u VIRTUAL_ENV uv run --frozen --extra foxglove --directory /home/bam/like_keras pytest -q tests/test_data_recorder_foxglove.py

What is pinned: a backend may answer `watched(topic)`; the recorder then skips that backend's conversion and send for a
topic nobody watches, while its PortStats (count, rate, latest) stay true. The Foxglove backend serves a WebSocket that a
raw foxglove.sdk.v1 client (websocket-client, not foxglove-sdk) subscribes to and reads JSON from; a port no client
subscribes to is never encoded; unsubscribing or disconnecting makes it lazy again; only `foxglove_view.py` imports
foxglove. WHY (Zach, 2026-12-11): "if no one's consuming the data recorder stuff, then it should kind of be lazy and not
be doing computation".
"""

from __future__ import annotations

import collections
import json
import pathlib
import re
import subprocess
import sys
import time

import pytest

from robot_msgs.control import ServoState

import like_keras as lk
from like_keras import codec
from like_keras.data_recorder import DataRecorder, Mcap

from tests.test_data_recorder import loop, run_lockstep

REPO = pathlib.Path(__file__).resolve().parents[1]


class Choosy:
    """A backend (no technology) that watches only the topics in `wanted`, and keeps what it is given."""

    def __init__(self, wanted):
        self.wanted, self.messages, self.asked = set(wanted), [], collections.Counter()

    def open(self, graph):
        pass

    def watched(self, topic):
        self.asked[topic] += 1
        return topic in self.wanted

    def write(self, topic, value, t):
        self.messages.append(topic)

    def frame(self, t, stats):
        pass

    def close(self):
        pass


def test_an_unwatched_topic_skips_the_backend_but_still_counts(tmp_path):
    choosy = Choosy({"lazy.board.state"})
    recorder = DataRecorder(choosy, Mcap(tmp_path / "run.mcap"))
    run_lockstep(loop("lazy"), recorder)
    seen = collections.Counter(choosy.messages)
    assert set(seen) == {"lazy.board.state"}, seen  # hold.command, log, health: never written
    assert recorder.stats["lazy.hold.command"].count > 40  # still counted
    assert recorder.stats["lazy.hold.command"].latest is not None
    assert recorder.stats["lazy.board.state"].count == seen["lazy.board.state"]
    from like_keras import record

    channels, messages = record.read(tmp_path / "run.mcap")  # MCAP has no watched(): recording is deliberate
    in_file = collections.Counter(channels[channel][0] for channel, _, _ in messages)
    assert in_file["lazy.hold.command"] == recorder.stats["lazy.hold.command"].count


# ---- Foxglove, through a raw protocol client

try:
    import websocket  # websocket-client: an independent raw foxglove.sdk.v1 client, not foxglove-sdk
except ImportError:
    websocket = None
needs_foxglove = pytest.mark.skipif(
    websocket is None or not __import__("importlib.util").util.find_spec("foxglove"),
    reason="needs the `foxglove` extra and websocket-client")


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


def _connect(url: str):
    # WHY both names: foxglove-sdk's server speaks `foxglove.sdk.v1` (the renamed foxglove.websocket.v1); the app offers both
    return websocket.create_connection(url, subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"], timeout=1)


def _advertised(client, topics: set[str]) -> dict[str, dict]:
    channels: dict[str, dict] = {}

    def done(frame) -> bool:
        if isinstance(frame, str):
            message = json.loads(frame)
            if message.get("op") == "advertise":
                channels.update({channel["topic"]: channel for channel in message["channels"]})
        return topics <= set(channels)

    _read(client, done)
    return channels


def _live(name: str, backend) -> tuple[lk.Deployment, DataRecorder]:
    s = loop(name)
    recorder = DataRecorder(backend, hz=50)
    deployment = lk.Deployment(s, recorder=recorder)
    deployment.place(s.board, s.hold, hz=100)
    deployment.start()
    return deployment, recorder


def _wait(condition, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.02)


@needs_foxglove
def test_a_foxglove_client_subscribes_to_one_topic_and_receives_it_and_only_that_is_encoded(monkeypatch):
    from like_keras.data_recorder import Foxglove

    encoded = collections.Counter()
    real = Foxglove._encode

    def counting(self, topic, value):
        encoded[topic] += 1
        return real(self, topic, value)

    monkeypatch.setattr(Foxglove, "_encode", counting)
    backend = Foxglove()  # a free port
    deployment, recorder = _live("fox", backend)
    client = None
    try:
        assert backend.url.startswith("ws://127.0.0.1:") and backend.port > 0
        assert backend.app_url.startswith("https://app.foxglove.dev/")
        assert "ds=foxglove-websocket" in backend.app_url and str(backend.port) in backend.app_url
        client = _connect(backend.url)
        channels = _advertised(client, {"fox.board.state", "fox.hold.command"})
        assert channels["fox.board.state"]["encoding"] == "json"
        assert channels["fox.board.state"]["schemaName"].endswith("ServoState")
        _wait(lambda: recorder.stats.get("fox.hold.command") and recorder.stats["fox.hold.command"].count > 20)
        assert encoded["fox.board.state"] == 0 and encoded["fox.hold.command"] == 0  # nobody subscribed yet

        client.send(json.dumps({"op": "subscribe",
                                "subscriptions": [{"id": 7, "channelId": channels["fox.board.state"]["id"]}]}))
        received: list[dict] = []

        def data(frame) -> bool:
            if isinstance(frame, bytes) and frame[0] == 0x01:
                assert int.from_bytes(frame[1:5], "little") == 7
                received.append(json.loads(frame[13:]))
            return len(received) >= 3

        _read(client, data)
        # the message as codec.to_json writes it (A51/A76: a shaped array is {dtype, shape, data}), so it reads back
        message = codec.from_json(ServoState, json.dumps(received[-1]))
        assert message.name == ("j",) and message.position.shape == (1,)
        assert received[-1]["position"]["data"] == [float(message.position[0])]
        assert encoded["fox.board.state"] >= 3
        assert encoded["fox.hold.command"] == 0  # never subscribed: never encoded
        assert recorder.stats["fox.hold.command"].count > 20  # and still counted
        assert recorder.stats["fox.hold.command"].rate > 0

        client.send(json.dumps({"op": "unsubscribe", "subscriptionIds": [7]}))
        _wait(lambda: not backend.watched("fox.board.state"))
        before = encoded["fox.board.state"]
        time.sleep(0.3)
        assert encoded["fox.board.state"] - before <= 2  # at most what was mid-drain

        client.send(json.dumps({"op": "subscribe",
                                "subscriptions": [{"id": 8, "channelId": channels["fox.board.state"]["id"]}]}))
        _wait(lambda: backend.watched("fox.board.state"))
        client.close()  # a client that goes away without unsubscribing
        client = None
        _wait(lambda: not backend.watched("fox.board.state"))
    finally:
        if client is not None:
            client.close()
        deployment.stop()


@needs_foxglove
def test_a_taken_port_is_refused_loudly():
    from like_keras.data_recorder import Foxglove

    first = Foxglove()
    deployment, _ = _live("taken_a", first)
    try:
        second = Foxglove(port=first.port)
        with pytest.raises(OSError, match=str(first.port)):
            second.open(None)
    finally:
        deployment.stop()


BLOCKED = """
import sys, pathlib
sys.modules["foxglove"] = None  # importing foxglove now raises ImportError
sys.path[:0] = [{src!r}, {repo!r}]
from like_keras.data_recorder import DataRecorder, Mcap, Foxglove
from tests.test_data_recorder import loop, run_lockstep
run_lockstep(loop("no_foxglove"), DataRecorder(Mcap({path!r})))
assert not [name for name in sys.modules if name.startswith("foxglove") and sys.modules[name] is not None]
print("ok")
"""


def test_like_keras_runs_with_foxglove_absent(tmp_path):
    code = BLOCKED.format(src=str(REPO / "src"), repo=str(REPO), path=str(tmp_path / "run.mcap"))
    done = subprocess.run([sys.executable, "-c", code], check=False, capture_output=True, text=True, timeout=120)
    assert done.returncode == 0 and done.stdout.strip() == "ok", done.stderr[-2000:]


def test_nothing_but_the_foxglove_backend_imports_foxglove():
    importers = []
    for path in [*(REPO / "src/like_keras").rglob("*.py"), *(REPO / "examples").rglob("*.py")]:
        if ".venv" in path.parts:
            continue
        if re.search(r"^\s*(import foxglove|from foxglove)\b", path.read_text(encoding="utf-8"), re.MULTILINE):
            importers.append(str(path.relative_to(REPO)))
    assert importers == ["src/like_keras/foxglove_view.py"], importers


@needs_foxglove
def test_a_client_that_stops_reading_never_holds_up_stop():
    """Found 2026-12-11 measuring the cost: foxglove-sdk's server.stop() waits forever on a subscribed client whose
    socket buffers are full (it stopped reading). Stopping a deployment must never hang on a viewer."""
    import threading

    import numpy as np
    from robot_msgs.control import ServoState

    from like_keras.data_recorder import Foxglove, SystemGraph

    topic = "stalled.board.state"
    graph = SystemGraph("stalled", [], {}, {topic: []}, {topic: "stalled.board"}, kinds={topic: ServoState})
    backend = Foxglove()
    backend.open(graph)
    client = _connect(backend.url)
    try:
        channels = _advertised(client, {topic})
        client.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": channels[topic]["id"]}]}))
        _wait(lambda: backend.watched(topic))
        value = ServoState(name=tuple(f"j{i}" for i in range(6)), position=np.zeros(6), velocity=np.zeros(6))
        for _ in range(60000):  # the client reads none of it: the socket buffers fill
            backend.write(topic, value, time.time())
        done = threading.Event()
        threading.Thread(target=lambda: (backend.close(), done.set()), daemon=True).start()
        assert done.wait(10.0), "Foxglove.close() hung on a client that stopped reading"
    finally:
        client.close()
