"""The data recorder's Foxglove backend, live: a foxglove-sdk WebSocket server, one JSON channel per port.

The only module of like_keras that imports foxglove (the `foxglove` extra), and only when a `Foxglove` backend opens
(like_keras.data_recorder.Foxglove), as rerun_view is for Rerun. Prior art: /home/bam/data_recorder's FoxgloveSink and
live.ClientMessages (copied, not imported).

WHY a subscriber count per channel (Zach, 2026-12-11: "if no one's consuming the data recorder stuff, then it should
kind of be lazy and not be doing computation"): the server knows which channels each client subscribed to, so
`watched(topic)` answers "is anyone reading this port right now"; the recorder then skips the JSON conversion and the
send for every port nobody reads. Channels are still advertised for every port, so a client can pick any of them.

WHY Foxglove's own schemas for pictures and logs (A85; robot_component_viz's report, 2026-12-11): Foxglove's stock
Image panel draws only foxglove.RawImage / CompressedImage and its Log panel only foxglove.Log, so a picture sent as
robot_msgs JSON was a panel that could never draw. Every other port stays its codec JSON (the one JSON form, A51).

WHY client publish is opt-in and goes through the attach socket (A86): a viewer only watches unless its owner asks;
writing through the attach socket's lease is the one way into an exposed In, so a Foxglove client is refused while
another writer holds it, exactly like `lk send` or an attached planner.
"""

from __future__ import annotations

import json
import logging
import math
import threading
from typing import Any
from urllib.parse import quote

import foxglove
from foxglove import channels as typed
from foxglove import messages
from foxglove.websocket import ServerListener

from like_keras import codec
from like_keras.component import message_type, type_name
from like_keras.data_recorder import OUTSIDE, record_kind

LOOPBACK = "127.0.0.1"


class Subscribers(ServerListener):
    """Who subscribes to which channel: topic -> {(client id, subscription)}; the SDK calls it on its own thread.
    `on_publish(topic, data)`, when set, takes each client message (client publish on, A86)."""

    def __init__(self) -> None:
        self.by_topic: dict[str, set[int]] = {}
        self._lock = threading.Lock()
        self.client_channels: dict[tuple[int, int], str] = {}  # (client id, client channel id) -> topic
        self.on_publish = None

    def count(self, topic: str) -> int:
        return len(self.by_topic.get(topic, ()))

    def on_subscribe(self, client: Any, channel: Any) -> None:
        with self._lock:
            self.by_topic.setdefault(channel.topic, set()).add(client.id)

    def on_unsubscribe(self, client: Any, channel: Any) -> None:
        with self._lock:
            self.by_topic.get(channel.topic, set()).discard(client.id)

    # WHY explicit no-ops: foxglove-sdk (0.31, measured 2026-12-07 in data_recorder) calls every ServerListener method
    # an object lacks and logs "Callback failed: AttributeError" per call.
    def on_client_advertise(self, client: Any, channel: Any) -> None:
        self.client_channels[(client.id, channel.id)] = channel.topic

    def on_client_unadvertise(self, client: Any, client_channel_id: int) -> None:
        self.client_channels.pop((client.id, client_channel_id), None)

    def on_message_data(self, client: Any, client_channel_id: int, data: bytes) -> None:
        topic = self.client_channels.get((client.id, client_channel_id))
        if topic is not None and self.on_publish is not None:
            self.on_publish(topic, bytes(data))

    def on_get_parameters(self, client: Any, param_names: list[str], request_id: str | None = None) -> list:
        return []

    def on_set_parameters(self, client: Any, parameters: list, request_id: str | None = None) -> list:
        return parameters

    def on_parameters_subscribe(self, param_names: list[str]) -> None:
        return None

    def on_parameters_unsubscribe(self, param_names: list[str]) -> None:
        return None

    def on_connection_graph_subscribe(self) -> None:
        return None

    def on_connection_graph_unsubscribe(self) -> None:
        return None


def app_url(websocket_url: str) -> str:
    """The app.foxglove.dev link that opens `websocket_url` (docs.foxglove.dev "Shareable links"). Opening it is the
    person's click: nothing here launches a browser."""
    return f"https://app.foxglove.dev/~/view?ds=foxglove-websocket&ds.url={quote(websocket_url, safe='')}"


def _finite(value: Any) -> Any:
    """NaN and infinities as null: JSON has neither, and the Foxglove app's parser refuses the whole message."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, list):
        return [_finite(item) for item in value]
    if isinstance(value, dict):
        return {key: _finite(item) for key, item in value.items()}
    return value


def encode(value: Any) -> bytes:
    """A port's value as a JSON object: `codec.to_json`, the one JSON form of a message (A51/A69), so the live feed
    and a JSON-text port read alike. A primitive (A78) is wrapped as {"value": ...}: Foxglove messages are objects."""
    text = codec.to_json(value)
    if "NaN" in text or "Infinity" in text:
        text = json.dumps(_finite(json.loads(text)), separators=(",", ":"))
    if not text.startswith("{"):
        text = '{"value":' + text + "}"
    return text.encode()


LEVELS = {10: messages.LogLevel.Debug, 20: messages.LogLevel.Info, 30: messages.LogLevel.Warning,
          40: messages.LogLevel.Error, 50: messages.LogLevel.Fatal}  # Python's logging levels -> foxglove.Log's


def _timestamp(value: Any, t: float) -> Any:
    stamp = getattr(getattr(value, "header", None), "stamp", None)
    stamp = stamp if isinstance(stamp, (int, float)) and stamp > 0 else t
    return messages.Timestamp.from_epoch_secs(max(float(stamp), 0.0))


def raw_image(value: Any, t: float) -> Any:
    """A robot_msgs-shaped Image (fields `data` + `encoding`) as a foxglove.RawImage: rows of `step` bytes, C order."""
    import numpy as np

    data = np.ascontiguousarray(np.asarray(value.data))
    height, width = (data.shape[0], data.shape[1]) if data.ndim >= 2 else (0, 0)
    header = getattr(value, "header", None)
    return messages.RawImage(timestamp=_timestamp(value, t), frame_id=str(getattr(header, "frame_id", "") or ""),
                             width=int(width), height=int(height), encoding=str(value.encoding),
                             step=int(data.strides[0]) if data.ndim >= 2 else 0, data=data.tobytes())


def log(value: Any, t: float) -> Any:
    """A log record (fields `level`, `message`, `path`, `tick`) as a foxglove.Log; `name` is the component's path."""
    level = LEVELS.get(int(getattr(value, "level", 20)) // 10 * 10, messages.LogLevel.Info)
    return messages.Log(timestamp=_timestamp(value, t), level=level, message=str(value.message),
                        name=str(getattr(value, "path", "") or ""))


class Writer:
    """Client messages into exposed Ins (A86), through the deployment's attach socket (one `attach.Writer` per socket)."""

    def __init__(self, graph: Any, lease_s: float) -> None:
        self.graph, self.lease_s, self.writers, self.ignored = graph, lease_s, {}, 0

    def input(self, topic: str) -> dict | None:
        inputs = getattr(self.graph, "inputs", {}) or {}
        return inputs.get(topic) or inputs.get(f"{OUTSIDE}.{topic}")

    def __call__(self, topic: str, data: bytes) -> None:
        target = self.input(topic)
        if target is None:  # not an exposed In: a client may advertise anything; only exposed inputs are written
            self.ignored += 1
            return
        from like_keras.attach import Writer as AttachWriter

        try:
            value = codec.from_json(message_type(target["type"]), data.decode())
        except (TypeError, ValueError, LookupError, UnicodeDecodeError) as error:
            logging.getLogger(__name__).warning("foxglove: a client message on %s refused: %s", topic, error)
            return
        writer = self.writers.get(target["address"])
        if writer is None:
            writer = self.writers[target["address"]] = AttachWriter(target["address"], self.lease_s, "foxglove")
        writer.write(target["name"], value)

    def close(self) -> None:
        for writer in self.writers.values():
            writer.close()


class Server:
    """One foxglove.Context and WebSocket server per backend, so another Foxglove user in the process never shares
    its channels. `port=None` (or 0): a free port; a port that is taken is refused, naming it."""

    def __init__(self, *, host: str = LOOPBACK, port: int | None = None, name: str = "like_keras",
                 client_publish: bool = False, publish_lease_s: float = 1.0, graph: Any = None) -> None:
        self.context = foxglove.Context()
        self.subscribers = Subscribers()
        self.channels: dict[str, Any] = {}
        self.kinds: dict[str, str] = {}  # topic -> "image" / "log" / "" (JSON)
        self.writer = None
        publish = {}
        if client_publish:
            self.writer = self.subscribers.on_publish = Writer(graph, publish_lease_s)
            publish = {"capabilities": [foxglove.Capability.ClientPublish], "supported_encodings": ["json"]}
        try:
            self.server = foxglove.start_server(name=name, host=host, port=port or 0, context=self.context,
                                                server_listener=self.subscribers, **publish)
        except Exception as error:  # the SDK raises its own error type for a taken port
            raise OSError(f"Foxglove: cannot serve on {host}:{port} ({error})") from error
        self.port = self.server.port
        self.url = f"ws://{host if host not in ('', '0.0.0.0') else LOOPBACK}:{self.port}"
        self.app_url = app_url(self.url)
        if client_publish and graph is not None:  # WHY advertised: a Publish panel learns the input's schema from it
            for topic, target in graph.inputs.items():
                self.advertise(topic, message_type(target["type"]))

    def advertise(self, topic: str, kind: Any) -> Any:
        channel = self.channels.get(topic)
        if channel is None and kind is not None and record_kind(kind) in ("image", "log"):
            self.kinds[topic] = record_kind(kind)
            made = typed.RawImageChannel if self.kinds[topic] == "image" else typed.LogChannel
            channel = self.channels[topic] = made(topic, context=self.context)
        if channel is None:
            name = type_name(kind) if kind is not None else "json"
            schema = foxglove.Schema(name=name, encoding="jsonschema",
                                     data=json.dumps({"title": name, "type": "object"}).encode())
            channel = self.channels[topic] = foxglove.Channel(topic, schema=schema, message_encoding="json",
                                                              context=self.context)
        return channel

    def watched(self, topic: str) -> bool:
        return self.subscribers.count(topic) > 0

    def encode(self, topic: str, value: Any) -> Any:
        """What `send` takes for this port: a foxglove message for a picture or a log record, else JSON bytes."""
        kind = self.kinds.get(topic, "")
        if kind == "image":
            return raw_image(value, 0.0)
        if kind == "log":
            return log(value, 0.0)
        return encode(value)

    def send(self, topic: str, payload: Any, t: float) -> None:
        # WHY log_time only for wall-clock runs: a lockstep run's logical seconds would read as 1970 in the app
        channel = self.channels[topic]
        if t > 1e9:
            channel.log(payload, log_time=int(t * 1e9))
        else:
            channel.log(payload)

    def close(self, timeout_s: float = 2.0) -> None:
        if self.writer is not None:
            self.writer.close()
        # WHY a bounded wait on a daemon thread (measured 2026-12-11, foxglove-sdk 0.32.2): server.stop() waits forever
        # on a subscribed client whose socket buffers are full (it stopped reading), and a viewer must never hold up a
        # deployment's stop. Past the bound the server is left to die with the process.
        stopper = threading.Thread(target=self.server.stop, name="lk-foxglove-stop", daemon=True)
        stopper.start()
        stopper.join(timeout_s)
