"""The data recorder's Foxglove backend, live: a foxglove-sdk WebSocket server, one JSON channel per port.

The only module of like_keras that imports foxglove (the `foxglove` extra), and only when a `Foxglove` backend opens
(like_keras.data_recorder.Foxglove), as rerun_view is for Rerun. Prior art: /home/bam/data_recorder's FoxgloveSink and
live.ClientMessages (copied, not imported).

WHY a subscriber count per channel (Zach, 2026-12-11: "if no one's consuming the data recorder stuff, then it should
kind of be lazy and not be doing computation"): the server knows which channels each client subscribed to, so
`watched(topic)` answers "is anyone reading this port right now"; the recorder then skips the JSON conversion and the
send for every port nobody reads. Channels are still advertised for every port, so a client can pick any of them.
"""

from __future__ import annotations

import json
import math
import threading
from typing import Any
from urllib.parse import quote

import foxglove
from foxglove.websocket import ServerListener

from like_keras import codec
from like_keras.component import type_name

LOOPBACK = "127.0.0.1"


class Subscribers(ServerListener):
    """Who subscribes to which channel: topic -> {(client id, subscription)}; the SDK calls it on its own thread."""

    def __init__(self) -> None:
        self.by_topic: dict[str, set[int]] = {}
        self._lock = threading.Lock()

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
        return None

    def on_client_unadvertise(self, client: Any, client_channel_id: int) -> None:
        return None

    def on_message_data(self, client: Any, client_channel_id: int, data: bytes) -> None:
        return None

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


class Server:
    """One foxglove.Context and WebSocket server per backend, so another Foxglove user in the process never shares
    its channels. `port=None` (or 0): a free port; a port that is taken is refused, naming it."""

    def __init__(self, *, host: str = LOOPBACK, port: int | None = None, name: str = "like_keras") -> None:
        self.context = foxglove.Context()
        self.subscribers = Subscribers()
        self.channels: dict[str, Any] = {}
        try:
            self.server = foxglove.start_server(name=name, host=host, port=port or 0, context=self.context,
                                                server_listener=self.subscribers)
        except Exception as error:  # noqa: BLE001 - the SDK raises its own error type for a taken port
            raise OSError(f"Foxglove: cannot serve on {host}:{port} ({error})") from error
        self.port = self.server.port
        self.url = f"ws://{host if host not in ('', '0.0.0.0') else LOOPBACK}:{self.port}"
        self.app_url = app_url(self.url)

    def advertise(self, topic: str, kind: Any) -> Any:
        channel = self.channels.get(topic)
        if channel is None:
            name = type_name(kind) if kind is not None else "json"
            schema = foxglove.Schema(name=name, encoding="jsonschema",
                                     data=json.dumps({"title": name, "type": "object"}).encode())
            channel = self.channels[topic] = foxglove.Channel(topic, schema=schema, message_encoding="json",
                                                              context=self.context)
        return channel

    def watched(self, topic: str) -> bool:
        return self.subscribers.count(topic) > 0

    def send(self, topic: str, payload: bytes, t: float) -> None:
        # WHY log_time only for wall-clock runs: a lockstep run's logical seconds would read as 1970 in the app
        channel = self.channels[topic]
        if t > 1e9:
            channel.log(payload, log_time=int(t * 1e9))
        else:
            channel.log(payload)

    def close(self, timeout_s: float = 2.0) -> None:
        # WHY a bounded wait on a daemon thread (measured 2026-12-11, foxglove-sdk 0.32.2): server.stop() waits forever
        # on a subscribed client whose socket buffers are full (it stopped reading), and a viewer must never hold up a
        # deployment's stop. Past the bound the server is left to die with the process.
        stopper = threading.Thread(target=self.server.stop, name="lk-foxglove-stop", daemon=True)
        stopper.start()
        stopper.join(timeout_s)
