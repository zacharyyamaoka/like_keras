"""The lazy Foxglove backend's cost per message: 0 subscribers vs 1 (CONTRACT §15 A82), written to a committed file.

    env -u VIRTUAL_ENV uv run --frozen --extra foxglove --extra test --directory /home/bam/like_keras python docs/measure_recorder_lazy.py

What is timed: the recorder's per-message path for one backend, `if backend.watched(topic): backend.write(...)`, the
exact two calls DataRecorder._drain makes. With nobody subscribed, `watched` is a dict lookup and the message is
never converted; with one raw foxglove.sdk.v1 client subscribed (websocket-client, reading on its own thread) it is
converted to JSON (or a foxglove.RawImage) and sent. Median of 5 runs of N messages each. Writes
docs/measurements/recorder-lazy.json (the numbers, the host and the versions).

WHY a committed file (2026-12-11): the A82 lane measured this in a scratch script and the number lived only in chat.
"""

from __future__ import annotations

import json
import pathlib
import platform
import statistics
import threading
import time

import numpy as np
import websocket
from robot_msgs.control import ServoState
from robot_msgs.sensor import Image

from like_keras.data_recorder import Foxglove, SystemGraph

OUT = pathlib.Path(__file__).resolve().parent / "measurements" / "recorder-lazy.json"
RUNS = 5


def per_message(backend: Foxglove, topic: str, value, n: int) -> float:
    runs = []
    for _ in range(RUNS):
        started = time.perf_counter()
        for _ in range(n):
            if backend.watched(topic):
                backend.write(topic, value, time.time())
        runs.append((time.perf_counter() - started) / n * 1e6)
    return statistics.median(runs)


def measure(label: str, kind: type, value, n: int) -> dict:
    topic = "bench.part.state"
    graph = SystemGraph("bench", [], {}, {topic: []}, {topic: "bench.part"}, kinds={topic: kind})
    backend = Foxglove()
    backend.open(graph)
    try:
        zero = per_message(backend, topic, value, n)
        client = websocket.create_connection(backend.url, subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"],
                                             timeout=1)
        channel = None
        while channel is None:
            message = client.recv()
            if isinstance(message, str) and json.loads(message).get("op") == "advertise":
                channel = next((c for c in json.loads(message)["channels"] if c["topic"] == topic), None)
        client.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": channel["id"]}]}))
        while not backend.watched(topic):
            time.sleep(0.01)
        reading = True

        def read() -> None:
            while reading:
                try:
                    client.recv()
                except Exception:  # noqa: BLE001  WHY: a timeout or the close; the reader only keeps the socket drained
                    pass

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        one = per_message(backend, topic, value, n)
        reading = False
        client.close()
    finally:
        backend.close()
    return {"message": label, "schema": channel["schemaName"], "messages_per_run": n, "runs": RUNS,
            "us_per_message_0_subscribers": round(zero, 3), "us_per_message_1_subscriber": round(one, 2),
            "ratio": round(one / zero, 1)}


def main() -> int:
    from importlib.metadata import version

    names = tuple(f"j{i}" for i in range(6))
    servo = ServoState(name=names, position=np.linspace(0, 1, 6), velocity=np.zeros(6), effort=np.ones(6))
    picture = Image(data=np.zeros((480, 640, 3), np.uint8), encoding="rgb8")
    rows = [measure("ServoState, 6 joints (codec JSON)", ServoState, servo, 20000),
            measure("Image 640x480 rgb8 (foxglove.RawImage)", Image, picture, 500)]
    result = {"what": "Foxglove backend, per message: watched() + write(), 0 vs 1 subscribed client",
              "measured": time.strftime("%Y-%m-%d %H:%M:%S %z"), "host": platform.node(),
              "cpu": platform.processor() or platform.machine(), "python": platform.python_version(),
              "foxglove_sdk": version("foxglove-sdk"), "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
