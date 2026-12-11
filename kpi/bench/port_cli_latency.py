"""One-shot latency of `lk pub --once` and `lk call` (CONTRACT §15 A74), unix socket vs the TCP listener on loopback.

An inproc deployment of one 1 kHz component (so its own period adds at most 1 ms) answering `utility_request` on
`utility_response` by request_id. For each address, N times, through like_keras.ports exactly as the CLI runs it:
- connect: open the connection, HELLO + DESCRIBE answered;
- write+ack: one WRITE and its acknowledgement (the HELLO after it answered, no REFUSED): what `pub --once` waits for
  before its two-period linger;
- call: one WRITE on utility_request until its UserResponse is back;
- process: the whole `lk pub --once` / `lk call` as a fresh process (interpreter start and imports included), fewer times.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -m kpi.bench.port_cli_latency [--n 300]

Prints one JSON object: milliseconds, median / p90 / p99 / max per measure and address.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import socket
import statistics
import subprocess
import sys
import time
import uuid

from robot_msgs.interaction import CommandRequest, UserResponse
from robot_msgs.std import Header

import like_keras as lk


class Answerer(lk.Component):
    """utility_request -> utility_response, once per request_id."""

    utility_request = lk.In(CommandRequest)
    utility_response = lk.Out(UserResponse)

    @dataclasses.dataclass(frozen=True)
    class Params:
        pass

    def activate(self):
        self._answered = None

    def forward(self, utility_request):
        if utility_request is None or utility_request.request_id == self._answered:
            return None
        self._answered = utility_request.request_id
        return UserResponse(header=Header(stamp=time.time()), request_id=utility_request.request_id, status="done",
                            text="ok")


def stats(samples: list[float]) -> dict:
    ordered = sorted(samples)
    pick = lambda q: ordered[min(len(ordered) - 1, int(q * len(ordered)))]
    return {"n": len(ordered), "median": round(statistics.median(ordered), 3), "p90": round(pick(0.9), 3),
            "p99": round(pick(0.99), 3), "max": round(ordered[-1], 3)}


def measure(address: str, n: int, processes: int) -> dict:
    from like_keras import ports

    connect, ack, call = [], [], []
    for _ in range(n):
        started = time.perf_counter()
        client = ports.PortClient(address, "latency")
        client.ack(time.monotonic() + 2)  # the first HELLO's reply too: the connection is ready
        connect.append((time.perf_counter() - started) * 1e3)
        name = client.port("utility_request", "in")
        value = ports._value(client, name, "{verb: ping}", f"bench-{uuid.uuid4().hex[:8]}")
        started = time.perf_counter()
        client.write(name, value)
        client.ack(time.monotonic() + 2)
        ack.append((time.perf_counter() - started) * 1e3)
        client.close()
        client = ports.PortClient(address, "latency")
        client.ack(time.monotonic() + 2)
        started = time.perf_counter()
        ports.call(client, "utility_request", "{verb: ping}", reply_spec=None, timeout_s=2)
        call.append((time.perf_counter() - started) * 1e3)
        client.close()
        time.sleep(0.002)
    process = {"pub": [], "call": []}
    for _ in range(processes):
        for command, data in (("pub", "{verb: ping}"), ("call", "{verb: ping}")):
            started = time.perf_counter()
            subprocess.run([sys.executable, "-m", "like_keras.cli", command, address, "utility_request", data],
                           check=True, capture_output=True)
            process[command].append((time.perf_counter() - started) * 1e3)
    return {"connect": stats(connect), "write+ack": stats(ack), "call": stats(call),
            "process lk pub --once": stats(process["pub"]), "process lk call": stats(process["call"])}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--n", type=int, default=300)
    parser.add_argument("--processes", type=int, default=20)
    arguments = parser.parse_args()
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    os.environ["LK_ATTACH_TCP"] = f"127.0.0.1:{port}"
    system = lk.System(f"latency_{os.getpid()}")
    box = system.add(Answerer(), "box")
    system.expose(box.utility_request, box.utility_response)
    deployment = lk.Deployment(system)
    deployment.place(system.box, hz=1000)
    sheet = deployment.describe()
    deployment.start()
    try:
        results = {kind: measure(sheet["attach"][key], arguments.n, arguments.processes)
                   for kind, key in (("unix", "socket"), ("tcp", "tcp"))}
    finally:
        deployment.stop()
    print(json.dumps({"ms": results, "component_hz": 1000, "python": sys.version.split()[0]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
