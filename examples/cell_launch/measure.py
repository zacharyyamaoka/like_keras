"""Cross-computer port latency, measured on one clock: a ping placed on the workstation, an echo placed on the box, the
round trip timed back on the workstation (half of it is the one-way latency, with no clock offset in it).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/like_keras uv run --directory /home/bam/like_keras/examples/cell_launch python -m examples.cell_launch.measure --box cell-3lf70284

Also prints the box's CPU and memory while the ping runs at 100 Hz beside the always-on core (`ps` and `free` in
lk-host), and the time one start() took.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import statistics
import subprocess
import time

from robot_msgs.std import Header

import like_keras as lk
from like_keras.backends import dora
from like_keras.backends.dora import computers


class Ping(lk.Component):
    """Sends its wall clock (time.time) and a sequence number."""

    ping = lk.Out(Header)

    def activate(self):
        self.k = 0

    def forward(self):
        self.k += 1
        return Header(stamp=time.time(), frame_id=str(self.k))


class Echo(lk.Component):
    """Sends back what it got, untouched."""

    ping = lk.In(Header, queue=100)
    pong = lk.Out(Header)

    def forward(self, ping):
        return ping


class RoundTrip(lk.Component):
    """Writes the round trip of every echo, in ms, on the clock that stamped it."""

    pong = lk.In(Header, queue=100)

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = ""

    def activate(self):
        self.file = open(self.params.path, "a", encoding="utf-8")  # noqa: SIM115

    def forward(self, pong):
        self.file.write(f"{(time.time() - pong.stamp) * 1000.0:.3f}\n")
        self.file.flush()

    def deactivate(self):
        self.file.close()


def round_trip_system(path: str) -> lk.System:
    with lk.System("cell_ping") as s:
        ping, echo, trip = Ping(), Echo(), RoundTrip(path=path)
        echo_out = echo(ping=ping.o.ping)
        trip(pong=echo_out.pong)
    return s


def box_load(box: str) -> dict:
    """CPU (% of one core, summed) and resident memory of every python process in lk-host, and the box's memory."""
    said = subprocess.run([*computers.ssh(box), "ps -eo pcpu,rss,args | grep '[p]ython'; free -m | sed -n 2p; nproc"],
                          capture_output=True, text=True, timeout=30).stdout.splitlines()
    rows = [line.split(None, 2) for line in said if "python" in line]
    memory, cores = said[-2].split(), said[-1]
    return {
        "processes": [{"cpu_pct": float(cpu), "rss_mb": round(int(rss) / 1024), "what": what[-90:]} for cpu, rss, what in rows],
        "cpu_pct_of_one_core": round(sum(float(cpu) for cpu, _, _ in rows), 1),
        "cores": int(cores), "memory_used_mb": int(memory[2]), "memory_total_mb": int(memory[1]),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--box", default="cell-3lf70284")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--out", default="build/cell_launch/round_trip_ms.txt")
    arguments = parser.parse_args(argv)
    os.makedirs(os.path.dirname(os.path.abspath(arguments.out)), exist_ok=True)
    open(arguments.out, "w").close()
    s = round_trip_system(os.path.abspath(arguments.out))
    deployment = lk.Deployment(s, transport="dora")
    deployment.place(s.ping, process="ping", hz=100)
    deployment.place(s.echo, computer=arguments.box, process="echo")
    deployment.place(s.trip, process="trip")
    up = None if dora.answering()[0] else dora.up(
        machine_id="workstation", interface="0.0.0.0", listen=computers.address_toward(arguments.box))
    try:
        begun = time.monotonic()
        deployment.start()
        launched_s = time.monotonic() - begun
        time.sleep(arguments.seconds / 2)
        load = box_load(arguments.box)
        time.sleep(arguments.seconds / 2)
        begun = time.monotonic()
        deployment.stop()
        stopped_s = time.monotonic() - begun
    finally:
        if up is not None:
            up.down()
    trips = sorted(float(line) for line in open(arguments.out) if line.strip())
    trips = trips[len(trips) // 10:]  # WHY: the first second is start-up (imports, the first zenoh routes)

    def at(q: float) -> float:
        return round(trips[min(len(trips) - 1, int(q * len(trips)))], 2)

    print(json.dumps({
        "box": arguments.box, "launched_s": round(launched_s, 2), "stopped_s": round(stopped_s, 2),
        "round_trips": len(trips), "round_trip_ms": {"p50": at(0.5), "p90": at(0.9), "p99": at(0.99), "max": trips[-1],
                                                      "mean": round(statistics.mean(trips), 2)},
        "box_load": load,
    }, indent=1))
    return 0


if __name__ == "__main__":
    if not os.environ.get("LK_SSH_CONFIG"):
        os.environ["LK_SSH_CONFIG"] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "computers.ssh_config")
    from examples.cell_launch.measure import main as imported_main  # WHY: components rebuild by module:qualname

    raise SystemExit(imported_main())
