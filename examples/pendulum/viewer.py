"""The live feed: an attached, read-only cell whose deployment's data recorder draws the running core in Rerun.

    .venv/bin/python -m examples.pendulum.viewer --web-port 9096 --save /tmp/pendulum.rrd

It only reads (it never writes an exposed input, so it never takes the lease): it can stay up while scripts come and
go, and it can itself be restarted without touching the core. Open the printed web address to watch: the core's boxes
(fetched from its attach socket), its exposed `state` and `command` lighting up with their counts and rates, and
position, velocity and torque, measured (`bus.state`) over commanded (`guard.safe`), in degrees.

WHY no rr.log here (Zach, 2026-12-04, .claude/feedback.md): this file names no viewer technology. The proxy's Outs reach
the data recorder in this deployment's recorder slot; Rerun is one backend behind it, beside MCAP (`--mcap`).
"""

from __future__ import annotations

import argparse
import json
import signal

import like_keras as lk
from examples.pendulum.script import ADDRESS
from like_keras.data_recorder import DataRecorder, Mcap, Rerun


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--address", default=ADDRESS)
    parser.add_argument("--grpc-port", type=int, default=9886)
    parser.add_argument("--web-port", type=int, default=9096)
    parser.add_argument("--save", default="", help="also write the whole feed to this .rrd")
    parser.add_argument("--mcap", default="", help="also record what arrives to this .mcap")
    arguments = parser.parse_args(argv)
    rerun = Rerun(web_port=arguments.web_port, grpc_port=arguments.grpc_port, save=arguments.save or None,
                  application_id="lk_pendulum", recording_id="pendulum-live")
    s = lk.System("viewer")
    s.add(lk.attach(arguments.address), "pendulum")
    recorder = DataRecorder(rerun, *([Mcap(arguments.mcap)] if arguments.mcap else []))
    deployment = lk.Deployment(s, recorder=recorder)
    deployment.place(s.pendulum, hz=100)  # the proxy samples what arrived, 100 times a second
    deployment.start()
    print(json.dumps({"ready": True, "web": rerun.url, "rrd": arguments.save or None}), flush=True)
    try:
        signal.sigwait({signal.SIGTERM, signal.SIGINT})
    finally:
        deployment.stop()
    return 0


if __name__ == "__main__":
    signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM, signal.SIGINT})
    raise SystemExit(main())
