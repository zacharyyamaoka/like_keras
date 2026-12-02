"""`python -m examples.usecases [NAME ...] [--backend inproc|dora] [--seconds S] [--private-dora] [--json]`."""

from __future__ import annotations

import argparse
import json
import sys

from examples.usecases import harness


def main() -> int:
    parser = argparse.ArgumentParser(description="Run like_keras use cases (mock boxes, real communication).")
    parser.add_argument("names", nargs="*", help="use cases to run (default: list them)")
    parser.add_argument("--backend", default="inproc", choices=["inproc", "dora"])
    parser.add_argument("--seconds", type=float)
    parser.add_argument("--private-dora", action="store_true",
                        help="start a dora coordinator and daemon for this run (in a private network namespace)")
    parser.add_argument("--machine-id", help="with --private-dora: name its daemon, as a distributed set-up does")
    parser.add_argument("--json", action="store_true", help="print each report as one JSON line")
    arguments = parser.parse_args()
    if not arguments.names:
        for name in harness.names():
            print(f"{name:<22} {harness.title(name)}")
        return 0
    names = harness.names() if arguments.names == ["all"] else arguments.names
    private = None
    if arguments.private_dora:
        from like_keras.backends import dora

        private = dora.up(machine_id=arguments.machine_id)
    failed = 0
    try:
        for name in names:
            if arguments.backend not in getattr(harness.load(name), "BACKENDS", ("inproc", "dora")):
                print(f"{name} on {arguments.backend}: skipped, the use case names its backends (BACKENDS)", flush=True)
                continue
            report = harness.run(name, arguments.backend, arguments.seconds)
            print(json.dumps(report, default=str) if arguments.json else harness.table(report), flush=True)
            failed += bool(harness.hard(report["problems"]))
    finally:
        if private is not None:
            private.down()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
