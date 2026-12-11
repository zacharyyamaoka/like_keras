"""A tiny owner for tests/test_names.py: holds a name with like_keras.names.own and serves one Echo box under it.

    python tests/names_support/owner.py <name> <rows.jsonl> [--replace] [--no-queue]

Prints "ready <address>" each time it serves the name, "taken <why>" (exit 3) when the name is held, and exits with
own()'s code otherwise. Echo writes every command it receives as a JSON row {"pid", "stamp"} to <rows.jsonl>.
"""

from __future__ import annotations

import dataclasses
import json
import os
import sys

from robot_msgs.std import Header

import like_keras as lk
from like_keras import names


class Echo(lk.Component):
    command = lk.In(Header, optional=True)
    state = lk.Out(Header)

    @dataclasses.dataclass(frozen=True)
    class Params:
        rows: str

    def forward(self, command):
        if command is not None:
            with open(self.params.rows, "a") as file:
                file.write(json.dumps({"pid": os.getpid(), "stamp": command.stamp}) + "\n")
        return Header(stamp=float(os.getpid()))


def build(rows: str) -> lk.Deployment:
    system = lk.System("echo_owner")
    box = system.add(Echo(rows=rows), "box")
    system.expose(box.command, box.state)
    deployment = lk.Deployment(system)
    deployment.place(system.box, hz=100)
    return deployment


def main() -> int:
    name, rows, *flags = sys.argv[1:]
    try:
        return names.own(name, lambda: build(rows), replace="--replace" in flags, queue="--no-queue" not in flags,
                         ready=lambda address: print("ready", address, flush=True), by=f"test owner {os.getpid()}")
    except names.NameTaken as taken:
        print("taken", taken, flush=True)
        return 3


if __name__ == "__main__":
    sys.exit(main())
