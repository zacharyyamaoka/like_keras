"""The BAM five-bar arm's always-on core: hardware + controller at 100 Hz, exposing `jcs`, `jtc` and `state`
on an attach socket. Scripts, behaviour trees and agents attach, send a plan under the write lease, and leave; the core
never goes down between them (Zach, Daily Note 2026-12-04: "its always running, and we just like change what its
running").

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/like_keras uv run --directory /home/bam/like_keras/examples/bam_fb_arm python -m examples.bam_fb_arm.core

WRAPPING ONLY (Zach, same note: "you basiccaly shouldn't be writing any functional code write now"): every leaf is
arm.py's (BamFBHardware with a Binding, Controller = robot_msgs ControllerManager + robot_controllers JTC, TickSource);
the always-on form is examples/pendulum/core.py's; attach + the write lease are like_keras CONTRACT §4.5 / §9.3.
Twin only today: REAL refuses in activate() (arm.py), so this cannot open a bus.
"""

from __future__ import annotations

import argparse
import json
import signal

import like_keras as lk

from .arm import MIXED, REAL, TWIN, BamFBHardware, Controller, Recorder, TickSource

LANGUAGE = "python"  # THE LINE (robot_msgs.language, CONTRACT §15 A68). The whole core in C++ where a C++ side counts: "cpp"

NAME = "bam_fb_core"
ADDRESS = f"unix:/run/user/1000/like_keras/{NAME}.sock"
BINDINGS = {"twin": TWIN, "real": REAL, "mixed": MIXED}


def always_on(bind: str = "twin", language: str = LANGUAGE) -> lk.Deployment:
    """The core alone: what it exposes is the attach socket. The policy, perception and the planning tree stay outside.

    `language` is one line for both levels: each node's C++ side where one counts (lk.Deployment, A68) and each part
    built inside a node (Controller's JTC). Asking for C++ never makes anything C++ by itself; every row says what ran."""
    with lk.System(NAME) as s:
        clock, hw, recorder = TickSource(), BamFBHardware(name="hw", binding=BINDINGS[bind]), Recorder()
        controller = Controller(language=language)
        hw_out = hw(controller.o.command, clock.o.tick)
        controller(state=hw_out.state)  # jcs / jtc left unbound: attach clients write them
        recorder(image=[hw_out.overhead_image, hw_out.front_image])  # WHY: arm.py's sink for the camera Outs
        # WHY no `result`: robot_msgs SequenceRun is not in the wire catalogue yet (KeyError over attach, 2026-12-04),
        # so attached clients judge 'done' from `state` settling; registering it is robot_msgs' job, not this wrapper's
        s.expose(controller.jcs, controller.jtc, hw_out.state)
    keepers = [recorder]
    deployment = lk.Deployment(s, language=language)
    deployment.place(*(x for x in lk.system.leaves_of(s) if x not in keepers), process="bam-fb-core", hz=100)
    for keeper in keepers:
        deployment.place(keeper, process="bam-fb-core")
    return deployment


def languages(deployment: lk.Deployment, sheet: dict, asked: str) -> dict:
    """What the line asked and what ran, per node (the datasheet's A68 rows) and per part inside a node (each
    Controller's robot_msgs.language rows): the ready line carries it, so a C++ run is never assumed from the flag."""
    nodes = {name: {key: node[key] for key in ("asked", "why") if key in node} | {"ran": node.get("language")}
             for name, node in _leaf_sheets(sheet)}
    parts = [row for leaf in lk.system.leaves_of(deployment._system) if isinstance(leaf, Controller)
             for row in leaf.language.rows()]
    ran_cpp = sum(row["ran"] == "cpp" for row in parts) + sum(node["ran"] == "cpp" for node in nodes.values())
    return {"asked": asked, "ran_cpp": ran_cpp, "of": len(parts) + len(nodes), "nodes": nodes, "parts": parts}


def _leaf_sheets(sheet: dict):
    """(name, leaf sheet) for every leaf on the datasheet, however deep (a leaf's sheet is the dict that has `impl`)."""
    stack = [("", sheet)]
    while stack:
        name, value = stack.pop()
        if isinstance(value, dict):
            if "impl" in value and "ports" in value:
                yield name, value
                continue
            stack.extend((key, child) for key, child in value.items())
        elif isinstance(value, list):
            stack.extend((name, child) for child in value)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bind", choices=sorted(BINDINGS), default="twin")
    parser.add_argument("--record", default="", help="an .mcap path: every exposed port, for the run's evidence")
    parser.add_argument("--language", choices=("python", "cpp"), default=LANGUAGE,
                        help=f"the language line for this run (default: LANGUAGE = {LANGUAGE!r} in this file)")
    arguments = parser.parse_args(argv)
    deployment = always_on(arguments.bind, arguments.language)
    if arguments.record:
        deployment.record(arguments.record)
    sheet = deployment.describe()
    deployment.start()
    print(json.dumps({"ready": True, "bind": arguments.bind, "attach": sheet.get("attach"),
                      "language": languages(deployment, sheet, arguments.language)}), flush=True)
    try:
        signal.sigwait({signal.SIGTERM, signal.SIGINT})
    finally:
        deployment.stop()
    return 0


if __name__ == "__main__":
    signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM, signal.SIGINT})
    raise SystemExit(main())
