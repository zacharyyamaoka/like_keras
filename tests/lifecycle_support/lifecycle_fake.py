"""A fake target resolver and a plain "module:callable" target for tests/test_lifecycle.py. Nothing opens a device.

    LK_TARGETS=lifecycle_fake:resolve   claims "fake:<word>" -> a one-Echo deployment named "fake:<word>"
    lifecycle_fake:deployment           a plain builder (the `ros2 run pkg exe` shape): run it with --name

$FAKE_HELD_BY=<pid> makes every fake target read as held by that pid without the name (a stray process on the port).
"""

from __future__ import annotations

import dataclasses
import os
import pathlib

from robot_msgs.std import Header

import like_keras as lk
from like_keras import lifecycle

HERE = str(pathlib.Path(__file__).resolve().parent)


class Echo(lk.Component):
    command = lk.In(Header, optional=True)
    state = lk.Out(Header)

    def forward(self, command):
        return Header(stamp=float(os.getpid()))


def deployment() -> lk.Deployment:
    system = lk.System("lifecycle_fake")
    box = system.add(Echo(), "box")
    system.expose(box.command, box.state)
    built = lk.Deployment(system)
    built.place(system.box, hz=50)
    return built


def _held() -> list[tuple[int, str]]:
    pid = os.environ.get("FAKE_HELD_BY")
    return [(int(pid), "stray_tool")] if pid else []


def resolve(text: str):
    if not text.startswith("fake:"):
        return None
    if text == "fake:broken":
        raise lifecycle.Refused("fake:broken is claimed by no driver")
    return lifecycle.Target(name=text, build=deployment, describe=f"fake echo for {text}", holders=_held,
                            env={"PYTHONPATH": os.pathsep.join(filter(None, [HERE, os.environ.get("PYTHONPATH")]))})


resolve.known = lambda: ["fake:dev0"]
