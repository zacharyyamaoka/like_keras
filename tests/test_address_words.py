"""Where a component runs is its address, computer / process / thread; what carries messages is the transport.

    dep = lk.Deployment(cell, transport="dora")
    dep.place(cell.tree, cell.jtc, thread="control", hz=100)   # two components, one thread: the same name
    dep.place(cell.planner, process="planner", hz=10)
    dep.place(cell.detect, computer="win-a", process="grasp", hz=10)
    lk.Deployment(cell, one_process=True)                      # test switch: every process a thread of this one

WHY (Zach, Dec 2, picking "A. Address" of three vocabulary proposals, vault: Placement Vocabulary — Three
Proposals): "it just tells you basically where it runs", "I prefer to just have like different dimensions for each
thing and make them very clear ... we don't want to tangle things together", "what carries message between
processes? Okay, let's call that transport. And that's where now you can select Dora or like something else", and
"dora does not tell me its different process that means nothing to me". So: `computer=` (was `host=`), a named
`thread=` (a group had no name), `transport=` (was `backend=`), `one_process=True` (was `backend=inproc`), and each
wire reads back what it crosses in plain words. Every old word keeps working: eight box lanes are open on it, and the
kpi ruler's miswire codes ("group") are frozen.

Additive only: `crosses` keeps its values; the plain words are a new `across` field on each edge.

    PYTHONPATH=<this worktree>/src /home/bam/like_keras/.venv/bin/python -m pytest -q tests/test_address_words.py
"""

from __future__ import annotations

import os

import pytest

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

import like_keras as lk  # noqa: E402
import like_keras.backends.dora as dora  # noqa: E402
import like_keras.backends.inproc as inproc  # noqa: E402
from robot_msgs.std import Header  # noqa: E402


class Source(lk.Component):
    out = lk.Out(Header)

    def forward(self):
        return Header(stamp=self.now())


class Sink(lk.Component):
    inp = lk.In(Header)

    def forward(self, inp):
        return None


def cell():
    system = lk.System("cell")
    tree = system.add(Source(), "tree")
    jtc = system.add(Sink(), "jtc", inp=tree.out)
    camera = system.add(Sink(), "camera", inp=tree.out)
    planner = system.add(Sink(), "planner", inp=tree.out)
    detect = system.add(Sink(), "detect", inp=tree.out)
    return system, tree, jtc, camera, planner, detect


def placed(**deployment):
    system, tree, jtc, camera, planner, detect = cell()
    dep = lk.Deployment(system, **deployment)
    dep.place(tree, jtc, thread="control", hz=100)
    dep.place(camera, thread="camera", hz=30)
    dep.place(planner, process="planner", hz=10)
    if deployment.get("one_process"):
        dep.place(detect, process="grasp", hz=10)
    else:
        dep.place(detect, computer="win-a", process="grasp", hz=10)
    return dep


def across(sheet: dict) -> dict[str, str]:
    return {edge["dst"].split(".")[1]: edge["across"] for edge in sheet["edges"] if edge["src"] == "cell.tree.out"}


# ---------------------------------------------------------------------------------------------- the address


def test_computer_is_the_word_for_the_machine():
    sheet = placed(transport="dora").describe()
    detect = next(group for group in sheet["groups"] if group["order"] == ["cell.detect"])
    assert detect["computer"] == "win-a"


def test_host_still_works():
    system, tree, jtc, camera, planner, detect = cell()
    dep = lk.Deployment(system, backend=dora).place(tree, jtc, camera, planner, hz=10)
    dep.place(detect, process="grasp", host="win-a", hz=10)
    detect_group = next(group for group in dep.describe()["groups"] if group["order"] == ["cell.detect"])
    assert detect_group["computer"] == "win-a"


def test_a_thread_has_a_name_and_two_places_can_share_it():
    system, tree, jtc, camera, planner, detect = cell()
    dep = lk.Deployment(system, transport="dora")
    dep.place(tree, thread="control", hz=100).place(jtc, thread="control", hz=100)
    dep.place(camera, planner, detect, hz=10)
    groups = dep.describe()["groups"]
    control = [group for group in groups if group["thread"] == "control"]
    assert len(control) == 1 and control[0]["order"] == ["cell.tree", "cell.jtc"]
    assert all(isinstance(group["thread"], str) and group["thread"] for group in groups)  # unnamed: one is made up


def test_one_thread_name_cannot_be_in_two_processes():
    system, tree, jtc, camera, planner, detect = cell()
    dep = lk.Deployment(system, transport="dora")
    dep.place(tree, thread="control", hz=100).place(jtc, thread="control", process="elsewhere", hz=100)
    dep.place(camera, planner, detect, hz=10)
    with pytest.raises(ValueError, match="control"):
        dep.describe()


# ---------------------------------------------------------------------------------------------- read back


def test_each_wire_says_what_it_crosses_in_plain_words():
    assert across(placed(transport="dora").describe()) == {
        "jtc": "same thread",
        "camera": "across threads",
        "planner": "across processes",
        "detect": "across computers",
    }


def test_crosses_keeps_its_old_values():
    edges = {edge["dst"]: edge["crosses"] for edge in placed(transport="dora").describe()["edges"]}
    assert edges["cell.jtc.inp"] == "none" and edges["cell.camera.inp"] == "group"
    assert edges["cell.planner.inp"] == "process"


# ---------------------------------------------------------------------------------------------- transport


def test_transport_names_what_carries_messages():
    assert placed(transport="dora").describe()["transport"]["name"] == "dora"


def test_backend_still_works():
    system, tree, jtc, camera, planner, detect = cell()
    sheet = lk.Deployment(system, backend=dora).place(tree, jtc, camera, planner, detect, hz=10).describe()
    assert sheet["transport"]["name"] == "dora"


def test_an_unknown_transport_is_refused_by_name():
    system, *_ = cell()
    with pytest.raises(ValueError, match="carrier_pigeon"):
        lk.Deployment(system, transport="carrier_pigeon")


def test_one_process_runs_every_process_as_a_thread_of_this_one():
    sheet = placed(one_process=True).describe()
    assert sheet["one_process"] is True
    assert across(sheet)["planner"] == "across processes"  # still read back as written: the address is unchanged


def test_one_process_refuses_another_computer():
    system, tree, jtc, camera, planner, detect = cell()
    dep = lk.Deployment(system, one_process=True).place(tree, jtc, camera, planner, hz=10)
    dep.place(detect, computer="win-a", hz=10)
    with pytest.raises(ValueError, match="win-a"):
        dep.describe()


def test_one_process_and_a_transport_are_not_given_together():
    system, *_ = cell()
    with pytest.raises(ValueError):
        lk.Deployment(system, transport="dora", one_process=True)


def test_inproc_backend_still_means_one_process():
    system, tree, jtc, camera, planner, detect = cell()
    sheet = lk.Deployment(system, backend=inproc).place(tree, jtc, camera, planner, detect, hz=10).describe()
    assert sheet["one_process"] is True
