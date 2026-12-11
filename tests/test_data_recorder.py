"""The data recorder (like_keras.data_recorder): one sink in a deployment's recorder slot, swappable backends behind it.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras pytest -q tests/test_data_recorder.py

What is pinned: like_keras and its MCAP backend run with rerun absent; no file of like_keras outside rerun_view.py, and
no example component or script, imports rerun; every backend receives the same messages (MCAP read back from the file,
Rerun from its own .rrd when rerun is installed); every Out of every box is subscribed, same thread or not; the graph is
the datasheet's, and an attach proxy is replaced by the deployment it reaches; under dora the slot is refused.
"""

from __future__ import annotations

import collections
import pathlib
import re
import subprocess
import sys

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoState

import like_keras as lk
from like_keras import record
from like_keras.data_recorder import OUTSIDE, DataRecorder, Mcap, SystemGraph

from kpi.support.reporting import Reporting, ports  # A75: log, health, metrics are a domain's (the ruler's here)

REPO = pathlib.Path(__file__).resolve().parents[1]


class Board(Reporting, lk.Component):
    command = lk.In(ServoCommand, lagged=True)
    state = lk.Out(ServoState)
    log, health, metrics = ports()

    def activate(self):
        self._q = 0.0

    def forward(self, command):
        if command is not None:
            self._q = float(command.position[0])
        return ServoState(name=("j",), position=np.array([self._q]), velocity=np.array([0.0])), None, None, None


class Hold(Reporting, lk.Component):
    state = lk.In(ServoState)
    command = lk.Out(ServoCommand)
    log, health, metrics = ports()

    def forward(self, state):
        if state is None:
            return None
        self.log.info("holding at %.3f", float(state.position[0]))
        return ServoCommand(name=("j",), position=np.array([float(state.position[0]) + 0.01])), None, None, None


def loop(name: str) -> lk.System:
    s = lk.System(name)
    board = s.add(Board(), "board")
    hold = s.add(Hold(), "hold", state=board.state)
    s.wire(board, command=hold.command)
    s.expose(board.state)
    return s


class Memory:
    """A backend that keeps what it is given (the backend protocol, no technology)."""

    def __init__(self):
        self.graph, self.messages, self.frames, self.closed = None, [], 0, False

    def open(self, graph):
        self.graph = graph

    def write(self, topic, value, t):
        self.messages.append((topic, value, t))

    def frame(self, t, stats):
        self.frames += 1

    def close(self):
        self.closed = True


def run_lockstep(s: lk.System, recorder: DataRecorder, seconds: float = 1.0) -> lk.Deployment:
    deployment = lk.Deployment(s, realtime=False, recorder=recorder)
    deployment.place(s.board, s.hold, hz=50)
    deployment.start(until=seconds)
    return deployment


def test_every_out_of_every_box_reaches_each_backend_alike(tmp_path):
    memory = Memory()
    recorder = DataRecorder(Mcap(tmp_path / "run.mcap"), memory)
    run_lockstep(loop("same_messages"), recorder)
    seen = collections.Counter(topic for topic, _, _ in memory.messages)
    # same thread: board -> hold -> board never crosses a group, and both edges are still recorded
    assert seen["same_messages.board.state"] == seen["same_messages.hold.command"] > 40, seen
    assert seen["same_messages.hold.log"] > 0 and seen["same_messages.board.health"] >= 1, seen
    channels, messages = record.read(tmp_path / "run.mcap")
    in_file = collections.Counter(channels[channel][0] for channel, _, _ in messages)
    assert in_file == seen  # the MCAP backend got every message the recorder delivered, in the file
    assert memory.closed and memory.frames >= 1
    assert recorder.stats["same_messages.board.state"].count == seen["same_messages.board.state"]


def test_the_graph_is_the_datasheets(tmp_path):
    memory = Memory()
    run_lockstep(loop("shape"), DataRecorder(memory))
    graph = memory.graph
    assert graph.components == ["shape.board", "shape.hold", OUTSIDE]
    assert graph.ports["shape.board.state"] == ["shape.hold", OUTSIDE]  # read inside and exposed
    assert graph.ports["shape.hold.command"] == ["shape.board"]
    assert graph.threads["shape.board"] == "50 Hz"
    assert "shape.board.state" in graph.observed


def test_the_recorder_is_not_planned_or_placed(tmp_path):
    s = loop("unplanned")
    deployment = lk.Deployment(s, realtime=False, recorder=DataRecorder(Memory()))
    deployment.place(s.board, s.hold, hz=50)
    with_recorder = deployment.describe()
    bare = lk.Deployment(loop("unplanned"), realtime=False)
    bare.place(bare.robot.board, bare.robot.hold, hz=50)
    assert with_recorder["components"].keys() == bare.describe()["components"].keys()
    assert with_recorder["hash"] == bare.describe()["hash"]  # the datasheet does not change


def test_an_attach_proxy_is_drawn_as_the_deployment_it_reaches():
    remote = {
        "system": "core",
        "components": {"core.arm.bus": {"ports": {"state": {"dir": "out"}, "command": {"dir": "in"}}},
                       "core.arm.jtc": {"ports": {"state": {"dir": "in"}, "trajectory": {"dir": "in"},
                                                  "command": {"dir": "out"}}}},
        "edges": [{"src": "core.arm.bus.state", "dst": "core.arm.jtc.state"},
                  {"src": "core.arm.jtc.command", "dst": "core.arm.bus.command"}],
        "groups": [{"hz": 100, "order": ["core.arm.bus", "core.arm.jtc"]}],
        "exposed": {"state": "core.arm.bus.state", "trajectory": "core.arm.jtc.trajectory"},
    }
    local = {
        "system": "viewer",
        "components": {"viewer.arm": {"impl": "like_keras:attach", "params": {"address": "unix:/x.sock"},
                                      "ports": {"state": {"dir": "out"}, "trajectory": {"dir": "in"}}}},
        "edges": [],
        "groups": [{"hz": 100, "order": ["viewer.arm"]}],
        "exposed": {},
    }
    graph = SystemGraph.from_sheet(local, fetch=lambda address: remote)
    assert graph.system == "core"
    assert graph.components == ["core.arm.bus", "core.arm.jtc", OUTSIDE]
    assert graph.aliases == {"viewer.arm.state": "core.arm.bus.state"}
    assert graph.ports["core.arm.bus.state"] == ["core.arm.jtc", OUTSIDE]
    assert graph.ports[f"{OUTSIDE}.trajectory"] == ["core.arm.jtc"]


def test_refused_under_dora():
    from like_keras.backends import dora

    s = loop("refused")
    deployment = lk.Deployment(s, backend=dora, recorder=DataRecorder(Memory()))
    deployment.place(s.board, s.hold, hz=50)
    with pytest.raises(ValueError, match="data recorder"):
        deployment.describe()


BLOCKED = """
import sys, pathlib
sys.modules["rerun"] = None  # importing rerun now raises ImportError
sys.path[:0] = [{src!r}, {repo!r}]
import like_keras as lk
from like_keras.data_recorder import DataRecorder, Mcap
from tests.test_data_recorder import loop, run_lockstep
run_lockstep(loop("no_rerun"), DataRecorder(Mcap({path!r})))
assert pathlib.Path({path!r}).stat().st_size > 1000
assert not [name for name in sys.modules if name.startswith("rerun") and sys.modules[name] is not None]
print("ok")
"""


def test_like_keras_and_mcap_run_with_rerun_absent(tmp_path):
    code = BLOCKED.format(src=str(REPO / "src"), repo=str(REPO), path=str(tmp_path / "run.mcap"))
    done = subprocess.run([sys.executable, "-c", code], check=False, capture_output=True, text=True, timeout=120)
    assert done.returncode == 0 and done.stdout.strip() == "ok", done.stderr[-2000:]


def test_nothing_but_the_rerun_backend_imports_rerun():
    """Zach, 2026-12-04: components, main code and scripts never call rr.log; they emit on ports (.claude/feedback.md)."""
    importers = []
    for path in [*(REPO / "src/like_keras").rglob("*.py"), *(REPO / "examples").rglob("*.py")]:
        if ".venv" in path.parts:
            continue
        text = path.read_text(encoding="utf-8")
        if re.search(r"^\s*(import rerun|from rerun)\b", text, re.MULTILINE):
            importers.append(str(path.relative_to(REPO)))
    assert importers == ["src/like_keras/rerun_view.py"], importers


def rows_per_entity(rrd: pathlib.Path) -> collections.Counter:
    """Rows per entity path, as rerun's own reader prints the file (`rerun rrd print`): an oracle outside like_keras."""
    rerun = pathlib.Path(sys.executable).with_name("rerun")
    printed = subprocess.run([str(rerun), "rrd", "print", str(rrd)], check=False, capture_output=True, text=True, timeout=120)
    rows = collections.Counter()
    for match in re.finditer(r"with (\d+) rows .*? - (/\S+) - data columns", printed.stdout + printed.stderr):
        rows[match.group(2)] += int(match.group(1))
    return rows


def test_rerun_backend_gets_the_same_messages(tmp_path):
    pytest.importorskip("rerun")
    from like_keras.data_recorder import Rerun

    rrd = tmp_path / "run.rrd"
    memory = Memory()
    recorder = DataRecorder(Rerun(save=str(rrd), application_id="lk_test", recording_id="same"), memory)
    run_lockstep(loop("rerun_same"), recorder)
    seen = collections.Counter(topic for topic, _, _ in memory.messages)
    rows = rows_per_entity(rrd)
    # one row per message: the position of every state the board sent, and every command the hold sent
    assert rows["/values/position_deg/j/board.state"] == seen["rerun_same.board.state"] > 40, rows
    assert rows["/values/position_deg/j/hold.command"] == seen["rerun_same.hold.command"], rows
    assert rows["/system/log"] == seen["rerun_same.hold.log"] + seen["rerun_same.board.log"], rows
    assert rows["/system/graph"] >= 2  # the edges (static) and at least one frame of nodes
