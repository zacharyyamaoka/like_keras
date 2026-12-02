"""Lane dora's tests of what "first class" means for the dora backend (Zach, 2026-12-02: "Dora RS support first
class"), each written before the fix it judges:

1. A System whose message types come from a catalogue of its own (CONTRACT §15 A61, the README's `register(...)` at
   import) runs across dora processes. Before: every node died at start-up with `KeyError: '<type>'`, because a node
   looked its port types up before it had imported the module that registers them.
2. `start()` returns only with every node stepping. A node that never starts makes it raise, naming the node and
   where its output is, and no dataflow is left running. Before: `start()` waited 30 s and returned as if all was
   well, while dora restarted the dead nodes forever.
3. A type that no catalogue has in the node's process is refused at once, naming the type and the fix.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test python kpi/run.py \
        ../tests/test_dora_first_class.py

It needs a private dora (bwrap --unshare-net, as kpi/run.py runs the dora suites).
"""

from __future__ import annotations

import dataclasses
import json
import os
import time
import types

import pytest

import like_keras as lk
from kpi.support.lk import backend
from like_keras import catalogue
from like_keras.catalogue import Catalogue, register

first = register(Catalogue("first_class_msgs", version="0.1"))  # registered when this module is imported


@first.message("first_class/Tick")
@dataclasses.dataclass(frozen=True)
class Tick:
    number: int
    stamp: float


@first.message("first_class/Command")
@dataclasses.dataclass(frozen=True)
class Command(Tick):
    """A subclass of the port's type, as robot_msgs' CommandRequest is of UserRequest ("Send a subclass")."""

    verb: str = ""


late = Catalogue("late_msgs", version="0.1")  # NOT registered at import: only the test's own process registers it


@late.message("late/Tick")
@dataclasses.dataclass(frozen=True)
class LateTick:
    number: int


class Counter(lk.Component):
    tick = lk.Out(Tick)

    def activate(self):
        self.number = 0

    def forward(self):
        self.number += 1
        return Tick(number=self.number, stamp=self.now())


class TickLog(lk.Component):
    tick = lk.In(Tick, queue=64)

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = "ticks.jsonl"

    def forward(self, tick):
        with open(self.params.path, "a") as file:
            file.write(json.dumps({"number": tick.number, "pid": os.getpid()}) + "\n")


class LateCounter(lk.Component):
    tick = lk.Out(LateTick)

    def forward(self):
        return LateTick(number=1)


class LateLog(lk.Component):
    tick = lk.In(LateTick, queue=8)

    def forward(self, tick):
        return None


class Commander(lk.Component):
    tick = lk.Out(Tick)  # the port says Tick; what is sent is a Command

    def forward(self):
        return Command(number=1, stamp=self.now(), verb="pause")


class KindLog(lk.Component):
    tick = lk.In(Tick, queue=64)

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = "kinds.jsonl"

    def forward(self, tick):
        with open(self.params.path, "a") as file:
            file.write(json.dumps({"kind": type(tick).__name__, "verb": getattr(tick, "verb", None)}) + "\n")


def two_processes(name: str, source: lk.Component, sink: lk.Component, backend_name: str = "dora") -> lk.Deployment:
    s = lk.System(name)
    s.add(source, "source")
    s.add(sink, "sink", tick=s.source.tick)
    dep = lk.Deployment(s, backend=backend(backend_name))
    dep.place(s.source, process="source", hz=50)
    dep.place(s.sink, process="sink")
    return dep


def running(name: str) -> bool:
    from like_keras.backends import dora

    code, listing = dora.call("list", timeout=30)  # a stopped dataflow stays listed, as Finished or Failed
    return code == 0 and any(line.split()[1:3] == [name, "Running"] for line in listing.splitlines()[1:])


def test_own_catalogue_crosses_dora_processes(tmp_path, request):
    request.getfixturevalue("private_dora")
    log = tmp_path / "ticks.jsonl"
    dep = two_processes(f"own_catalogue_{os.getpid()}", Counter(), TickLog(path=str(log)))
    begun = time.monotonic()
    try:
        dep.start()
        took = time.monotonic() - begun
        time.sleep(2.0)
    finally:
        dep.stop()
    assert took < 20.0, f"start() took {took:.1f} s"
    got = [json.loads(line) for line in log.read_text().splitlines()] if log.exists() else []
    assert len(got) >= 50, f"the reader got {len(got)} ticks in 2 s at 50 Hz"
    numbers = [row["number"] for row in got]
    assert numbers == sorted(numbers), "ticks arrived out of order"
    assert {row["pid"] for row in got} != {os.getpid()}, "the reader ran in the launching process"


def test_start_raises_when_a_node_never_starts(tmp_path, request, monkeypatch):
    request.getfixturevalue("private_dora")
    from like_keras.backends.dora import emit

    real = emit.sys  # every node's interpreter becomes /bin/false: it exits before like_keras is imported
    monkeypatch.setattr(emit, "sys", types.SimpleNamespace(executable="/bin/false", path=real.path,
                                                           prefix=real.prefix, base_prefix=real.base_prefix))
    name = f"never_starts_{os.getpid()}"
    dep = two_processes(name, Counter(), TickLog(path=str(tmp_path / "ticks.jsonl")))
    begun = time.monotonic()
    try:
        with pytest.raises((RuntimeError, TimeoutError)) as refused:
            dep.start()
        took = time.monotonic() - begun
        text = str(refused.value)
        assert "source" in text and "sink" in text, f"the error does not name the nodes: {text}"
        assert str(emit.directory_of(name)) in text, f"the error does not say where the nodes' output is: {text}"
        assert took < 45.0, f"start() raised after {took:.1f} s"
        assert not running(name), "the dataflow was left running after start() raised"
    finally:
        dep.stop()


def test_a_type_on_no_catalogue_in_the_node_is_refused_at_once(request):
    request.getfixturevalue("private_dora")
    register(late)
    name = f"late_type_{os.getpid()}"
    dep = two_processes(name, LateCounter(), LateLog())
    begun = time.monotonic()
    try:
        with pytest.raises(RuntimeError, match="late/Tick") as refused:
            dep.start()
        took = time.monotonic() - begun
        assert "register" in str(refused.value), f"the refusal does not say the fix: {refused.value}"
        assert took < 15.0, f"start() raised after {took:.1f} s"
        assert not running(name), "the dataflow was left running after start() raised"
    finally:
        dep.stop()
        catalogue._catalogues.pop("late_msgs", None)
        catalogue._changed()


# ---------------------------------------------------------------- this machine's daemon may have a name
#
# Zach, 2026-11-28: a deployment should be "brought up in the dora system that is always there". That daemon runs with
# --machine-id (the always-on one on the workstation is `ubuntu`), and dora only gives such a daemon the nodes deployed
# to its id: every like_keras dataflow was refused with "failed to resolve daemon for machine None" (the dora box's
# feedback 2026-11-28-gateway-ignores-host). A process placed without host= runs on THIS machine, whatever its daemon
# is called; so does the gateway.


def fake_proc(folder, *command_lines: list[str]):
    """A /proc with one process per command line (and no namespace links: every process counts as ours)."""
    for pid, argv in enumerate(command_lines, start=100):
        (folder / str(pid)).mkdir()
        (folder / str(pid) / "cmdline").write_bytes(b"\0".join(part.encode() for part in argv) + b"\0")
    return str(folder)


def test_local_machine_is_the_name_of_the_daemon_on_this_machine(tmp_path):
    from like_keras.backends import dora

    python_form = ["/v/bin/python", "/v/bin/dora", "daemon", "--machine-id", "ubuntu", "--coordinator-addr", "127.0.0.1"]
    binary_form = ["dora", "daemon", "--machine-id=rack", "--quiet"]
    unnamed = ["/usr/bin/dora", "daemon", "--coordinator-addr", "127.0.0.1", "--quiet"]
    elsewhere = ["dora", "daemon", "--machine-id", "lab", "--coordinator-port", "40000"]  # another coordinator's
    others = [["dora", "coordinator"], ["python", "-m", "like_keras.backends.dora.host", "plan.json", "daemon"]]

    def machine(name: str, *lines):
        (tmp_path / name).mkdir()
        return dora.local_machine(fake_proc(tmp_path / name, *lines))

    assert machine("a", python_form, *others) == "ubuntu"
    assert machine("b", binary_form) == "rack"
    assert machine("c", unnamed, python_form) is None, "an unnamed daemon takes un-hosted nodes as before"
    assert machine("d", *others) is None
    assert machine("e", elsewhere) is None
    with pytest.raises(RuntimeError, match="host="):
        machine("f", python_form, binary_form)


def test_unhosted_processes_and_the_gateway_deploy_to_the_named_local_daemon(tmp_path, monkeypatch):
    from like_keras.backends import dora
    from like_keras.backends.dora import emit

    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(dora, "local_machine", lambda: "ubuntu")
    s = lk.System("named_daemon")
    s.add(Counter(), "source")
    s.add(TickLog(path=str(tmp_path / "ticks.jsonl")), "sink", tick=s.source.tick)
    s.expose(s.source.tick)  # an exposed port: the dataflow gets a gateway node
    dep = lk.Deployment(s, backend=backend("dora"))
    dep.place(s.source, process="source", hz=50)
    dep.place(s.sink, process="sink", host="ubuntu")  # named explicitly: still this machine
    directory, document = emit.write(dep._plan(), None)
    nodes = {node["id"]: node for node in json.loads((directory / "dataflow.yml").read_text())["nodes"]}
    assert set(nodes) == {"source", "sink", emit.GATEWAY}
    assert {name: node.get("_unstable_deploy") for name, node in nodes.items()} == dict.fromkeys(
        nodes, {"machine": "ubuntu"})
    assert emit.stop_order(document) == [["source"]], "a node on this machine's daemon is signalled as a local one"


def test_without_a_named_local_daemon_nothing_is_deployed_by_name(tmp_path, monkeypatch):
    from like_keras.backends import dora
    from like_keras.backends.dora import emit

    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(dora, "local_machine", lambda: None)
    s = lk.System("unnamed_daemon")
    s.add(Counter(), "source")
    s.add(TickLog(path=str(tmp_path / "ticks.jsonl")), "sink", tick=s.source.tick)
    dep = lk.Deployment(s, backend=backend("dora"))
    dep.place(s.source, process="source", hz=50)
    dep.place(s.sink, process="sink", host="robot-2")
    directory, _ = emit.write(dep._plan(), None)
    nodes = {node["id"]: node for node in json.loads((directory / "dataflow.yml").read_text())["nodes"]}
    assert "_unstable_deploy" not in nodes["source"]
    assert nodes["sink"]["_unstable_deploy"] == {"machine": "robot-2"}


def test_a_use_case_runs_on_a_named_daemon_end_to_end():
    """The whole thing, as on the workstation: a coordinator and a daemon named `ubuntu`, nothing unnamed, and the
    pick loop placed with no host= anywhere. In a namespace of its own (the session's private dora is unnamed)."""
    import shutil
    import subprocess
    import sys

    bwrap = shutil.which("bwrap")
    if bwrap is None:
        pytest.skip("bwrap is not installed: no private network namespace for a second dora")
    command = [bwrap, "--dev-bind", "/", "/", "--unshare-net", "--unshare-pid", "--proc", "/proc", "--die-with-parent",
               "--", sys.executable, "-m", "examples.usecases", "pick_loop", "--backend", "dora", "--private-dora",
               "--machine-id", "ubuntu"]
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    done = subprocess.run(command, capture_output=True, text=True, timeout=180, env=environment)
    # WHY not the literal "ok: no problems": on a loaded host the table may carry a TIMING line for the 1 kHz loop
    # (harness.TIMING_FROM_HZ) and then ends "ok: the communication is right ..."; this test is about the daemon's name
    right = done.returncode == 0 and "PROBLEM" not in done.stdout and "\n  ok: " in done.stdout
    assert right, done.stdout[-3000:] + done.stderr[-3000:]


def test_start_names_the_fix_when_no_coordinator_answers():
    import shutil
    import subprocess
    import sys

    bwrap = shutil.which("bwrap")
    if bwrap is None:
        pytest.skip("bwrap is not installed: no namespace without a dora coordinator")
    command = [bwrap, "--dev-bind", "/", "/", "--unshare-net", "--unshare-pid", "--proc", "/proc", "--die-with-parent",
               "--", sys.executable, "-m", "examples.usecases", "pick_loop", "--backend", "dora"]
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    begun = time.monotonic()
    done = subprocess.run(command, capture_output=True, text=True, timeout=120, env=environment)
    assert done.returncode != 0
    assert "no dora coordinator answers" in done.stderr and "dora up" in done.stderr, done.stderr[-3000:]
    assert time.monotonic() - begun < 30.0


@pytest.mark.parametrize("backend_name", ["inproc", "dora"])
def test_a_subclass_sent_on_a_port_arrives_whole(backend_name, tmp_path, request):
    """A message of a subclass of the port's type is what the reader gets, on every backend. Before: across dora
    processes the reader got a plain instance of the port's type and the subclass's fields were gone, with no error
    (the sender encoded the value's own type, the receiver decoded the port's): a Customer App command lost its verb."""
    if backend_name == "dora":
        request.getfixturevalue("private_dora")
    log = tmp_path / "kinds.jsonl"
    dep = two_processes(f"subclass_{backend_name}_{os.getpid()}", Commander(), KindLog(path=str(log)), backend_name)
    try:
        dep.start()
        time.sleep(1.5)
    finally:
        dep.stop()
    got = [json.loads(line) for line in log.read_text().splitlines()] if log.exists() else []
    assert len(got) >= 20, f"the reader got {len(got)} messages"
    assert {(row["kind"], row["verb"]) for row in got} == {("Command", "pause")}, got[:3]


def test_a_dora_started_by_up_dies_with_the_process_that_started_it():
    """`dora.up()` starts a coordinator and a daemon in a session of their own. A launcher that is killed (a timeout,
    the OOM killer) never reaches `down()`, and they must not outlive it: 30 coordinators of 2026-11-28/29 test runs
    were still alive on the workstation four days later, each in a network namespace of its own."""
    import shutil
    import signal
    import subprocess
    import sys

    bwrap = shutil.which("bwrap")
    if bwrap is None:
        pytest.skip("bwrap is not installed: no private network namespace for a second dora")
    script = ("import os, signal, sys\n"
              "from like_keras.backends import dora\n"
              "started = dora.up()\n"
              "print(started.coordinator.pid, started.daemon.pid, flush=True)\n"
              "os.kill(os.getpid(), signal.SIGKILL)\n")
    # WHY no --unshare-pid here: inside a pid namespace everything dies with it, which would hide the leak
    command = [bwrap, "--dev-bind", "/", "/", "--unshare-net", "--die-with-parent", "--", sys.executable, "-c", script]
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    done = subprocess.run(command, capture_output=True, text=True, timeout=120, env=environment)
    pids = [int(word) for word in done.stdout.split()]
    assert len(pids) == 2, done.stdout + done.stderr[-2000:]

    def alive(pid: int) -> bool:
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as file:
                return b"dora" in file.read()
        except OSError:
            return False

    deadline = time.monotonic() + 10.0
    while any(alive(pid) for pid in pids) and time.monotonic() < deadline:
        time.sleep(0.1)
    left = [pid for pid in pids if alive(pid)]
    for pid in left:  # never leave them behind, whatever the verdict
        os.kill(pid, signal.SIGTERM)
    assert not left, f"the coordinator / daemon {left} outlived the process that started them"
