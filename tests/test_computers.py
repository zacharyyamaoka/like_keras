"""One launch from the workstation starts, on every computer, exactly the processes placed there (CONTRACT §15 A70).

    deployment.place(cell.core, computer="cell-3lf70284", process="core", hz=100)
    deployment.place(cell.viewer, process="viewer")      # this computer
    deployment.start()                                    # both computers, one call

WHY (Zach, 2026-12-04): "We don't just want like the low level control running on this box. We potentially need much
more.. like the entire system possibly or any sub parts of it. I think basically we just do like a .launch() or
something and the things that are supposed to be on that host should then launch." Moving a part between computers is
a one-line placement change, never a repackage: the launcher mirrors its own interpreter environment, import path and
plan onto the other computer (rsync over ssh) before dora starts the nodes there.

Three tiers:
- the mirror set (no network): what a placed computer is sent;
- the refusal (a private dora, bwrap --unshare-net as the other dora suites): a placed computer whose daemon is not
  connected, or that ssh cannot reach, is refused before anything starts, naming the computer and the fix;
- two computers (opt-in: LK_TEST_COMPUTER names an lk-host reachable as `ssh <name>` whose dora daemon joins
  LK_TEST_COORDINATOR_PORT on this machine; LK_TEST_LISTEN is this machine's address that computer reaches):
  a process placed there runs there, its messages arrive here, and stop() leaves nothing running there.

    LK_TEST_COMPUTER=lk-box-sim LK_TEST_LISTEN=172.17.0.1 env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_computers.py
"""

from __future__ import annotations

import dataclasses
import json
import os
import pathlib
import socket
import subprocess
import sys
import time

import pytest
from robot_msgs.std import Header

import like_keras as lk
from like_keras.backends.dora import computers, emit


class Where(lk.Component):
    """Says which computer it steps on: its hostname in every header."""

    out = lk.Out(Header)

    def activate(self):
        self.name = socket.gethostname()

    def forward(self):
        return Header(stamp=self.now(), frame_id=self.name)


class HeaderLog(lk.Component):
    """Writes the frame_id of every header it receives, one JSON line each."""

    inp = lk.In(Header, queue=100)

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str = ""

    def activate(self):
        self.file = open(self.params.path, "a", encoding="utf-8")  # noqa: SIM115

    def forward(self, inp):
        self.file.write(json.dumps({"frame_id": inp.frame_id, "here": socket.gethostname()}) + "\n")
        self.file.flush()

    def deactivate(self):
        self.file.close()


def two_computer_system(name: str, log: pathlib.Path) -> lk.System:
    with lk.System(name) as s:
        where, log_here = Where(), HeaderLog(path=str(log))
        log_here(inp=where.o.out)
    return s


# ------------------------------------------------------------------------------------------- the mirror set


def test_the_mirror_set_is_the_launchers_environment_import_path_plan_and_shipped_files(tmp_path):
    document = {"directory": str(tmp_path / "build" / "like_keras" / "cell")}
    shipped = [str(tmp_path / "bundle")]
    for folder in (document["directory"], *shipped):  # what does not exist is not sent
        os.makedirs(folder)
    found = computers.mirror_set(document, shipped)
    assert os.path.realpath(sys.prefix) in [os.path.realpath(p) for p in found], "the interpreter environment (venv)"
    for entry in emit.python_path():
        assert entry in found, f"import path entry {entry} is not sent"
    assert document["directory"] in found, "the plan's directory"
    assert shipped[0] in found, "a shipped file"
    base_sent = os.path.realpath(sys.base_prefix) in [os.path.realpath(p) for p in found]
    if computers.user_installed(sys.base_prefix):
        assert base_sent, "a user-installed (uv) base interpreter is sent: the other computer has none"
    else:
        assert not base_sent, "a system base interpreter is the computer's own (lk-host's /usr/bin/python3.12)"


def test_ship_is_listed_in_the_datasheet(tmp_path):
    s = lk.System("ship_sheet")
    s.add(Where(), "where")
    deployment = lk.Deployment(s, transport="dora")
    deployment.place(s.where, computer="cell-x", process="where", hz=5)
    deployment.ship(tmp_path)
    assert deployment.describe()["shipped"] == [str(tmp_path)]


# ------------------------------------------------------------------------------------------- the refusal


def test_a_placed_computer_that_is_not_connected_is_refused_before_anything_starts(tmp_path, request):
    request.getfixturevalue("private_dora")
    name = f"refuse_computer_{os.getpid()}"
    s = two_computer_system(name, tmp_path / "log.jsonl")
    deployment = lk.Deployment(s, transport="dora")
    deployment.place(s.where, computer="lk-no-such-computer", process="where", hz=10)
    deployment.place(s.log_here, process="log")
    begun = time.monotonic()
    try:
        with pytest.raises(RuntimeError, match="lk-no-such-computer") as raised:
            deployment.start()
        assert "Fix" in str(raised.value)
        assert time.monotonic() - begun < computers.CONNECT_S + 10.0
        assert not (tmp_path / "log.jsonl").exists() or not (tmp_path / "log.jsonl").read_text(), "a node ran"
    finally:
        deployment.stop()


# ------------------------------------------------------------------------------------------- two computers

REMOTE = os.environ.get("LK_TEST_COMPUTER")
two_computers = pytest.mark.skipif(not REMOTE, reason="set LK_TEST_COMPUTER to an lk-host (`ssh <name>` reaches it)")


@pytest.fixture(scope="module")
def lan_dora():
    """A coordinator on every interface and this machine's daemon `workstation`, on LK_TEST_COORDINATOR_PORT."""
    from like_keras.backends import dora

    os.environ["DORA_COORDINATOR_PORT"] = os.environ.get("LK_TEST_COORDINATOR_PORT", "6113")
    try:
        with dora.up(machine_id="workstation", interface="0.0.0.0", listen=os.environ["LK_TEST_LISTEN"]) as started:
            yield started
    finally:
        os.environ.pop("DORA_COORDINATOR_PORT", None)


def remote_hostname() -> str:
    return subprocess.run([*computers.ssh(REMOTE), "hostname"], capture_output=True, text=True, check=True).stdout.strip()


def remote_nodes(system: str) -> str:
    found = subprocess.run([*computers.ssh(REMOTE), f"ps -eo args | grep '[l]ike_keras.backends.dora.host' | grep {system} || true"],
                           capture_output=True, text=True)
    return found.stdout.strip()


@two_computers
def test_one_start_runs_each_process_on_its_computer_and_stop_ends_both(tmp_path, lan_dora):
    name = f"two_computers_{os.getpid()}"
    log = tmp_path / "log.jsonl"
    s = two_computer_system(name, log)
    deployment = lk.Deployment(s, transport="dora")
    deployment.place(s.where, computer=REMOTE, process="where", hz=20)
    deployment.place(s.log_here, process="log")
    try:
        deployment.start()
        assert remote_nodes(name), "nothing of this dataflow runs on the other computer"
        time.sleep(2.0)
    finally:
        deployment.stop()
    rows = [json.loads(line) for line in log.read_text().splitlines()]
    assert len(rows) >= 10, f"{len(rows)} headers crossed in 2 s at 20 Hz"
    assert {row["frame_id"] for row in rows} == {remote_hostname()}, "`where` did not step on the other computer"
    assert {row["here"] for row in rows} == {socket.gethostname()}, "the log did not step here"
    time.sleep(1.0)
    assert not remote_nodes(name), "stop() left a node running on the other computer"


@two_computers
def test_moving_a_process_between_computers_is_one_placement_line(tmp_path, lan_dora):
    for computer, expected in ((None, socket.gethostname()), (REMOTE, None)):
        name = f"moved_{os.getpid()}_{'here' if computer is None else 'there'}"
        log = tmp_path / f"{name}.jsonl"
        s = two_computer_system(name, log)
        deployment = lk.Deployment(s, transport="dora")
        deployment.place(s.where, computer=computer, process="where", hz=20)  # the one line that moves it
        deployment.place(s.log_here, process="log")
        try:
            deployment.start(until=1.5)
        finally:
            deployment.stop()
        seen = {json.loads(line)["frame_id"] for line in log.read_text().splitlines()}
        assert seen == {expected or remote_hostname()}


# ------------------------------------------------------------------------------------------- one computer's slice


def test_a_slice_is_one_computers_processes_as_a_dataflow_of_their_own(tmp_path):
    """`deployment.slice(computer)`: filter, don't fork. The slice runs alone (`dora run`): no deploy key, no input or
    lk_hello peer from another computer, and slicing a computer with nothing on it is refused."""
    name = f"slice_{os.getpid()}"
    s = two_computer_system(name, tmp_path / "log.jsonl")
    deployment = lk.Deployment(s, transport="dora")
    deployment.place(s.where, computer="cell-x", process="where", hz=20)
    deployment.place(s.log_here, process="log")
    there = json.loads(pathlib.Path(deployment.slice("cell-x")).read_text())["nodes"]
    assert [node["id"] for node in there] == ["where"]
    assert "deploy" not in there[0]
    assert not [key for key in there[0]["inputs"] if key.startswith("lk_hello")], "a peer on another computer"
    here = json.loads(pathlib.Path(deployment.slice(None)).read_text())["nodes"]
    assert [node["id"] for node in here] == ["log"]
    assert not [spec for spec in here[0]["inputs"].values() if spec["source"].startswith("where/")]
    with pytest.raises(ValueError, match="nothing is placed on computer 'win-z'"):
        deployment.slice("win-z")


# ------------------------------------------------------------------------------------------- what is never mirrored


def test_a_launch_from_home_is_refused_before_any_rsync_runs(tmp_path, monkeypatch):
    """sys.path[0] is the working directory for `python -c`, a REPL or `-m` run from a folder: launched from ~, the
    import path holds the whole home, and a mirror would send it (with --delete) to the other computer. Refused,
    with a Fix line, before anything is sent."""
    home = os.path.realpath(os.path.expanduser("~"))
    sent = []
    monkeypatch.setattr(computers, "rsync", lambda *arguments, **options: sent.append(arguments))
    monkeypatch.setattr(computers.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(AssertionError(f"ran {a}")))
    for unsafe in (home, "/", os.path.dirname(home)):
        monkeypatch.setattr(emit, "python_path", lambda unsafe=unsafe: [unsafe])
        with pytest.raises(RuntimeError, match="Fix") as raised:
            computers.mirror("cell-x", {"directory": str(tmp_path)})
        assert unsafe in str(raised.value)
    assert sent == [], f"rsync ran: {sent}"


def test_an_entry_that_holds_another_venv_is_refused(tmp_path, monkeypatch):
    """A folder that holds another checkout with its own venv (a folder of repos, not one) is refused."""
    other = tmp_path / "other_repo"
    (other / ".venv").mkdir(parents=True)
    (other / ".git").mkdir()
    (other / ".venv" / "pyvenv.cfg").write_text("home = /usr/bin\n")
    monkeypatch.setattr(emit, "python_path", lambda: [str(tmp_path)])
    with pytest.raises(RuntimeError, match="venv"):
        computers.check_mirror_set(computers.mirror_set({"directory": str(tmp_path / "plan")}))


def test_a_first_sync_over_the_cap_is_refused(tmp_path, monkeypatch):
    """`rsync --dry-run --stats` first: more than LK_MIRROR_MAX_GB to send is refused before anything is sent."""
    monkeypatch.setenv("LK_MIRROR_MAX_GB", "0.5")
    monkeypatch.setattr(computers, "to_send_bytes", lambda machine, entries: 2 * 1024**3)
    monkeypatch.setattr(computers, "rsync", lambda *a, **k: (_ for _ in ()).throw(AssertionError("rsync ran")))
    monkeypatch.setattr(computers.subprocess, "run", lambda *a, **k: None)
    with pytest.raises(RuntimeError, match="LK_MIRROR_MAX_GB"):
        computers.mirror("cell-x", {"directory": str(tmp_path)})
