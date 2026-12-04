"""The dora backend (CONTRACT §9.2): every process a dora 1.2.0 node, the dataflow generated from the plan.

`start()` writes build/like_keras/<system>/{dataflow.yml, plan.json}, refuses a dora CLI of another version within
2 s, and runs `dora start --detach`; the launching process runs no components. Python processes run
`python -m like_keras.backends.dora.host`, a native .so runs in `lk-dora-host` (cpp/hosts), and a gateway node
serves the attach socket and the recordings when the System exposes ports or records.

This package is the one place like_keras names dora (criterion 6): the core and the components never do.
"""

from __future__ import annotations

import os
import pathlib
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from like_keras.backends import address  # noqa: F401  (the attach socket describe() prints)

NAME = "dora"
VERSION = "1.2.0"  # CONTRACT §2.2: the one place the dora version is written
# processes: every process is a dora node of its own, so every component is rebuilt there as module:qualname(**params);
# no mixed_process: a native .so runs in lk-dora-host, a process of its own (CONTRACT §4.3 check 3).
# live (CONTRACT §15 A56): a running dataflow changes by whole processes, through dora 1.x's own dynamic topology
# (`dora node add / remove / replace / connect`); what it can and cannot change is in backends/dora/live.py.
CAPABILITIES = ("latest", "queue", "lagged", "host", "lockstep", "processes", "live")
SKEW_TIMEOUT_S = 2.0  # T11: a refusal within 2 s, never a hang
START_S = 30.0  # start(): how long every node gets to be stepping (interpreter start-up on loaded cores included)
DRAIN_S = 10.0  # stop(): how long the signalled nodes get, in all, to deactivate and send their last records
# WHY hidden: dora 0.5.0 built its version string each time it parsed its arguments, running `uv pip show dora-rs`
# then `pip show dora-rs` off PATH (0.8-2.6 s on the powered rig; the skew check refused healthy starts 27 of 50
# times, M3 verifier r1). dora 1.2.0 answers `--version` in ~0.02 s without them; they stay shadowed by `false`
# (the rest of PATH kept) so a CLI that shells out to either never pays for it, and a CLI that really hangs still
# hangs, so T11's 2 s refusal still covers it (tests/test_dora_cli.py).
HIDDEN_HELPERS = ("uv", "pip")


def start(plan, until: float | None):
    run = Run(plan)
    run.start(until)
    return run


def write_slice(plan, computer: str | None) -> str:
    """Deployment.slice (A70): the processes placed on `computer` as a dataflow `dora run` starts alone."""
    from like_keras.backends.dora import emit

    return str(emit.write_slice(plan, computer))


def cli() -> str:
    """The dora CLI: the one on PATH, else the one beside this interpreter (the venv's)."""
    return shutil.which("dora") or os.path.join(os.path.dirname(sys.executable), "dora")


def call(*arguments: str, timeout: float, cwd: str | None = None) -> tuple[int, str]:
    """Run the dora CLI with HIDDEN_HELPERS shadowed; on timeout kill its whole process group (a child holding the
    pipe would hang us)."""
    with tempfile.TemporaryDirectory(prefix="lk-dora-cli-") as hidden:
        for helper in HIDDEN_HELPERS:
            os.symlink(shutil.which("false") or "/bin/false", os.path.join(hidden, helper))
        path = os.pathsep.join([hidden, os.environ.get("PATH", os.defpath)])
        process = subprocess.Popen(
            [cli(), *arguments],
            cwd=cwd,
            env={**os.environ, "PATH": path},
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        try:
            output, _ = process.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate()
            raise
    return process.returncode, output


COORDINATOR_PORT = "6013"  # dora 1.x: the one WebSocket port the CLI and every daemon reach the coordinator on


def coordinator_port() -> str:
    """The coordinator port this process's dora CLI talks to: DORA_COORDINATOR_PORT, else dora's default."""
    return os.environ.get("DORA_COORDINATOR_PORT") or COORDINATOR_PORT


def local_machine(proc: str = "/proc") -> str | None:
    """The machine id of the dora daemon on this machine; None when it runs unnamed (`dora up`) or none is found.

    WHY (the dora box's feedback 2026-11-28; Zach: a deployment is "brought up in the dora system that is always
    there"): a daemon started with --machine-id, as the always-on one on the workstation (`ubuntu`), only takes the
    nodes deployed to that id, so dora refused every like_keras dataflow with "failed to resolve daemon for machine
    None". A process placed without host= runs on this machine, whatever its daemon is called, and so does the
    gateway. WHY from the daemon's command line: dora's CLI names no daemon's machine id in `dora status`. A
    daemon of another coordinator port, or in another network namespace, is not ours."""

    def namespace(pid: str) -> str | None:
        try:
            return os.readlink(os.path.join(proc, pid, "ns", "net"))
        except OSError:
            return None

    def depth(pid: str) -> int:
        """How many pid namespaces deep (/proc/<pid>/status NSpid, readable by anyone). WHY (A70): a daemon in a
        container on this machine (the lk-host image run as a simulated second computer) is root's, so its network
        namespace reads as None, which counted it as this machine's."""
        try:
            with open(os.path.join(proc, pid, "status")) as file:
                return next((len(line.split()) - 1 for line in file if line.startswith("NSpid:")), 1)
        except OSError:
            return 1

    ours, named, unnamed = namespace("self"), set(), False
    own_depth = depth("self")
    for pid in os.listdir(proc):
        if not pid.isdigit():
            continue
        try:
            with open(os.path.join(proc, pid, "cmdline"), "rb") as file:
                argv = [part.decode(errors="replace") for part in file.read().split(b"\0") if part]
        except OSError:
            continue
        at = next((index for index, part in enumerate(argv[:2]) if os.path.basename(part) == "dora"), None)
        if at is None or argv[at + 1 : at + 2] != ["daemon"] or namespace(pid) not in (ours, None):
            continue
        if depth(pid) > own_depth:  # a container's daemon: another computer as far as a deployment is concerned
            continue
        options: dict[str, str] = {}
        for index, part in enumerate(argv[at + 2 :], start=at + 2):
            if part.startswith("--") and "=" in part:
                options[part.split("=", 1)[0]] = part.split("=", 1)[1]
            elif part.startswith("--") and index + 1 < len(argv) and not argv[index + 1].startswith("--"):
                options[part] = argv[index + 1]
        if options.get("--coordinator-port", COORDINATOR_PORT) != coordinator_port():
            continue
        if "--machine-id" in options:
            named.add(options["--machine-id"])
        else:
            unnamed = True
    if unnamed or not named:
        return None
    if len(named) > 1:
        raise RuntimeError(f"this machine runs dora daemons named {sorted(named)}, and a process placed without "
                           "host= could run on either. Fix: say which, place(..., host=<one of them>)")
    return named.pop()


class Up:
    """A dora coordinator and daemon started by `up()`, on this machine's loopback; `down()` ends both."""

    def __init__(self, coordinator: subprocess.Popen, daemon: subprocess.Popen | None, workdir: str) -> None:
        self.coordinator, self.daemon, self.workdir = coordinator, daemon, workdir

    def down(self) -> None:
        for process in (self.daemon, self.coordinator):
            if process is None or process.poll() is not None:
                continue
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        self.daemon = None
        shutil.rmtree(self.workdir, ignore_errors=True)

    def __enter__(self) -> Up:
        return self

    def __exit__(self, *exc) -> None:
        self.down()


def _die_with_parent() -> None:
    """In the child, before exec: the kernel sends it SIGTERM when the process that started it dies (Linux).
    WHY (2026-12-02): a coordinator runs in a session of its own, so a launcher killed before `down()` (a timeout, the
    OOM killer) left it running for good; 30 such coordinators of four-day-old test runs were alive on the workstation."""
    import ctypes

    ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGTERM)  # 1: PR_SET_PDEATHSIG


def answering() -> tuple[bool, bool]:
    """(a coordinator answers on 127.0.0.1:<coordinator_port()>, a daemon is connected to it), from `dora status`."""
    import json

    try:
        _, output = call("status", "--format", "json", timeout=5)
        found = json.loads(output[output.index("{"):output.rindex("}") + 1])
    except (subprocess.TimeoutExpired, OSError, ValueError):
        return False, False
    return (found.get("coordinator", {}).get("status") == "running",
            found.get("daemon", {}).get("status") == "running")


def free_port() -> int:
    """A TCP port nothing on this loopback listens on now (the OS picks it)."""
    import socket

    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def up(machine_id: str | None = None, timeout_s: float = 60.0, interface: str = "127.0.0.1",
       listen: str | None = None) -> Up:
    """Start a dora coordinator and a daemon here (loopback only) and return once both answer: what a deployment
    needs on a machine with no dora running (a laptop, CI, a private network namespace).

        with dora.up():
            deployment.start(until=10)

    `machine_id` names the daemon, as a distributed set-up does. Across computers (CONTRACT §15 A70) the coordinator
    binds `interface` (e.g. "0.0.0.0") so other computers' daemons can join, and this daemon's data listener binds
    `listen`, this computer's address they reach (dora derives loopback from a local coordinator):

        with dora.up(machine_id="workstation", interface="0.0.0.0", listen="192.168.1.65"):
            deployment.start(until=10)

    WHY loopback by default: 0.0.0.0 with lk-host's root ssh is for the bench LAN only (A70). Refused when a
    coordinator already answers: use it. Both die with the thread that called this (the kernel signals them), so call it from the thread that lives as long
    as the run; a launcher that is killed leaves nothing behind."""
    if answering()[0]:
        raise RuntimeError(f"a dora coordinator already answers on 127.0.0.1:{coordinator_port()}: deployments "
                           "start on it as it is")
    check_version()
    # WHY a short folder of its own: the daemon's unix sockets sit under its working directory (108 bytes at most)
    workdir = tempfile.mkdtemp(prefix="lk-dora-")
    log = open(os.path.join(workdir, "dora.log"), "ab")  # noqa: SIM115 - the two processes keep it
    spawn = {"cwd": workdir, "stdout": log, "stderr": subprocess.STDOUT, "start_new_session": True,
             "preexec_fn": _die_with_parent}
    # WHY --store memory: dora 1.x persists a coordinator's state to ~/.dora/coordinator.redb by default, and this one
    # lives as long as the run that started it
    coordinator = subprocess.Popen(
        [cli(), "coordinator", "--interface", interface, "--port", coordinator_port(), "--store", "memory",
         "--quiet"], **spawn
    )
    started = Up(coordinator, None, workdir)
    deadline = time.monotonic() + timeout_s
    try:
        while not answering()[0]:
            if coordinator.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"the dora coordinator did not come up (its output: {workdir}/dora.log)")
            time.sleep(0.1)
        named = ["--machine-id", machine_id] if machine_id else []
        # WHY a free local-listen port: dora's default, 53291, is the always-on dora's own on the workstation, and a
        # 1.x daemon whose port is taken refuses every `dora node add` / `replace` (a live change) naming it
        started.daemon = subprocess.Popen(
            [cli(), "daemon", "--coordinator-addr", "127.0.0.1", "--coordinator-port", coordinator_port(),
             "--local-listen-port", str(free_port()), "--quiet", *named,
             *(["--zenoh-listen", listen] if listen else [])], **spawn)
        while not answering()[1]:
            if started.daemon.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"the dora daemon did not come up (its output: {workdir}/dora.log)")
            time.sleep(0.1)
    except BaseException:
        started.down()
        raise
    return started


def check_version() -> None:
    """`dora --version` must be VERSION (CONTRACT §9.2 skew): refused naming both versions, within 2 s."""
    try:
        _, output = call("--version", timeout=SKEW_TIMEOUT_S - 0.2)
    except (subprocess.TimeoutExpired, OSError) as error:
        raise RuntimeError(
            f"`{cli()} --version` did not answer within {SKEW_TIMEOUT_S} s ({type(error).__name__}); like_keras "
            f"needs the dora CLI {VERSION}. Fix: put dora-cli {VERSION} first on PATH"
        ) from None
    found = re.search(r"dora-cli\s+(\S+)", output)
    theirs = found.group(1) if found else output.strip()[:80] or "nothing"
    if theirs != VERSION:
        raise RuntimeError(
            f"the dora CLI on PATH ({cli()}) is {theirs}; like_keras runs dora {VERSION}. "
            f"Fix: install dora-rs-cli=={VERSION} first on PATH"
        )


def rows(listing: str) -> list[dict]:
    """`dora list --format json` / `dora node list --format json`: one JSON object per line."""
    import json

    found = []
    for line in listing.splitlines():
        try:
            found.append(json.loads(line))
        except ValueError:
            continue
    return [row for row in found if isinstance(row, dict)]


class Run:
    """A started dataflow, seen from the launching process: it runs no components (CONTRACT §9.2)."""

    def __init__(self, plan) -> None:
        self.plan, self.name, self.uuid, self.directory, self.document = plan, plan.datasheet["system"], None, None, {}
        self.puller, self.mirrored_s = None, {}

    def start(self, until: float | None) -> None:
        from like_keras.backends.dora import emit

        check_version()
        self.directory, document = self.directory, self.document = emit.write(self.plan, until)
        # CONTRACT §15 A70: a process placed on another computer starts there from the launcher's own files
        from like_keras.backends.dora import computers

        away_machines = computers.remote_machines(document)
        computers.check(away_machines)
        self.mirrored_s = {machine: computers.mirror(machine, document, self.plan.shipped) for machine in away_machines}
        self.puller = computers.Puller(away_machines, document).start() if away_machines else None
        code, listing = call("list", "--format", "json", timeout=30)
        if code != 0 and not answering()[0]:
            raise RuntimeError(
                f"no dora coordinator answers on 127.0.0.1:{coordinator_port()}, so there is nothing to start the "
                "dataflow on. Fix: run `dora up` once (a coordinator and a daemon, left running), or wrap the run in "
                "`with like_keras.backends.dora.up():`"
            )
        if code == 0 and any(row.get("name") == self.name and row.get("status") == "Running" for row in rows(listing)):
            raise RuntimeError(f"a dataflow named {self.name!r} is running already: stop it (dora stop {self.name})")
        code, output = call(
            "start", "dataflow.yml", "--name", self.name, "--detach", timeout=120, cwd=str(self.directory)
        )
        found = re.search(r"[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}", output)
        if code != 0 or not found:
            hint = ""
            if "failed to resolve daemon" in output:
                hint = ("\nFix: the coordinator has no daemon for a machine this dataflow names. Start one here "
                        "(`dora daemon --coordinator-addr 127.0.0.1`), or place(..., host=<a connected daemon's id>)")
            raise RuntimeError(f"dora start refused {self.directory / 'dataflow.yml'}:\n{output[-2000:]}{hint}")
        self.uuid = found.group(0)
        try:
            if self.plan.realtime:  # WHY wait: start() returns with every group stepping, as inproc's does
                # WHY loud for this machine's nodes: a node that never starts (a missing interpreter or package, a
                # crash before its first line) used to leave start() returning after 30 s as if it stepped. A node
                # placed with host= on another computer is waited for as loudly once its markers are pulled back
                # (A70: the puller), and a node marks `started` only after every peer's lk_hello arrived (host.py), so
                # this wait is also the heartbeat across every pair of computers that exchange data.
                here = [name for name, node in document["nodes"].items() if not node["host"]]
                away = [name for name in document["nodes"] if name not in here]
                try:
                    emit.wait_markers(document["markers"], "started|refused", here, START_S, failures_raise=True)
                    emit.wait_markers(document["markers"], "started|refused", away, START_S,
                                      quiet=self.puller is None, failures_raise=True)
                except TimeoutError as error:
                    raise TimeoutError(computers.no_path(document, str(error))) from None
            if until is None:
                return
            if self.plan.realtime:
                time.sleep(until)
            else:  # lockstep: every node marks when it has stepped to `until` (the gateway: received all of it)
                emit.wait_markers(
                    document["markers"], "done", list(document["nodes"]), timeout_s=max(120.0, 20 * until)
                )
        except BaseException:
            self.stop()  # the Deployment never saw this run: stop the dataflow here, never leave it running
            raise

    def stepping_here(self) -> bool:
        """Never: the launching process runs no components (CONTRACT §9.2)."""
        return False

    def change(self, fn, plan=None, added=(), removed=(), replaced=(), read: bool = False, keep=()):
        """The live seam (like_keras.backends, CONTRACT §15 A56), on dora's dynamic topology: backends/dora/live.py.
        `keep` (A67, a replaced component kept warm for a rollback) is refused: on dora the replaced process is
        removed at the switch."""
        from like_keras.backends import LiveChangeUnsupported
        from like_keras.backends.dora import live

        if keep:
            raise LiveChangeUnsupported(f"dora {VERSION}: keep_warm_s (A67) is not live on dora yet: the replaced "
                                        "process is removed at the switch. Fix: replace with keep_warm_s=0.0")
        return live.change(self, fn, plan, list(added), list(removed), list(replaced), read)

    def stop(self) -> None:
        uuid, self.uuid = self.uuid, None
        if uuid is None:
            if self.puller is not None:
                self.puller, puller = None, self.puller
                puller.stop()
            return
        from like_keras.backends.dora import emit

        if self.plan.realtime:
            emit.stop_in_order(self.document, DRAIN_S)
        call("stop", uuid, "--grace-duration", "10s", timeout=60)
        document = self.document
        # WHY only the nodes that started: one that never did (start() raised on it) has no exit to wait 15 s for
        markers = pathlib.Path(document["markers"])
        began = [name for name in document["nodes"] if (markers / f"started.{name}").exists()]
        emit.wait_markers(document["markers"], "exit", began, 15.0, quiet=True, failures_raise=False)
        puller, self.puller = self.puller, None
        if puller is not None:
            puller.stop()
