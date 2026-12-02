"""The dora backend (CONTRACT §9.2): every process a dora 0.5.0 node, the dataflow generated from the plan.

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
VERSION = "0.5.0"  # CONTRACT §2.2: the one place the dora version is written
# processes: every process is a dora node of its own, so every component is rebuilt there as module:qualname(**params);
# no mixed_process: a native .so runs in lk-dora-host, a process of its own (CONTRACT §4.3 check 3).
CAPABILITIES = ("latest", "queue", "lagged", "host", "lockstep", "processes")
# CONTRACT §15 A56: no "live" capability; Deployment.live quotes this when it refuses a change to a running dataflow
LIVE_REFUSAL = "dora 0.5 has no dynamic topology; dora 1.x lane pending"
SKEW_TIMEOUT_S = 2.0  # T11: a refusal within 2 s, never a hang
START_S = 30.0  # start(): how long every node gets to be stepping (interpreter start-up on loaded cores included)
DRAIN_S = 10.0  # stop(): how long the signalled nodes get, in all, to deactivate and send their last records
# WHY hidden: dora 0.5.0 builds its version string each time it parses its arguments (binaries/cli/src/lib.rs:23,
# 62-88), so every call (--version, list, start, stop) first runs `uv pip show dora-rs`, then `pip show dora-rs`,
# off PATH. Outside a .venv that is pip's start-up, 0.8-2.6 s on the powered rig, and the skew check refused healthy
# starts 27 of 50 times (M3 verifier r1). like_keras reads only the `dora-cli X` line, so the CLI runs with these two
# shadowed by `false` and the rest of PATH kept: the same line in a median 0.03-0.06 s, and a CLI that really hangs
# still hangs, so T11's 2 s refusal still covers it (tests/test_dora_cli.py).
HIDDEN_HELPERS = ("uv", "pip")


def start(plan, until: float | None):
    run = Run(plan)
    run.start(until)
    return run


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


DAEMON_PORT = "53290"  # the coordinator port a dora daemon connects to unless told otherwise (dora 0.5.0)


def local_machine(proc: str = "/proc") -> str | None:
    """The machine id of the dora daemon on this machine; None when it runs unnamed (`dora up`) or none is found.

    WHY (the dora box's feedback 2026-11-28; Zach: a deployment is "brought up in the dora system that is always
    there"): a daemon started with --machine-id, as the always-on one on the workstation (`ubuntu`), only takes the
    nodes deployed to that id, so dora refused every like_keras dataflow with "failed to resolve daemon for machine
    None". A process placed without host= runs on this machine, whatever its daemon is called, and so does the
    gateway. WHY from the daemon's command line: dora 0.5.0 has no command that lists the connected daemons. A
    daemon of another coordinator port, or in another network namespace, is not ours."""

    def namespace(pid: str) -> str | None:
        try:
            return os.readlink(os.path.join(proc, pid, "ns", "net"))
        except OSError:
            return None

    ours, named, unnamed = namespace("self"), set(), False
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
        options: dict[str, str] = {}
        for index, part in enumerate(argv[at + 2 :], start=at + 2):
            if part.startswith("--") and "=" in part:
                options[part.split("=", 1)[0]] = part.split("=", 1)[1]
            elif part.startswith("--") and index + 1 < len(argv) and not argv[index + 1].startswith("--"):
                options[part] = argv[index + 1]
        if options.get("--coordinator-port", DAEMON_PORT) != DAEMON_PORT:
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
    """(a coordinator answers on 127.0.0.1:6012, a daemon is connected to it), from `dora check`."""
    try:
        _, output = call("check", timeout=5)
    except (subprocess.TimeoutExpired, OSError):
        return False, False
    return "Coordinator: Running" in output, "Daemon: Running" in output


def up(machine_id: str | None = None, timeout_s: float = 60.0) -> Up:
    """Start a dora coordinator and a daemon here (loopback only) and return once both answer: what a deployment
    needs on a machine with no dora running (a laptop, CI, a private network namespace).

        with dora.up():
            dep.start(until=10)

    `machine_id` names the daemon, as a distributed set-up does. Refused when a coordinator already answers: use it.
    Both die with the thread that called this (the kernel signals them), so call it from the thread that lives as long
    as the run; a launcher that is killed leaves nothing behind."""
    if answering()[0]:
        raise RuntimeError("a dora coordinator already answers on 127.0.0.1:6012: deployments start on it as it is")
    check_version()
    # WHY a short folder of its own: the daemon's unix sockets sit under its working directory (108 bytes at most)
    workdir = tempfile.mkdtemp(prefix="lk-dora-")
    log = open(os.path.join(workdir, "dora.log"), "ab")  # noqa: SIM115 - the two processes keep it
    spawn = {"cwd": workdir, "stdout": log, "stderr": subprocess.STDOUT, "start_new_session": True,
             "preexec_fn": _die_with_parent}
    coordinator = subprocess.Popen(
        [cli(), "coordinator", "--interface", "127.0.0.1", "--control-interface", "127.0.0.1", "--quiet"], **spawn
    )
    started = Up(coordinator, None, workdir)
    deadline = time.monotonic() + timeout_s
    try:
        while not answering()[0]:
            if coordinator.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"the dora coordinator did not come up (its output: {workdir}/dora.log)")
            time.sleep(0.1)
        named = ["--machine-id", machine_id] if machine_id else []
        started.daemon = subprocess.Popen([cli(), "daemon", "--coordinator-addr", "127.0.0.1", "--quiet", *named], **spawn)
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


class Run:
    """A started dataflow, seen from the launching process: it runs no components (CONTRACT §9.2)."""

    def __init__(self, plan) -> None:
        self.plan, self.name, self.uuid, self.directory, self.document = plan, plan.datasheet["system"], None, None, {}

    def start(self, until: float | None) -> None:
        from like_keras.backends.dora import emit

        check_version()
        self.directory, document = self.directory, self.document = emit.write(self.plan, until)
        code, listing = call("list", timeout=30)
        if code != 0 and not answering()[0]:
            raise RuntimeError(
                "no dora coordinator answers on 127.0.0.1:6012, so there is nothing to start the dataflow on. Fix: "
                "run `dora up` once (a coordinator and a daemon, left running), or wrap the run in "
                "`with like_keras.backends.dora.up():`"
            )
        if code == 0 and any(line.split()[1:3] == [self.name, "Running"] for line in listing.splitlines()[1:]):
            raise RuntimeError(f"a dataflow named {self.name!r} is running already: stop it (dora stop --name ...)")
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
                # placed with host= may mark on another machine's disk, so it is still waited for quietly.
                here = [name for name, node in document["nodes"].items() if not node["host"]]
                away = [name for name in document["nodes"] if name not in here]
                emit.wait_markers(document["markers"], "started|refused", here, START_S, failures_raise=True)
                emit.wait_markers(
                    document["markers"], "started|refused", away, START_S, quiet=True, failures_raise=True
                )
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

    def stop(self) -> None:
        uuid, self.uuid = self.uuid, None
        if uuid is None:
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
