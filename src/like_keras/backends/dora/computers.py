"""Another computer's part of a dora deployment (CONTRACT §15 A68): reach it, mirror the launcher's files onto it, and
read its markers back.

A process placed with `computer="cell-3lf70284"` is a dora node deployed to the daemon of that machine id. dora starts
it there with the launcher's command line (its interpreter, `-m like_keras.backends.dora.host <plan.json>`, its
PYTHONPATH), so before `dora start` the launcher makes those paths true on that computer: it mirrors its interpreter
environment (the venv), every import path entry and the plan's directory there, at the same absolute paths, with
rsync over ssh. The computer's own part is only a base interpreter at the venv's base path and a dora daemon of the
same version: the `lk-host` service of a balena release (bam-cell-provisioning release/lk-host).

WHY mirror at the same paths (Zach, 2026-12-04: "the things that are supposed to be on that host should then launch"):
moving a process between computers is then a one-line placement change, never a repackage or a new release; the
emitted dataflow, the hosts and the markers are unchanged. WHY rsync over ssh: both are stock, incremental (a second
launch sends only what changed) and already how every computer here is reached; the computer's name is its ssh Host
(~/.ssh/config, or the file LK_SSH_CONFIG names, holds the address, port, user and key). dora 1.2's own alternative, a node `git:` source built on the
target, needs a pushed commit and credentials on the box.

A remote node writes its markers (started, refused, exit, ...) on its own disk; a puller copies them back into the
launcher's markers directory, so every wait in the backend reads them as it reads a local node's.
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
import threading
import time

CONNECT_S = 45.0  # how long start() waits for a placed computer's daemon to join: a dora 1.2 daemon retries a lost
# coordinator with a backoff that reaches ~35 s, so a coordinator started just now is joined within this
PULL_S = 0.25  # how often a remote computer's markers and logs are copied back
SSH_OPTIONS = (
    "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
    # WHY a shared connection: every pull is an rsync, and a new ssh handshake each time costs ~0.2 s
    "-o", "ControlMaster=auto", "-o", "ControlPath=/tmp/lk-ssh-%C", "-o", "ControlPersist=60",
)
# WHY these never travel: caches and other checkouts' state, rebuilt or unused on the other computer
EXCLUDED = ("__pycache__/", ".git", ".venv/", "node_modules/", "build/", "wandb/", "*.mcap", ".pytest_cache/",
            ".ruff_cache/")


def ssh(machine: str) -> list[str]:
    """The ssh command line that runs a command on `machine` (its name is its ssh Host): ~/.ssh/config, or the file
    LK_SSH_CONFIG names (a deployment's own list of computers, e.g. examples/cell_launch/computers.ssh_config)."""
    config = os.environ.get("LK_SSH_CONFIG")
    return ["ssh", *(["-F", config] if config else []), *SSH_OPTIONS, machine]


def address_toward(machine: str) -> str:
    """This computer's address on the route to `machine` (its ssh HostName, from `ssh -G`): what to bind a listener
    on that the machine can reach. No packet is sent (a UDP socket's connect only picks the route)."""
    import socket

    resolved = subprocess.run([*ssh(machine)[:-1], "-G", machine], capture_output=True, text=True, check=True).stdout
    host = next(line.split()[1] for line in resolved.splitlines() if line.startswith("hostname "))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.connect((socket.gethostbyname(host), 9))
        return probe.getsockname()[0]


def remote_machines(document: dict) -> list[str]:
    """The computers other than this one that the plan places a process on."""
    return sorted({node["host"] for node in document["nodes"].values() if node.get("host")})


def connected() -> set[str]:
    """The machine ids of the daemons connected to the coordinator (`dora cluster status`: `<id>-<uuid>` rows)."""
    from like_keras.backends import dora

    try:
        _, listing = dora.call("cluster", "status", timeout=10)
    except subprocess.TimeoutExpired:
        return set()
    uuid = r"-[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}"
    return {found.group(1) for line in listing.splitlines() if (found := re.match(rf"(\S+?){uuid}\s", line))}


def check(machines: list[str]) -> None:
    """Refuse, naming the computer and the fix, when a placed computer's daemon has not joined within CONNECT_S or
    ssh cannot reach it. Nothing is started before this passes."""
    if not machines:
        return
    deadline = time.monotonic() + CONNECT_S
    while (missing := sorted(set(machines) - connected())) and time.monotonic() < deadline:
        time.sleep(0.5)
    from like_keras.backends import dora

    if missing:
        raise RuntimeError(
            f"computer {', '.join(missing)}: no dora daemon of that name is connected to the coordinator on port "
            f"{dora.coordinator_port()} (waited {CONNECT_S:.0f} s). Fix: start that computer's lk-host (its daemon "
            f"runs `dora daemon --machine-id <name> --coordinator-addr <this computer>`), or place the process on a "
            "connected computer"
        )
    for machine in machines:
        reached = subprocess.run([*ssh(machine), "true"], capture_output=True, text=True, timeout=30)
        if reached.returncode != 0:
            raise RuntimeError(
                f"computer {machine}: its daemon is connected but `ssh {machine}` fails, so the launcher cannot send it "
                f"this deployment's files ({reached.stderr.strip()[-300:]}). Fix: a Host {machine} entry in "
                "~/.ssh/config (or the file LK_SSH_CONFIG names) with its address, port (lk-host: 2222), User root "
                "and a key it authorizes"
            )


def no_path(document: dict, said: str) -> str:
    """A start() that timed out on another computer's nodes, with the pairs of computers whose data never met.
    WHY (dora docs, multi-machine): two daemons with no direct zenoh path (NAT, the wrong interface announced) pass no
    data and report no error; here the lk_hello of a node on one computer never reached its peer on the other."""
    nodes = document["nodes"]
    missing = [name for name in nodes if f"[{name!r}" in said or f"'{name}'" in said]
    pairs = sorted({tuple(sorted((nodes[name]["host"] or "this computer", nodes[peer]["host"] or "this computer")))
                    for name in missing for peer in nodes[name]["peers"] if nodes[peer]["host"] != nodes[name]["host"]})
    if not pairs:
        return said
    named = ", ".join(f"{a} <-> {b}" for a, b in pairs)
    return (f"no data path between {named}: a node there never heard its peer's lk_hello. Fix: every daemon must "
            "announce an address the other computers reach: this one's coordinator on --interface 0.0.0.0 and its "
            "daemon with --zenoh-listen <its LAN address> (dora.up(interface=, listen=)), the other's lk-host "
            f"daemon pointed at this computer's LAN address.\n{said}")


def mirror_set(document: dict, shipped: list[str] | tuple[str, ...] = ()) -> list[str]:
    """What a placed computer is sent: the interpreter environment (sys.prefix, the venv), every import path entry,
    the plan's directory and the files the deployment ships; the base interpreter too when it is the user's own (a
    uv- or pyenv-managed standalone build under ~, relocatable). A system one (/usr/bin/python3.12) is the
    computer's own: lk-host's image carries Ubuntu 24.04's."""
    from like_keras.backends.dora import emit

    own = [*links(sys.executable), sys.base_prefix] if user_installed(sys.base_prefix) else []
    found = [*own, sys.prefix, *emit.python_path(), document["directory"], *shipped]
    return [entry for entry in dict.fromkeys(os.path.abspath(entry) for entry in found) if os.path.exists(entry)]


def links(path: str) -> list[str]:
    """Every symlink on the way from `path` to its file, under ~ (a venv's python -> uv's cpython-3.14 -> 3.14.6)."""
    found, home = [], os.path.realpath(os.path.expanduser("~")) + os.sep
    for _ in range(40):  # WHY a bound: a symlink loop
        here = next((ancestor for ancestor in ancestors(path) if os.path.islink(ancestor)), None)
        if here is None:
            break
        if here.startswith(home):
            found.append(here)
        path = os.path.normpath(os.path.join(os.path.dirname(here), os.readlink(here)) + path[len(here):])
    return found


def ancestors(path: str) -> list[str]:
    """`path` and each directory above it, nearest first."""
    out = []
    while path not in ("/", ""):
        out.append(path)
        path = os.path.dirname(path)
    return out


def user_installed(prefix: str) -> bool:
    home = os.path.realpath(os.path.expanduser("~"))
    return os.path.realpath(prefix).startswith(home + os.sep)


def rsync(machine: str, *arguments: str, timeout: float = 600) -> None:
    command = ["rsync", "-a", "-e", " ".join(ssh(machine)[:-1]), *arguments]
    done = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    if done.returncode not in (0, 24):  # 24: a source file vanished while copying (a cache rewritten meanwhile)
        raise RuntimeError(f"computer {machine}: {' '.join(command[:4])} ... failed ({done.returncode}): "
                           f"{done.stderr.strip()[-600:]}")


def mirror(machine: str, document: dict, shipped: list[str] | tuple[str, ...] = ()) -> float:
    """Make the launcher's paths true on `machine`; returns the seconds it took. The venv and the plan travel whole;
    code directories without their caches and other checkouts' venvs (EXCLUDED)."""
    begun = time.monotonic()
    whole = {os.path.abspath(sys.prefix), os.path.abspath(sys.base_prefix), os.path.abspath(document["directory"])}
    home = os.path.expanduser("~")
    subprocess.run([*ssh(machine), f"mkdir -p {home}"], capture_output=True, timeout=30, check=True)
    for entry in mirror_set(document, shipped):
        if not os.path.isdir(entry):
            rsync(machine, "--relative", entry, f"{machine}:/")
            continue
        excludes = [] if entry in whole else [f"--exclude={pattern}" for pattern in EXCLUDED]
        # WHY --relative: the entry keeps its absolute path there; --delete: a module removed here is gone there too
        rsync(machine, "--relative", "--delete", *excludes, entry, f"{machine}:/")
    return time.monotonic() - begun


class Puller:
    """Copies each remote computer's markers and node logs back into the launcher's directory every PULL_S, for the
    run's whole life, so the backend's waits read a remote node's markers as a local one's."""

    def __init__(self, machines: list[str], document: dict) -> None:
        self.machines, self.document = machines, document
        self.ending = threading.Event()
        self.thread = threading.Thread(target=self.loop, name="lk-markers-pull", daemon=True)

    def pull(self) -> None:
        markers, logs = self.document["markers"], os.path.join(self.document["directory"], "logs")
        for machine in self.machines:
            for folder in (markers, logs):
                try:  # WHY no --delete: the launcher's own markers (a local node's) live in the same folder
                    rsync(machine, f"{machine}:{folder}/", f"{folder}/", timeout=10)
                except (RuntimeError, subprocess.TimeoutExpired):
                    continue  # the next pull tries again; a wait that runs out names what is missing

    def loop(self) -> None:
        while not self.ending.wait(PULL_S):
            self.pull()

    def start(self) -> Puller:
        self.thread.start()
        return self

    def stop(self) -> None:
        self.ending.set()
        if self.thread.is_alive():
            self.thread.join(timeout=15)
        self.pull()  # the last markers (exit) the stop waited for
