"""Start, stop, run and look at deployments by name (CONTRACT §15 A79): `lk run / start / stop / status`, the
`ros2 run` / `ros2 node` of like_keras. v1 is deliberately simple: no hand-over, no auto-start, no queue.

    lk run TARGET [--name NAME]          foreground: hold the name, build, serve until stopped (scripts, the unit)
    lk start TARGET [--name NAME]        the same as a systemd transient user unit; waits until the name answers
    lk stop NAME|TARGET                  end whoever holds the name (a script too); systemctl's stop for our unit
    lk status [NAME|TARGET] [--json]     running / not-running / held-by-other, read only (`lk list` is the same)

TARGET is "module:callable" (a builder taking no arguments that returns an unstarted Deployment; the name defaults to
TARGET itself), or anything a registered resolver understands (entry point group `like_keras.targets`, plus the
"module:callable" resolvers in $LK_TARGETS): robot_drivers resolves a device key such as `usb:8086:0b5b:130523071221`.
A resolver is a callable `(text) -> Target | None` (raise Refused to say why it cannot run); an optional attribute
`known()` lists the targets it would show in `lk status` before anything runs (the claimed, plugged devices).

Every verb's LAST stdout line is one JSON object (`status` with no name: a list of them), with exactly these keys:

    {"device", "name", "state", "address", "pid", "unit", "started_by", "why"}

state: not-running | running | held-by-other | started | already-running | stopped | refused.
Exit codes: 0 done, 3 already running, 11 refused, 2 usage.

WHY (Zach, 2026-12-11): "the happy path is just in dev no system running I just plug it in and I want to see whats
going on, then you can kill it or once deployed then you just attach to what is running. This transfer of ownership
feels very fragile... So like in v1 we don't have any transfer of ownership." And: "I feel these should actually just
be like Keras CLI commands ... This kind of mirrors ROS... let's please migrate this over to like Keras CLI."
"""

from __future__ import annotations

import dataclasses
import importlib
import importlib.metadata
import json
import re
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

from like_keras import names

GROUP = "like_keras.targets"
TARGETS_ENV = "LK_TARGETS"  # extra resolvers, "module:callable" separated by commas (tests, development)
UNIT_ENV = "LK_UNIT"  # set by `lk start` on the unit it starts: `run` writes it into the name's lock ("started by")
OK, RUNNING, REFUSED, USAGE = 0, 3, 11, 2
START_TIMEOUT_S = 30.0
STOP_TIMEOUT_S = 20.0
UNIT_IN_BY = re.compile(r"\(unit (\S+)\)")  # `run` writes "lk start (unit <unit>)" as who holds the name
KEYS = ("device", "name", "state", "address", "pid", "unit", "started_by", "why")


class Refused(RuntimeError):
    """The target cannot be run, started or stopped: the message is why."""


@dataclasses.dataclass(frozen=True)
class Target:
    """What a TARGET resolves to. `build` runs only in the `lk run` process; the rest is read by every verb."""

    name: str
    build: Callable[[], Any]
    describe: str = ""
    holders: Callable[[], list[tuple[int, str]]] | None = None  # processes using the resource WITHOUT the name
    python: str | None = None  # the interpreter `lk start` runs `lk run` with (default: this one)
    env: dict[str, str] = dataclasses.field(default_factory=dict)  # environment for the `lk run` process


def row(device: str, name: str | None, state: str, **fields: Any) -> dict:
    return {"device": device, "name": name, "state": state, **{key: fields.get(key) for key in KEYS[3:]}}


# ---------------------------------------------------------------- resolving a TARGET


def _load(dotted: str) -> Any:
    module, _, qualname = dotted.partition(":")
    value = importlib.import_module(module)
    for part in qualname.split("."):
        value = getattr(value, part)
    return value


def resolvers() -> list[Callable]:
    found = []
    for dotted in filter(None, (item.strip() for item in os.environ.get(TARGETS_ENV, "").split(","))):
        found.append(_load(dotted))
    for point in importlib.metadata.entry_points(group=GROUP):
        try:
            found.append(point.load())
        except Exception as error:  # noqa: BLE001  WHY: one broken resolver must not hide the others
            print(f"lk: resolver {point.name} ({point.value}) did not load: {type(error).__name__}: {error}",
                  file=sys.stderr)
    return found


def resolve(text: str, name: str | None = None) -> Target:
    """The Target for `text`: the first resolver that claims it, else "module:callable". Raises Refused."""
    for resolver in resolvers():
        found = resolver(text)
        if found is not None:
            return dataclasses.replace(found, name=names.check(name)) if name else found
    module, colon, qualname = text.partition(":")
    if not colon or not module or not qualname:
        raise Refused(f"{text!r} is neither \"module:callable\" nor a target a resolver knows "
                      f"(resolvers: entry points {GROUP!r}, ${TARGETS_ENV})")
    try:
        names.check(name or text)
    except ValueError as error:
        raise Refused(f"{error}: pass --name") from None

    def build():
        made = _load(text)
        if not callable(made):
            raise Refused(f"{text} is not callable")
        return made()

    return Target(name=name or text, build=build, describe=text)


def name_of(text: str) -> str:
    """A NAME as given, or the name a TARGET resolves to (for stop / status)."""
    try:
        return resolve(text).name
    except Refused:
        return names.check(text)


# ---------------------------------------------------------------- reading who runs a name


def _answers(name: str, timeout_s: float = 0.5) -> bool:
    probe = socket.socket(socket.AF_UNIX)
    probe.settimeout(timeout_s)
    try:
        probe.connect(names.socket_of(name))
        return True
    except OSError:
        return False
    finally:
        probe.close()


def unit_of(name: str) -> str:
    """The transient unit `lk start` runs NAME as: `lk-<systemd-escape NAME>.service`."""
    out = []
    for index, char in enumerate(name):
        if char == "/":
            out.append("-")
        elif char.isascii() and (char.isalnum() or char in ":_" or (char == "." and index)):
            out.append(char)
        else:
            out.append("".join(f"\\x{byte:02x}" for byte in char.encode()))
    return f"lk-{''.join(out)}.service"


def _systemctl(*args: str, timeout_s: float = 60.0) -> subprocess.CompletedProcess:
    return subprocess.run(["systemctl", "--user", *args], stdin=subprocess.DEVNULL, capture_output=True, text=True,
                          timeout=timeout_s, check=False)


def _unit_state(unit: str) -> dict:
    try:
        done = _systemctl("show", unit, "-p", "ActiveState,SubState,MainPID,LoadState,Result")
    except (OSError, subprocess.SubprocessError):
        return {}
    return dict(line.split("=", 1) for line in done.stdout.splitlines() if "=" in line)


def _journal_tail(unit: str, lines: int = 6) -> str:
    try:
        done = subprocess.run(["journalctl", "--user", "-u", unit, "-n", "40", "-o", "cat", "--no-pager"],
                              stdin=subprocess.DEVNULL, capture_output=True, text=True, check=False, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return ""
    kept = [line for line in done.stdout.splitlines() if line.strip() and not line.startswith(("Started ", "Stopped "))]
    return " | ".join(kept[-lines:])


def _status_of(device: str, name: str, target: Target | None) -> dict:
    held = names.holder(name)
    if held:
        by = held.get("by") or None
        found = UNIT_IN_BY.search(by or "")
        unit = found.group(1) if found else None
        return row(device, name, "running", address=names.address(name), pid=held["pid"], unit=unit, started_by=by,
                   why=None if _answers(name) else "starting: the name is held, its socket does not answer yet")
    others = target.holders() if target is not None and target.holders else []
    if others:
        pid, what = others[0]
        return row(device, name, "held-by-other", pid=pid,
                   why=f"held by pid {pid} ({what}), not a like_keras deployment of {name}: stop it yourself first")
    return row(device, name, "not-running")


def status(text: str) -> dict:
    try:
        target = resolve(text)
    except Refused:
        target = None
    try:
        name = target.name if target else names.check(text)
    except ValueError as error:
        return row(text, None, "refused", why=str(error))
    return _status_of(text, name, target)


def status_all() -> list[dict]:
    """Every target a resolver knows (`known()`) and every name held now, one row each, sorted by name."""
    rows: dict[str, dict] = {}
    for resolver in resolvers():
        for text in (resolver.known() if callable(getattr(resolver, "known", None)) else []):
            try:
                target = resolver(text)
            except Refused:
                continue
            if target is not None:
                rows.setdefault(target.name, _status_of(text, target.name, target))
    directory = Path(names.directory())
    for lock in sorted(directory.glob("*.lock")) if directory.is_dir() else []:
        name = lock.name[: -len(".lock")]
        if name not in rows and names.holder(name) is not None:
            rows[name] = _status_of(name, name, None)
    return [rows[name] for name in sorted(rows)]


# ---------------------------------------------------------------- the verbs


def run(text: str, name: str | None = None, *, emit=print) -> int:
    """Foreground: hold the name, build, serve until a signal ends the process. Refused/already-running return."""
    try:
        target = resolve(text, name)
    except Refused as refused:
        emit(json.dumps(row(text, name, "refused", why=str(refused))))
        return REFUSED
    unit = os.environ.get(UNIT_ENV) or None
    by = f"lk start (unit {unit})" if unit else f"lk run pid {os.getpid()}"

    def ready(address: str) -> None:
        emit(json.dumps(row(text, target.name, "running", address=address, pid=os.getpid(), unit=unit, started_by=by)))
        sys.stdout.flush()

    try:
        return names.own(target.name, target.build, ready=ready, by=by)
    except names.NameTaken as taken:
        holder = taken.holder or {}
        emit(json.dumps(row(text, target.name, "already-running", address=names.address(target.name),
                            pid=holder.get("pid"), unit=(m.group(1) if (m := UNIT_IN_BY.search(holder.get("by") or ""))
                                                         else None), started_by=holder.get("by"),
                            why=f"already running at {names.address(target.name)} (pid {holder.get('pid')}): "
                                "attach to it, or stop it first")))
        return RUNNING
    except Refused as refused:
        emit(json.dumps(row(text, target.name, "refused", why=str(refused))))
        return REFUSED


def start(text: str, name: str | None = None, *, timeout_s: float = START_TIMEOUT_S) -> tuple[int, dict]:
    """`lk run TARGET` as a systemd transient user unit (it outlives the caller, logs go to the journal, stop is
    systemctl's). Refuses a running name: no replace, ever. Waits until the name answers."""
    try:
        target = resolve(text, name)
    except Refused as refused:
        return REFUSED, row(text, name, "refused", why=str(refused))
    now = _status_of(text, target.name, target)
    if now["state"] == "running":
        return RUNNING, {**now, "state": "already-running",
                         "why": f"already running at {now['address']} (pid {now['pid']}): attach to it, or stop it first"}
    if now["state"] == "held-by-other":
        return REFUSED, now
    unit = unit_of(target.name)
    if _unit_state(unit).get("ActiveState") in ("active", "activating", "deactivating"):
        return REFUSED, row(text, target.name, "refused", unit=unit,
                            why=f"{unit} is {_unit_state(unit).get('ActiveState')} but holds no name: "
                                f"systemctl --user stop {unit}")
    _systemctl("reset-failed", unit)  # a failed run of the same name would block the unit name
    env = {key: os.environ[key] for key in ("XDG_RUNTIME_DIR", TARGETS_ENV) if os.environ.get(key)}
    env.update(target.env)
    env[UNIT_ENV] = unit
    command = ["systemd-run", "--user", f"--unit={unit}", "--collect", "--quiet", "--property=KillSignal=SIGTERM",
               f"--property=TimeoutStopSec={int(STOP_TIMEOUT_S)}", f"--working-directory={os.getcwd()}",
               f"--description=like_keras deployment {target.name} (lk start {text})",
               *[f"--setenv={key}={value}" for key, value in sorted(env.items())],
               "--", target.python or sys.executable, "-m", "like_keras.cli", "run", text, "--name", target.name]
    try:
        done = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60, check=False)
    except (OSError, subprocess.SubprocessError) as error:
        return REFUSED, row(text, target.name, "refused", why=f"systemd-run: {error}")
    if done.returncode != 0:
        return REFUSED, row(text, target.name, "refused", unit=unit,
                            why=f"systemd-run: {(done.stderr.strip().splitlines() or [f'exit {done.returncode}'])[-1]}")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        held = names.holder(target.name)
        if held and _answers(target.name):
            return OK, row(text, target.name, "started", address=names.address(target.name), pid=held["pid"], unit=unit,
                           started_by=held.get("by"))
        if not held and _unit_state(unit).get("ActiveState") not in ("active", "activating"):
            time.sleep(0.3)  # the journal catches up
            return REFUSED, row(text, target.name, "refused", unit=unit,
                                why=f"it exited before it answered: {_journal_tail(unit) or 'no journal lines'}")
        time.sleep(0.05)
    _systemctl("stop", unit)
    return REFUSED, row(text, target.name, "refused", unit=unit,
                        why=f"did not answer within {timeout_s:g} s, stopped it: {_journal_tail(unit)}")


def stop(text: str, *, timeout_s: float = STOP_TIMEOUT_S) -> tuple[int, dict]:
    """End whoever holds the name: systemctl's stop for a unit `lk start` made, else SIGTERM to the holder (a script
    too). Never signals a process that does not hold the name (held-by-other is refused)."""
    try:
        target = resolve(text)
    except Refused:
        target = None
    try:
        name = target.name if target else names.check(text)
    except ValueError as error:
        return REFUSED, row(text, None, "refused", why=str(error))
    now = _status_of(text, name, target)
    if now["state"] == "not-running":
        return OK, now
    if now["state"] == "held-by-other":
        return REFUSED, now
    pid, unit = now["pid"], now["unit"]
    if unit and _unit_state(unit).get("MainPID") == str(pid):
        _systemctl("stop", unit, timeout_s=timeout_s + 10)
    else:
        unit = None
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        except PermissionError as error:
            return REFUSED, row(text, name, "refused", pid=pid, why=f"cannot signal pid {pid}: {error}")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if names.holder(name) is None:
            return OK, row(text, name, "stopped", pid=pid, unit=unit, started_by=now["started_by"])
        time.sleep(0.05)
    return REFUSED, row(text, name, "refused", pid=pid, unit=unit,
                        why=f"pid {pid} still holds {name} after {timeout_s:g} s (it is stopping its deployment)")


# ---------------------------------------------------------------- CLI


def add_commands(commands) -> None:
    running = commands.add_parser("run", help="run TARGET in the foreground under its name (scripts, lk start)")
    starting = commands.add_parser("start", help="start TARGET as a systemd user unit; waits until it answers")
    for parser in (running, starting):
        parser.add_argument("target", help='"module:callable", or a target a resolver knows (a device key)')
        parser.add_argument("--name", help="the name to serve under (default: the resolver's, or TARGET)")
    starting.add_argument("--timeout", type=float, default=START_TIMEOUT_S, help="seconds to wait for it to answer")
    stopping = commands.add_parser("stop", help="stop whoever runs NAME (a script too)")
    stopping.add_argument("target", help="NAME, or a TARGET that resolves to it")
    stopping.add_argument("--timeout", type=float, default=STOP_TIMEOUT_S)
    for verb in ("status", "list"):
        looking = commands.add_parser(verb, help="who runs NAME, or every known target and running name")
        looking.add_argument("target", nargs="?", help="NAME or TARGET (default: all)")
        looking.add_argument("--json", action="store_true", help="only the JSON line")


def _say(reply: dict) -> None:
    if reply.get("why"):
        print(f"{reply.get('name') or reply['device']}: {reply['state']}: {reply['why']}", file=sys.stderr)
    print(json.dumps(reply), flush=True)


def run_command(arguments) -> int:
    if arguments.command == "run":
        return run(arguments.target, arguments.name, emit=lambda line: print(line, flush=True))
    if arguments.command == "start":
        code, reply = start(arguments.target, arguments.name, timeout_s=arguments.timeout)
        _say(reply)
        return code
    if arguments.command == "stop":
        code, reply = stop(arguments.target, timeout_s=arguments.timeout)
        _say(reply)
        return code
    found = status(arguments.target) if arguments.target else status_all()
    if not arguments.json:
        for item in found if isinstance(found, list) else [found]:
            detail = f"  pid {item['pid']}" if item["pid"] else ""
            detail += f"  {item['address']}" if item["address"] else ""
            detail += f"  ({item['unit'] or item['started_by']})" if item["unit"] or item["started_by"] else ""
            print(f"{item['name'] or item['device']}  {item['state']}{detail}" + (f"  {item['why']}" if item["why"]
                                                                                 else ""))
    print(json.dumps(found), flush=True)
    return OK


__all__ = ["GROUP", "Refused", "Target", "name_of", "resolve", "run", "start", "status", "status_all", "stop",
           "unit_of"]
