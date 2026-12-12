"""`lk`: look at a running deployment through its attach socket (CONTRACT §9.3).

    lk ls [ADDRESS]     the exposed ports: name, direction, type, schema hash, policy; the backend and its version
    lk top ADDRESS      every component's health and metrics, live; STALE when a record is overdue
    lk stub MODULE:NAME the typed `class ...(lk.System)` for a live System (NAME a System, or a builder taking no
                        arguments), printed to paste (S1)
    lk send PART LINE   one line typed at one part of a served tree (`arm.j1 pos 10deg --hold 3s`), one JSON reply
    lk attach PART      a session: one line per stdin line, one JSON reply each; holds the write lease while it lives
    lk pub [ADDRESS] PORT DATA    write any exposed input, ros2-topic-pub style: --once, -r HZ, --times, --for, --hold,
                                  --echo PORT (stream outputs back on the same connection)
    lk echo [ADDRESS] PORT        print each value of any exposed output, one JSON object a line: --once, -n, --field
    lk call [ADDRESS] PORT DATA   write once, print the reply (X_request pairs with X_response; --reply, --timeout)

Start and stop deployments by name (like_keras.lifecycle, A79; `ros2 run` / `ros2 node`): no hand-over, no auto-start.

    lk run TARGET [--name NAME]   foreground: hold the name, build, serve until stopped
    lk start TARGET [--name NAME] the same as a systemd user unit; refuses a running name (attach to it, or stop it)
    lk stop NAME|TARGET           end whoever holds the name (a script too)
    lk status [NAME] [--json]     running / not-running / held-by-other (`lk list` is the same); last line JSON

The managed lifecycle of a running deployment's components (like_keras.managed, A88; `ros2 lifecycle`):

    lk lifecycle NAME get [PATH] [--json]             every component's state, or one's
    lk lifecycle NAME set PATH TRANSITION             configure, activate, deactivate, cleanup or shutdown
    lk lifecycle NAME manage MANAGER VERB             startup, pause, resume, reset or shutdown a named manager

Its last stdout line is one JSON object {name, path, manager, verb, state, states, why}; exit 0 done, 11 refused, 2 usage.

`send` and `attach` take the address from `--at ADDRESS` or $LK_AT; the line's grammar is like_keras.console's
(CONTRACT §15 A72). `pub`, `echo` and `call` are like_keras.ports (A74). Exit codes: 0 ok, 2 refused, 3 no gateway or
no answer, 4 lease held, 5 stale.

ADDRESS is the explicit `unix:<path>` that describe() prints, or the `tcp:HOST:PORT` of the attach server's TCP
listener when the deployment was started with $LK_ATTACH_TCP (A74). `lk ls` without one lists the sockets under
$XDG_RUNTIME_DIR/like_keras as a convenience, never as the source of truth. `lk top` prints plain text, one block a
second, when its output is not a terminal (Ctrl-C ends it).
"""

from __future__ import annotations

import argparse
import importlib
import itertools
import json
import math
import os
import select
import signal
import struct
import sys
import threading
import time

attach = importlib.import_module("like_keras.attach")  # the module: the package attribute `attach` is lk.attach
console = importlib.import_module("like_keras.console")


def ls(address: str | None) -> int:
    if address is None:
        from like_keras.backends import address as socket_of

        directory = os.path.dirname(attach.socket_path(socket_of("any")))  # where every deployment's socket lives
        found = (
            sorted(name for name in os.listdir(directory) if name.endswith(".sock")) if os.path.isdir(directory) else []
        )
        for name in found:
            print(f"unix:{os.path.join(directory, name)}")
        return 0
    _, sheet, connection = attach.request(address)
    connection.close()
    backend = sheet["backend"]
    print(
        f"{sheet['system']}  {address}  like_keras {sheet['like_keras']}  abi {sheet['abi']}  "
        f"backend {backend['name']} {backend['version']}  describe {sheet['hash'][:16]}"
    )
    print(f"  transports here: {', '.join(f'{name} {version}' for name, version in _backends().items())}")
    if sheet.get("recorder"):  # A87: where its data recorder streams, while it runs
        said = []
        for backend in sheet["recorder"].get("backends", []):
            where = backend.get("web") or backend.get("ws") or backend.get("path") or backend.get("grpc") or ""
            said.append(f"{backend.get('kind', '?')} {where}".strip())
        print(f"  recorder  {'  '.join(said)}")
    for name, port in attach.exposed_ports(sheet).items():
        policy = f"queue({port['queue']})" if port["queue"] else "latest"
        stale = f" stale={port['stale']}" if port["stale"] else ""
        print(
            f"  {name:<20} {port['dir']:<4} {port['type']:<28} {port['hash']}  {policy}{stale}  "
            f"<- {sheet['exposed'][name]}"
        )
    return 0


def _backends() -> dict[str, str]:
    """Every backend this like_keras has, with the version it pins (each backend module writes its own)."""
    import pkgutil

    from like_keras import backends

    versions = {}
    for module in pkgutil.iter_modules(backends.__path__):
        try:
            versions[module.name] = getattr(backends, module.name).VERSION
        except Exception:  # noqa: BLE001, S112 - a backend that cannot load here is not listed
            continue
    return versions


def _overdue(health, now: float) -> bool:
    """STALE (io-diagnostics record v0): no record for max(3 x expected_period_s, 5 s)."""
    record, heard = health
    return now - heard > max(3.0 * record.expected_period_s, 5.0)


def _render(sheet: dict, health: dict, metrics: dict, started: float) -> str:
    now = time.monotonic()
    natives = {leaf for leaf, component in sheet["components"].items() if component["language"] == "native"}
    paths = sorted(set(health) | set(metrics) | set(sheet["components"]))
    backend = sheet["backend"]
    lines = [f"{sheet['system']}  {time.strftime('%H:%M:%S')}  backend {backend['name']} {backend['version']}"]
    for name in paths:
        if name in health:
            record = health[name][0]
            level = "STALE" if _overdue(health[name], now) else record.level
            status = f"{level:<7} {record.code or '-':<14} mode={record.mode}"
            if record.stale_inputs:
                status += f" stale_inputs={','.join(record.stale_inputs)}"
            if record.message:
                status += f"  {record.message}"
        elif name in natives or name not in sheet["components"]:
            status = "-"  # a native box's own record carries metrics, never health (CONTRACT §15 A9)
        else:
            status = "STALE   no record yet" if now - started > 5.0 else "unknown waiting for the first record"
        lines.append(f"{name}  {status}")
        if name in metrics:
            values = metrics[name][0]
            lines.append(
                "    "
                + "  ".join(
                    f"{key}={value:.6g}" if math.isfinite(value) else f"{key}={value}"
                    for key, value in zip(values.names, (float(number) for number in values.values))
                )
            )
    return "\n".join(lines)


def top(address: str, once: bool = False) -> int:
    from like_keras import codec
    from like_keras.component import message_type

    _, sheet, connection = attach.request(address)
    connection.sendall(attach.frame(attach.SUB, b'["' + attach.FACILITIES.encode() + b'"]'))
    connection.setblocking(False)
    kinds = {
        codec.schema_hash(message_type(name)): message_type(name) for name in ("std/DiagnosticRecord", "std/Metrics")
    }
    health, metrics, buffer, started = {}, {}, bytearray(), time.monotonic()
    interactive, next_print = sys.stdout.isatty(), time.monotonic() + 1.0
    stopping = []
    signal.signal(signal.SIGINT, lambda *_: stopping.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))
    while not stopping:
        readable, _, _ = select.select([connection], [], [], max(0.0, next_print - time.monotonic()))
        if readable:
            chunk = connection.recv(1 << 20)
            if not chunk:
                print(f"{address} closed", file=sys.stderr)
                break
            buffer += chunk
            for kind, payload in attach.frames(buffer):
                if kind != attach.DATA or struct.unpack_from("<H", payload)[0] != attach.FACILITY_PORT:
                    continue
                cls = kinds.get(struct.unpack_from("<Q", payload, 2 + 8)[0])
                if cls is None:
                    continue
                record = codec.decode(payload[2:], cls)
                (health if cls.type_name == "std/DiagnosticRecord" else metrics)[record.path] = (
                    record,
                    time.monotonic(),
                )
        if time.monotonic() >= next_print:
            next_print += 1.0
            text = _render(sheet, health, metrics, started)
            print(("\x1b[H\x1b[2J" if interactive else "") + text + ("" if interactive else "\n"), flush=True)
            if once:
                break
    connection.close()
    return 0


def stub(target: str) -> int:
    from like_keras.stub import stub as typed
    from like_keras.system import System

    module, _, name = target.partition(":")
    if not name:
        raise ValueError(f"{target!r}: name the System, MODULE:NAME (e.g. examples.world_model.cell:estimator)")
    found = getattr(importlib.import_module(module), name)
    system = found if isinstance(found, System) else found()
    if not isinstance(system, System):
        print(f"lk stub: {target} gave {type(system).__name__}, not a System", file=sys.stderr)
        return 1
    print(typed(system), end="")
    return 0


# ---------------------------------------------------------------------------------------------------- lk send, lk attach

OK, REFUSED, NO_ANSWER, LEASE_HELD, STALE = 0, 2, 3, 4, 5  # drivers.md's exit codes, plus 4 (report part-cli)
SETTLED_DEG, SETTLED_MM = 0.5, 0.5  # --wait: a position read within this of its target has settled


class Answer(Exception):
    """A line's outcome that ends it early: its exit code and the reply's fields."""

    def __init__(self, code: int, **reply) -> None:
        super().__init__(reply.get("refused", ""))
        self.code, self.reply = code, reply


class PartClient:
    """One part of a served tree (robot_components.hardware.serve_hardware) over its deployment's attach socket, synchronous:
    write a port, then pump the socket until the part answers. It reads the part's own outputs and the part's log on
    lk.facilities, which is where a refused command is said (PartComponent._call), so a writer hears the refusal.
    WHY not attach._Link: a CLI wants each line's answer before the next, on one thread it can bound with a deadline."""

    def __init__(self, address: str, part_path: str, *, who: str, timeout_s: float, lease_s: float = 0.25) -> None:
        self.address, self.lease_s, self.who = address, float(lease_s), who
        try:
            hello, self.sheet, self.connection = attach.request(address, timeout_s)
        except (OSError, ConnectionError) as error:
            raise Answer(NO_ANSWER, refused=f"no gateway at {address}: {error}") from None
        self.hello = hello
        self.names = list(self.sheet["exposed"])
        self.ports = attach.exposed_ports(self.sheet)
        prefix = part_path.replace(".", "__").rstrip("_") + "__"
        if prefix + "read" not in self.ports:
            parts = sorted({name.rsplit("__", 1)[0].replace("__", ".") for name in self.names if name.endswith("__read")})
            self.connection.close()
            raise Answer(REFUSED, refused=f"{address} serves no part {part_path!r}; its parts: {', '.join(parts) or 'none'}")
        self.prefix, self.part_path = prefix, part_path
        self.leaf = self.sheet["exposed"][prefix + "read"].rsplit(".", 1)[0]
        params = self.sheet["components"][self.leaf]["params"]
        self.part = console.Part.from_params(params)
        self.period_s = 1.0 / float(params.get("hz") or 30.0)
        from like_keras import codec
        from like_keras.component import message_type

        self._codec, self._type = codec, message_type
        self._log_hash = codec.schema_hash(message_type("std/LogRecord"))
        outs = [prefix + name for name in ("read", "settings", "diagnostics", "utility_response")
                if self.ports.get(prefix + name, {}).get("dir") == "out"]
        self.connection.settimeout(None)
        self.connection.sendall(attach.frame(attach.HELLO, json.dumps({"client": who, "lease_s": self.lease_s}).encode())
                                + attach.frame(attach.SUB, json.dumps([*outs, attach.FACILITIES]).encode()))
        self.connection.setblocking(False)
        self.buffer = bytearray()
        self.latest: dict[str, object] = {}
        self.counts: dict[str, int] = dict.fromkeys(outs, 0)
        self.logs: list[object] = []  # this part's LogRecords, in arrival order
        self.refusals: list[dict] = []
        self.writing, self.last_sent, self.closed = False, time.monotonic(), False
        self._ids = itertools.count(1)
        # WHY wait for the cached values first: SUB answers with each Out's cached latest value, and one that arrived
        # after a write would read as the part's answer to it (a refused configure passed as ok under load)
        cached = [name for name in (prefix + "read", prefix + "settings") if name in self.counts]
        deadline = time.monotonic() + timeout_s
        while any(self.counts[name] == 0 for name in cached) and time.monotonic() < deadline:
            self.pump(min(0.05, max(0.0, deadline - time.monotonic())))

    # ---- the socket
    def pump(self, seconds: float = 0.0) -> None:
        """Read whatever arrives for `seconds` (0: what is there now), heart-beating the lease while writing."""
        deadline = time.monotonic() + seconds
        while True:
            beat = self.last_sent + self.lease_s / 3 if self.writing else math.inf
            wait = max(0.0, min(deadline, beat) - time.monotonic())
            readable, _, _ = select.select([self.connection], [], [], wait)
            if readable:
                try:
                    chunk = self.connection.recv(1 << 20)
                except BlockingIOError:
                    chunk = None
                if chunk == b"":
                    raise Answer(NO_ANSWER, refused=f"{self.address} closed the connection")
                if chunk:
                    self.buffer += chunk
                    for kind, payload in attach.frames(self.buffer):
                        self._frame(kind, payload)
            if self.writing and time.monotonic() >= self.last_sent + self.lease_s / 3:
                self._send(attach.frame(attach.LEASE))
            if time.monotonic() >= deadline:
                return

    def _frame(self, kind: int, payload: bytes) -> None:
        if kind == attach.REFUSED:
            self.refusals.append(json.loads(payload))
            return
        if kind != attach.DATA:
            return
        (index,) = struct.unpack_from("<H", payload)
        if index == attach.FACILITY_PORT:
            if struct.unpack_from("<Q", payload, 2 + 8)[0] == self._log_hash:
                record = self._codec.decode(payload[2:], self._type("std/LogRecord"))
                if record.path == self.leaf:
                    self.logs.append(record)
            return
        name = self.names[index]
        self.latest[name] = self._codec.decode(payload[2:], self._type(self.ports[name]["type"]))
        self.counts[name] = self.counts.get(name, 0) + 1

    def _send(self, data: bytes) -> None:
        self.connection.setblocking(True)
        try:
            self.connection.sendall(data)
        finally:
            self.connection.setblocking(False)
        self.last_sent = time.monotonic()

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            self.connection.close()

    # ---- one line
    def run(self, parsed: console.Parsed) -> dict:
        """Write what `parsed` says and wait for the part's answer: the reply's fields, or Answer(code, ...)."""
        started = time.monotonic()
        deadline = started + parsed.timeout_s
        if parsed.hold_s is not None and "hold_max_s" not in self.hello:
            raise Answer(REFUSED, refused=f"{self.address} does not hold after leave (its like_keras predates A72); "
                                          "use a session (lk attach) instead of --hold")
        reply: dict = {"part": self.part_path}
        if parsed.alias_of:
            reply.update(generic=parsed.generic, alias_of=parsed.alias_of)
        if parsed.port is None:
            reply.update(self._readback(parsed.verb, deadline))
        else:
            port = self.prefix + parsed.port
            if port not in self.ports:
                raise Answer(REFUSED, refused=f"{parsed.port} of {self.part_path} is not on the socket")
            request_id = f"lk-{os.getpid()}-{next(self._ids)}" if parsed.port == "utility_request" else ""
            value = console.message(parsed, request_id=request_id, stamp=time.time())
            self.pump()
            mark, before = len(self.logs), dict(self.counts)
            refusals = len(self.refusals)
            self._send(attach.frame(attach.WRITE, struct.pack("<H", self.names.index(port)) + self._codec.lkf(value)))
            self.writing = True
            if parsed.hold_s is not None:
                self._send(attach.frame(attach.LEASE, json.dumps({"hold_s": parsed.hold_s}).encode()))
            reply["sent"] = parsed.shown
            if parsed.port == "utility_request":
                reply.update(self._utility(request_id, refusals, deadline))
            else:
                self._heard(parsed.port, mark, before, refusals, deadline)
                if parsed.port == "configure":
                    reply["settings"] = console.shown(self.latest.get(self.prefix + "settings"), self.part)
                else:
                    if parsed.wait:
                        self._settle(parsed, deadline)
                    reply["read"] = console.shown(self.latest.get(self.prefix + "read"), self.part)
                    if parsed.hold_s is not None:
                        reply["held_until_s"] = parsed.hold_s
        reply["ms"] = round((time.monotonic() - started) * 1000.0, 1)
        return reply

    def _refused(self, refusals: int, mark: int, what: str) -> None:
        for refusal in self.refusals[refusals:]:
            if refusal.get("reason") == "lease held":
                raise Answer(LEASE_HELD, refused="lease held", holder=refusal.get("holder"))
            raise Answer(REFUSED, refused=str(refusal.get("reason")))
        for record in self.logs[mark:]:
            message = record.message
            if message.startswith(f"{what} refused: "):
                reason = message.removeprefix(f"{what} refused: ")
                raise Answer(REFUSED, refused=reason.split(": ", 1)[1] if ": " in reason else reason)

    def _heard(self, port: str, mark: int, before: dict, refusals: int, deadline: float) -> None:
        """A command or configure is answered by the part: refused on its log (or by the lease), else accepted once
        the part has stepped a few times since the write. WHY three reads plus a grace: the attach socket sends the
        newest read before the step's log records, and may coalesce steps; a refusal is said in the step that applied
        the write, so by the third read after it, and its grace, it has arrived."""
        out = self.prefix + ("settings" if port == "configure" else "read")
        if out not in self.counts:  # settings off the socket (no wire layout): the next reads answer instead
            out = self.prefix + "read"
        steps = 1 if port == "configure" else 3
        while time.monotonic() < deadline:
            self.pump(min(self.period_s, max(0.0, deadline - time.monotonic())))
            self._refused(refusals, mark, port)
            if self.counts.get(out, 0) - before.get(out, 0) >= steps:
                self.pump(max(2.0 * self.period_s, 0.02))
                self._refused(refusals, mark, port)
                return
        self._refused(refusals, mark, port)
        if self.counts.get(out, 0) > before.get(out, 0) or self.latest.get(out) is None:
            raise Answer(NO_ANSWER, refused=f"no answer: {self.part_path} did not answer within the timeout")
        raise Answer(STALE, refused=f"stale: {self.part_path} has not stepped since the write (only its cached "
                                    f"{out.rsplit('__', 1)[1]} arrived)")

    def _settle(self, parsed: console.Parsed, deadline: float) -> None:
        target = parsed.fields.get("position", [math.nan])[0]
        if not math.isfinite(target):
            return
        tolerance = math.radians(SETTLED_DEG) if self.part.kind == "servo" else SETTLED_MM * 1e-3
        while time.monotonic() < deadline:
            read = self.latest.get(self.prefix + "read")
            if read is not None and abs(float(read.position[0]) - target) <= tolerance:
                return
            self.pump(self.period_s)
            self._refused(len(self.refusals), len(self.logs), "command")
        raise Answer(NO_ANSWER, refused=f"no answer: {self.part_path} did not settle at the target within "
                                        f"{parsed.timeout_s:g} s", read=console.shown(
                                            self.latest.get(self.prefix + "read"), self.part))

    def _utility(self, request_id: str, refusals: int, deadline: float) -> dict:
        out = self.prefix + "utility_response"
        while time.monotonic() < deadline:
            self.pump(min(self.period_s, max(0.0, deadline - time.monotonic())))
            self._refused(refusals, len(self.logs), "utility")
            response = self.latest.get(out)
            if response is not None and response.request_id == request_id:
                if response.status != "done":
                    raise Answer(REFUSED, refused=response.text, status=response.status)
                meta = response.header.meta
                values = {key[len("value."):]: json.loads(value) for key, value in meta.items()
                          if key.startswith("value.")}
                return {"status": "done", "text": response.text, "ok_result": json.loads(meta.get("ok", "true")),
                        "values": values}
        raise Answer(NO_ANSWER, refused=f"no answer: {self.part_path} did not answer the utility within the timeout")

    def _readback(self, verb: str, deadline: float) -> dict:
        out = self.prefix + ("read" if verb == "read" else "settings")
        if out not in self.ports:
            raise Answer(REFUSED, refused=f"{out.rsplit('__', 1)[1]} of {self.part_path} is not on the socket")
        while self.latest.get(out) is None and time.monotonic() < deadline:
            self.pump(min(self.period_s, max(0.0, deadline - time.monotonic())))
        if self.latest.get(out) is None:
            raise Answer(NO_ANSWER, refused=f"no answer: no {verb} from {self.part_path} within the timeout")
        return {"read" if verb == "read" else "settings": console.shown(self.latest[out], self.part)}


def _address(at: str | None) -> str | None:
    return at or os.environ.get("LK_AT") or None


def _reply(code: int, line: str, address: str | None, fields: dict) -> dict:
    reply = {"ok": code == OK, "line": line, "at": address, **fields}
    if code != OK:
        reply["exit"] = code
    return reply


def _emit(reply: dict) -> None:
    print(json.dumps(reply, default=str), flush=True)


def _deadline(timeout_s: float, line: str, address: str | None) -> threading.Timer:
    """The hard deadline (drivers.md, moteus-net): a CLI that hears nothing kills itself at timeout x 2 + 5 s."""

    def die() -> None:
        _emit(_reply(NO_ANSWER, line, address, {"refused": f"hard deadline: nothing heard in {timeout_s * 2 + 5:g} s"}))
        os._exit(NO_ANSWER)

    timer = threading.Timer(timeout_s * 2 + 5, die)
    timer.daemon = True
    timer.start()
    return timer


def _line_timeout(tokens: list[str]) -> float:
    for index, token in enumerate(tokens[:-1]):
        if token == "--timeout":
            try:
                return console.seconds(tokens[index + 1], token)
            except console.Refused:
                break
    return console.DEFAULT_TIMEOUT_S


def send(part_path: str, tokens: list[str], at: str | None, lease_s: float = 0.25) -> int:
    """`lk send PART LINE`: one line, one JSON reply on stdout, the exit code."""
    line, address = " ".join(tokens), _address(at)
    timeout_s = _line_timeout(tokens)
    timer = _deadline(timeout_s, line, address)
    client = None
    try:
        if address is None:
            raise Answer(NO_ANSWER, refused="no gateway: pass --at unix:<path> (or tcp:HOST:PORT) or set LK_AT (lk ls lists the sockets)")
        client = PartClient(address, part_path, who=f"pid {os.getpid()} (lk send)", timeout_s=timeout_s,
                            lease_s=lease_s)
        fields, code = client.run(console.parse(tokens, client.part)), OK
    except console.Refused as refused:
        fields, code = {"refused": refused.reason}, REFUSED
    except Answer as answer:
        fields, code = answer.reply, answer.code
    finally:
        if client is not None:
            client.close()  # a clean close: the gateway retracts at once, unless --hold keeps the command
        timer.cancel()
    _emit(_reply(code, line, address, fields))
    return code


def session(part_path: str, at: str | None, lease_s: float = 0.25) -> int:
    """`lk attach PART`: read lines on stdin, answer each with one JSON line, hold the lease while connected. Leaving
    (EOF, `quit`) closes the connection, so the gateway retracts what the session wrote (unless a line held it) and
    the part's retract rule runs."""
    address = _address(at)
    try:
        if address is None:
            raise Answer(NO_ANSWER, refused="no gateway: pass --at unix:<path> (or tcp:HOST:PORT) or set LK_AT (lk ls lists the sockets)")
        client = PartClient(address, part_path, who=f"pid {os.getpid()} (lk attach)", timeout_s=2.0, lease_s=lease_s)
    except Answer as answer:
        _emit(_reply(answer.code, f"attach {part_path}", address, answer.reply))
        return answer.code
    interactive = sys.stdin.isatty()
    prompt = f"{part_path}> "
    if interactive:
        print(f"{part_path}  {client.part.contract}  at {address}  (help: verbs; Ctrl-D leaves and releases)",
              file=sys.stderr)
    stdin, pending, done = sys.stdin.fileno(), b"", False
    try:
        while not done:
            if interactive:
                print(prompt, end="", file=sys.stderr, flush=True)
            while b"\n" not in pending and not done:
                readable, _, _ = select.select([stdin, client.connection], [], [], client.lease_s / 3)
                if client.connection in readable or client.writing:
                    client.pump()
                if stdin in readable:
                    chunk = os.read(stdin, 65536)
                    pending += chunk
                    done = not chunk
            lines = pending.split(b"\n")
            pending = lines.pop() if not done else b""
            for raw in [*lines, *([pending] if done and pending else [])]:
                text = raw.decode(errors="replace").strip()
                if not text or text.startswith("#"):
                    continue
                if text in ("quit", "exit"):
                    done = True
                    break
                if text == "help":
                    _emit(_reply(OK, text, address, {"help": console.help_text(client.part)}))
                    continue
                timer = _deadline(_line_timeout(text.split()), text, address)
                try:
                    fields, code = client.run(console.parse(text, client.part)), OK
                except console.Refused as refused:
                    fields, code = {"refused": refused.reason}, REFUSED
                except Answer as answer:
                    fields, code = answer.reply, answer.code
                finally:
                    timer.cancel()
                _emit(_reply(code, text, address, fields))
                if code == NO_ANSWER and "closed the connection" in str(fields.get("refused", "")):
                    return NO_ANSWER
    finally:
        client.close()
    return OK


def _split_at(rest: list[str]) -> tuple[list[str], str | None, float]:
    """`--at ADDRESS` and `--lease S` anywhere among `send`/`attach`'s words; the rest is the line, untouched."""
    out, at, lease, index = [], None, 0.25, 0
    while index < len(rest):
        token = rest[index]
        if token in ("--at", "--lease") and index + 1 < len(rest):
            at, lease = (rest[index + 1], lease) if token == "--at" else (at, float(rest[index + 1]))
            index += 2
            continue
        if token.startswith("--at="):
            at = token.split("=", 1)[1]
        else:
            out.append(token)
        index += 1
    return out, at, lease


def port_command(argv: list[str]) -> int:
    """`lk pub`, `lk echo`, `lk call` (like_keras.ports, CONTRACT §15 A74): one JSON reply, or one object per value."""
    ports = importlib.import_module("like_keras.ports")
    command = argv[0]
    parser = argparse.ArgumentParser(prog=f"lk {command}", description=ports.__doc__.splitlines()[0])
    parser.add_argument("words", nargs="+", help="[ADDRESS] PORT" + ("" if command == "echo" else " DATA"))
    parser.add_argument("--at", help="unix:<path> or tcp:HOST:PORT (default $LK_AT)")
    parser.add_argument("--lease", type=float, default=0.25, help="the write lease, s")
    if command == "pub":
        parser.add_argument("--once", action="store_true", help="one write (the default)")
        parser.add_argument("-r", "--rate", type=float, help="writes per second")
        parser.add_argument("--times", type=int, help="stop after N writes")
        parser.add_argument("--for", dest="for_s", type=float, help="stop after S seconds")
        parser.add_argument("--hold", type=float, help="keep the last value S s after leaving (A72, capped)")
        parser.add_argument("--echo", action="append", default=[], help="an output to stream back meanwhile")
        parser.add_argument("--timeout", type=float, default=2.0, help="for the write's acknowledgement, s")
    elif command == "echo":
        parser.add_argument("--once", action="store_true", help="one value, then exit")
        parser.add_argument("-n", type=int, help="N values, then exit")
        parser.add_argument("--field", help="print one field, dotted (header.stamp, position.0)")
        parser.add_argument("--timeout", type=float, help="exit 3 without the values in S s (default 5 with -n/--once)")
    else:
        parser.add_argument("--reply", help="the output the answer comes on (default: the X_response of X_request)")
        parser.add_argument("--timeout", type=float, default=2.0, help="for the answer, s")
    arguments = parser.parse_args(argv[1:])
    words = list(arguments.words)
    address = words.pop(0) if words[0].startswith(("unix:", "tcp:")) else _address(arguments.at)
    wanted = 1 if command == "echo" else 2
    if len(words) != wanted:
        parser.error(f"name {'the port' if wanted == 1 else 'the port and its data'}; got {words}")
    reply: dict = {"at": address, "port": words[0]}
    client, code = None, OK
    try:
        if address is None:
            raise ports.Answer(NO_ANSWER, refused="no gateway: name ADDRESS, pass --at or set LK_AT (lk ls lists them)")
        client = ports.PortClient(address, f"pid {os.getpid()} (lk {command})", timeout_s=arguments.timeout or 2.0,
                                  lease_s=arguments.lease)
        if command == "echo":
            count = 1 if arguments.once else arguments.n
            timeout = arguments.timeout if arguments.timeout is not None else (5.0 if count else None)
            ports.echo(client, words[0], count=count, pick=arguments.field, timeout_s=timeout)
            return OK
        if command == "pub":
            reply.update(ports.pub(client, words[0], words[1], rate=arguments.rate, times=arguments.times,
                                   for_s=arguments.for_s, hold_s=arguments.hold, echo=arguments.echo,
                                   timeout_s=arguments.timeout))
        else:
            reply.update(ports.call(client, words[0], words[1], reply_spec=arguments.reply, timeout_s=arguments.timeout))
    except ports.Answer as answer:
        reply.update(answer.reply)
        code = answer.code
    finally:
        if client is not None:
            client.close()
    _emit({"ok": code == OK, **reply, **({"exit": code} if code != OK else {})})
    return code


LIFECYCLE_TIMEOUT_S = 60.0  # a transition runs hooks that may open or close a device


def lifecycle_command(arguments) -> int:
    """`lk lifecycle NAME get|set|manage ...` (CONTRACT §15 A88): one request on the attach socket of whoever runs NAME,
    answered by its deployment.lifecycle. The last stdout line is one JSON object with exactly the keys name, path,
    manager, verb, state, states, why. Exit 0 done, 11 refused (a name nobody runs, an unknown path or manager, an
    illegal transition), 2 usage (argparse)."""
    from like_keras import lifecycle, managed, names

    if arguments.action == "get":
        request = {"verb": "get", "path": arguments.path}
    elif arguments.action == "set":
        request = {"verb": "set", "path": arguments.path, "transition": arguments.transition}
    else:
        request = {"verb": "manage", "manager": arguments.manager, "action": arguments.verb}
    reply = dict.fromkeys(managed.REPLY_KEYS)
    reply.update(path=request.get("path"), manager=request.get("manager"),
                 verb=request.get("transition") or request.get("action"))
    try:
        address = names.address(arguments.name)
        connection = attach.connect(address, timeout_s=1.0)
    except (OSError, ValueError) as error:
        reply["why"] = f"nobody runs {arguments.name} (no answer on its attach socket: {error}). Fix: lk status"
    else:
        try:
            connection.settimeout(LIFECYCLE_TIMEOUT_S)
            connection.sendall(attach.frame(attach.LIFECYCLE, json.dumps(request).encode()))
            buffer, answered = bytearray(), None
            while answered is None:
                chunk = connection.recv(65536)
                if not chunk:
                    raise ConnectionError(f"{address} closed before it answered")
                buffer += chunk
                for kind, payload in attach.frames(buffer):
                    if kind == attach.LIFECYCLE:
                        answered = json.loads(payload)
                    elif kind == attach.REFUSED:
                        answered = {"why": json.loads(payload).get("reason")}
            reply.update({key: answered.get(key, reply[key]) for key in managed.REPLY_KEYS})
        except (OSError, ValueError) as error:
            reply["why"] = f"{arguments.name}: no lifecycle answer: {error}"
        finally:
            connection.close()
    reply = {"name": arguments.name, **reply}
    if reply["why"]:
        print(f"lk lifecycle {arguments.name}: refused: {reply['why']}", file=sys.stderr)
    elif not getattr(arguments, "json", False) and reply["states"]:
        for where, state in reply["states"].items():
            print(f"{where}  {state}")
    print(json.dumps(reply), flush=True)
    return lifecycle.REFUSED if reply["why"] else lifecycle.OK


def _lifecycle_parser(commands) -> None:
    from like_keras.managed import MANAGER_VERBS, TRANSITIONS

    parser = commands.add_parser("lifecycle", help="get or set the lifecycle of a running deployment's components")
    parser.add_argument("name", help="the NAME the deployment runs under (lk status)")
    actions = parser.add_subparsers(dest="action", required=True)
    getting = actions.add_parser("get", help="every component's lifecycle state, or one's")
    getting.add_argument("path", nargs="?", help="a component path, as describe() names it (default: all)")
    getting.add_argument("--json", action="store_true", help="only the JSON line")
    setting = actions.add_parser("set", help="one transition of one component")
    setting.add_argument("path", help="a component path, as describe() names it")
    setting.add_argument("transition", choices=TRANSITIONS)
    managing = actions.add_parser("manage", help="drive a lifecycle manager the deployment registered")
    managing.add_argument("manager", help="the manager's name (deployment.lifecycle.manager(name, ...))")
    managing.add_argument("verb", choices=MANAGER_VERBS)


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] in (["pub"], ["echo"], ["call"]):
        return port_command(argv)
    # WHY before argparse: a line's own options (--hold, --wait) belong to the line, not to lk
    if argv[:1] in (["send"], ["attach"]) and not {"-h", "--help"} & set(argv):
        words, at, lease = _split_at(argv[1:])
        if not words:
            print(f"lk {argv[0]}: name the part, e.g. lk {argv[0]} arm.j1" + (" pos 10deg" if argv[0] == "send" else ""),
                  file=sys.stderr)
            return REFUSED
        if argv[0] == "send":
            return send(words[0], words[1:], at, lease)
        if len(words) != 1:
            print("lk attach PART [--at ADDRESS]: lines come on stdin", file=sys.stderr)
            return REFUSED
        return session(words[0], at, lease)
    parser = argparse.ArgumentParser(prog="lk", description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True)
    listing = commands.add_parser("ls", help="list a deployment's exposed ports")
    listing.add_argument("address", nargs="?", help="unix:<path> or tcp:HOST:PORT, as describe() prints it")
    watching = commands.add_parser("top", help="every component's health and metrics, live")
    watching.add_argument("address", help="unix:<path> or tcp:HOST:PORT, as describe() prints it")
    watching.add_argument("--once", action="store_true", help="print one block and exit")
    stubbing = commands.add_parser("stub", help="print the typed System class for a live System")
    stubbing.add_argument("target", help="MODULE:NAME, a System or a builder taking no arguments")
    sending = commands.add_parser("send", help="one line at one part: lk send arm.j1 pos 10deg --hold 3s")
    sending.add_argument("part", help="the part's path in the served tree, e.g. arm.j1")
    sending.add_argument("line", nargs="*", help="the line (like_keras.console); options --hold <s>, --wait, --timeout")
    sending.add_argument("--at", help="unix:<path> or tcp:HOST:PORT (default $LK_AT)")
    attaching = commands.add_parser("attach", help="a session at one part: one JSON reply per stdin line")
    attaching.add_argument("part", help="the part's path in the served tree, e.g. arm.j1")
    attaching.add_argument("--at", help="unix:<path> or tcp:HOST:PORT (default $LK_AT)")
    for command, text in (("pub", "write any exposed input: lk pub [ADDRESS] PORT DATA"),
                          ("echo", "print each value of any exposed output: lk echo [ADDRESS] PORT"),
                          ("call", "write once, print the reply: lk call [ADDRESS] PORT DATA")):
        commands.add_parser(command, help=text, add_help=False)
    lifecycle = importlib.import_module("like_keras.lifecycle")
    lifecycle.add_commands(commands)
    _lifecycle_parser(commands)
    arguments = parser.parse_args(argv)
    if arguments.command in ("run", "start", "stop", "status", "list"):
        return lifecycle.run_command(arguments)
    if arguments.command == "lifecycle":
        return lifecycle_command(arguments)
    try:
        if arguments.command == "ls":
            return ls(arguments.address)
        if arguments.command == "stub":
            return stub(arguments.target)
        return top(arguments.address, arguments.once)
    except (OSError, ValueError, TypeError) as error:
        print(f"lk {arguments.command}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
