"""Typing at any exposed port of a running deployment, ros2-topic style (CONTRACT §15 A74): `lk pub`, `lk echo`,
`lk call`, over the stock attach frames (§9.3) on a unix socket or the attach server's TCP listener.

    lk pub  [ADDRESS] box.target '{name: [j1], position: [1.25]}' [--once | -r HZ [--times N | --for S]] [--hold S]
                                                                   [--echo PORT ...]
    lk echo [ADDRESS] box.counter [--once | -n N] [--field a.b] [--timeout S]
    lk call [ADDRESS] box.utility_request '{verb: double, args: [21]}' [--reply PORT] [--timeout S]

ADDRESS is `unix:<path>` or `tcp:HOST:PORT` (default $LK_AT). A port is named as `lk ls` lists it (`target`), as its
component's path and port (`box.target`), or dotted for a served part (`arm.j1.read` for `arm__j1__read`). DATA is
JSON or flow YAML (`{position: [1, 2]}`, `position: [1, 2]`), parsed into the port's type from DESCRIBE: a field left
out keeps its default; `header` is stamped now; a request's `request_id`, `source` and `text` are filled in.

Every command prints JSON objects, one per line (echo: one per value; pub and call: one reply, `ok`, `at`, `port`).
Exit codes as `lk send` (A72): 0 ok, 2 refused, 3 no gateway or no answer, 4 lease held.

How each one rides the stock frames, with no new frame kind:
- a write is acknowledged by a HELLO sent right after it: the server answers frames in order, so a REFUSED for the
  write arrives before the HELLO's reply, and silence until it means accepted (one round trip);
- `pub --once` keeps the write lease for two periods of the group that reads the port, so the value is stepped on,
  then leaves: the input is retracted (A72's safe stop) unless `--hold S` keeps it;
- `call` replies are the first value on the reply port after the write's acknowledgement, matched by `request_id`
  when both types carry one (robot_msgs UserRequest / UserResponse), waiting through `received`/`accepted`/`running`
  for `done`, `answer` or `refused`.
"""

from __future__ import annotations

import collections
import dataclasses
import importlib
import itertools
import json
import math
import os
import re
import select
import struct
import time
import typing
from collections.abc import Mapping
from typing import Any

attach = importlib.import_module("like_keras.attach")  # the module: the package attribute `attach` is lk.attach

OK, REFUSED, NO_ANSWER, LEASE_HELD = 0, 2, 3, 4
TERMINAL = ("done", "answer", "refused")  # robot_msgs UserResponse statuses that end a request


class Answer(Exception):
    """An outcome that ends a command early: its exit code and the reply's fields."""

    def __init__(self, code: int, **reply) -> None:
        super().__init__(reply.get("refused", ""))
        self.code, self.reply = code, reply


# ---------------------------------------------------------------------------------------------------- the data line

_TOKEN = re.compile(r"""\s*(?:("(?:[^"\\]|\\.)*")|('(?:[^'\\]|\\.)*')|([{}\[\],:])|([^\s{}\[\],:'"][^{}\[\],:]*?(?=\s*[{}\[\],:]|\s*$)))""")
_WORDS = {"true": True, "false": False, "null": None, "~": None, "nan": math.nan, ".nan": math.nan, "inf": math.inf,
          ".inf": math.inf, "-inf": -math.inf, "-.inf": -math.inf}


def data(text: str) -> Any:
    """JSON, or the flow YAML people type after `ros2 topic pub` (`{a: [1, x], b: 'two'}`, or `a: 1, b: 2` without
    braces). WHY a small parser, not PyYAML: like_keras has no runtime dependency (CONTRACT §2.1, A61)."""
    try:
        return json.loads(text)
    except ValueError:
        pass
    tokens, at = [], 0
    while at < len(text):
        found = _TOKEN.match(text, at)
        if not found or found.end() == at:
            if text[at:].strip():
                raise ValueError(f"cannot read {text[at:]!r} in {text!r}")
            break
        at = found.end()
        double, single, mark, word = found.groups()
        if double is not None:
            tokens.append(("v", json.loads(double)))
        elif single is not None:
            tokens.append(("v", single[1:-1].replace("\\'", "'")))
        elif mark is not None:
            tokens.append(("p", mark))
        else:
            tokens.append(("v", _scalar(word.strip())))
    if tokens and tokens[0] != ("p", "{") and ("p", ":") in tokens:
        tokens = [("p", "{"), *tokens, ("p", "}")]
    value, end = _parse(tokens, 0, text)
    if end != len(tokens):
        raise ValueError(f"{text!r}: unexpected {tokens[end][1]!r} after the value")
    return value


def _scalar(word: str) -> Any:
    if word.lower() in _WORDS:
        return _WORDS[word.lower()]
    try:
        return int(word)
    except ValueError:
        pass
    try:
        return float(word)
    except ValueError:
        return word


def _parse(tokens: list, at: int, text: str) -> tuple[Any, int]:
    if at >= len(tokens):
        raise ValueError(f"{text!r} ends too early")
    kind, value = tokens[at]
    if kind == "v":
        return value, at + 1
    if value == "[":
        items, at = [], at + 1
        while tokens[at:at + 1] != [("p", "]")]:
            item, at = _parse(tokens, at, text)
            items.append(item)
            if tokens[at:at + 1] == [("p", ",")]:
                at += 1
            elif tokens[at:at + 1] != [("p", "]")]:
                raise ValueError(f"{text!r}: a list needs ',' or ']'")
        return items, at + 1
    if value == "{":
        items, at = {}, at + 1
        while tokens[at:at + 1] != [("p", "}")]:
            key, at = _parse(tokens, at, text)
            if tokens[at:at + 1] != [("p", ":")]:
                raise ValueError(f"{text!r}: {key!r} needs ': value'")
            items[str(key)], at = _parse(tokens, at + 1, text)
            if tokens[at:at + 1] == [("p", ",")]:
                at += 1
            elif tokens[at:at + 1] != [("p", "}")]:
                raise ValueError(f"{text!r}: a mapping needs ',' or '}}'")
        return items, at + 1
    raise ValueError(f"{text!r}: unexpected {value!r}")


# ---------------------------------------------------------------------------------------------------- values


def build(kind: type, given: Mapping, fill: Mapping[str, Any] | None = None) -> Any:
    """A `kind` message from `given` (parsed data): its fields by name, nested messages from mappings, a left-out
    field keeps its default; `fill` supplies a left-out field that has none (or any of header, request_id, source,
    text). A name the type does not have is refused, naming the fields it does."""
    if not dataclasses.is_dataclass(kind):
        return given
    if not isinstance(given, Mapping):
        raise TypeError(f"a {kind.__name__} is a mapping of its fields, got {given!r}")
    fields = {field.name: field for field in dataclasses.fields(kind) if field.init}
    unknown = sorted(set(given) - set(fields))
    if unknown:
        raise ValueError(f"{kind.__name__} has no field {', '.join(unknown)}; its fields: {', '.join(fields)}")
    hints = _hints(kind)
    arguments = {name: _field(hints.get(name), value) for name, value in given.items()}
    for name, value in (fill or {}).items():
        if name in fields and name not in arguments:
            arguments[name] = value
    try:
        return kind(**arguments)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{kind.__name__}: {error}") from None


def _hints(kind: type) -> dict:
    try:
        return typing.get_type_hints(kind)
    except Exception:  # noqa: BLE001 - an unresolvable annotation: values go to the constructor as given
        return {}


def _field(hint, value):
    if isinstance(value, Mapping):
        for candidate in (hint, *typing.get_args(hint)):
            if isinstance(candidate, type) and dataclasses.is_dataclass(candidate):
                return build(candidate, value)
    return value


def plain(value: Any) -> Any:
    """A message as JSON-ready data: fields by name, arrays and tuples as lists, a non-finite float as "nan" / "inf" /
    "-inf" (WHY strings: one strict JSON object per line that jq and any agent reads; `data` reads them back)."""
    if isinstance(value, float):
        return value if math.isfinite(value) else "nan" if math.isnan(value) else "inf" if value > 0 else "-inf"
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {field.name: plain(getattr(value, field.name)) for field in dataclasses.fields(value)}
    if hasattr(value, "tolist"):
        return plain(value.tolist())
    if isinstance(value, Mapping):
        return {str(key): plain(item) for key, item in value.items()}
    if isinstance(value, (tuple, list, set, frozenset)):
        return [plain(item) for item in value]
    return str(value)


def field(value: Any, dotted: str) -> Any:
    """`a.b` of a plain value (`plain`'s output); a list index is a number (`position.0`)."""
    for name in dotted.split("."):
        if isinstance(value, list) and name.lstrip("-").isdigit():
            value = value[int(name)]
        elif isinstance(value, Mapping) and name in value:
            value = value[name]
        else:
            raise KeyError(f"no field {name!r} in {dotted!r}")
    return value


# ---------------------------------------------------------------------------------------------------- the client


class PortClient:
    """One connection to an attach server, synchronous, on the calling thread: subscribe, write under the lease
    (heart-beating it while writing), acknowledge a write, and collect DATA in arrival order.
    WHY not attach._Link: a CLI wants each step's outcome before the next, bounded by a deadline, on one thread."""

    def __init__(self, address: str, who: str, timeout_s: float = 2.0, lease_s: float = 0.25) -> None:
        from like_keras import codec
        from like_keras.component import message_type

        self.address, self.who, self.lease_s = address, who, float(lease_s)
        try:
            attach.parse_address(address)
        except ValueError as error:
            raise Answer(REFUSED, refused=str(error)) from None
        try:
            self.hello, self.sheet, self.connection = attach.request(address, min(timeout_s, 2.0))
        except (OSError, ConnectionError) as error:
            raise Answer(NO_ANSWER, refused=f"no gateway at {address}: {error}") from None
        self._codec, self._type = codec, message_type
        self.names = list(self.sheet["exposed"])
        self.ports = attach.exposed_ports(self.sheet)
        self.news: collections.deque = collections.deque()  # (seq, port name, value), in arrival order
        self.refusals: list[tuple[int, dict]] = []  # (seq, REFUSED's JSON)
        self.seq, self.asked, self.acks, self.acked_at = 0, 0, 0, 0
        self.buffer, self.writing, self.last_sent, self.closed = bytearray(), False, time.monotonic(), False
        self.connection.settimeout(None)
        self._send(attach.frame(attach.HELLO, json.dumps({"client": who, "lease_s": self.lease_s}).encode()))
        self.asked += 1  # its reply is the first acknowledgement; ack() waits for it with the rest

    # ---- naming
    def port(self, spec: str, direction: str) -> str:
        """The exposed name `spec` means, in `direction` ("in" or "out"); refused naming what is there."""
        candidates = [spec, spec.replace(".", "__")]
        found = [name for name in candidates if name in self.ports]
        if not found:
            for name in self.names:
                refs = [ref.strip() for ref in self.sheet["exposed"][name].split(",")]
                if any(ref == spec or ref.endswith("." + spec) for ref in refs):
                    found.append(name)
        found = list(dict.fromkeys(found))
        listing = ", ".join(f"{name} ({self.ports[name]['dir']})" for name in self.names) or "nothing"
        if not found:
            raise Answer(REFUSED, refused=f"{self.address} exposes no port {spec!r}; it exposes {listing}")
        if len(found) > 1:
            raise Answer(REFUSED, refused=f"{spec!r} is ambiguous: {', '.join(found)}; name one of them")
        name = found[0]
        if self.ports[name]["dir"] != direction:
            role = "an output: echo it, or name it as --reply" if direction == "in" else "an input: pub to it"
            raise Answer(REFUSED, refused=f"{spec!r} ({name}) is {role}")
        return name

    def kind(self, name: str) -> type:
        return self._type(self.ports[name]["type"])

    # ---- the socket
    def _send(self, data: bytes) -> None:
        self.connection.sendall(data)
        self.last_sent = time.monotonic()

    def subscribe(self, names: list[str]) -> None:
        self._send(attach.frame(attach.SUB, json.dumps(names).encode()))

    def write(self, name: str, value: Any) -> None:
        self._send(attach.frame(attach.WRITE, struct.pack("<H", self.names.index(name)) + self._codec.lkf(value)))
        self.writing = True

    def hold(self, seconds: float) -> None:
        if "hold_max_s" not in self.hello:
            raise Answer(REFUSED, refused=f"{self.address} does not hold after leave (its like_keras predates A72)")
        self._send(attach.frame(attach.LEASE, json.dumps({"hold_s": seconds}).encode()))

    def ack(self, deadline: float) -> None:
        """Wait until the server has handled every frame sent so far (a HELLO's reply comes after them); raise the
        first refusal among them: 4 for a held lease (naming its holder), 2 otherwise."""
        self._send(attach.frame(attach.HELLO, json.dumps({"client": self.who, "lease_s": self.lease_s}).encode()))
        self.asked += 1
        while self.acks < self.asked:
            if time.monotonic() >= deadline:
                raise Answer(NO_ANSWER, refused=f"no answer: {self.address} did not acknowledge the write in time")
            self.pump(min(0.05, max(0.0, deadline - time.monotonic())), early=True)
        for _, refusal in self.refusals:
            if refusal.get("reason") == "lease held":
                raise Answer(LEASE_HELD, refused="lease held", holder=refusal.get("holder"))
            raise Answer(REFUSED, refused=str(refusal.get("reason")))

    def pump(self, seconds: float = 0.0, early: bool = False) -> None:
        """Read what arrives for `seconds` (0: what is there now), heart-beating the lease while writing; `early`
        returns as soon as something was read (WHY: a waiter checks its condition per frame, not per slice: without
        it every acknowledgement and reply cost the whole 50 ms slice, measured by kpi/bench/port_cli_latency.py)."""
        deadline = time.monotonic() + seconds
        while True:
            beat = self.last_sent + self.lease_s / 3 if self.writing else math.inf
            readable, _, _ = select.select([self.connection], [], [], max(0.0, min(deadline, beat) - time.monotonic()))
            if readable:
                chunk = self.connection.recv(1 << 20)
                if not chunk:
                    raise Answer(NO_ANSWER, refused=f"{self.address} closed the connection")
                self.buffer += chunk
                for kind, payload in attach.frames(self.buffer):
                    self._frame(kind, payload)
            if self.writing and time.monotonic() >= self.last_sent + self.lease_s / 3:
                self._send(attach.frame(attach.LEASE))
            if (early and readable) or time.monotonic() >= deadline:
                return

    def _frame(self, kind: int, payload: bytes) -> None:
        self.seq += 1
        if kind == attach.HELLO:
            self.acks += 1
            self.acked_at = self.seq
        elif kind == attach.REFUSED:
            self.refusals.append((self.seq, json.loads(payload)))
        elif kind == attach.DATA:
            (index,) = struct.unpack_from("<H", payload)
            if index < len(self.names):
                name = self.names[index]
                self.news.append((self.seq, name, self._codec.decode(payload[2:], self.kind(name))))

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            self.connection.close()  # a clean close: the server retracts what this client wrote, unless held


# ---------------------------------------------------------------------------------------------------- the commands


def _period(client: PortClient, name: str) -> float:
    """One period of the group that reads exposed input `name` (0.05 s when it has no rate)."""
    leaf = client.sheet["exposed"][name].split(",")[0].strip().rsplit(".", 1)[0]
    rates = [group["hz"] for group in client.sheet["groups"] if leaf in group["order"] and group.get("hz")]
    return 1.0 / float(rates[0]) if rates else 0.05


def _fill(client: PortClient, kind: type, text: str, request_id: str = "") -> dict:
    """The fields the CLI writes for the user when left out: header (now), request_id, source (who), text (the line)."""
    fill: dict[str, Any] = {"source": client.who, "text": text}
    if request_id:
        fill["request_id"] = request_id
    header = next((f for f in dataclasses.fields(kind) if f.name == "header"), None) if dataclasses.is_dataclass(kind) else None
    if header is not None:
        hint = _hints(kind).get("header")
        for candidate in (hint, *typing.get_args(hint)):
            if isinstance(candidate, type) and dataclasses.is_dataclass(candidate):
                fill["header"] = candidate(stamp=time.time())
                break
    return fill


def _value(client: PortClient, name: str, text: str, request_id: str = "") -> Any:
    kind = client.kind(name)
    try:
        return build(kind, data(text), _fill(client, kind, text, request_id))
    except (ValueError, TypeError, KeyError) as error:
        raise Answer(REFUSED, refused=f"{name} ({client.ports[name]['type']}): {error}") from None


def _emit(reply: dict) -> None:
    print(json.dumps(reply, default=str), flush=True)


def _shown(name: str, value: Any, pick: str | None) -> dict:
    shown = plain(value)
    return {"port": name, pick: field(shown, pick)} if pick else {"port": name, "value": shown}


def _echoed(client: PortClient, names: set[str], pick: str | None = None) -> int:
    """Print every queued value of `names`; how many."""
    printed = 0
    while client.news:
        _, name, value = client.news.popleft()
        if name in names:
            _emit(_shown(name, value, pick))
            printed += 1
    return printed

_ids = itertools.count(1)


def pub(client: PortClient, spec: str, text: str, *, rate: float | None, times: int | None, for_s: float | None,
        hold_s: float | None, echo: list[str], timeout_s: float) -> dict:
    name = client.port(spec, "in")
    echoes = {client.port(item, "out") for item in echo}
    if echoes:
        client.subscribe(sorted(echoes))
    started, sent = time.monotonic(), 0
    kind = client.kind(name)
    # WHY an id: a request type (robot_msgs UserRequest) requires request_id; fire-and-forget still sends a fresh one
    needs_id = dataclasses.is_dataclass(kind) and any(f.name == "request_id" for f in dataclasses.fields(kind))
    fresh = (lambda: f"lk-{os.getpid()}-{next(_ids)}-{time.time_ns() % 10**9}") if needs_id else (lambda: "")
    value = _value(client, name, text, fresh())
    if times is None and for_s is None and rate is None:
        times = 1  # --once
    period = 1.0 / rate if rate else 0.0
    ends = started + for_s if for_s is not None else math.inf
    try:
        while (times is None or sent < times) and time.monotonic() < ends:
            value = _value(client, name, text, fresh()) if sent else value  # each write stamped when it is sent
            client.write(name, value)
            sent += 1
            if sent == 1:
                client.ack(time.monotonic() + timeout_s)  # a refused lease answers here, at the first write
            _echoed(client, echoes)
            following = started + sent * period
            while (times is None or sent < times) and time.monotonic() < min(following, ends):
                client.pump(max(0.0, min(following, ends) - time.monotonic()))
                _echoed(client, echoes)
        client.ack(time.monotonic() + timeout_s)
        if hold_s is not None:
            client.hold(hold_s)
            client.ack(time.monotonic() + timeout_s)
        else:  # WHY linger: the reading group steps on the value before the clean close retracts it (A72)
            client.pump(2.0 * _period(client, name))
        if echoes and for_s is not None:
            while time.monotonic() < ends:
                client.pump(max(0.0, ends - time.monotonic()))
                _echoed(client, echoes)
        elif echoes and rate is None and for_s is None:  # --once --echo: stream until Ctrl-C
            while True:
                client.pump(0.1)
                _echoed(client, echoes)
    except KeyboardInterrupt:
        pass
    _echoed(client, echoes)
    reply = {"port": name, "type": client.ports[name]["type"], "sent": sent, "value": plain(value)}
    if hold_s is not None:
        reply["held_s"] = min(hold_s, float(client.hello.get("hold_max_s", hold_s)))
    reply["ms"] = round((time.monotonic() - started) * 1000.0, 2)
    return reply


def echo(client: PortClient, spec: str, *, count: int | None, pick: str | None, timeout_s: float | None) -> int:
    """Print each value of `spec` as it arrives (the cached latest first); returns how many."""
    name = client.port(spec, "out")
    client.subscribe([name])
    printed, deadline = 0, (time.monotonic() + timeout_s) if timeout_s else math.inf
    try:
        while count is None or printed < count:
            if time.monotonic() >= deadline:
                raise Answer(NO_ANSWER, refused=f"no answer: {printed} of {count} values of {name} within "
                                                f"{timeout_s:g} s", port=name)
            client.pump(min(0.1, max(0.0, deadline - time.monotonic())), early=True)
            while client.news and (count is None or printed < count):
                _, arrived, value = client.news.popleft()
                if arrived == name:
                    try:
                        _emit(_shown(name, value, pick))
                    except KeyError as error:
                        raise Answer(REFUSED, refused=str(error.args[0]), port=name) from None
                    printed += 1
    except KeyboardInterrupt:
        pass
    return printed



def call(client: PortClient, spec: str, text: str, *, reply_spec: str | None, timeout_s: float) -> dict:
    started = time.monotonic()
    deadline = started + timeout_s
    name = client.port(spec, "in")
    if reply_spec:
        reply = client.port(reply_spec, "out")
    elif name.endswith("_request") and client.ports.get(name[: -len("request")] + "response", {}).get("dir") == "out":
        reply = name[: -len("request")] + "response"
    else:
        raise Answer(REFUSED, refused=f"{name} has no {name.removesuffix('_request')}_response pair: name the port "
                                      "its answer comes on with --reply PORT", port=name)
    request_kind, reply_kind = client.kind(name), client.kind(reply)

    def has(kind, field_name):
        return dataclasses.is_dataclass(kind) and any(f.name == field_name for f in dataclasses.fields(kind))

    correlated = has(request_kind, "request_id") and has(reply_kind, "request_id")
    request_id = f"lk-{os.getpid()}-{next(_ids)}-{time.time_ns() % 10**9}" if correlated else ""
    value = _value(client, name, text, request_id)
    request_id = getattr(value, "request_id", request_id) if correlated else ""
    client.subscribe([reply])
    client.write(name, value)
    client.ack(deadline)
    after = client.acked_at  # WHY: a reply is a value that arrived after the write was handled
    while time.monotonic() < deadline:
        while client.news:
            seq, arrived, answer = client.news.popleft()
            # WHY the order filter only without an id: a fast component answers before the write's acknowledgement
            # reaches us (seen at 1 kHz), and a request_id already says which value is the answer
            if arrived != reply or (not correlated and seq <= after):
                continue
            if correlated and answer.request_id != request_id:
                continue
            status = getattr(answer, "status", None)
            if correlated and status is not None and status not in TERMINAL:
                continue  # received / accepted / running: the request is not answered yet
            fields = {"port": name, "reply_port": reply, "matched": "request_id" if correlated else "first_after_write",
                      **({"request_id": request_id} if correlated else {}), "reply": plain(answer),
                      "ms": round((time.monotonic() - started) * 1000.0, 2)}
            if status == "refused":
                raise Answer(REFUSED, refused=str(getattr(answer, "text", "refused")), **fields)
            return fields
        client.pump(min(0.05, max(0.0, deadline - time.monotonic())), early=True)
    raise Answer(NO_ANSWER, refused=f"no answer on {reply} within {timeout_s:g} s", port=name, reply_port=reply)
