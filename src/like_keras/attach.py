"""Attach (CONTRACT §9.3): a running deployment's exposed ports on a unix socket, the IP-camera idea, and on a TCP
listener when one is configured (CONTRACT §15 A74: `LK_ATTACH_TCP=127.0.0.1:7447`; the LAN only with an allowlist).

    arm = s.add(lk.attach("unix:/run/user/1000/like_keras/arm_controller.sock"), "arm")
    planner = s.add(PickPlanner(), target=targets.target, state=arm.state)   # an exposed Out: subscribed
    s.wire(arm, trajectory=planner.trajectory)                               # an exposed In: written, under the lease

Frames: `u32 length (kind + payload) | u8 kind | payload`. HELLO and DESCRIBE carry JSON, SUB a JSON list of port
names, DATA and WRITE a u16 port index (into the datasheet's `exposed`, in order) and one LKF message, LEASE nothing,
REFUSED JSON {reason, holder, port}, LIFECYCLE a JSON request and its JSON reply (`lk lifecycle`, CONTRACT §15 A88:
like_keras.managed.answer). A subscriber gets each Out's cached latest value at once; a reader behind on a port
gets that port's newest value (a queued, not yet started DATA frame of the port is replaced: keep last, A81); a client whose
16-frame send queue still fills is dropped; the deployment never waits on a client. Each exposed input has its own write lease
(CONTRACT §15 A36): one client at a time writes it (its first WRITE on it takes it; every WRITE and the proxy's
heartbeat LEASE, each lease_s / 3, renew every lease the client holds); a holder silent for lease_s loses them, and
each input it held is retracted, so the controller holds (R5).

Hold after leave (CONTRACT §15 A72, proposed): a LEASE whose payload is JSON {"hold_s": h} keeps every input its
client holds, with its last value, for min(h, HOLD_MAX_S) after the client leaves or goes silent; then the input is
retracted as above. A new WRITE on an input ends that input's hold; any client may take over an input whose holder has
left. HELLO's reply carries `hold_max_s`, so a client can tell a server that holds from one that does not. WHY (report
part-cli-2026-12-10, D's rule): `lk send ... pos 10deg --hold 5s` is fire-and-forget without the CLI staying alive, and
the safe stop still never depends on the CLI. An empty LEASE is the heartbeat, unchanged.

The wire format is not public (CONTRACT §3): `lk ls` and `lk top` (like_keras.cli) are its other readers.
"""

from __future__ import annotations

import collections
import dataclasses
import json
import logging
import os
import selectors
import socket
import struct
import sys
import threading
import time
from typing import Any

from like_keras.component import Component, In, Out, path

HELLO, DESCRIBE, SUB, DATA, WRITE, LEASE, REFUSED, CONTROL, LIFECYCLE = range(1, 10)
FACILITIES = "lk.facilities"  # SUB name of every component's monitor streams (lk top; A75: Out(monitor=True)), and the socket's own
FACILITY_PORT = 0xFFFF  # their DATA port index
QUEUE_FRAMES = 16
HOLD_MAX_S = 30.0  # the cap on hold after leave (like_keras.console.HOLD_MAX_S says the same to a typing user)


def frame(kind: int, payload: bytes = b"") -> bytes:
    return struct.pack("<IB", len(payload) + 1, kind) + payload


def frames(buffer: bytearray):
    """Pop every complete frame from `buffer`: (kind, payload)."""
    while len(buffer) >= 5:
        length, kind = struct.unpack_from("<IB", buffer)
        if len(buffer) < 4 + length:
            return
        payload = bytes(buffer[5 : 4 + length])
        del buffer[: 4 + length]
        yield kind, payload


def parse_address(address: str) -> tuple[str, Any]:
    """`unix:<path>` -> ("unix", path); `tcp:HOST:PORT` (IPv6 as `tcp:[::1]:PORT`) -> ("tcp", (host, port))."""
    if isinstance(address, str) and address.startswith("unix:") and len(address) > len("unix:"):
        return "unix", address[len("unix:") :]
    if isinstance(address, str) and address.startswith("tcp:"):
        host, _, port = address[len("tcp:") :].rpartition(":")
        host = host[1:-1] if host.startswith("[") and host.endswith("]") else host
        if host and port.isdigit() and 0 < int(port) < 65536:
            return "tcp", (host, int(port))
    raise ValueError(
        f"attach address {address!r}: pass the explicit unix:<path> or tcp:HOST:PORT that describe() or `lk ls` "
        "prints (CONTRACT §9.3: nothing is discovered)"
    )


def socket_path(address: str) -> str:
    family, target = parse_address(address)
    if family != "unix":
        raise ValueError(f"attach address {address!r}: a unix:<path> is wanted here")
    return target


def connect(address: str, timeout_s: float = 1.0) -> socket.socket:
    """An open connection to the attach server at `address`, unix or TCP: the same frames either way (A74)."""
    family, target = parse_address(address)
    if family == "unix":
        connection = socket.socket(socket.AF_UNIX)
        connection.settimeout(timeout_s)
        connection.connect(target)
        return connection
    connection = socket.create_connection(target, timeout=timeout_s)
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # WHY: one small frame is one round trip
    return connection


def tcp_listen(bind: str | None = None, allow: str | None = None) -> dict | None:
    """The attach server's TCP listener, from `bind` / `allow` (default $LK_ATTACH_TCP / $LK_ATTACH_ALLOW), as the
    datasheet's `attach` entries: None when no bind is asked for. Refused (ValueError): no port, a wildcard bind
    (0.0.0.0, ::), a public address, or a LAN address without an allowlist of the peers it serves. WHY these rules
    (CONTRACT §15 A74): attach has no authentication, and a write moves hardware; loopback is the default, the LAN
    is opt-in by name, and the internet is never reached this way (a relay or Zenoh is the later step)."""
    import ipaddress

    bind = os.environ.get("LK_ATTACH_TCP", "") if bind is None else bind
    allow = os.environ.get("LK_ATTACH_ALLOW", "") if allow is None else allow
    if not bind:
        return None
    host, _, port = bind.rpartition(":")
    host = host[1:-1] if host.startswith("[") and host.endswith("]") else host
    if not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError(f"LK_ATTACH_TCP={bind!r}: name HOST:PORT with an explicit port, e.g. 127.0.0.1:7447")
    host = "127.0.0.1" if host == "localhost" else host
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        raise ValueError(f"LK_ATTACH_TCP={bind!r}: bind a literal IP address, not a name") from None
    if ip.is_unspecified:
        raise ValueError(f"LK_ATTACH_TCP={bind!r}: a wildcard bind serves every network; bind one address")
    if not (ip.is_loopback or ip.is_private or ip.is_link_local):
        raise ValueError(f"LK_ATTACH_TCP={bind!r}: {host} is a public address; attach never binds one")
    networks = [str(ipaddress.ip_network(item.strip(), strict=False)) for item in allow.split(",") if item.strip()]
    if not ip.is_loopback and not networks:
        raise ValueError(f"LK_ATTACH_TCP={bind!r}: a LAN bind needs LK_ATTACH_ALLOW, the allowlist of peer networks "
                         "(e.g. 192.168.1.0/24)")
    shown = f"[{host}]" if ip.version == 6 else host
    return {"tcp": f"tcp:{shown}:{int(port)}", **({"tcp_allow": networks} if networks else {})}


def allowed(peer: str, networks: list[str]) -> bool:
    """A TCP peer the listener serves: loopback always, else one inside an allowlisted network."""
    import ipaddress

    ip = ipaddress.ip_address(peer)
    return ip.is_loopback or any(ip in ipaddress.ip_network(network) for network in networks)


def exposed_ports(sheet: dict) -> dict[str, dict]:
    """name -> the port sheet (dir, type, hash, queue, stale) of the leaf port behind each exposed name."""
    ports = {}
    for name, leaf_port in sheet["exposed"].items():
        leaf, port = leaf_port.split(", ")[0].rsplit(".", 1)
        ports[name] = sheet["components"][leaf]["ports"][port]
    return ports


def request(address: str, timeout_s: float = 1.0) -> tuple[dict, dict, socket.socket]:
    """Connect, say HELLO, ask DESCRIBE: (their hello, the datasheet, the open socket)."""
    connection = connect(address, timeout_s)
    connection.sendall(frame(HELLO, json.dumps({"client": f"pid {os.getpid()}"}).encode()) + frame(DESCRIBE))
    buffer, replies = bytearray(), {}
    while DESCRIBE not in replies:
        chunk = connection.recv(65536)
        if not chunk:
            raise ConnectionError(f"{address} closed before it described itself")
        buffer += chunk
        replies.update({kind: json.loads(payload) for kind, payload in frames(buffer) if kind in (HELLO, DESCRIBE)})
    return replies.get(HELLO, {}), replies[DESCRIBE], connection


# ---------------------------------------------------------------- the deployment's side


class _Client:
    def __init__(self, connection: socket.socket) -> None:
        # outbox: [port index or None, frame bytes]; head_sent: bytes of the first already sent (it is never replaced)
        self.connection, self.inbox, self.outbox, self.head_sent = connection, bytearray(), collections.deque(), 0
        self.name, self.lease_s, self.subscribed = "?", 0.25, set()
        self.gone = False  # left or dropped: a lease it held lives on only by its hold


class Server:
    """The attach socket of one deployment: one I/O thread; producers only append and wake it (never block)."""

    def __init__(self, sheet: dict, inputs: dict[str, list], clock, writable: bool = True) -> None:
        self.sheet, self.inputs, self.clock, self.writable = sheet, inputs, clock, writable
        self.names = list(sheet["exposed"])
        self.ports = exposed_ports(sheet)
        self.cached: dict[int, Any] = {}  # port index -> its latest value
        self.unwired: set[int] = set()  # ports whose value has no wire layout (warned once each; never sent)
        self.news: collections.deque = collections.deque()
        # WHY per exposed input (CONTRACT §15 A36, consumer-019): a planner holding `trajectory` and a guard holding
        # `verdict` are two processes; one lease per socket refused the guard while the planner wrote
        self.leases: dict[str, tuple[_Client, float]] = {}  # input -> (holder, when its lease lapses)
        self.holds: dict[str, float] = {}  # input -> until when its value outlives its holder (A72, proposed)
        self.refused = collections.Counter()
        self.granted = 0  # leases granted: the tick of the socket's own LogRecords
        self.heard = {name: time.monotonic() for name, port in self.ports.items() if port["dir"] == "out"}
        self.rates = {leaf: group["hz"] for group in sheet["groups"] for leaf in group["order"]}
        self.path = socket_path(sheet["attach"]["socket"])
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        # CONTRACT §15 A77: the name's lock, not "connect, and unlink a dead socket" (two starters raced through that);
        # the holder alone unlinks a leftover socket (names.Name took care of it), so bind cannot meet another's file
        from like_keras import names

        self.name, self._own_name = names.take_for_socket(self.path, sheet["system"])
        self.listener = socket.socket(socket.AF_UNIX)
        try:
            self.listener.bind(self.path)
        except BaseException:
            self.listener.close()
            self.name.serving = False
            if self._own_name:
                self.name.release()
            raise
        self.listener.listen(16)
        self.listener.setblocking(False)
        self.wake_read, self.wake_write = os.pipe()
        os.set_blocking(self.wake_read, False)
        os.set_blocking(self.wake_write, False)
        self.selector = selectors.DefaultSelector()
        self.selector.register(self.listener, selectors.EVENT_READ, None)
        # A74: the same frames on TCP, when the datasheet names a listener (attach.tcp_listen checked the bind)
        self.tcp, self.tcp_allow = None, list(sheet["attach"].get("tcp_allow", ()))
        if sheet["attach"].get("tcp"):
            _, (host, port) = parse_address(sheet["attach"]["tcp"])
            self.tcp = socket.socket(socket.AF_INET6 if ":" in host else socket.AF_INET)
            self.tcp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.tcp.bind((host, port))
            self.tcp.listen(16)
            self.tcp.setblocking(False)
            self.selector.register(self.tcp, selectors.EVENT_READ, "tcp")
        self.selector.register(self.wake_read, selectors.EVENT_READ, "wake")
        self.closed = False
        # A88: the deployment's `lifecycle` (set by serve), and the replies its worker threads hand the I/O thread
        self.lifecycle, self.replies = None, collections.deque()
        self.thread = threading.Thread(target=self._loop, name=f"lk-attach-{sheet['system']}", daemon=True)
        self.thread.start()

    # ------------------------------------------------------------ producers (any thread)

    def publish(self, name: str, value) -> None:
        self.news.append((name, value))
        self._wake()

    def facility(self, value) -> None:
        self.news.append((None, value))
        self._wake()

    def _wake(self) -> None:
        try:
            os.write(self.wake_write, b"!")
        except (BlockingIOError, OSError):
            pass  # a wake is already pending (or the server closed)

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self._wake()
        self.thread.join(timeout=5)
        for key in list(self.selector.get_map().values()):
            if isinstance(key.data, _Client):
                key.data.connection.close()
        self.listener.close()
        if self.tcp is not None:
            self.tcp.close()
        for fd in (self.wake_read, self.wake_write):
            os.close(fd)
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            pass
        self.name.serving = False
        if self._own_name:
            self.name.release()  # after the unlink: whoever takes the name next finds no file of ours

    # ------------------------------------------------------------ the I/O thread

    def _loop(self) -> None:
        next_record = time.monotonic() + 1.0
        while not self.closed:
            now = time.monotonic()
            timeout = min([next_record, *(expires for _, expires in self.leases.values())]) - now
            # WHY read before lapsing (part-cli lane, 2026-12-10): a starved I/O thread (load 54, the deployment's own
            # groups holding the GIL) woke past a deadline and retracted a holder whose heartbeat or hold was already
            # waiting in its socket; frames that arrived count before the lease is judged silent
            for key, events in self.selector.select(max(0.0, timeout)):
                if key.data is None or key.data == "tcp":
                    self._accept(self.listener if key.data is None else self.tcp)
                elif key.data == "wake":
                    self._drain_wake()
                elif events & selectors.EVENT_READ:
                    self._read(key.data)
                if isinstance(key.data, _Client) and events & selectors.EVENT_WRITE:
                    self._flush(key.data)
            now = time.monotonic()
            for name in [name for name, (_, expires) in self.leases.items() if now > expires]:
                self._retract(name)  # its holder went silent for lease_s (crashed, killed, slow)
            if now >= next_record:
                self._records()
                next_record += 1.0

    def _accept(self, listener: socket.socket) -> None:
        try:
            connection, peer = listener.accept()
        except BlockingIOError:
            return
        if listener is self.tcp:
            if not allowed(peer[0], self.tcp_allow):
                print(f"like_keras attach {self.sheet['system']}: refused {peer[0]}: not in the allowlist",
                      file=sys.stderr)
                connection.close()
                return
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        connection.setblocking(False)
        self.selector.register(connection, selectors.EVENT_READ, _Client(connection))

    def _drain_wake(self) -> None:
        from like_keras import codec

        try:
            while os.read(self.wake_read, 4096):
                pass
        except BlockingIOError:
            pass
        while self.replies:  # A88: `lk lifecycle` replies, written on this thread like every other frame
            client, data = self.replies.popleft()
            if not client.gone:
                self._send(client, data)
        # WHY the newest only, encoded only for a subscriber: an exposed Out is latest (a reader wants the newest),
        # and encoding is the costly part on a busy host; it shares the GIL with the deployment's own threads
        newest, records = {}, []
        while self.news:
            name, value = self.news.popleft()
            if name is None:
                records.append(value)
            else:
                newest[name] = value
                self.heard[name] = time.monotonic()
        clients = self._clients()
        for name, value in newest.items():
            index = self.names.index(name)
            self.cached[index] = value
            readers = [client for client in clients if name in client.subscribed]
            data = self._data(index, value) if readers else None
            if data is not None:
                for client in readers:
                    self._send(client, data, port=index)
        readers = [client for client in clients if FACILITIES in client.subscribed]
        for value in records if readers else ():
            data = frame(DATA, struct.pack("<H", FACILITY_PORT) + codec.lkf(value))
            for client in readers:
                self._send(client, data)

    def _data(self, index: int, value) -> bytes | None:
        """A port's DATA frame, or None when its value has no wire layout (CONTRACT §7.1: a bare str, a dict).
        WHY not raise (2026-12-11, the real D405 owner): this runs on the attach thread; one such port (robot_components'
        `status = Out(str)`) killed the thread and every client of that owner lost every port. It is skipped and warned
        once; the other ports keep flowing."""
        from like_keras import codec

        try:
            return frame(DATA, struct.pack("<H", index) + codec.lkf(value))
        except TypeError as error:
            if index not in self.unwired:
                self.unwired.add(index)
                logging.getLogger(__name__).warning(
                    "attach %s: port %r is not sent: %s has no wire layout (%s)", self.sheet["system"],
                    self.names[index], type(value).__name__, error)
            return None

    def _clients(self) -> list[_Client]:
        return [key.data for key in self.selector.get_map().values() if isinstance(key.data, _Client)]

    def _read(self, client: _Client) -> None:
        try:
            chunk = client.connection.recv(1 << 20)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            chunk = b""
        if not chunk:
            self._drop(client)
            return
        client.inbox += chunk
        for kind, payload in frames(client.inbox):
            try:
                self._handle(client, kind, payload)
            except (ValueError, KeyError, IndexError, struct.error) as refused:  # a bad frame costs its client only
                print(f"like_keras attach {self.sheet['system']}: dropped {client.name}: {refused}", file=sys.stderr)
                self._drop(client)
                return

    def _handle(self, client: _Client, kind: int, payload: bytes) -> None:
        if kind == HELLO:
            hello = json.loads(payload or b"{}")
            client.name, client.lease_s = str(hello.get("client", "?")), float(hello.get("lease_s", 0.25))
            reply = {
                "like_keras": self.sheet["like_keras"],
                "abi": self.sheet["abi"],
                "system": self.sheet["system"],
                "backend": self.sheet["backend"],
                "describe": self.sheet["hash"],
                "address": self.sheet["attach"]["socket"],  # A77: the name it serves under, the system's by default
                "pid": os.getpid(),
                "hold_max_s": HOLD_MAX_S,
                **({"tcp": self.sheet["attach"]["tcp"]} if self.sheet["attach"].get("tcp") else {}),
            }
            self._send(client, frame(HELLO, json.dumps(reply).encode()))
        elif kind == DESCRIBE:
            self._send(client, frame(DESCRIBE, json.dumps(self.sheet, default=str).encode()))
        elif kind == SUB:
            from like_keras import codec

            for name in json.loads(payload):
                client.subscribed.add(name)
                index = self.names.index(name) if name in self.names else None
                if index in self.cached and (data := self._data(index, self.cached[index])) is not None:
                    self._send(client, data)  # the cached latest value, at once
        elif kind == WRITE:
            self._write(client, payload)
        elif kind == LEASE:
            if payload:
                self._hold(client, float(json.loads(payload)["hold_s"]))
            self._write(client, None)
        elif kind == CONTROL:
            self._control(client, payload)
        elif kind == LIFECYCLE:
            # WHY a thread of its own: a transition runs hooks that may take seconds (a device closing) and waits for
            # its group's step to end; the I/O thread must keep serving every other client meanwhile
            threading.Thread(target=self._lifecycle, args=(client, json.loads(payload or b"{}")),
                             name=f"lk-lifecycle-{self.sheet['system']}", daemon=True).start()

    def _lifecycle(self, client: _Client, request: dict) -> None:
        from like_keras.managed import answer

        reply = answer(self.lifecycle, request)
        self.replies.append((client, frame(LIFECYCLE, json.dumps(reply, default=str).encode())))
        self._wake()

    def _control(self, client: _Client, payload: bytes) -> None:
        """CONTROL is refused (CONTRACT §15 A79): a name is never handed over; the running deployment keeps serving.
        To take a name, stop whoever holds it first (`lk stop NAME`)."""
        self._send(client, frame(REFUSED, json.dumps({
            "reason": f"{self.sheet['system']} does not hand its name over (A79): stop it first (lk stop), then start "
                      "the new one", "holder": None}).encode()))

    def _write(self, client: _Client, payload: bytes | None) -> None:
        from like_keras import codec
        from like_keras.component import message_type

        name = None
        if payload is not None:
            (index,) = struct.unpack_from("<H", payload)
            name = self.names[index] if index < len(self.names) else None
            if name is None or self.ports[name]["dir"] != "in" or not self.writable:
                self._send(
                    client,
                    frame(
                        REFUSED,
                        json.dumps({"reason": f"port {index} is not a writable input", "holder": None}).encode(),
                    ),
                )
                return
        now = time.monotonic()
        if name is None:  # the heartbeat: it renews every lease this client holds, and takes none
            for held, (holder, _) in self.leases.items():
                if holder is client:
                    self.leases[held] = (client, max(now + client.lease_s, self.holds.get(held, 0.0)))
            return
        holder, expires = self.leases.get(name, (client, 0.0))
        if holder is not client and holder.gone:  # its holder left; only a hold kept it: anyone may take it over
            self._log(f"lease on {name!r} taken over by {client.name} from {holder.name}'s hold")
            self.holds.pop(name, None)
            holder, expires = client, 0.0
            self.leases[name] = (client, now + client.lease_s)
        if holder is not client and now <= expires:
            self.refused[name] += 1
            self._send(
                client,
                frame(REFUSED, json.dumps({"reason": "lease held", "holder": holder.name, "port": name}).encode()),
            )
            return
        if holder is not client or name not in self.leases:
            self.granted += 1
            self._log(f"lease on {name!r} granted to {client.name}")
        self.holds.pop(name, None)  # a new value: an earlier hold was the old value's
        self.leases[name] = (client, now + client.lease_s)
        value = codec.decode(payload[2:], message_type(self.ports[name]["type"]))
        sent = self.clock()
        for slot in self.inputs.get(name, []):
            (slot.push if hasattr(slot, "ready") else slot.write)(value, sent)

    def _hold(self, client: _Client, hold_s: float) -> None:
        """Keep every input `client` holds for min(hold_s, HOLD_MAX_S) after it leaves (A72, proposed)."""
        if not hold_s > 0:
            raise ValueError(f"hold_s {hold_s!r}: a hold is a time > 0 s")
        until = time.monotonic() + min(hold_s, HOLD_MAX_S)
        for name, (holder, expires) in self.leases.items():
            if holder is client:
                self.holds[name] = until
                self.leases[name] = (client, max(expires, until))
                self._log(f"lease on {name!r} held for {min(hold_s, HOLD_MAX_S):g} s after {client.name} leaves")

    def _retract(self, name: str) -> None:
        """The input's lease lapsed: it reads None (a queue is emptied) until its next value."""
        holder, _ = self.leases.pop(name)
        self.holds.pop(name, None)
        self._log(f"lease on {name!r} released: {holder.name} left or went silent; {name!r} retracted")
        for slot in self.inputs.get(name, []):
            if hasattr(slot, "ready"):
                slot.ready.clear()
                slot.arriving.clear()
            else:
                slot.write(None, self.clock())

    def _send(self, client: _Client, data: bytes, port: int | None = None) -> None:
        if port is not None:
            # A81 keep last: a reader behind on this port gets its newest value, not every value; the frame already being
            # written (the head, once a byte of it is sent) is never touched, so the stream stays whole
            for at in range(1 if client.head_sent else 0, len(client.outbox)):
                if client.outbox[at][0] == port:
                    client.outbox[at] = [port, data]
                    self._flush(client)
                    return
        if len(client.outbox) >= QUEUE_FRAMES:
            print(
                f"like_keras attach {self.sheet['system']}: dropped {client.name}: {QUEUE_FRAMES} frames unread",
                file=sys.stderr,
                flush=True,
            )
            self._drop(client)  # a slow client is dropped; the deployment never waits on one
            return
        client.outbox.append([port, data])
        self._flush(client)

    def _flush(self, client: _Client) -> None:
        try:
            while client.outbox:
                data = client.outbox[0][1]
                # WHY a view and an offset (A81): a big frame sent in pieces was re-copied after every partial send
                client.head_sent += client.connection.send(memoryview(data)[client.head_sent:])
                if client.head_sent < len(data):
                    break
                client.outbox.popleft()
                client.head_sent = 0
        except (BlockingIOError, InterruptedError):
            pass
        except OSError:
            self._drop(client)
            return
        events = selectors.EVENT_READ | (selectors.EVENT_WRITE if client.outbox else 0)
        try:
            self.selector.modify(client.connection, events, client)
        except (KeyError, ValueError):
            pass

    def _drop(self, client: _Client) -> None:
        client.gone = True
        now = time.monotonic()
        for name in [name for name, (holder, _) in self.leases.items() if holder is client]:
            if self.holds.get(name, 0.0) > now:  # held after leave: the loop retracts it when the hold runs out
                self.leases[name] = (client, self.holds[name])
            else:
                self._retract(name)
        try:
            self.selector.unregister(client.connection)
        except (KeyError, ValueError):
            pass
        client.connection.close()

    def _log(self, message: str) -> None:
        """The socket's own LogRecord (path = the System's), on lk.facilities beside every component's log: a lease
        granted, a lease released. WHY: a client attached to a core can then read what happened to its writes there."""
        from like_keras.component import message_type

        try:  # WHY (CONTRACT §15 A75): the socket's own records need a catalogue with std/*; none installed, none sent
            Header, LogRecord = message_type("std/Header"), message_type("std/LogRecord")
        except LookupError:
            return
        self.news.append((None, LogRecord(header=Header(stamp=time.time()), path=self.sheet["system"], tick=self.granted,
                                          level=20, message=message)))
        self._wake()

    def _records(self) -> None:
        """The socket's own health and metrics, path = the System's (it has no facility ports of its own): lease
        refusals, and InputStale for an exposed Out that stopped arriving (a transport stall, T4)."""
        from like_keras.component import message_type

        try:  # WHY (CONTRACT §15 A75): the socket's own records need a catalogue with std/*; none installed, none sent
            Header, DiagnosticRecord, Metrics = (message_type(f"std/{name}") for name in ("Header", "DiagnosticRecord",
                                                                                          "Metrics"))
        except LookupError:
            self._drain_wake()
            return
        now, stamp = time.monotonic(), time.time()
        stale = []
        for name, heard in self.heard.items():
            leaf, port = self.sheet["exposed"][name].rsplit(".", 1)
            # WHY these ages: five periods of the producing group, or a monitor stream's STALE rule (5 s, CONTRACT §8)
            monitored = self.sheet["components"].get(leaf, {}).get("ports", {}).get(port, {}).get("monitor")
            limit = (
                5.0 if monitored else max(5.0 / self.rates[leaf], 0.1) if self.rates.get(leaf) else None
            )
            if limit is not None and now - heard > limit:
                stale.append(name)
        level, code = ("warn", "InputStale") if stale else ("ok", "")
        system = self.sheet["system"]
        self.news.append(
            (
                None,
                DiagnosticRecord(
                    header=Header(stamp=stamp),
                    path=system,
                    level=level,
                    code=code,
                    message=f"stale: {', '.join(stale)}" if stale else "",
                    mode="operational",
                    stale_inputs=tuple(stale),
                ),
            )
        )
        names = [f"refused_writes.{name}" for name, port in self.ports.items() if port["dir"] == "in"]
        values = [float(self.refused[name.split(".", 1)[1]]) for name in names] + [float(len(self._clients()))]
        self.news.append(
            (None, Metrics(header=Header(stamp=stamp), path=system, names=(*names, "clients"), values=values))
        )
        self._drain_wake()


def serve(run) -> Server:
    """The inproc deployment's attach socket (CONTRACT §9.1): its exposed ports, and every component's monitor streams
    for `lk top` (Out(monitor=True): a domain's log, health and metrics, whatever it names them, CONTRACT §15 A75; A30:
    log lines reach attach). Producers hand values over in their own sinks; the socket thread does the rest."""
    plan = run.plan
    server = Server(plan.datasheet, run.inputs, clock=lambda: run.epoch0 + time.monotonic() - run.mono0)
    server.lifecycle = getattr(run, "lifecycle", None)  # A88: `lk lifecycle` reaches deployment.lifecycle here
    for name, ref in plan.graph.exposed_out.items():
        run.subscribe(ref.owner, ref.name, lambda value, sent, name=name: server.publish(name, value))
    for leaf in plan.graph.leaves:
        for port, spec in type(leaf)._lk_ports.items():
            if spec.output and getattr(spec, "monitor", False):
                run.subscribe(leaf, port, lambda value, sent: server.facility(value))
    return server


# ---------------------------------------------------------------- the client's side: lk.attach


def attach(address: str, lease_s: float = 0.25) -> Component:
    """A component mirroring a running deployment's exposed ports, reached at `address` (CONTRACT §4.5): an exposed
    In becomes an In you wire into, an exposed Out an Out you subscribe from. Place it in an hz group."""
    parse_address(address)
    if not lease_s > 0:
        raise ValueError(f"attach(lease_s={lease_s!r}): a lease is a time in seconds, > 0")
    _, sheet, connection = request(address)
    connection.close()
    ports = {}
    for name, port in exposed_ports(sheet).items():
        ports[name] = In(port["type"]) if port["dir"] == "in" else Out(port["type"])  # latest: the proxy samples
        # WHY optional: a reader (lk top, an observer) attaches without writing; an input nobody wires is never
        # sent, so it needs no writer (the core's unbound check honours it: docs/friction/contract-006.md)
        ports[name].optional = port["dir"] == "in"
    cls = type(sheet["system"], (_Attached,), {**ports, "__module__": __name__, "_lk_impl": "like_keras:attach",
                                               "_lk_mirrored": tuple(ports)})
    return cls(address=address, lease_s=lease_s)


class Writer:
    """Writes values into a running deployment's exposed Ins over its attach socket, and nothing else: no SUB, and no
    heartbeat, so its lease lasts `lease_s` past its last write and the input is then retracted (a live viewer's
    client publish, A86: the input is held while a client keeps publishing, and released once it stops). A refused
    write (another writer holds the lease) is kept in `refusals`. Reconnects on its next write if the socket closed."""

    def __init__(self, address: str, lease_s: float = 1.0, name: str = "writer") -> None:
        self.address, self.lease_s, self.name = address, lease_s, name
        self.refusals: collections.deque = collections.deque(maxlen=16)
        self.connection: socket.socket | None = None
        self.names: list[str] = []
        self._lock = threading.Lock()

    def _connect(self) -> socket.socket:
        _, sheet, connection = request(self.address)
        self.names = list(sheet["exposed"])
        connection.sendall(frame(HELLO, json.dumps({"client": self.name, "lease_s": self.lease_s}).encode()))
        connection.settimeout(None)
        threading.Thread(target=self._read, args=(connection,), name=f"lk-attach-writer-{self.name}", daemon=True).start()
        return connection

    def _read(self, connection: socket.socket) -> None:
        buffer = bytearray()
        try:
            while chunk := connection.recv(65536):
                buffer += chunk
                self.refusals.extend(json.loads(payload) for kind, payload in frames(buffer) if kind == REFUSED)
        except OSError:
            pass

    def write(self, name: str, value) -> None:
        from like_keras import codec

        with self._lock:
            for attempt in (0, 1):
                try:
                    if self.connection is None:
                        self.connection = self._connect()
                    self.connection.sendall(frame(WRITE, struct.pack("<H", self.names.index(name)) + codec.lkf(value)))
                    return
                except OSError:
                    self.close()
                    if attempt:
                        raise

    def close(self) -> None:
        connection, self.connection = self.connection, None
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            connection.close()


class _Attached(Component):
    """The proxy: each step sends what is new on its inputs and returns what arrived on its outputs. WHY only the
    mirrored ports (`_lk_mirrored`, CONTRACT §15 A75): a domain may subclass the proxy to add ports of its own (a health
    port fed from its log), and those are never the remote's."""

    _lk_mirrored: tuple[str, ...] = ()

    @dataclasses.dataclass(frozen=True)
    class Params:
        address: str
        lease_s: float = 0.25

    def activate(self) -> None:
        mirrored = type(self)._lk_mirrored
        self._link = _Link(self.params.address, self.params.lease_s, path(self),
                           tuple(name for name in type(self)._lk_outs if name in mirrored))
        self._drops = 0

    def forward(self, **inputs: Any):
        link = self._link
        if link.drops > self._drops:
            self._drops = link.drops
            self.log.warning("reconnected to %s (the deployment dropped this slow reader)", self.params.address)
        mirrored = type(self)._lk_mirrored
        for name, value in inputs.items():
            if value is not None and value is not link.sent.get(name) and name in mirrored:
                link.write(name, value)
        if link.refusals:
            refusal = link.refusals.popleft()
            message = f"write refused: the lease is held by {refusal.get('holder')} ({refusal.get('reason')})"
            # CONTRACT §4.5: the log line names the holder; a domain hears it in its log_record hook (§15 A75)
            self.log.error(message)
        outs = type(self)._lk_outs
        news = [link.take(name) if name in mirrored else None for name in outs]
        return news[0] if len(news) == 1 else tuple(news) if news else None

    def deactivate(self) -> None:
        self._link.close()

    def _lk_params(self) -> dict[str, Any]:
        return {"address": self.params.address, "lease_s": self.params.lease_s}


class Proxy(_Attached):
    """An attach proxy whose ports are declared in code, as any component's (CONTRACT §15 A70), so a transport can
    rebuild it by module:qualname in a process of its own, on the computer whose running deployment it reaches:

        class CoreLink(Proxy):                                   # the always-on core's exposed ports
            state = lk.Out(ServoState)
            jtc = lk.In(JointTrajectory, optional=True)

        deployment.place(cell.core_link, computer="cell-3lf70284", process="core-link", hz=100)

    `lk.attach(address)` builds its class from the running deployment's datasheet, in the launcher, which a socket on
    another computer cannot answer. Each declared port must be one that deployment exposes, in the same direction and
    type (refused in activate otherwise). activate() waits up to WAIT_S for the socket, so a launch may race an
    always-on core that is (re)starting. WHY (Zach, 2026-12-04): the core is always running on the box, outside any
    launched dataflow, and the brain attaches to it; only the brain is launched and moved."""

    WAIT_S = 20.0

    def activate(self) -> None:
        deadline = time.monotonic() + self.WAIT_S
        while True:
            try:
                super().activate()
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.2)
        exposed, problems = exposed_ports(self._link.sheet), []
        # WHY a plain join, not a quote nested in an f-string: like_keras supports Python 3.11 (PEP 701 is 3.12+)
        offered = ", ".join(f"{key} ({port['dir']})" for key, port in exposed.items()) or "nothing"
        for name in [*type(self)._lk_outs, *self._lk_input_names()]:
            port = exposed.get(name)
            want = "out" if name in type(self)._lk_outs else "in"
            if port is None or port["dir"] != want:
                problems.append(f"{name} ({want}): the deployment at {self.params.address} exposes {offered}")
        if problems:
            self._link.close()
            raise RuntimeError(f"{type(self).__name__} declares ports its deployment does not expose: "
                               + "; ".join(problems))


class _Link:
    """The proxy's connection: one I/O thread reading DATA and REFUSED, sending WRITEs and the lease heartbeat.
    WHY it reconnects: the deployment drops a client that reads too slowly (and may restart); the proxy comes back
    and subscribes again instead of going silent (the IP-camera idea)."""

    def __init__(self, address: str, lease_s: float, name: str, outs: tuple[str, ...]) -> None:
        self.address, self.name, self.outs, self.lease_s = address, name, outs, lease_s
        self.connection = self._connect()
        self.names, self.ports = list(self.sheet["exposed"]), exposed_ports(self.sheet)
        self.latest: dict[str, Any] = {}
        self.sent: dict[str, Any] = {}
        self.pending: collections.deque = collections.deque()
        self.refusals: collections.deque = collections.deque(maxlen=16)
        self.writing, self.closed, self.last_sent, self.drops = False, False, 0.0, 0
        # WHY these two (like_keras.arm.AttachedBackend): a blocking reader waits on `arrived` (set on every DATA, REFUSED
        # and loss) instead of polling, and `lost` counts connections that ended, so it raises instead of reading stale
        self.arrived, self.lost = threading.Event(), 0
        self.undecodable: dict[str, str] = {}  # port -> why its values could not be decoded (a sender's older message)
        self.wake_read, self.wake_write = socket.socketpair()
        self.first = threading.Event()  # every subscribed Out has its cached latest value
        self.thread = threading.Thread(target=self._loop, name=f"lk-attach-{name}", daemon=True)
        self.thread.start()
        # WHY wait (activate may block): the first steps then see the deployment's state, so an attached planner
        # does not skip its first target (T5: a restarted planner commands again within 1 s)
        self.first.wait(0.5 if outs else 0.0)

    def _connect(self) -> socket.socket:
        _, self.sheet, connection = request(self.address)
        connection.sendall(
            frame(HELLO, json.dumps({"client": self.name, "lease_s": self.lease_s}).encode())
            + frame(SUB, json.dumps(list(self.outs)).encode())
        )
        connection.settimeout(None)
        return connection

    def write(self, name: str, value) -> None:
        self.sent[name] = value
        self.pending.append((name, value))
        self.wake_write.send(b"!")

    def take(self, name: str):
        return self.latest.pop(name, None)

    def close(self) -> None:
        self.closed = True
        self.wake_write.send(b"!")
        self.thread.join(timeout=5)
        self.connection.close()
        self.wake_read.close()
        self.wake_write.close()

    def _loop(self) -> None:
        while not self.closed:
            try:
                self._serve()
            except OSError:
                pass
            self.connection.close()
            if not self.closed:
                self.lost += 1
                self.arrived.set()
            while not self.closed:  # dropped or restarted: subscribe again
                try:
                    self.connection = self._connect()
                    self.drops += 1
                    break
                except OSError:
                    time.sleep(0.2)

    def _serve(self) -> None:
        from like_keras import codec
        from like_keras.component import message_type

        buffer = bytearray()
        selector = selectors.DefaultSelector()
        selector.register(self.connection, selectors.EVENT_READ, "socket")
        selector.register(self.wake_read, selectors.EVENT_READ, "wake")
        heartbeat = self.lease_s / 3
        try:
            while not self.closed:
                for key, _ in selector.select(heartbeat):
                    if key.data == "wake":
                        self.wake_read.recv(4096)
                        continue
                    chunk = self.connection.recv(1 << 20)
                    if not chunk:
                        return
                    buffer += chunk
                    for kind, payload in frames(buffer):
                        if kind == DATA:
                            (index,) = struct.unpack_from("<H", payload)
                            name = self.names[index]
                            try:
                                self.latest[name] = codec.decode(payload[2:], message_type(self.ports[name]["type"]))
                            except (ValueError, TypeError, LookupError) as error:
                                # WHY skip, not die (2026-12-11, RobotDx's Open in Rerun on the real fdcanusb): a deployment
                                # started before its robot_msgs changed sends values this reader's types refuse (a renamed
                                # config, a reshaped CameraInfo.k); raising here ended the I/O thread and every other port
                                # went silent for good. The port is said once in `undecodable` and the rest keep flowing.
                                if name not in self.undecodable:
                                    self.undecodable[name] = f"{type(error).__name__}: {error}"
                                continue
                            if not self.first.is_set() and all(out in self.latest or out in self.undecodable for out in self.outs):
                                self.first.set()
                        elif kind == REFUSED:
                            self.refusals.append(json.loads(payload))
                        self.arrived.set()
                out = b""
                while self.pending:
                    name, value = self.pending.popleft()
                    out += frame(WRITE, struct.pack("<H", self.names.index(name)) + codec.lkf(value))
                    self.writing = True
                if not out and self.writing and time.monotonic() - self.last_sent >= heartbeat:
                    out = frame(LEASE)
                if out:
                    self.connection.sendall(out)
                    self.last_sent = time.monotonic()
        finally:
            selector.close()
