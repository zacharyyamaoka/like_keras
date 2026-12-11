"""Name ownership (CONTRACT §15 A77): one running deployment per name, held by a lock for the process's life, served on
`<name>.sock`, handed over on request, and taken back from a waiting place in line. The D-Bus well-known-name model.

    held = names.Name.take("usb:0483:5740:272813EF")          # NameTaken if another process holds it
    names.own("usb:0483:5740:272813EF", build)                 # take, build, serve; hand over when replaced; queue
    names.own("usb:0483:5740:272813EF", build, replace=True)   # a deliberate launch: the old owner lets go first

Holding a name is an `flock` on `$XDG_RUNTIME_DIR/like_keras/<name>.lock` for as long as the process lives (the kernel
drops it on death, so no stale state outlives its owner) plus serving `<name>.sock`. A name is any word of
[A-Za-z0-9_.:@-], so a caller's identifiers with `:` fit with no escaping; like_keras gives them no meaning.

Replace (≈ D-Bus REPLACE_EXISTING, ICCCM `--replace`): the newcomer sends CONTROL {"replace": true, "by": ...} on the
name's socket. The owner drops every write lease (a writer reads REFUSED "replaced", not silence), stops its deployment
(each component's deactivate runs), releases the name, and then waits in line (the D-Bus owner queue) to take it back
once the newcomer leaves; with queue=False it returns EXIT_REPLACED instead. The newcomer waits for the lock, so it
never touches the name's resources before the old owner has closed them. Clients reconnect to the same name and take
their leases again by writing; a lease never transfers. Only an owner started through `own` hands over: a plain
`Deployment.start()` takes its system's name with the same lock but refuses replacement (D-Bus's default, no
ALLOW_REPLACEMENT), because nothing could rebuild it afterwards.

WHY a lock rather than "connect, and unlink the socket if it is dead": two starters that both saw a dead socket both
unlinked and bound, and one of them served into a deleted file. With the lock, whoever holds it may unlink, nobody else.
WHY here (robot_drivers PEP 0006): every deployment needs one owner per name, device or not; which names exist and what
they mean is the caller's (robot_drivers names a USB device by its key), so this module knows no domain.
"""

from __future__ import annotations

import errno
import fcntl
import json
import os
import re
import socket
import threading
import time
from typing import Any, Callable

EXIT_REPLACED = 10  # `own(queue=False)` returns this once another owner took the name; a unit counts it as clean
WORD = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.:@-]*\Z")
POLL_S = 0.02

_held: dict[str, "Name"] = {}  # lock path -> the Name this process holds (the attach Server finds its own here)
_held_lock = threading.Lock()


class NameTaken(RuntimeError):
    """The name is held by another process: `holder` is what it wrote in the lock ({"pid": ..., "by": ...}) or None."""

    def __init__(self, name: str, holder: dict | None, why: str = "") -> None:
        self.name, self.holder = name, holder
        who = f"pid {holder.get('pid')} ({holder.get('by') or '?'})" if holder else "another process"
        super().__init__(f"name {name!r} is held by {who}{': ' + why if why else ''}")


def directory() -> str:
    """Where every name's socket and lock live (the attach socket's directory, CONTRACT §9.3)."""
    return os.path.join(os.environ.get("XDG_RUNTIME_DIR") or "/tmp", "like_keras")


def check(name: str) -> str:
    if not isinstance(name, str) or not WORD.match(name):
        raise ValueError(f"name {name!r}: use [A-Za-z0-9_.:@-], starting with a letter, digit or _")
    return name


def socket_of(name: str) -> str:
    return os.path.join(directory(), f"{check(name)}.sock")


def address(name: str) -> str:
    """The attach address of whoever holds `name`."""
    return f"unix:{socket_of(name)}"


def lock_of(socket_path: str) -> str:
    """The lock beside a socket: `<name>.sock` -> `<name>.lock`."""
    base = socket_path[: -len(".sock")] if socket_path.endswith(".sock") else socket_path
    return base + ".lock"


def holder(name: str | None = None, *, lock_path: str | None = None) -> dict | None:
    """Who holds the name now, read only: {"pid", "by", ...} from the kernel's lock table and the lock file, or None.
    WHY /proc/locks and not a trial flock: a trial would hold the name for an instant and make a real starter fail."""
    path = lock_path or lock_of(socket_of(name))
    try:
        stat = os.stat(path)
    except FileNotFoundError:
        return None
    pid = _lock_pid(stat)
    if pid is None:
        return None
    try:
        with open(path) as file:
            written = json.loads(file.read() or "{}")
    except (OSError, ValueError):
        written = {}
    return {**written, "pid": pid}


def _lock_pid(stat: os.stat_result) -> int | None:
    want = f"{os.major(stat.st_dev):02x}:{os.minor(stat.st_dev):02x}:{stat.st_ino}"
    try:
        with open("/proc/locks") as table:
            for line in table:
                fields = line.split()
                if "->" in fields or len(fields) < 6 or fields[1] != "FLOCK":
                    continue  # a blocked waiter, or a POSIX lock: not a holder of ours
                if fields[5] == want:
                    return int(fields[4])
    except OSError:
        pass
    return None


class Name:
    """A name this process holds: the open, flocked lock file. `release()` (or process death) lets it go."""

    def __init__(self, name: str, lock_path: str, fd: int) -> None:
        self.name, self.lock_path, self.fd = name, lock_path, fd
        self.on_replace: Callable[[dict], None] | None = None  # set by `own`; None: replacement is refused
        self.serving = False  # an attach Server of this process serves it now
        with _held_lock:
            _held[lock_path] = self

    @classmethod
    def take(cls, name: str, *, replace: bool = False, timeout_s: float = 10.0, by: str = "") -> Name:
        """Hold `name` now, or raise NameTaken. With replace, ask its owner to let go and wait up to timeout_s for it."""
        return cls._take(check(name), lock_of(socket_of(name)), replace=replace, timeout_s=timeout_s, by=by)

    @classmethod
    def _take(cls, name: str, lock_path: str, *, replace: bool = False, timeout_s: float = 10.0, by: str = "") -> Name:
        os.makedirs(os.path.dirname(lock_path), exist_ok=True)
        fd = os.open(lock_path, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
        try:
            if _try_lock(fd):
                return cls._held_now(name, lock_path, fd, by)
            if not replace:
                raise NameTaken(name, holder(lock_path=lock_path))
            deadline = time.monotonic() + timeout_s
            asked = None
            while time.monotonic() < deadline:
                if _try_lock(fd):
                    return cls._held_now(name, lock_path, fd, by)
                if asked is None:  # the owner may still be starting: its socket answers once it serves
                    asked = _ask_replace(lock_path[: -len(".lock")] + ".sock", by)
                    if asked is not None and asked.get("refused"):
                        raise NameTaken(name, holder(lock_path=lock_path), asked["refused"])
                time.sleep(POLL_S)
            raise NameTaken(name, holder(lock_path=lock_path), f"it did not let go within {timeout_s:g} s")
        except BaseException:
            os.close(fd)
            raise

    @classmethod
    def _held_now(cls, name: str, lock_path: str, fd: int, by: str) -> Name:
        os.ftruncate(fd, 0)
        os.pwrite(fd, json.dumps({"pid": os.getpid(), "by": by, "since": time.time()}).encode(), 0)
        socket_path = lock_path[: -len(".lock")] + ".sock"
        try:  # WHY safe now: whoever served it is gone (the kernel dropped its lock), and only the holder unlinks
            os.unlink(socket_path)
        except FileNotFoundError:
            pass
        return cls(name, lock_path, fd)

    @classmethod
    def wait_turn(cls, name: str, *, after: int | None = None, stop: threading.Event | None = None,
                  handed_s: float = 10.0, by: str = "") -> Name | None:
        """Wait in line for `name`: first until a process other than `after` holds it (the one it was handed to; at
        most handed_s, in case it never came), then until it is free. None if `stop` is set meanwhile."""
        lock_path = lock_of(socket_of(name))
        deadline = time.monotonic() + handed_s
        while after is not None and time.monotonic() < deadline:
            if stop is not None and stop.is_set():
                return None
            now = holder(lock_path=lock_path)
            if now is not None and now["pid"] != after:
                break
            time.sleep(POLL_S)
        fd = os.open(lock_path, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
        while not _try_lock(fd):
            if stop is not None and stop.is_set():
                os.close(fd)
                return None
            time.sleep(POLL_S * 5)
        return cls._held_now(name, lock_path, fd, by)

    def release(self) -> None:
        with _held_lock:
            if _held.get(self.lock_path) is self:
                del _held[self.lock_path]
        if self.fd >= 0:
            os.close(self.fd)  # closing the only descriptor drops the flock; the lock file stays (deleting it races)
            self.fd = -1


def held_for(socket_path: str) -> Name | None:
    """The Name this process holds for an attach socket, if any (the attach Server serves under it)."""
    with _held_lock:
        return _held.get(lock_of(socket_path))


def take_for_socket(socket_path: str, system: str) -> tuple[Name, bool]:
    """The attach Server's lock: the one this process already holds for the socket (from `own`/`take`), or a new one
    taken now (refused, naming the system, if another process holds it). Returns (name, taken here)."""
    held = held_for(socket_path)
    if held is not None and held.serving:  # this process already serves it (a second deployment of one system)
        raise RuntimeError(f"{socket_path} is served by another running deployment named {system!r} (this process)")
    if held is not None:
        held.serving = True
        return held, False
    name = os.path.basename(socket_path)[: -len(".sock")] if socket_path.endswith(".sock") else system
    try:
        held = Name._take(name, lock_of(socket_path), by=f"deployment {system}")
        held.serving = True
        return held, True
    except NameTaken as taken:
        raise RuntimeError(f"{socket_path} is served by another running deployment named {system!r} "
                           f"({taken.holder and 'pid ' + str(taken.holder.get('pid'))})") from None


def _try_lock(fd: int) -> bool:
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except OSError as error:
        if error.errno in (errno.EWOULDBLOCK, errno.EAGAIN):
            return False
        raise


def _ask_replace(socket_path: str, by: str) -> dict | None:
    """Send CONTROL replace to the owner's socket: its reply ({"replacing": ...} or {"refused": reason}), or None when
    the socket does not answer (yet)."""
    from like_keras.attach import CONTROL, HELLO, REFUSED, frame, frames

    try:
        connection = socket.socket(socket.AF_UNIX)
        connection.settimeout(2.0)
        connection.connect(socket_path)
    except OSError:
        return None
    try:
        request = {"replace": True, "by": by or f"pid {os.getpid()}", "pid": os.getpid()}
        connection.sendall(frame(HELLO, json.dumps({"client": f"replacing pid {os.getpid()}"}).encode())
                           + frame(CONTROL, json.dumps(request).encode()))
        buffer = bytearray()
        while True:
            chunk = connection.recv(65536)
            if not chunk:
                return {"replacing": True}  # it closed on us: it is letting go
            buffer += chunk
            for kind, payload in frames(buffer):
                if kind == CONTROL:
                    return json.loads(payload)
                if kind == REFUSED:
                    return {"refused": json.loads(payload).get("reason", "refused")}
    except OSError:
        return {"replacing": True}
    finally:
        connection.close()


def serve_as(deployment: Any, name: str) -> Any:
    """Serve `deployment`'s attach socket under `name` instead of its system's name (call before start())."""
    deployment.__dict__["_lk_name"] = check(name)
    return deployment


def own(name: str, build: Callable[[], Any], *, replace: bool = False, queue: bool = True,
        ready: Callable[[str], None] | None = None, stop: threading.Event | None = None,
        timeout_s: float = 10.0, by: str = "") -> int:
    """Hold `name` and serve the Deployment `build()` returns under it until `stop` is set (returns 0) or a signal ends
    the process (the deployment stops first, CONTRACT §5.7). Raises NameTaken when another process holds the name and
    replace is False. When another owner replaces this one: the deployment stops and the name is released; then with
    queue the call waits in line and builds a fresh deployment once the name is free again, else it returns
    EXIT_REPLACED. `ready(address)` runs each time the name is served (a service manager's readiness, say)."""
    stop = stop or threading.Event()
    held = Name.take(name, replace=replace, timeout_s=timeout_s, by=by)
    while True:
        replaced: dict = {}
        asked = threading.Event()

        def on_replace(request: dict, replaced: dict = replaced, asked: threading.Event = asked) -> None:
            replaced.update(request)
            asked.set()

        held.on_replace = on_replace
        deployment = serve_as(build(), name)
        try:
            deployment.start()
            if ready is not None:
                ready(address(name))
            while not (stop.is_set() or asked.is_set()):
                time.sleep(0.05)  # WHY short sleeps, not Event.wait: a signal handler must run on this thread
        finally:
            deployment.stop()
            held.release()
        if stop.is_set() and not asked.is_set():
            return 0
        if not queue:
            return EXIT_REPLACED
        held = Name.wait_turn(name, after=os.getpid(), stop=stop, by=by)
        if held is None:
            return 0


def replace_request(payload: bytes) -> dict:
    """The CONTROL payload the attach Server reads (empty is no request)."""
    request = json.loads(payload or b"{}")
    if not isinstance(request, dict):
        raise ValueError("CONTROL carries a JSON object")
    return request


__all__ = ["EXIT_REPLACED", "Name", "NameTaken", "address", "check", "directory", "holder", "own", "serve_as",
           "socket_of"]
