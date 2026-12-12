"""Name ownership (CONTRACT §15 A77, A79): one running deployment per name, held by a lock for the process's life and
served on `<name>.sock`.

    held = names.Name.take("usb:0483:5740:272813EF")          # NameTaken if another process holds it
    names.own("usb:0483:5740:272813EF", build)                 # take, build, serve until stopped (NameTaken if held)

Holding a name is an `flock` on `$XDG_RUNTIME_DIR/like_keras/<name>.lock` for as long as the process lives (the kernel
drops it on death, so no stale state outlives its owner) plus serving `<name>.sock`. A name is any word of
[A-Za-z0-9_.:@-], so a caller's identifiers with `:` fit with no escaping; like_keras gives them no meaning.

No hand-over (A79, 2026-12-11, v1): a name is never transferred. A second starter is refused while the name is held;
to take it, stop the running deployment first (`lk stop NAME`, like_keras.lifecycle). WHY (Zach): "This transfer of
ownership feels very fragile... So like in v1 we don't have any transfer of ownership." The A77 replace request, the
owner queue and EXIT_REPLACED are gone; CONTROL is refused again, as in v0.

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
import threading
import time
from typing import Any, Callable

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
        self.serving = False  # an attach Server of this process serves it now
        with _held_lock:
            _held[lock_path] = self

    @classmethod
    def take(cls, name: str, *, by: str = "") -> Name:
        """Hold `name` now, or raise NameTaken (A79: never a hand-over; stop the holder first)."""
        return cls._take(check(name), lock_of(socket_of(name)), by=by)

    @classmethod
    def _take(cls, name: str, lock_path: str, *, by: str = "") -> Name:
        os.makedirs(os.path.dirname(lock_path), exist_ok=True)
        fd = os.open(lock_path, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
        try:
            if _try_lock(fd):
                return cls._held_now(name, lock_path, fd, by)
            raise NameTaken(name, holder(lock_path=lock_path), "stop it first (lk stop)")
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


def serve_as(deployment: Any, name: str) -> Any:
    """Serve `deployment`'s attach socket under `name` instead of its system's name (call before start())."""
    deployment.__dict__["_lk_name"] = check(name)
    return deployment


def own(name: str, build: Callable[[], Any], *, ready: Callable[[str], None] | None = None,
        stop: threading.Event | None = None, by: str = "") -> int:
    """Hold `name` and serve the Deployment `build()` returns under it until `stop` is set (returns 0) or a signal ends
    the process (the deployment stops first, CONTRACT §5.7). Raises NameTaken when another process holds the name (A79:
    no replace, no queue). `ready(address)` runs once the name is served (a service manager's readiness, say)."""
    stop = stop or threading.Event()
    held = Name.take(name, by=by)
    try:
        deployment = serve_as(build(), name)
        try:
            deployment.start()
            if ready is not None:
                ready(address(name))
            while not stop.is_set():
                time.sleep(0.05)  # WHY short sleeps, not Event.wait: a signal handler must run on this thread
        finally:
            deployment.stop()
    finally:
        held.release()
    return 0


__all__ = ["Name", "NameTaken", "address", "check", "directory", "holder", "own", "serve_as",
           "socket_of"]
