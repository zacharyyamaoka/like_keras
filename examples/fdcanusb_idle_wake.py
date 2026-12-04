# VENDORED from bam_ws src/core/mdp/agent/actuators/moteus_servo/src/moteus_servo/fdcanusb_idle_wake.py @ 9f828bc60.
# Fix it there and re-copy; never patch this copy (stdlib only, so it vendors cleanly).
"""Wake an idle fdcanusb with ``can status`` before the next frame, so the reply is not dropped.

WHY (2026-12-04, fdcanusb firmware 0.1-20261006 on all five adapters; full write-up in
tools/fdcanusb/UPSTREAM_ISSUE_DRAFT.md and tools/fdcanusb/README.md): after the host has written
nothing to the adapter for more than ~1 s, it answers the next ``can send`` with ``OK`` but DROPS
the board's ``rcv`` reply. fw/can_manager.cc:352 gates received frames on CDC activity within
``kActivityTimeoutUs`` = 1 s, and that timestamp is refreshed only on an IN completion. On
272813EF the first query after 2 s quiet answered 0/5 plain and 5/5 after a ``can status`` and its
answer (~2 ms, nothing on the CAN bus); back to back 40/40. Zach: "assume this is standard
behaviour and update our code accordingly".

So every FdcanusbDevice behind ``frame_budget.guard_transport`` gets this, at the device's own
entry points (``transaction`` / ``send_frame``: the object that writes the frames) and under its
``_command_lock``: if the last host write on its serial stream was more than ``IDLE_WAKE_S`` ago,
or there was none since it opened, write ``can status``, wait up to ``WAKE_WAIT_S`` for its
one-line answer, then let the real frame go. The answer (``lec=...``, or ``ERR not in BusOn`` with
the bus off; never an OK) is swallowed here, so moteus never takes it for a frame, a protocol error
or a waiter's ERR.

pi3hat / socketcan / python-can devices are untouched; a multi-device Transport gets one wake
state per fdcanusb, so only the idle adapter is woken. ``BAM_FDCANUSB_IDLE_WAKE=off`` disables it
(the same switch bam_rack_twin's line window reads). Stdlib only: moteus is never imported here.
"""

from __future__ import annotations

import asyncio
import os
import time
import types
from collections import deque
from typing import Any

IDLE_WAKE_ENV = "BAM_FDCANUSB_IDLE_WAKE"
# WHY 0.9 s: the firmware's kActivityTimeoutUs is 1 s; 0.9 s quiet still answered on the bench
IDLE_WAKE_S = 0.9
WAKE_WAIT_S = 0.05  # the status line comes back in ~2 ms; a dead adapter costs this once per pause
STALE_ANSWER_S = 1.0  # an unanswered wake older than this no longer claims a status / ERR line
# adapter-only: no CAN frame; answered by ONE status line and no OK (fw Command_Status)
WAKE_LINE = b"can status\n"
MARKER = "_bam_fdcanusb_idle_wake"
_HOOKS = (
    "_serial",
    "_command_lock",
    "transaction",
    "send_frame",
    "_ensure_reader_started",
    "_handle_other_response",
    "_handle_err_response",
)


def idle_wake_enabled(environ=None) -> bool:
    """On unless ``BAM_FDCANUSB_IDLE_WAKE`` is off / 0 / false / no."""

    value = (os.environ if environ is None else environ).get(IDLE_WAKE_ENV, "on")
    return value.strip().lower() not in ("off", "0", "false", "no")


class WakeState:
    """One fdcanusb's host-write clock and its wakes in flight."""

    def __init__(self) -> None:
        self.last_host_write_s: float | None = None
        self.pending: deque[tuple[float, asyncio.Future]] = deque()
        self.wakes = 0
        self.answered = 0
        self.unanswered = 0

    def claim(self) -> bool:
        """The arriving line answers the oldest live wake (the adapter answers lines in order)."""

        now = time.monotonic()
        while self.pending and now - self.pending[0][0] > STALE_ANSWER_S:
            self.pending.popleft()
        if not self.pending:
            return False
        _, future = self.pending.popleft()
        if not future.done():
            future.set_result(None)
        self.answered += 1
        return True


def is_fdcanusb_device(node: Any) -> bool:
    """``isinstance(node, moteus.fdcanusb_device.FdcanusbDevice)`` by module and name: moteus is
    optional here, and the frame-budget lint forbids naming moteus transport makers as values."""

    return any(
        cls.__module__ == "moteus.fdcanusb_device" and cls.__qualname__ == "FdcanusbDevice"
        for cls in type(node).__mro__
    )


def fdcanusb_devices(root: Any):
    """Every FdcanusbDevice reachable from ``root`` through guards, wrappers and multi-device
    transports (``_transport``, ``_resolved``, ``_devices``)."""

    seen, stack = set(), [root]
    while stack:
        node = stack.pop()
        if node is None or id(node) in seen:
            continue
        seen.add(id(node))
        if is_fdcanusb_device(node):
            yield node
            continue
        try:
            members = vars(node)
        except TypeError:
            continue
        for name in ("_transport", "_resolved", "_devices"):
            child = members.get(name)
            if isinstance(child, (list, tuple)):
                stack.extend(child)
            elif child is not None:
                stack.append(child)


def _is_status_line(line: Any) -> bool:
    try:
        return bytes(line).lstrip().startswith(b"lec=")
    except Exception:  # noqa: BLE001
        return False


async def _wake_if_idle(device: Any, state: WakeState) -> None:
    last = state.last_host_write_s
    if last is not None and time.monotonic() - last <= IDLE_WAKE_S:
        return
    await device._ensure_reader_started()  # the answer is read by moteus's own reader task
    future = asyncio.get_running_loop().create_future()
    state.pending.append((time.monotonic(), future))
    state.wakes += 1
    device._serial.write(WAKE_LINE)
    await device._serial.drain()
    try:
        await asyncio.wait_for(asyncio.shield(future), WAKE_WAIT_S)
    except (asyncio.TimeoutError, TimeoutError):
        # it stays pending (up to STALE_ANSWER_S), so a late answer is still swallowed
        state.unanswered += 1


def install_idle_wake(transport: Any) -> int:
    """Give every fdcanusb under ``transport`` the idle wake (idempotent); returns how many devices
    have it. 0 when switched off or when there is no fdcanusb (pi3hat, socketcan, a stand-in)."""

    if not idle_wake_enabled():
        return 0
    count = 0
    for device in fdcanusb_devices(transport):
        if getattr(device, MARKER, None) is None:
            missing = [name for name in _HOOKS if not hasattr(device, name)]
            if missing:
                raise RuntimeError(
                    f"fdcanusb idle wake: moteus FdcanusbDevice has no {missing}; "
                    "moteus changed under fdcanusb_idle_wake.py"
                )
            _install(device)
        count += 1
    return count


def _install(device: Any) -> None:
    state = WakeState()
    setattr(device, MARKER, state)
    link = device._serial
    write = link.write

    # every host write on this stream (moteus's lines, a line window's nudge, ours) resets the clock
    def stamped_write(data):
        state.last_host_write_s = time.monotonic()
        return write(data)

    link.write = stamped_write

    transaction, send_frame = device.transaction, device.send_frame
    other, err = device._handle_other_response, device._handle_err_response

    async def woken_transaction(self, requests, **kwargs):
        async with self._command_lock:
            await _wake_if_idle(self, state)
        return await transaction(requests, **kwargs)

    async def woken_send_frame(self, frame):
        async with self._command_lock:
            await _wake_if_idle(self, state)
        return await send_frame(frame)

    async def handle_other(self, line):
        if _is_status_line(line) and state.claim():
            return None
        return await other(line)

    async def handle_err(self, line):
        # ``ERR not in BusOn`` (bus off): the wake's answer, in order, before any waiter's line
        if state.claim():
            return None
        return await err(line)

    device.transaction = types.MethodType(woken_transaction, device)
    device.send_frame = types.MethodType(woken_send_frame, device)
    device._handle_other_response = types.MethodType(handle_other, device)
    device._handle_err_response = types.MethodType(handle_err, device)


def wake_state(transport: Any) -> list[WakeState]:
    """The wake state of each fdcanusb under ``transport`` (for tests and reports)."""

    return [
        getattr(device, MARKER)
        for device in fdcanusb_devices(transport)
        if getattr(device, MARKER, None) is not None
    ]
