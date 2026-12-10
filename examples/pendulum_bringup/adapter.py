"""``PartComponentBackend``: a like_keras part component serving robot_msgs' ``HardwareInterface``.

    part = MoteusServoPart("hinge", config, model=model)          # any robot_models servo part (here: the firmware twin)
    hw = HardwareInterface(TABLE, backend=PartComponentBackend(part, key="can#11"))
    state = hw.read()                                             # what the part component's `read` port sent
    hw.write(command, defines)                                    # into its `command` port; one cycle

So the skills and controllers that talk to a HardwareInterface (robot_skills' homing sequence via run_sequence,
robot_controllers' hold rung) run unchanged on Milestone 1's path: part -> ``like_keras.part.part_component`` (ports
frozen at like_keras a96fb59) -> a Deployment. Sim -> real stays one switch: the part's backend.

How a cycle runs. The Deployment places a small host component and the part component on ONE thread at the part's rate,
host first: each step the host takes the command ``write()`` handed it and sends it on its ``command`` Out, the part
component applies it and reads the part once, and the next step's host gets that read on its lagged ``state`` In and
hands it back to ``write()``. So one ``write()`` is one step: one command and one read of the part, one transaction.

WHY a lost reply costs one period and is never waited on (Pendulum Milestone 1, 2026-12-10: CAN 11 loses about one reply
in 670): a loop that waits or retries on silence stalls the whole cycle and lets the board's watchdog expire. When the
part's read fails (the part component sends no ``read`` that step), the host counts it in ``lost_replies`` and ``write()``
returns at once; ``read()`` keeps returning the last state that did arrive.

WHY defines live here: a ``ServoCommand`` has no define, and a robot_models servo part has no define verb (its utilities
are check_comms, reset, identify), so the adapter shifts the encoder the way a board's "set output position" and sim2real's
MuJoCo backend do: the current reading becomes the defined value, every command points into the same frame.

Kept under this example for now (Milestone 2): it is generic over any servo part and would belong in like_keras.part or
robot_models' adapters once its seam is decided.
"""

from __future__ import annotations

import math
import queue
import threading
import time
from collections.abc import Mapping
from typing import Any

import like_keras as lk
import numpy as np
from driver_moteus.safety import LIMITER_CODES
from like_keras.part import part_component
from robot_msgs.control import ServoCommand, ServoState

LOST = object()  # the host's word for "the part sent no read this step"
CLOSE = object()


class PartHost(lk.Component):
    """The HardwareInterface's side of the loop, as one component: the newest read in, the next command out."""

    state = lk.In(ServoState, optional=True, lagged=True, fresh=True)  # lagged: same thread, the part's read of last step
    command = lk.Out(ServoCommand)

    def forward(self, state: ServoState | None = None) -> ServoCommand | None:
        return self.__dict__["exchange"](state)


class PartComponentBackend:
    """A robot_msgs ``HardwareBackend`` (servo-keyed ``read`` / ``write``, ``period_s``, ``simulated``) over one servo part,
    through ``part_component(part)`` in a like_keras Deployment.

    - ``key``: the servo key the HardwareInterface's table gives this joint (``"<bus>#<can_id>"``).
    - ``simulated``: whether this part is a twin (it carries no ground truth either way).
    - ``wake_hz``: how often the loop thread wakes; None = the part's own rate, 1 / period_s.
    - ``reply_timeout_s``: how long ``write()`` waits for its step to come round before it says the loop is dead (a dead
      thread, never a lost reply: a lost reply returns at once).
    - ``limiter_codes``: codes the part reports in ``ServoState.fault`` that only say a limit is active (moteus 96-105,
      102 = the torque cap); read here as no fault and counted in ``limited_reads``. WHY (found here, 2026-12-10):
      driver_moteus' part copies the board's fault register into ``fault`` as it is, and robot_msgs' sequence
      controller ends a sequence on any nonzero fault, so HomePendulumBottom's sweep and lifts, which reach the 3 N.m
      cap on purpose, ended "faulted" at 102 on the firmware twin (and would on CAN 11). Belongs in driver_moteus'
      ServoState mapping; kept here until it is.

    Counters: ``cycles`` (writes), ``lost_replies``, ``steps`` (host steps, the first one included), ``longest_wait_s``,
    ``limited_reads``.
    """

    def __init__(self, part: Any, *, key: str, simulated: bool = True, wake_hz: float | None = None,
                 reply_timeout_s: float = 10.0, limiter_codes: Any = LIMITER_CODES) -> None:
        self.part, self.key, self.simulated = part, str(key), bool(simulated)
        self.period_s = float(part.period_s)
        self.reply_timeout_s = float(reply_timeout_s)
        self.limiter_codes = frozenset(int(code) for code in limiter_codes)
        self.cycles = self.lost_replies = self.steps = self.limited_reads = 0
        self.longest_wait_s = 0.0
        self.shift_rad = 0.0
        self._commands: queue.Queue = queue.Queue()
        self._replies: queue.Queue = queue.Queue()
        self._raw: ServoState | None = None
        self._sent = self._started = self._closed = False

        self.joint = part_component(part)
        with lk.System(f"{part.name}_hardware_interface") as cell:
            host = PartHost()
            self.joint(command=host.command)
            host(state=self.joint.read)
        host.__dict__["exchange"] = self._exchange
        self.deployment = lk.Deployment(cell, realtime=True)
        # WHY one thread, host first: a step is then command -> part -> read with nothing in between, and the host's
        # lagged input is exactly the read that answered the command it sent one step before
        self.deployment.place(host, self.joint, thread=f"{part.name}-loop", hz=wake_hz or 1.0 / self.period_s)
        self.deployment.start()

    # ---------------------------------------------------------------- the loop thread

    def _exchange(self, state: ServoState | None) -> ServoCommand | None:
        self.steps += 1
        if self._closed:
            return None
        if self._sent:
            self._replies.put(LOST if state is None else state)
        elif state is not None and not self._started:
            self._started = True
            self._replies.put(state)  # the first read, before any command: what the first read() returns
        if not self._started:
            return None  # WHY: nothing to answer yet; the part component reads every step until it has a state
        while True:
            try:
                command = self._commands.get(timeout=0.5)
                break
            except queue.Empty:
                if self._closed:
                    return None
        self._sent = command is not CLOSE
        return None if command is CLOSE else command

    # ---------------------------------------------------------------- the HardwareBackend

    def read(self) -> ServoState:
        if self._raw is None:
            self._take()
        if self._raw is None:
            raise TimeoutError(f"{self.part.name!r}: the part never answered its first read")
        return self._joint_frame(self._raw)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        if self._closed:
            raise RuntimeError(f"{self.part.name!r}: the backend is closed")
        if defines:
            self._define(defines)
        self._commands.put(self._part_frame(command))
        self._take()
        self.cycles += 1

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._commands.put(CLOSE)
        try:
            self.deployment.stop()
        finally:
            self.part.close()

    # ---------------------------------------------------------------- helpers

    def _take(self) -> None:
        """Wait for this cycle's step: a state, or a lost reply (counted, the last state kept)."""
        started = time.monotonic()
        try:
            reply = self._replies.get(timeout=self.reply_timeout_s)
        except queue.Empty:
            raise TimeoutError(f"{self.part.name!r}: the loop did not step within {self.reply_timeout_s:g} s (its thread "
                               "stopped: see the deployment's log)") from None
        self.longest_wait_s = max(self.longest_wait_s, time.monotonic() - started)
        if reply is LOST:
            self.lost_replies += 1
        else:
            self._raw = reply
            if reply.fault is not None and int(reply.fault[0]) in self.limiter_codes:
                self.limited_reads += 1

    def _define(self, defines: Mapping[str, float]) -> None:
        if set(defines) != {self.key} or not math.isfinite(value := float(defines[self.key])):
            raise ValueError(f"a define gives one finite position for {self.key!r}, got {dict(defines)}")
        if self._raw is None:
            raise ValueError("a define needs a read first: it makes the current reading the defined value")
        self.shift_rad = value - float(self._raw.position[0])

    def _part_frame(self, command: ServoCommand) -> ServoCommand:
        """Servo key -> the part's name; a position moved out of the defined frame (NaN stays NaN: the board's stop)."""
        if tuple(command.name) != (self.key,):
            raise ValueError(f"this backend drives {self.key!r}; the command names {tuple(command.name)}")
        moved = command.replace(name=(self.part.name,))
        if _no_torque(command):
            return ServoCommand(name=(self.part.name,), position=np.array([math.nan]), mode=("stop",))
        if command.position is not None:
            moved = moved.replace(position=command.position - self.shift_rad)
        return moved

    def _joint_frame(self, state: ServoState) -> ServoState:
        moved = state.replace(name=(self.key,), position=state.position + self.shift_rad)
        if state.fault is not None and int(state.fault[0]) in self.limiter_codes:
            moved = moved.replace(fault=np.zeros(1, dtype=np.asarray(state.fault).dtype))
        return moved


def _no_torque(command: ServoCommand) -> bool:
    """robot_msgs' limp: a position-mode command with a max_effort of 0 (robot_msgs JointCommandController sends limp as
    position NaN, effort 0, cap 0).

    WHY sent as the part's stop (found here, 2026-12-10): driver_moteus' firmware-twin part maps a cap of 0 to "no cap"
    (messages.to_moteus_command: maximum_torque None) and a NaN position to a zero-velocity hold, so a limp release held
    the pendulum still at full torque and HomePendulumBottom's releases never swung. Its real commanding part already
    sends the board's stop for exactly this command (part.py: "a non-finite position or a max_effort of 0 is the board's
    stop"); this keeps the twin path the same. Belongs in driver_moteus' twin part; kept here until it is."""
    if command.mode is not None and command.mode[0] != "position":
        return False
    cap = command.max_effort
    return cap is not None and len(cap) > 0 and float(cap[0]) == 0.0
