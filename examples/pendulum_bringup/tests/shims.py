"""Test shims around driver_moteus' firmware-twin part. They wrap the part's own `_read` / `_command`; the twin is untouched."""

from __future__ import annotations

import random
import time

from driver_moteus.part import MoteusServoPart


class CountingServoPart(MoteusServoPart):
    """Counts the part's transactions: one `command()` and one `read()` reach the twin per call."""

    def __init__(self, *args, **options) -> None:
        self.reads = self.commands = 0
        super().__init__(*args, **options)

    def _read(self):
        self.reads += 1
        return super()._read()

    def _command(self, command) -> None:
        self.commands += 1
        super()._command(command)


class DroppingServoPart(MoteusServoPart):
    """Loses `drop_share` of the replies, seeded: the read raises TimeoutError as a bounded wait on a silent board does.
    The command before it still reached the twin (the board acted; only its answer was lost), as on CAN 11, where about
    one reply in 670 never arrives (Pendulum Milestone 1, 2026-12-10)."""

    def __init__(self, *args, drop_share: float = 0.05, seed: int = 0, **options) -> None:
        self.drop_share, self.dropped, self._random = float(drop_share), 0, random.Random(seed)
        super().__init__(*args, **options)

    def _read(self):
        state = super()._read()  # WHY read first: the board answered on the wire; the reply is what goes missing
        if self._random.random() < self.drop_share:
            self.dropped += 1
            raise TimeoutError(f"{self.name!r}: no reply within the bound (dropped by the test shim)")
        return state


class LimitedServoPart(MoteusServoPart):
    """Every reply carries the board's torque-cap limit (code 102), built by the driver's own mapping
    (``messages.to_servo_state``): the limit goes to ``header.meta`` and ``fault`` stays 0."""

    def _read(self):
        from driver_moteus import messages

        state = super()._read()
        feedback = messages.from_servo_state(state)
        return messages.to_servo_state(self.name, messages.MoteusFeedback(**{**feedback.__dict__, "fault": 102}),
                                       seq=state.seq, stamp=state.header.stamp)


class TimedWrites:
    """Wraps a HardwareInterface and times every ``write()`` on the test's own clock, split by whether the part's shim
    dropped that cycle's reply (``lost_count()`` reads the shim's own tally, never the adapter's counters). So the gate
    sees a wait wherever the adapter hides it: in the loop thread, in ``write()``, or in a retry."""

    def __init__(self, hw, lost_count) -> None:
        self._hw, self._lost_count = hw, lost_count
        self.answered_s: list[float] = []
        self.lost_s: list[float] = []

    def __getattr__(self, name):
        return getattr(self._hw, name)

    def read(self):
        return self._hw.read()

    def write(self, *args, **options) -> None:
        lost_before, started = self._lost_count(), time.monotonic()
        self._hw.write(*args, **options)
        took = time.monotonic() - started
        (self.lost_s if self._lost_count() > lost_before else self.answered_s).append(took)
