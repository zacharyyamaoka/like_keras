"""The empty-step components of criterion 9: every facility must work on them with one declaration line.

Until CONTRACT §15 A75 that was zero user lines: log, health and metrics were like_keras's ports on every component.
Since A75 they are a domain's; these two declare them through the ruler's reference domain (kpi/support/reporting.py)
and the runtime's hooks fill them exactly as the facilities did.
"""

import dataclasses

import like_keras as lk

from kpi.support.reporting import Reporting, ports


class Empty(Reporting, lk.Component):
    """Does nothing each step. Its params, lifecycle, recording and introspection are the framework's; its log, health
    and metrics are the reference domain's ports, filled from the runtime's hooks."""

    log, health, metrics = ports()

    @dataclasses.dataclass(frozen=True)
    class Params:
        gain: float = 1.0

    def forward(self):
        return None


class Talker(Reporting, lk.Component):
    """The one user line a log test needs: a log call."""

    log, health, metrics = ports()

    def forward(self):
        self.log.info("step")
