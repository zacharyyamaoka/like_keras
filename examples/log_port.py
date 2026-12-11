"""A log port of the examples' own (CONTRACT §15 A75): like_keras gives a component no port, so an example that wants
its components' log lines on a wire declares the port itself and hears each line in the `log_record` hook.

    class Sensors(LogPort, lk.Component):
        feedback = lk.In(Feedback)
        log = lk.Out(LOG, monitor=True)        # declared here, like any port: the examples' name and type

        def on_feedback(self, feedback) -> ObsOut:
            self.log.info("saw %.4f", feedback.position)   # goes out on `log` as a std/LogRecord

`self.log` stands for the port in wiring (`logger.batch_wire(".log", [sensors, robot])`). A monitor port declared after
the data outputs may be left out of what forward returns (like_keras.component.step_values). WHY a mixin with no port of
its own: a base class's port comes first in a component's output order and would shift what forward returns; the
component that wants the port declares it, last, where it can see it. The robotics domain's own version of this is
robot_components.RobotComponent's `log` port.
"""

from __future__ import annotations

import logging

from like_keras.component import message_type

LOG = "std/LogRecord"  # the robot_msgs catalogue's log line (any catalogue's type of that name would do)


def log_line(record: logging.LogRecord):
    """A stdlib log record as a std/LogRecord: path (the logger's name: the component's path), the step it was logged
    in, level, text; a coded event's code and args in header.meta (like_keras.component.event_meta)."""
    Header, LogRecord = message_type("std/Header"), message_type(LOG)
    meta = getattr(record, "lk_event_meta", None)
    return LogRecord(header=Header(stamp=record.created, meta=meta) if meta else Header(stamp=record.created),
                     path=record.name, tick=int(getattr(record, "lk_tick", 0)), level=record.levelno,
                     message=record.getMessage())


class LogPort:
    """Mixin for an lk.Component that declares `log = lk.Out(LOG, monitor=True)`: each line `self.log` takes goes there."""

    def log_record(self, record: logging.LogRecord) -> None:
        self.send("log", log_line(record))
