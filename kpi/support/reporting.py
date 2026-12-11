"""The ruler's reference domain for log, health and metrics (CONTRACT §15 A75).

Until A75 every like_keras Component had three facility ports, `log`, `health` and `metrics`, filled by the runtime.
A75 (Zach, 2026-12-10: "the base like keras Component shouldn't declare any ports by default in my view that should be
completely up to the domain") took them out: the runtime now hands a component what it saw through hooks that name no
port (`runtime_report`, `log_record`, `forward_raised`), and the component sends on ports it declares (`send`).

Criterion 9 still measures the same seven behaviours, through a domain that declares these three ports and fills
them by the rule the facilities had (CONTRACT §8, §15 A22). That domain is this file: a Python subject declares
`log, health, metrics = reporting.ports()` in its class body and mixes in `Reporting`. A C++ box still has the three
streams from its C ABI (like_keras.component.NATIVE_STREAMS), so the python <-> cpp comparisons are unchanged.

    class Talker(Reporting, lk.Component):
        log, health, metrics = ports()

        def forward(self):
            self.log.info("tick")            # -> `log`, a std/LogRecord
            self.own_health("warn", "Hot")   # the component's own level and code, held (A22: was self.health(...))
"""

from __future__ import annotations

import logging
import re

from like_keras.component import Out, message_type

LOG, HEALTH, METRICS = "std/LogRecord", "std/DiagnosticRecord", "std/Metrics"
HEALTH_LEVELS = ("ok", "warn", "error")
HEALTH_CODE = re.compile(r"[A-Z][A-Za-z0-9]*(\.[A-Za-z0-9_]+)*")  # robot_msgs DiagnosticRecord.code's rule
SEVERITY = {"ok": 0, "unknown": 1, "warn": 2, "error": 3}
HEALTH_PORTS = ("health", "diagnostics")  # the facility's name, and the robotics domain's ("dx"): either is filled


def ports() -> tuple[Out, Out, Out]:
    """`log, health, metrics = ports()` in a class body: the three reporting streams, monitor ports (lk top reads them)."""
    return Out(LOG, monitor=True), Out(HEALTH, monitor=True), Out(METRICS, monitor=True)


def log_line(record: logging.LogRecord):
    Header, LogRecord = message_type("std/Header"), message_type(LOG)
    meta = getattr(record, "lk_event_meta", None)
    return LogRecord(header=Header(stamp=record.created, meta=meta) if meta else Header(stamp=record.created),
                     path=record.name, tick=int(getattr(record, "lk_tick", 0)), level=record.levelno,
                     message=record.getMessage())


def health_of(report, own: tuple[str, str] | None) -> tuple[str, str, str]:
    """(level, code, message): the facilities' health rule (CONTRACT §8, §15 A22), from the runtime's report and the
    component's own level and code. The worse of the two wins; on a tie the component's code (it says more), but an
    Exception always wins; a tie keeps the runtime's message."""
    level, code, message = "ok", "", ""
    if report.error:
        level, code, message = "error", "Exception", report.error
    elif report.logged_error:
        level, code, message = "error", "ErrorLogged", report.logged_error
    elif report.stale_inputs:
        level, code, message = "warn", "InputStale", f"stale: {', '.join(report.stale_inputs)}"
    elif report.overruns:
        level, code, message = "warn", "Overrun", f"{report.overruns} ticks skipped"
    elif report.warning:
        level, code, message = "warn", "WarningLogged", report.warning
    elif report.mode == "initialization":
        level = "unknown"
    if own is not None and code != "Exception" and SEVERITY[own[0]] >= max(SEVERITY[level], 1):
        message = message if SEVERITY[own[0]] == SEVERITY[level] else ""
        level, code = own
    return level, code, message


class Reporting:
    """Mixin for an lk.Component that declares any of `log`, `health` (or `diagnostics`), `metrics` (`ports()`): each
    is filled as the facility of that name was."""

    def own_health(self, level: str, code: str) -> None:
        """The component's own level and code, held until set again (CONTRACT §15 A22)."""
        if level not in HEALTH_LEVELS:
            raise ValueError(f"own_health({level!r}, {code!r}): level is one of {', '.join(HEALTH_LEVELS)}")
        if (code or level != "ok") and not HEALTH_CODE.fullmatch(code):
            raise ValueError(f"own_health({level!r}, {code!r}): code is a PascalCase reason (e.g. 'Refused'), "
                             "required unless the level is ok")
        self.__dict__["_reporting_own"] = (level, code)

    def log_record(self, record: logging.LogRecord) -> None:
        if "log" in type(self)._lk_ports:
            self.send("log", log_line(record))

    def runtime_report(self, report) -> None:
        ports, Header = type(self)._lk_ports, message_type("std/Header")
        for port in HEALTH_PORTS:
            if port in ports:
                level, code, message = health_of(report, self.__dict__.get("_reporting_own"))
                self.send(port, message_type(HEALTH)(
                    header=Header(stamp=report.now), path=report.path, level=level, code=code, message=message,
                    mode=report.mode, expected_period_s=1.0, uptime_s=report.uptime_s,
                    stale_inputs=report.stale_inputs))
        if "metrics" in ports:
            self.send("metrics", message_type(METRICS)(header=Header(stamp=report.now), path=report.path,
                                                       names=tuple(report.numbers),
                                                       values=[float(value) for value in report.numbers.values()]))


def reporting_proxy(proxy):
    """`lk.attach(...)`'s proxy with the reference domain's ports on it (CONTRACT §15 A75). Until A75 the proxy's own
    health said error / LeaseHeld while its writes were refused (§4.5), naming the holder through its log line; the
    proxy now only logs the refusal, and this domain reads that line: "write refused" -> own_health error/LeaseHeld,
    back to ok after a second with none."""
    import time

    base = type(proxy)

    class Proxy(Reporting, base):
        log, health, metrics = ports()

        def log_record(self, record: logging.LogRecord) -> None:
            if record.getMessage().startswith("write refused"):
                self.own_health("error", "LeaseHeld")
                self.__dict__["_refused_at"] = time.monotonic()
            super().log_record(record)

        def runtime_report(self, report) -> None:
            refused = self.__dict__.get("_refused_at")
            if refused is not None and time.monotonic() - refused > 1.0:
                self.own_health("ok", "")
                self.__dict__["_refused_at"] = None
            super().runtime_report(report)

    Proxy.__name__ = Proxy.__qualname__ = base.__name__
    Proxy.__module__ = base.__module__
    return Proxy(address=proxy.params.address, lease_s=proxy.params.lease_s)
