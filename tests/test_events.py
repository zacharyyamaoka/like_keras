"""Coded events (`self.log.event`): a log record with a code + args + text, on the log port like any log line.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras pytest -q tests/test_events.py

What is pinned: an event reaches the data recorder as a std/LogRecord whose `code` / `args` read back (robot_msgs'
accessors, carried in header.meta: the wire layout and its schema hash do not change); a plain log line has no code;
like_keras' stdlib-only spelling of the meta equals robot_msgs'; a bad code is refused at the call.
"""

from __future__ import annotations

import logging

import pytest
from robot_msgs.std import LogRecord
from robot_msgs.std import log_record as robot_log_record

import like_keras as lk
from like_keras import codec, component
from like_keras.data_recorder import DataRecorder

from kpi.support.reporting import LOG, Reporting  # A75: the log port is a domain's (the ruler's reference here)


class Twin(Reporting, lk.Component):
    """A twin joint that re-zeroes on its 3rd step and reports a collision on its 5th."""

    angle = lk.Out(float)
    log = lk.Out(LOG, monitor=True)

    def activate(self):
        self.steps = 0

    def forward(self):
        self.steps += 1
        if self.steps == 3:
            self.log.event("rezero", "J14 re-zeroed at -169.85 deg", joint=14, deg=-169.85)
        if self.steps == 5:
            self.log.event("jtc.collision", "collision on W2", level=logging.ERROR, joint="W2")
        self.log.info("step %d", self.steps)
        return float(self.steps), None


class Memory:
    def __init__(self):
        self.messages = []

    def open(self, graph):
        pass

    def write(self, topic, value, t):
        self.messages.append((topic, value, t))

    def frame(self, t, stats):
        pass

    def close(self):
        pass


def logs_of_a_run() -> list[LogRecord]:
    system = lk.System("cell")
    system.add(Twin(), "twin")
    memory = Memory()
    deployment = lk.Deployment(system, realtime=False, recorder=DataRecorder(memory))
    deployment.place(system.twin, hz=50)
    deployment.start(until=0.2)
    return [value for topic, value, _ in memory.messages if topic == "cell.twin.log"]


def test_an_event_reaches_the_recorder_with_its_code_and_args():
    logs = logs_of_a_run()
    events = [record for record in logs if record.code]
    assert [(record.code, record.args, record.level) for record in events] == [
        ("rezero", {"joint": "14", "deg": "-169.85"}, logging.INFO),
        ("jtc.collision", {"joint": "W2"}, logging.ERROR),
    ]
    assert events[0].message == "J14 re-zeroed at -169.85 deg" and events[0].path == "cell.twin"
    assert events[1].tick == events[0].tick + 2
    plain = [record for record in logs if not record.code]
    assert plain and all(record.args == {} for record in plain)


def test_an_event_crosses_the_wire_unchanged():
    event = next(record for record in logs_of_a_run() if record.code == "jtc.collision")
    again = codec.decode(codec.lkf(event), LogRecord)
    assert (again.code, again.args, again.message, again.level) == ("jtc.collision", {"joint": "W2"},
                                                                    "collision on W2", logging.ERROR)
    assert codec.schema_hash(LogRecord) == 0xD71A341A91D2D12A  # kpi/golden/schema_hashes.json: the layout is unchanged


def test_like_keras_spells_the_meta_as_robot_msgs_does():
    assert (component.EVENT_CODE_KEY, component.EVENT_ARG_PREFIX) == (robot_log_record.EVENT_CODE_KEY,
                                                                      robot_log_record.EVENT_ARG_PREFIX)
    args = {"joint": 14, "deg": -169.85, "homed": True, "board": "can_14", "gain": 1e-7}
    assert component.event_meta("rezero", args) == robot_log_record.event_meta("rezero", args)


@pytest.mark.parametrize("code", ["", "Rezero", "jtc collision", "jtc."])
def test_a_bad_code_is_refused_at_the_call(code):
    with pytest.raises(ValueError):
        component.event_meta(code, {})


@pytest.mark.parametrize("code", ["a.b\n", "a.1b", "jtc.9x"])
def test_a_trailing_newline_or_digit_led_segment_is_refused(code):
    with pytest.raises(ValueError):
        component.event_meta(code, {})


@pytest.mark.parametrize("name", ["", "a.b", "1x", "a-b"])
def test_a_bad_arg_name_is_refused_as_robot_msgs_does(name):
    with pytest.raises(ValueError, match="arg name"):
        component.event_meta("rezero", {name: 1})
    with pytest.raises(ValueError, match="arg name"):
        robot_log_record.event_meta("rezero", {name: 1})


def test_more_args_than_a_map_holds_are_refused_in_words():
    component.event_meta("rezero", {f"a{i}": i for i in range(31)})
    with pytest.raises(ValueError, match="32"):
        component.event_meta("rezero", {f"a{i}": i for i in range(32)})


class Quiet(Reporting, lk.Component):
    """Logs events by text-less call, by string level, and with a bad level name."""

    angle = lk.Out(float)
    log = lk.Out(LOG, monitor=True)
    outcome: str = ""

    def forward(self):
        self.log.event("rezero")  # no text: the code is the message
        self.log.event("jtc.collision", "bump", level="Error")
        self.log.event("bt.node_failure", "slow", level="WARNING")
        try:
            self.log.event("rezero", level="loud")
        except ValueError as error:
            Quiet.outcome = str(error)
        return 1.0, None


def records_of(component_class) -> list:
    system = lk.System("cell")
    system.add(component_class(), "twin")
    memory = Memory()
    deployment = lk.Deployment(system, realtime=False, recorder=DataRecorder(memory))
    deployment.place(system.twin, hz=50)
    deployment.start(until=0.2)
    return [value for topic, value, _ in memory.messages if topic == "cell.twin.log"]


def test_text_defaults_to_the_code_and_string_levels_name_a_level():
    events = [record for record in records_of(Quiet) if record.code][:3]
    assert [(r.code, r.message, r.level) for r in events] == [
        ("rezero", "rezero", logging.INFO), ("jtc.collision", "bump", logging.ERROR),
        ("bt.node_failure", "slow", logging.WARNING)]


def test_an_unknown_level_name_is_a_worded_value_error_not_a_key_error():
    records_of(Quiet)
    assert "'loud'" in Quiet.outcome and "error" in Quiet.outcome


def test_events_work_without_robot_msgs_on_the_stdlib_record():
    """A75: like_keras has no LogRecord of its own; an event rides on the stdlib record (`lk_event_meta`), for a domain's
    log_record hook to put in its message. No catalogue is looked up."""
    heard = []

    class Bare(lk.Component):
        angle = lk.Out(float)

        def forward(self):
            self.log.event("rezero", "J14 re-zeroed", joint=14, deg=-169.85)
            return 1.0

        def log_record(self, record):
            heard.append((record.getMessage(), record.lk_event_meta))

    assert Bare()() == 1.0
    assert heard == [("J14 re-zeroed", {"event.code": "rezero", "event.arg.joint": "14", "event.arg.deg": "-169.85"})]
