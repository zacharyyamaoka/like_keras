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


class Twin(lk.Component):
    """A twin joint that re-zeroes on its 3rd step and reports a collision on its 5th."""

    angle = lk.Out(float)

    def activate(self):
        self.steps = 0

    def forward(self):
        self.steps += 1
        if self.steps == 3:
            self.log.event("rezero", "J14 re-zeroed at -169.85 deg", joint=14, deg=-169.85)
        if self.steps == 5:
            self.log.event("jtc.collision", "collision on W2", level=logging.ERROR, joint="W2")
        self.log.info("step %d", self.steps)
        return float(self.steps)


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
