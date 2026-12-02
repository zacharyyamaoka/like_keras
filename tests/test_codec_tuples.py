"""Two field shapes robot_msgs gained after like_keras's v0 wire rules were written (CONTRACT §15 A62), each of which
left every type holding one with "no v0 wire layout" (tests/test_bam_fb_gaps.py was red on main for it):

1. a fixed-length tuple of one type: `Excitation.band: tuple[float, float]` travels as the list a `tuple[float, ...]`
   does, and its length stays the message's own rule;
2. a union field that holds one message or several: `Condition.record: Record | tuple[Record, ...] | None` travels as
   a JSON child (A51), a JSON list when there are several.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_codec_tuples.py
"""

from __future__ import annotations

import pytest
from robot_msgs.control import primitives
from robot_msgs.control.excitation import Excitation

from like_keras import codec


def round_trip(value):
    return codec.decode(codec.lkf(value), type(value))  # LKF: what attach and the recordings carry


def test_a_fixed_length_tuple_of_numbers_round_trips_as_a_tuple():
    sent = Excitation(kind="chirp", amplitude=0.1, band=(1.0, 5.0), duration=2.0)
    got = round_trip(sent)
    assert got == sent and isinstance(got.band, tuple) and got.band == (1.0, 5.0)


@pytest.mark.parametrize("count", [0, 1, 2])
def test_a_field_of_one_message_or_several_round_trips(count):
    records = tuple(primitives.Record(joint=f"j{index}", tag="touch") for index in range(1, count + 1))
    held = (primitives.TravelEnd(joint="j1"),)
    sent = primitives.Condition(until=held, record=None if count == 0 else records[0] if count == 1 else records)
    got = round_trip(sent)
    assert got == sent
    assert got.record == sent.record and type(got.record) is type(sent.record)
