"""CONTRACT §15 A75: a forward may leave out the monitor streams declared after its data outputs (component.step_values).

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_step_values.py
"""

from __future__ import annotations

import pytest

import like_keras as lk
from like_keras.component import step_values


class One(lk.Component):
    value = lk.Out(float)
    notes = lk.Out(str, monitor=True)

    def forward(self):
        return 1.5


class Two(lk.Component):
    a = lk.Out(float)
    b = lk.Out(float)
    notes = lk.Out(str, monitor=True)
    status = lk.Out(str, monitor=True)

    def forward(self):
        return 1.0, 2.0


def test_one_data_output_returns_the_bare_value():
    assert step_values(One, 1.5) == (1.5, None)
    assert One().update() == One.Outputs(1.5, None)
    assert step_values(One, (1.5, "said")) == (1.5, "said"), "a tuple as long as every output is every output"


def test_several_data_outputs_return_a_tuple_of_them():
    assert step_values(Two, (1.0, 2.0)) == (1.0, 2.0, None, None)
    assert Two().update() == Two.Outputs(1.0, 2.0, None, None)
    assert step_values(Two, None) == (None,) * 4


def test_a_wrong_count_is_refused_naming_the_outputs():
    with pytest.raises(TypeError, match="3 values for its 4 outputs"):
        step_values(Two, (1.0, 2.0, "x"))
    with pytest.raises(TypeError, match="one value, but it has 4 outputs"):
        step_values(Two, 1.0)


def test_a_monitor_port_before_a_data_port_must_be_returned():
    class Early(lk.Component):
        notes = lk.Out(str, monitor=True)
        value = lk.Out(float)

    assert step_values(Early, (None, 2.0)) == (None, 2.0)
    with pytest.raises(TypeError):
        step_values(Early, 2.0)


def test_placed_the_tail_is_not_sent_unless_returned():
    class Keep(lk.Component):
        value = lk.In(float, queue=16)

        def activate(self):
            self.seen = []

        def forward(self, value):
            self.seen.append(value)

    with lk.System("tail") as s:
        one, keep = One(), Keep()
        keep(value=one.value)
    deployment = lk.Deployment(s, realtime=False)
    deployment.place(s.one, hz=10)
    deployment.place(s.keep)
    deployment.start(until=0.35)
    deployment.stop()
    assert keep.seen == [1.5] * 4
