"""The worked example of the inside view (examples/world_model): `WorldModel` is I1, wired by exactly
`state = world_model(sensors.obs, actor.action, actuators.feedback)`; run inline and wired, it gives the same states.

    env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_world_model_example.py
"""

from __future__ import annotations

import inspect

from examples.world_model import cell
from examples.world_model.cell import State


def test_the_cell_is_wired_by_the_one_call_line():
    source = inspect.getsource(cell.cell)
    assert "state = world_model(sensors.obs, actor.action, actuators.feedback)" in source
    s = cell.cell()
    feeds = sorted((b.dst.owner._lk.name, b.dst.name, f"{b.src.owner._lk.name}.{b.src.name}") for b in s._bindings)
    assert feeds == [
        ("actor", "state", "world_model.state"),
        ("actuators", "action", "actor.action"),
        ("probe", "state", "world_model.state"),
        ("world_model", "action", "actor.action"),
        ("world_model", "feedback", "actuators.feedback"),
        ("world_model", "obs", "sensors.obs"),
    ]


def test_inline_gives_the_proposal_s_states():
    assert cell.inline() == [State(0.03, 0.5, 0.0), State(0.071, 0.5, 0.01), State(0.112, -0.2, 0.02)]


def test_wired_on_inproc_equals_inline():
    assert cell.wired() == cell.inline()
