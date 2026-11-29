"""The worked example of the inside view (examples/world_model), one test per point of Zach's 2026-11-28 spec, each
asserting inline == wired where both exist: I1 with generated __init__/__call__ (1), the call returning one *_out (2),
`.o`/`.i` (3), batch_wire (4), update() inline (5), a System called, updated and nested like a component (6).

    env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_world_model_example.py
"""

from __future__ import annotations

import inspect

import pytest

from examples.world_model import cell
from examples.world_model.cell import State

EXPECTED = [State(0.03, 0.5, 0.0), State(0.071, 0.5, 0.01), State(0.112, -0.2, 0.02)]  # the proposal sketch's output


def feeds(s) -> list[tuple[str, str, str]]:
    return sorted((b.dst.owner._lk.name, b.dst.name, f"{b.src.owner._lk.name}.{b.src.name}") for b in s._bindings)


@pytest.fixture(scope="module")
def flat():
    return cell.wired(cell.cell)


@pytest.fixture(scope="module")
def nested():
    return cell.wired(cell.nested_cell)


def test_1_the_author_writes_params_activate_and_callbacks_and_init_call_are_generated():
    model = cell.WorldModel
    defined = {name for name in vars(model) if not name.startswith("__")} - {"_lk_ports", "_lk_ins", "_lk_outs",
                                                                              "_lk_callbacks", "_lk_returns"}
    assert defined >= {"Params", "activate", "on_action", "on_feedback", "on_obs", "StateOut"}
    assert str(inspect.signature(model)) == "(*, gain: 'float' = 0.3)"
    assert list(inspect.signature(model.__call__).parameters) == ["self", "action", "feedback", "obs"]


def test_2_the_call_wires_every_input_and_returns_one_out_object():
    source = inspect.getsource(cell.cell)
    assert "world_model_out = world_model(sensors.obs, actor.action, actuators.feedback)" in source
    assert "state = world_model(" not in source
    assert [entry for entry in feeds(cell.cell()) if entry[0] != "log_sink"] == [
        ("actor", "state", "world_model.state"),
        ("actuators", "action", "actor.action"),
        ("probe", "state", "world_model.state"),
        ("world_model", "action", "actor.action"),
        ("world_model", "feedback", "actuators.feedback"),
        ("world_model", "obs", "sensors.obs"),
    ]


def test_2_3_5_inline_update_equals_the_wired_run(flat):
    assert cell.inline() == EXPECTED
    assert flat["states"] == cell.inline()


def test_3_ports_read_off_the_component_are_the_ones_the_call_returns():
    import like_keras as lk

    with lk.System("cell"):
        sensors, actor, actuators, model = cell.Sensors(), cell.Actor(), cell.Actuators(), cell.WorldModel()
        model_out = model(sensors.obs, actor.action, actuators.feedback)
    assert model_out == model.o == model.outputs and model_out.state == model.o.state
    assert model.i.obs.name == "obs" and model.i == model.inputs


def test_4_batch_wire_fans_every_peer_s_log_in_and_equals_their_logs_inline(flat, nested):
    assert [entry for entry in feeds(cell.cell()) if entry[0] == "log_sink"] == [
        ("log_sink", "record", "actor.log"),
        ("log_sink", "record", "actuators.log"),
        ("log_sink", "record", "sensors.log"),
    ]
    assert sorted(flat["logs"]) == sorted(cell.inline_logs())
    assert sorted(nested["logs"]) == sorted(cell.inline_logs()), "the estimator System brings its members' (none log)"


def test_6_a_system_is_called_updated_and_nested_like_a_component(nested):
    source = inspect.getsource(cell.nested_cell)
    assert "box_out = box(sensors.obs, actor.action, actuators.feedback)" in source
    assert cell.inline_system() == cell.inline()
    assert nested["states"] == cell.inline()
