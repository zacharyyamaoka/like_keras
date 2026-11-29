"""Every scenario in examples/scenarios runs inline and does what its README line says (CONTRACT §15 A54).

    cd ~/like_keras && unshare -rn .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_scenarios.py
"""

from __future__ import annotations

import contextlib
import importlib
import io
import itertools
import math
import pathlib

import pytest
from robot_msgs.std import Header

SCENARIOS = sorted(path.stem for path in (pathlib.Path(__file__).parents[1] / "examples" / "scenarios").glob("*.py")
                   if not path.name.startswith("_"))


def test_there_are_six_to_nine_scenarios_and_the_readme_lists_each():
    readme = (pathlib.Path(__file__).parents[1] / "examples" / "scenarios" / "README.md").read_text()
    assert 6 <= len(SCENARIOS) <= 9
    for name in SCENARIOS:
        assert f"examples.scenarios.{name}" in readme, name


@pytest.mark.parametrize("name", SCENARIOS)
def test_each_scenario_runs_and_prints(name):
    module = importlib.import_module(f"examples.scenarios.{name}")
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        module.main()
    assert printed.getvalue().count("\n") >= 4, printed.getvalue()


def test_pd_servo_settles_with_friction_feedforward_and_not_without():
    from examples.scenarios.pd_joint_servo import PdJointController, ShoulderServoLoop, step_response

    without = step_response(ShoulderServoLoop(), 30.0)
    with_ff = step_response(ShoulderServoLoop(controller=PdJointController.Config(friction_ff_nm=0.12)), 30.0)
    assert without["settled_at"] is None and abs(without["error_deg"]) > 1.0
    assert with_ff["settled_at"] is not None and abs(with_ff["error_deg"]) < 0.25


def test_twin_and_real_interfaces_share_one_graph_and_real_refuses():
    from robot_msgs.control import BackendUnavailable
    from robot_msgs.sensor import JointState

    from examples.scenarios.pd_joint_servo import ShoulderServoLoop
    from examples.scenarios.twin_vs_real_hwi import fingerprint

    assert fingerprint(ShoulderServoLoop(hardware="twin")) == fingerprint(ShoulderServoLoop(hardware="real"))
    with pytest.raises(BackendUnavailable):
        ShoulderServoLoop(hardware="real").update(joint_setpoint=JointState(name=("j",), position=[0.1]),
                                                  tick=Header(stamp=0.0))


def test_calibrate_recovers_the_hidden_friction_and_leaves_the_old_config():
    from examples.scenarios import calibrate_new_config as scenario

    nominal = scenario.ShoulderServoLoop.Config()
    under_test = scenario.dataclasses.replace(nominal, joint=scenario.TwinJointHwi.Config(friction_nm=0.30))
    fitted = scenario.calibrate(nominal, under_test)
    assert abs(fitted.joint.friction_nm - 0.30) < 0.01 and fitted.controller.friction_ff_nm == fitted.joint.friction_nm
    assert nominal.joint.friction_nm == 0.12


def test_the_landmark_localizer_beats_odometry_alone():
    from robot_msgs.geometry import Twist

    from examples.scenarios.mobile_base_nav import DeliveryBase, LandmarkLocalizer, WaypointNavigator
    from like_keras.system import snapshot

    errors = {}
    for gain in (0.0, 0.3):
        base, navigator = DeliveryBase(localizer=LandmarkLocalizer.Config(correction_gain=gain)), WaypointNavigator()
        observation = base.update(base_velocity=Twist())
        for _ in range(400):
            observation = base.update(base_velocity=navigator.update(base_pose=observation.base_pose).base_velocity)
            if navigator.state.status == "arrived":
                break
        true_x, true_y, _ = snapshot(base)["drive_hwi"].true_pose
        errors[gain] = math.dist((observation.base_pose.x, observation.base_pose.y), (true_x, true_y))
    assert errors[0.3] < 0.02 < errors[0.0]


def test_the_live_block_and_the_kept_class_fuse_the_same():
    from examples.scenarios.sensor_fusion_fan_in import FusionRig, error_mm, scratch

    bench, rig = scratch(), FusionRig()
    live = [error_mm(bench.update().item_pose) for _ in range(5)]
    kept = [error_mm(rig.update(tick=Header(stamp=(index + 1) * 0.033)).item_pose) for index in range(5)]
    assert live == kept


def test_the_nested_cell_places_both_items_and_snapshots_by_path():
    from examples.scenarios.nested_cell_robot import SortingCell
    from like_keras.system import snapshot

    cell = SortingCell()
    for tick_index in range(1, 501):
        cell.update(tick=Header(stamp=tick_index * 0.02))
    carried = snapshot(cell)
    assert carried["robot.sequencer"].picks_done == 2
    assert all(x > 0.25 for x, _ in carried["robot.cell_hwi"].items.values())
    assert carried["shift_log"].lines == 2


def test_live_updates_keep_the_joint_controlled_and_the_loop_stepping():
    from examples.scenarios.live_update_tiers import DEG, PdffJointControllerV2, run_tiers

    result = run_tiers(phase_s=0.5)
    phases = {phase["label"]: phase for phase in result["phases"]}
    ticks = [phase["ticks"] for phase in result["phases"]]
    assert all(later > earlier + 50 for earlier, later in itertools.pairwise(ticks))  # stepped through every change
    assert result["longest_gap_s"] < 0.1  # never stopped (the period is 5 ms; 0.1 s is load headroom)
    assert abs(phases["start"]["error_deg"]) > 1.0  # friction held it short before T0
    for label in ("T0 set_config", "T1 set_state", "T2 replace", "T3 add+connect", "then 45 deg"):
        assert abs(phases[label]["error_deg"]) < 0.5, (label, phases[label])
    migration = result["migration"]
    assert migration.copied["position_error_rad"] == "error_rad" and migration.defaulted == ("filtered_velocity_rad_s",)
    assert abs(migration.state.setpoint_rad * DEG - 30.0) < 1e-9  # the setpoint was carried, never resent
    assert isinstance(result["running"], PdffJointControllerV2) and result["monitor"].samples > 10
