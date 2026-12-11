"""The part tree off-device on the CAN 11 pendulum station: MuJoCo twin of record and the analytical twin through
robot_models' HardwareInterface adapter, plus the station's depth camera as bam_ws intel_rgbd's D435 twin. One
description, one script; the script runs in-process and attached to a core in another process. No device is opened.

    bash /home/bam/like_keras/examples/hw_parts/run.sh test
"""

from __future__ import annotations

import os
import subprocess
import sys
import time
import uuid

import pytest

from examples.hw_parts import station

assert os.environ.get("BAM_LANE_NO_DEVICES") == "1", "run through examples/hw_parts/run.sh (BAM_LANE_NO_DEVICES=1)"

import robot_models.interfaces as rm  # noqa: E402
from robot_models.interfaces.conformance import Case, run_case  # noqa: E402

from robot_components import hardware as lkp  # noqa: E402


@pytest.fixture(scope="module", params=["mujoco", "analytical"])
def backend(request):
    return request.param


def test_the_tree_mirrors_the_station_description():
    hw = station.hardware_tree("mujoco", name=f"hw_{uuid.uuid4().hex[:6]}")
    assert sorted(hw._children) == ["link_camera", "pendulum"] and sorted(hw.pendulum._children) == ["can11_hinge"]
    assert type(hw.pendulum.can11_hinge) is lkp.part_class(rm.SERVO)
    assert type(hw.link_camera) is lkp.part_class(rm.CAMERA_RGBD)
    assert type(hw.pendulum.can11_hinge.part).__name__ == "HardwareInterfaceServo"
    station.close(hw)


def test_the_d435_twin_passes_the_rgbd_camera_conformance():
    outcomes = list(run_case(Case("bam_ws intel_rgbd D435 twin", rm.CAMERA_RGBD, station.d435_camera)))
    failed = [(o.check, o.detail) for o in outcomes if o.result == "fail"]
    assert not failed and sum(o.result == "pass" for o in outcomes) >= 14, outcomes


def test_the_script_runs_in_process(backend):
    hw = station.hardware_tree(backend, name=f"hw_{uuid.uuid4().hex[:6]}")
    try:
        seen = station.script(hw)
    finally:
        station.close(hw)
    station.check(seen, frames=True)


def test_the_same_script_runs_attached_to_a_core_in_another_process():
    name = f"core_{uuid.uuid4().hex[:6]}"
    core = subprocess.Popen([sys.executable, "-m", "examples.hw_parts.serve_core", "--backend", "mujoco", "--name", name],
                            stdout=subprocess.PIPE, text=True)
    try:
        address = core.stdout.readline().strip()
        assert address.startswith("unix:"), address
        hw = lkp.attach_hardware(address, station.description())
        seen = station.script(hw)
        station.check(seen, frames=False)  # frames stay in the core: an Image/RgbdFrame has no wire layout yet
    finally:
        core.terminate()
        core.wait(timeout=10)
    assert core.returncode in (0, -15)
    time.sleep(0.1)
