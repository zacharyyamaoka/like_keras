"""A silent network failure is loud (CONTRACT §15 A68): with no data path between two computers' daemons, dora passes
no data and reports no error (its multi-machine docs). start() must refuse naming the pair, never return as if the
other computer's processes stepped.

Opt-in: LK_TEST_ISOLATED_COMPUTER names an lk-host whose zenoh data port is firewalled both ways while its coordinator
link and ssh stay open (lk-box-iso in examples/cell_launch/computers.ssh_config), and this machine's daemon announces
only loopback: neither can dial the other, yet both daemons are connected to the coordinator.

    LK_TEST_ISOLATED_COMPUTER=lk-box-iso env -u VIRTUAL_ENV uv run --frozen --extra test pytest -q tests/test_computers_no_path.py
"""

from __future__ import annotations

import os

import pytest

import like_keras as lk
from test_computers import two_computer_system

REMOTE = os.environ.get("LK_TEST_ISOLATED_COMPUTER")
pytestmark = pytest.mark.skipif(not REMOTE, reason="set LK_TEST_ISOLATED_COMPUTER to an lk-host with no data path here")


@pytest.fixture(scope="module")
def unreachable_dora():
    from like_keras.backends import dora

    os.environ["DORA_COORDINATOR_PORT"] = os.environ.get("LK_TEST_COORDINATOR_PORT", "6113")
    try:
        with dora.up(machine_id="workstation", interface="0.0.0.0", listen="127.0.0.1") as started:
            yield started
    finally:
        os.environ.pop("DORA_COORDINATOR_PORT", None)


def test_no_data_path_between_computers_is_refused_naming_the_pair(tmp_path, unreachable_dora):
    name = f"no_path_{os.getpid()}"
    s = two_computer_system(name, tmp_path / "log.jsonl")
    deployment = lk.Deployment(s, transport="dora")
    deployment.place(s.where, computer=REMOTE, process="where", hz=20)
    deployment.place(s.log_here, process="log")
    try:
        with pytest.raises((RuntimeError, TimeoutError), match=f"no data path between .*{REMOTE}"):
            deployment.start()
    finally:
        deployment.stop()
