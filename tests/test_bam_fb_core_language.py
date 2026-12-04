"""The five-bar arm's always-on core (examples/bam_fb_arm/core.py) on the language line: one word, every level asked.

WHY (Zach, 2026-12-04: "with one switch from python to cpp I should be able to switch the mini PC code to cpp"):
`core.LANGUAGE` / `--language` is that switch. It asks each node for its C++ side (lk.Deployment, CONTRACT §15 A68)
and each part built inside a node for its own (the Controller's JTC, robot_msgs.language). What is held here:
  a. asked "python", everything runs Python and the line asks nothing (the datasheet has no `asked` rows);
  b. asked "cpp", every node and every part is asked, and each one either runs C++ or says why not: never silent;
  c. wherever robot_controllers' C++ JTC row counts on this machine, the core's JTC part runs it (the switch reaches
     the one 100 Hz part that has a twin today).

Runs in the example's environment (see tests/test_bam_fb_arm_example.py for the command); skipped in like_keras's.
SIM ONLY: describe() and activate() on the twin binding; nothing starts, nothing opens a bus or the attach socket.
"""

from __future__ import annotations

import pytest

for _module in ("mujoco", "robot_controllers", "robot_skills", "sim2real"):
    pytest.importorskip(_module, reason=f"{_module} is the bam_fb_arm example's dependency, not like_keras's")
pytest.importorskip("robot_msgs.language", reason="robot_msgs before 0.21.0 has no language line")

from examples.bam_fb_arm import twin

if twin.bundle_root(build=False) is None:
    pytest.skip("the bam_fb_v2 cad2robot bundle is not on this machine (twin.bundle_root)", allow_module_level=True)

from robot_controllers.controllers.joint_trajectory import JointTrajectoryController
from robot_msgs.language import Language

from examples.bam_fb_arm import core
from examples.bam_fb_arm.arm import Controller


def leaves(language: str) -> dict[str, dict]:
    return dict(core._leaf_sheets(core.always_on("twin", language).describe()))


def jtc_row(language: str) -> dict:
    return part_row(language, "jtc")


def part_row(language: str, part: str) -> dict:
    controller = Controller(language=language)
    controller.activate()
    (row,) = [row for row in controller.language.rows() if row["part"] == part]
    return row


def test_the_line_defaults_to_python():
    assert core.LANGUAGE == "python"


def test_asked_python_everything_runs_python_and_nothing_is_asked():
    nodes = leaves("python")
    assert len(nodes) >= 6
    assert all(node["language"] == "python" and "asked" not in node for node in nodes.values()), nodes
    row = jtc_row("python")
    assert (row["asked"], row["ran"]) == ("python", "python")


def test_asked_cpp_every_node_is_asked_and_says_what_ran():
    nodes = leaves("cpp")
    for name, node in nodes.items():
        assert node["asked"] == "cpp", name
        assert node["language"] == "cpp" or node["why"].strip(), f"{name} kept Python without saying why"


def test_asked_cpp_the_jtc_part_runs_the_twin_wherever_its_row_counts():
    would = Language.of("cpp").choose("jtc", JointTrajectoryController)
    row = jtc_row("cpp")
    assert row["asked"] == "cpp"
    if would.language == "cpp":
        assert row["ran"] == "cpp", row
        assert row["parity"], "a C++ part counts only with a parity test"
    else:
        assert row["ran"] == "python" and row["why"].strip(), row


def test_asked_python_the_jcc_part_runs_python():
    row = part_row("python", "jcc")
    assert (row["asked"], row["ran"]) == ("python", "python")


def test_asked_cpp_the_jcc_part_runs_the_twin_wherever_its_row_counts():
    from robot_msgs.control import JointCommandController

    would = Language.of("cpp").choose("jcc", JointCommandController)
    row = part_row("cpp", "jcc")
    assert row["asked"] == "cpp"
    if would.language == "cpp":
        assert row["ran"] == "cpp", row
        assert row["parity"], "a C++ part counts only with a parity test"
    else:
        assert row["ran"] == "python" and row["why"].strip(), row
