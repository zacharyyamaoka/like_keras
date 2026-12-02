"""A Deployment's summary is its placement: every process, every thread and its rate, every edge between threads.

Zach, 2026-12-02, about the pick stack: the diagram must "make it clear like what loop hz different parts of the
system are running at". `System.summary()` cannot say (a System has no rates); inherited by Deployment it described
ONE group stepping everything and reported that group's problems (a same-group cycle) for a deployment that places
the loop in different threads. Written before the fix.

Also here: asking a System for a child it does not have names the children it does have.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_deployment_summary.py
"""

from __future__ import annotations

import pytest

import like_keras as lk
from examples.usecases import harness, pick_loop


def line(text: str, needle: str) -> str:
    found = [row for row in text.splitlines() if needle in row]
    assert found, f"no line with {needle!r} in:\n{text}"
    return found[0]


def test_a_deployment_summary_is_its_placement_with_every_loops_rate(capsys):
    dep, _, _ = harness.build("pick_loop")
    text = dep.summary()
    assert capsys.readouterr().out.strip() == text.strip(), "summary() prints what it returns"
    assert "problem" not in text, "placed in different threads, the loop is no same-group cycle"
    head = text.splitlines()[0]
    assert "uc_pick_loop" in head and "inproc" in head and "7 processes" in head and "10 threads" in head
    servo = line(text, "cell.servo")
    assert "1000 Hz" in servo and "cell.motor" in servo and servo.index("cell.servo") < servo.index("cell.motor")
    assert "on message" in line(text, "cell.detector")
    assert "100 Hz" in line(text, "cell.jtc") and "200 Hz" in line(text, "cell.collision")
    task = [row for row in text.splitlines() if "cell.grasp" in row or "cell.planner" in row][:2]
    assert "task" in task[0] and "10 Hz" in task[0] and "on message" in task[1], "two threads of one process"
    feedback = line(text, "cell.motor.joint_feedback -> cell.jtc.joint_feedback")
    assert "latest" in feedback and "stale 0.1 s" in feedback and "servo -> control" in feedback
    assert "1000 Hz -> 100 Hz" in feedback
    assert "queue 2" in line(text, "cell.camera.frame -> cell.detector.frame")
    inner = line(text, "cell.grasp.grasp -> cell.planner.grasp")
    assert "queue 1" in inner and "task" in inner, "an edge between two threads of one process is listed too"
    assert "cell.servo.torque -> cell.motor.torque" not in text, "an edge inside one thread is a plain call"


def test_the_summary_of_a_deployment_that_cannot_run_lists_why():
    with lk.System("misplaced") as s:
        camera, detector = pick_loop.Camera(), pick_loop.Detector()
        detector(camera.o.frame)
    dep = lk.Deployment(s)
    dep.place(s.camera)  # a source with no rate
    dep.place(s.detector)
    text = dep.summary()
    assert "problem:" in text and "misplaced.camera" in text and "hz" in text


def test_asking_a_system_for_a_child_it_lacks_names_its_children():
    cell = pick_loop.system()
    with pytest.raises(AttributeError) as refused:
        _ = cell.trajectory_controller
    text = str(refused.value)
    assert "trajectory_controller" in text
    for child in ("camera", "detector", "jtc", "servo", "motor"):
        assert child in text, f"the error does not name the child {child!r}: {text}"
