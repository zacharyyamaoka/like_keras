"""A group of robots is itself a Robot (Zach, 2026-11-29, praising the Nov 28 Robot API proposals: '"Robots only
compose with robots" works best as "a group of robots is itself a Robot". Love that! and really I think I realised it
just all components and systems.').

The spec this file holds:
1. A robot is a System, and a cell of robots is a System of the same kind: it is called like a component and nests
   inside a bigger System exactly as one robot does (closure under composition, CONTRACT S1).
2. Each robot inside the group still does its own job, and is reachable by its path.
3. A Deployment takes a single robot or any depth of group the same way, and the system it places is the one the
   caller built, unchanged ("If you want to replace the system, at the deployment level is likely where it happens").
   Whether a Deployment is itself a System with declared company ports (Zach later on 2026-11-29: "a deployment is
   yes another system ... A fleet is also a system") is not built yet, so nothing here asserts either way; see the
   WHY at `class Deployment` and reports/fleet-architecture-2026-11-29.html.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras pytest -q tests/test_robot_of_robots.py
"""

from __future__ import annotations

from typing import NamedTuple

import like_keras as lk
from examples.robot_cell.cell import Goal, Robot, State
from like_keras.system import graph

ROBOT_LEAVES = len(graph(Robot()).leaves)


class TwoRobotCell(lk.System):
    """Two robots in one box: a goal for each in, each one's state out."""

    class TwoRobotCellOut(NamedTuple):
        left_state: State
        right_state: State

    def __call__(self, left_goal: Goal, right_goal: Goal) -> TwoRobotCellOut:
        left, right = Robot(name="left"), Robot(name="right")
        left_out = left(goal=left_goal)
        right_out = right(goal=right_goal)
        return self.TwoRobotCellOut(left_state=left_out.state, right_state=right_out.state)


class Line(lk.System):
    """A group of groups: a two-robot cell and one more robot, wired by the same calls."""

    class LineOut(NamedTuple):
        left_state: State
        spare_state: State

    def __call__(self, left_goal: Goal, right_goal: Goal, spare_goal: Goal) -> LineOut:
        cell, spare = TwoRobotCell(), Robot(name="spare")
        cell_out = cell(left_goal, right_goal)  # a group is called exactly like one robot
        spare_out = spare(goal=spare_goal)
        return self.LineOut(left_state=cell_out.left_state, spare_state=spare_out.state)


def test_a_robot_and_a_group_of_robots_are_the_same_kind_of_thing():
    for box in (Robot(), TwoRobotCell(), Line()):
        assert isinstance(box, lk.System) and isinstance(box, lk.Component)
    assert TwoRobotCell().inputs._fields == ("left_goal", "right_goal")
    assert TwoRobotCell().outputs._fields[:2] == ("left_state", "right_state")


def test_groups_nest_to_any_depth_and_flatten_to_every_robot_inside():
    assert len(graph(TwoRobotCell()).leaves) == 2 * ROBOT_LEAVES
    assert len(graph(Line()).leaves) == 3 * ROBOT_LEAVES
    line = Line()
    assert sorted(line._children) == ["cell", "spare"]
    assert sorted(line._children["cell"]._children) == ["left", "right"]  # each robot reachable by its path


def test_each_robot_inside_the_group_still_does_its_own_job():
    cell = TwoRobotCell()
    out = cell.update(left_goal=Goal(1.0), right_goal=Goal(-1.0))
    for _ in range(40):
        out = cell.update()
    assert out.left_state.position > 0.5 and out.right_state.position < -0.5


def test_a_deployment_takes_any_depth_the_same_way():
    for box in (Robot(), TwoRobotCell(), Line()):
        leaves = len(graph(box).leaves)
        dep = lk.Deployment(box)
        assert dep.scene is None and dep.scenario is None  # one constructor, whatever the depth
        assert len(graph(box).leaves) == leaves  # placing a group never adds to or reshapes it
