"""Nested systems: a sorting cell containing a robot and a perception stack, each a System called like a component.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.nested_cell_robot

`SortingCell(lk.System)` holds three blocks: `PickRobot` (a System: the cell's hardware interface and the pick
sequencer), `Perception` (a System: detector and grasp planner) and a `ShiftLog`. Between the robot and perception
run two wires, `overhead_image` and `grasp_target`. Stepping out shows three blocks; stepping in shows a body. What
the whole cell carries is one `snapshot(cell)`, keyed by each leaf's path below it.

WHY a boundary here (Zach, 2026-11-29, on more than three wires between two boxes: "it will lead to cleaner design"):
more than three wires between two blocks is a smell that says check the boundary; the fix is to move the boundary,
or to group the wires in the block view only, never to merge them into one port type.

Reuses the components of pick_place_cell.py, unchanged: only the boxes around them differ.
"""

from __future__ import annotations

import dataclasses
from typing import NamedTuple

from robot_msgs.geometry import PoseStamped
from robot_msgs.manipulation import GraspPose
from robot_msgs.sensor import Image
from robot_msgs.std import Header, LogRecord
from robot_msgs.vision import Detection3DArray

import like_keras as lk
from examples.scenarios.pick_place_cell import DT, HARDWARE, GraspPlanner, ItemDetector, PickSequencer
from like_keras.system import graph, snapshot


class PickRobot(lk.System):
    """The robot: its hardware interface and its sequencer. A grasp target in, what it sees and where its tool is out."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"

    class PickRobotOut(NamedTuple):
        overhead_image: Image
        tool_pose: PoseStamped

    def __call__(self, grasp_target: GraspPose, tick: Header) -> PickRobotOut:
        cell_hw, sequencer = HARDWARE[self.config.hardware](), PickSequencer()
        cell_hw_out = cell_hw(sequencer.o.tool_goal, sequencer.o.gripper_command, tick)
        sequencer(grasp_target, cell_hw_out.gripper_feedback, cell_hw_out.tool_pose)
        return self.PickRobotOut(overhead_image=cell_hw_out.overhead_image, tool_pose=cell_hw_out.tool_pose)


class Perception(lk.System):
    """What the robot's camera sees, as items and the grasp to take next."""

    class PerceptionOut(NamedTuple):
        item_detections: Detection3DArray
        grasp_target: GraspPose

    def __call__(self, overhead_image: Image) -> PerceptionOut:
        detector, grasp_planner = ItemDetector(), GraspPlanner()
        detector_out = detector(overhead_image)
        grasp_planner_out = grasp_planner(detector_out.item_detections)
        return self.PerceptionOut(item_detections=detector_out.item_detections,
                                  grasp_target=grasp_planner_out.grasp_target)


class ShiftLog(lk.Component):
    """Every log line of the blocks it is batch-wired to; a System in the list brings every component inside it."""

    record = lk.In(LogRecord, queue=64)

    @dataclasses.dataclass
    class State:
        lines: int = 0

    def on_record(self, record: LogRecord) -> None:
        self.state.lines += 1


class SortingCell(lk.System):
    """The whole cell: a robot, its perception, a shift log. It takes the clock and gives the items it sees."""

    class SortingCellOut(NamedTuple):
        item_detections: Detection3DArray

    def __call__(self, tick: Header) -> SortingCellOut:
        robot, perception, shift_log = PickRobot(), Perception(), ShiftLog()
        robot_out = robot(perception.o.grasp_target, tick)
        perception_out = perception(robot_out.overhead_image)
        # WHY only the robot (CONTRACT §15 A75): a log port is a component's own now, and only the robot's sequencer
        # declares one; perception logs nothing
        shift_log.batch_wire(".log", [robot])
        return self.SortingCellOut(item_detections=perception_out.item_detections)


def main() -> None:
    cell = SortingCell()
    print("== step out: the cell's own blocks")
    for name, child in cell._children.items():
        kind = "system, step in" if isinstance(child, lk.System) else type(child).__name__
        print(f"  {name:<11} {type(child).__name__:<11} ({kind})")
    print("== step in: the robot's body")
    cell._children["robot"].summary()
    found = graph(cell)
    print(f"== flattened: {len(found.leaves)} leaves, {len(found.edges)} edges")
    for tick_index in range(1, 501):
        out = cell.update(tick=Header(stamp=tick_index * DT))
        if snapshot(cell)["robot.sequencer"].picks_done == 2:
            break
    in_bin = [item for item in out.item_detections.detections if item.bbox.center.position.x > 0.2]
    print(f"== inline: 2 picks in {tick_index * DT:.2f} s; perception sees {len(in_bin)} blob(s) at the bin, "
          f"{len(out.item_detections.detections) - len(in_bin)} on the table; "
          f"the shift log got {snapshot(cell)['shift_log'].lines} lines from inside the robot")
    print("== what the cell carries, by leaf path:")
    for where, state in snapshot(cell).items():
        print(f"  {where:<17} {type(state).__qualname__}")


if __name__ == "__main__":
    main()
