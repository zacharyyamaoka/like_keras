"""A pick-and-place cell: overhead camera -> detector -> grasp planner -> pick sequencer -> arm and gripper.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.pick_place_cell

`PickCell(lk.System)` wires to ONE hardware interface, the cell's, and never past it. Its slot is the cell's ports
(`tool_goal`, `gripper_command`, `tick` in; `overhead_image`, `tool_pose`, `gripper_feedback` out). `hardware="twin"`
fills it with `TwinCellHwi`, one simulator in which the camera sees the arm and the items it moves; `"real"` fills it
with `RealCellHwi`, a System of the D435, the arm and the gripper, which refuse to open. WHY the whole interface and
never a part of it (Zach, 2026-11-29): a twin camera beside a real arm would not see the live robot, so the backend is
swapped whole and the wiring never changes. A twin-vs-real comparison wires two interfaces (twin_vs_real_hwi.py).

STAND-IN: the simulator (a point tool that moves at a set speed, items as bright blobs in a 48x64 frame).
"""

from __future__ import annotations

import dataclasses
import math
from typing import NamedTuple

import numpy as np
from robot_msgs.control import BackendUnavailable, GripperCommand
from robot_msgs.geometry import Point, Pose, PoseStamped, Vector3
from robot_msgs.manipulation import GraspPose
from robot_msgs.sensor import Image, JointState
from robot_msgs.std import Header
from robot_msgs.vision import BoundingBox3D, Detection3D, Detection3DArray, ObjectHypothesis, ObjectHypothesisWithPose

import like_keras as lk

from examples.log_port import LOG, LogPort
from like_keras.system import snapshot

DT = 0.02  # s per tick
IMAGE_SHAPE = (48, 64)
METRES_PER_PIXEL = 0.01  # the overhead camera's footprint: 0.64 m x 0.48 m, centred on the base frame's origin
OPEN_M, CLOSED_M = 0.08, 0.0


def pixel_of(x: float, y: float) -> tuple[int, int]:
    return round(IMAGE_SHAPE[0] / 2 + y / METRES_PER_PIXEL), round(IMAGE_SHAPE[1] / 2 + x / METRES_PER_PIXEL)


def point_of(row: float, column: float) -> tuple[float, float]:
    return (column - IMAGE_SHAPE[1] / 2) * METRES_PER_PIXEL, (row - IMAGE_SHAPE[0] / 2) * METRES_PER_PIXEL


# ---------------------------------------------------------------- the cell's hardware interface: twin or real


class TwinCellHwi(lk.Component):
    """The whole cell in one simulator: items on the table, a tool that flies to its goal, a gripper that holds."""

    tool_goal = lk.In(PoseStamped, lagged=True)  # WHY lagged: sequencer -> hardware -> sequencer on one thread
    gripper_command = lk.In(GripperCommand, lagged=True)

    @dataclasses.dataclass(frozen=True)
    class Config:
        tool_speed_m_s: float = 0.8
        items: tuple[tuple[str, float, float], ...] = (("vial", 0.12, 0.06), ("cap", -0.10, 0.08))

    @dataclasses.dataclass
    class State:
        items: dict[str, tuple[float, float]] = dataclasses.field(default_factory=dict)
        held: str = ""
        tool: tuple[float, float, float] = (0.0, -0.15, 0.20)
        goal: tuple[float, float, float] = (0.0, -0.15, 0.20)
        gripper_m: float = OPEN_M

    def activate(self) -> None:
        if not self.state.items:  # a restored state keeps its own items
            self.state.items = {name: (x, y) for name, x, y in self.config.items}

    def on_tool_goal(self, tool_goal: PoseStamped) -> None:
        position = tool_goal.pose.position
        self.state.goal = (position.x, position.y, position.z)

    def on_gripper_command(self, gripper_command: GripperCommand) -> None:
        state = self.state
        state.gripper_m = gripper_command.width
        if state.gripper_m <= CLOSED_M + 1e-6 and not state.held:  # closing at an item's spot picks it
            near = [name for name, (x, y) in state.items.items()
                    if math.dist((x, y), state.tool[:2]) < 0.015 and state.tool[2] < 0.03]
            state.held = near[0] if near else ""
        elif state.gripper_m > CLOSED_M and state.held:
            state.items[state.held] = state.tool[:2]  # dropped where the tool is
            state.held = ""

    class HardwareOut(NamedTuple):
        overhead_image: Image
        tool_pose: PoseStamped
        gripper_feedback: JointState

    def on_tick(self, tick: Header) -> HardwareOut:
        state = self.state
        step = self.config.tool_speed_m_s * DT
        gap = [goal - now for goal, now in zip(state.goal, state.tool)]
        distance = math.sqrt(sum(value * value for value in gap))
        scale = 1.0 if distance <= step else step / distance
        state.tool = tuple(now + value * scale for now, value in zip(state.tool, gap))
        if state.held:
            state.items[state.held] = state.tool[:2]
        frame = np.full(IMAGE_SHAPE, 20, dtype=np.uint8)
        for name, (x, y) in state.items.items():
            if name == state.held:
                continue  # the gripper hides what it holds
            row, column = pixel_of(x, y)
            if 0 <= row < IMAGE_SHAPE[0] and 0 <= column < IMAGE_SHAPE[1]:
                frame[max(row - 1, 0): row + 2, max(column - 1, 0): column + 2] = 250
        header = Header(stamp=tick.stamp, frame_id="base")
        tool = Pose(position=Point(x=state.tool[0], y=state.tool[1], z=state.tool[2]))
        return self.HardwareOut(overhead_image=Image(data=frame, encoding="mono8", header=header),
                                tool_pose=PoseStamped(header=header, pose=tool),
                                gripper_feedback=JointState(name=("gripper",), position=[state.gripper_m]))


class RealPart(lk.Component):
    """A real part of the cell. Refuses in activate(): this example opens no device."""

    def activate(self) -> None:
        raise BackendUnavailable(f"{type(self).__name__} is real: this example opens no device. Fix: hardware='twin'")


class RealSenseCamera(RealPart):
    class ImageOut(NamedTuple):
        overhead_image: Image

    def on_tick(self, tick: Header) -> ImageOut:
        raise BackendUnavailable("never reached")


class RealArm(RealPart):
    tool_goal = lk.In(PoseStamped, lagged=True)

    def on_tool_goal(self, tool_goal: PoseStamped) -> None:
        raise BackendUnavailable("never reached")

    class PoseOut(NamedTuple):
        tool_pose: PoseStamped

    def on_tick(self, tick: Header) -> PoseOut:
        raise BackendUnavailable("never reached")


class RealGripper(RealPart):
    gripper_command = lk.In(GripperCommand, lagged=True)

    class GripperOut(NamedTuple):
        gripper_feedback: JointState

    def on_gripper_command(self, gripper_command: GripperCommand) -> GripperOut:
        raise BackendUnavailable("never reached")


class RealCellHwi(lk.System):
    """The same slot on the rig: one part per device. A slot does not care whether a component or a system fills it."""

    class HardwareOut(NamedTuple):
        overhead_image: Image
        tool_pose: PoseStamped
        gripper_feedback: JointState

    def __call__(self, tool_goal: PoseStamped, gripper_command: GripperCommand, tick: Header) -> HardwareOut:
        camera, arm, gripper = RealSenseCamera(), RealArm(), RealGripper()
        camera_out, arm_out, gripper_out = camera(tick), arm(tool_goal, tick), gripper(gripper_command)
        return self.HardwareOut(overhead_image=camera_out.overhead_image, tool_pose=arm_out.tool_pose,
                                gripper_feedback=gripper_out.gripper_feedback)


HARDWARE = {"twin": TwinCellHwi, "real": RealCellHwi}


# ---------------------------------------------------------------- perception, planning, sequencing


class ItemDetector(lk.Component):
    """Overhead image -> one Detection3D per bright blob, back-projected onto the table (z = 0)."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        brightness_threshold: int = 128

    class DetectionsOut(NamedTuple):
        item_detections: Detection3DArray

    def on_overhead_image(self, overhead_image: Image) -> DetectionsOut:
        bright = overhead_image.data > self.config.brightness_threshold
        found, seen = [], np.zeros_like(bright)
        for row, column in zip(*np.nonzero(bright)):
            if seen[row, column]:
                continue
            rows, columns = slice(max(row - 1, 0), row + 3), slice(max(column - 1, 0), column + 3)
            seen[rows, columns] = True
            blob_rows, blob_columns = np.nonzero(bright[rows, columns])
            x, y = point_of(blob_rows.mean() + rows.start, blob_columns.mean() + columns.start)
            pose = Pose(position=Point(x=float(x), y=float(y), z=0.0))
            hypothesis = ObjectHypothesisWithPose(hypothesis=ObjectHypothesis(class_id="item", score=0.9), pose=pose)
            found.append(Detection3D(header=overhead_image.header, id=f"item_{len(found)}", results=(hypothesis,),
                                     bbox=BoundingBox3D(center=pose, size=Vector3(x=0.02, y=0.02, z=0.04))))
        return self.DetectionsOut(item_detections=Detection3DArray(header=overhead_image.header,
                                                                   detections=tuple(found)))


class GraspPlanner(lk.Component):
    """Detections -> one top-down grasp on the item nearest the bin side (the one picked next)."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        open_width_m: float = OPEN_M
        place_x_m: float = 0.25  # items already past this are in the bin: never re-picked

    class GraspOut(NamedTuple):
        grasp_target: GraspPose

    def on_item_detections(self, item_detections: Detection3DArray) -> GraspOut:
        on_table = [item for item in item_detections.detections
                    if item.bbox.center.position.x < self.config.place_x_m - 0.02]
        if not on_table:
            return None
        nearest = max(on_table, key=lambda item: item.bbox.center.position.x)
        return self.GraspOut(grasp_target=GraspPose(pose=nearest.bbox.center, width=CLOSED_M,
                                                    pre_grasp_width=self.config.open_width_m, object_id=nearest.id))


class PickSequencer(LogPort, lk.Component):
    """The pick as a state machine: hover, descend, close, lift, carry to the bin, open. One stage per State."""
    log = lk.Out(LOG, monitor=True)  # its log lines, on a port of its own (CONTRACT §15 A75)

    @dataclasses.dataclass(frozen=True)
    class Config:
        hover_z_m: float = 0.12
        bin_xy_m: tuple[float, float] = (0.28, -0.12)
        reached_m: float = 0.004

    @dataclasses.dataclass
    class State:
        stage: str = "waiting"  # waiting | hover | descend | close | lift | carry | open
        target: tuple[float, float] = (0.0, 0.0)
        picks_done: int = 0
        tool: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def on_grasp_target(self, grasp_target: GraspPose) -> None:
        if self.state.stage == "waiting":
            position = grasp_target.pose.position
            self.state.stage, self.state.target = "hover", (position.x, position.y)

    def on_gripper_feedback(self, gripper_feedback: JointState) -> None:
        width = float(gripper_feedback.position[0])
        if self.state.stage == "close" and width <= CLOSED_M + 1e-6:
            self.state.stage = "lift"
        elif self.state.stage == "open" and width >= OPEN_M - 1e-6:
            self.state.stage, self.state.picks_done = "waiting", self.state.picks_done + 1
            self.log.info("placed item %d in the bin", self.state.picks_done)

    # WHY two ports, never one bundled "action" type (Zach, 2026-11-29): a slot that takes a tool goal and a gripper
    # command says exactly that; a merged type would make every arm support every action, and the box would lie
    class CommandOut(NamedTuple):
        tool_goal: PoseStamped
        gripper_command: GripperCommand

    def on_tool_pose(self, tool_pose: PoseStamped) -> CommandOut:
        state, config = self.state, self.config
        position = tool_pose.pose.position
        state.tool = (position.x, position.y, position.z)
        goals = {"hover": (*state.target, config.hover_z_m), "descend": (*state.target, 0.0),
                 "lift": (*state.target, config.hover_z_m), "carry": (*config.bin_xy_m, config.hover_z_m)}
        goal = goals.get(state.stage)
        if goal is not None and math.dist(goal, state.tool) < config.reached_m:
            state.stage = {"hover": "descend", "descend": "close", "lift": "carry", "carry": "open"}[state.stage]
            goal = goals.get(state.stage)
        gripper = {"close": CLOSED_M, "open": OPEN_M}.get(state.stage)
        if goal is None and gripper is None:
            return None
        tool_goal = None if goal is None else PoseStamped(pose=Pose(position=Point(x=goal[0], y=goal[1], z=goal[2])))
        command = None if gripper is None else GripperCommand(width=gripper, max_effort=20.0)
        return self.CommandOut(tool_goal=tool_goal, gripper_command=command)


class PickCell(lk.System):
    """One pick-and-place cell: it takes the clock and gives what the camera saw and how many picks are done."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"  # twin | real: the whole interface, never one part of it

    class PickCellOut(NamedTuple):
        item_detections: Detection3DArray
        tool_pose: PoseStamped

    def __call__(self, tick: Header) -> PickCellOut:
        cell_hw = HARDWARE[self.config.hardware]()
        detector, grasp_planner, sequencer = ItemDetector(), GraspPlanner(), PickSequencer()
        cell_hw_out = cell_hw(sequencer.o.tool_goal, sequencer.o.gripper_command, tick)
        detector_out = detector(cell_hw_out.overhead_image)
        grasp_planner_out = grasp_planner(detector_out.item_detections)
        sequencer(grasp_planner_out.grasp_target, cell_hw_out.gripper_feedback, cell_hw_out.tool_pose)
        return self.PickCellOut(item_detections=detector_out.item_detections, tool_pose=cell_hw_out.tool_pose)


def main() -> None:
    print("== PickCell on the twin: two items on the table, a bin at (0.28, -0.12) m")
    cell, stages = PickCell(), []
    for tick_index in range(1, 501):
        cell.update(tick=Header(stamp=tick_index * DT))
        sequencer_state = snapshot(cell)["sequencer"]
        if not stages or stages[-1][1] != sequencer_state.stage:
            stages.append((tick_index * DT, sequencer_state.stage))
        if sequencer_state.picks_done == 2:
            break
    print("  " + " -> ".join(f"{stage}@{seconds:.2f}s" for seconds, stage in stages))
    world = snapshot(cell)["cell_hw"]
    print(f"  picks done {snapshot(cell)['sequencer'].picks_done} in {tick_index * DT:.2f} s; items now at "
          + ", ".join(f"{name} ({x:.3f}, {y:.3f})" for name, (x, y) in world.items.items()))
    print(f"  what the cell carries: {', '.join(f'{where}: {type(state).__qualname__}' for where, state in snapshot(cell).items())}")
    print("== the real interface, same wiring")
    try:
        PickCell(hardware="real").update(tick=Header(stamp=0.0))
    except BackendUnavailable as error:
        print(f"  refused: {error}")


if __name__ == "__main__":
    main()
