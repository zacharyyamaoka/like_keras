"""2. The same frame and joints, with a belt reading held as "latest".

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.frame_with_belt

What to see: the same rule written on the function. `@synced` sets exactly what the port options of example 1 set,
so use whichever reads better: here the rule sits in one place, right above a body that is a pure function of matched
values. Two inputs follow the frame, each by its own rule: the joints are interpolated to the shutter time, and the
belt reading is the last one at or before it (never one from after the shutter).
"""

from __future__ import annotations

import like_keras as lk
from examples.synced import cell
from examples.synced.msgs import BeltReading, Frame, Grasp, JointReading
from like_keras.synced import synced, tally


class GraspOnBelt(lk.Component):
    frame = lk.In(Frame)
    joints = lk.In(JointReading)
    belt = lk.In(BeltReading)
    grasp = lk.Out(Grasp)

    @synced(on="frame", joints="interpolate", belt="latest", within=0.020)
    def forward(self, frame, joints, belt):
        return Grasp(frame=frame.number, frame_stamp=frame.stamp, tool_m=joints.position_m, belt_stamp=belt.stamp,
                     belt_m=belt.travel_m)


def main() -> None:
    system = lk.System("cell")
    arm, cable = cell.sources(system)
    belt = system.add(cell.Belt(), "belt")
    grasp = system.add(GraspOnBelt(), "grasp", frame=cable.arrived, joints=arm.joints, belt=belt.belt)
    keeper, grasps = cell.keep(Grasp)
    system.add(keeper, "keep", item=grasp.grasp)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.arm, hz=cell.ARM_HZ)
    dep.place(system.camera, hz=cell.CAMERA_HZ)
    dep.place(system.cable, hz=cell.STEP_HZ)
    dep.place(system.belt, hz=cell.BELT_HZ)
    dep.place(system.grasp)  # rate-less: it steps when a message arrives
    dep.place(system.keep)
    dep.start(until=0.6)
    dep.stop()
    print("frame   shutter at   tool (interpolated)   belt reading from   belt travel")
    for found in grasps:
        behind = 1e3 * (found.frame_stamp - found.belt_stamp)
        print(f"{found.frame:>5}   {found.frame_stamp:8.4f} s   {1e3 * found.tool_m:14.2f} mm   {found.belt_stamp:8.4f} s "
              f"({behind:4.1f} ms before)   {1e3 * found.belt_m:6.1f} mm")
    counted = tally(grasp)
    print(f"matched {counted['matched']}, skipped {counted['skipped'] or 'none'}")


if __name__ == "__main__":
    main()
