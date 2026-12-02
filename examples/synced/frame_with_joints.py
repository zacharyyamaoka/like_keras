"""1. A frame, with the joints as they were when its shutter fired.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.frame_with_joints

What to see: the rule is written on the port. `frame` leads, so `forward` runs once per frame, and `joints` is given
as it was at the frame's stamp: interpolated between the two readings either side of the shutter. The body is a pure
function of values that belong together. The frame arrives 50 ms after its shutter; the joints it is given are still
the ones from the shutter, to within a hundredth of a millimetre.
"""

from __future__ import annotations

import like_keras as lk
from examples.synced import cell
from examples.synced.msgs import Frame, JointReading, Pairing
from like_keras.synced import tally


class GraspFromFrame(lk.Component):
    frame = lk.In(Frame, queue=4)  # leads: one call per frame
    joints = lk.In(JointReading, at="frame", match="interpolate", within=0.020)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return Pairing(frame=frame.number, frame_stamp=frame.stamp, joints_stamp=joints.stamp,
                       position_m=joints.position_m)


def main() -> None:
    system = lk.System("cell")
    arm, cable = cell.sources(system)
    grasp = system.add(GraspFromFrame(), "grasp", frame=cable.arrived, joints=arm.joints)
    keeper, pairs = cell.keep(Pairing)
    system.add(keeper, "keep", item=grasp.pairing)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.arm, hz=cell.ARM_HZ)
    dep.place(system.camera, hz=cell.CAMERA_HZ)
    dep.place(system.cable, hz=cell.STEP_HZ)
    dep.place(system.grasp, hz=10)  # ten joint readings arrive per step: none is missed
    dep.place(system.keep)
    rule = dep.describe()["components"]["cell.grasp"]["ports"]["joints"]["synced"]
    dep.start(until=0.6)
    dep.stop()
    print(f"describe() shows the rule on the port: joints {rule}")
    print("frame   shutter at   joints given for   tool position given   the truth   off by")
    for pair in pairs:
        print(f"{pair.frame:>5}   {pair.frame_stamp:8.4f} s   {pair.joints_stamp:14.4f} s   {1e3 * pair.position_m:16.2f} mm"
              f"   {1e3 * cell.truth_m(pair.frame_stamp):6.2f} mm   {cell.error_mm(pair):4.2f} mm")
    counted = tally(grasp)
    print(f"matched {counted['matched']}, skipped {counted['skipped'] or 'none'}, "
          f"joint readings still remembered: {counted['remembered']['joints']}")


if __name__ == "__main__":
    main()
