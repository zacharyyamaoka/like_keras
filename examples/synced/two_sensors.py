"""3. Two sensors with no lead, matched within a tolerance.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.two_sensors

What to see: `@synced(within=0.010)` with no `on=`. Neither input sets the moment; the function runs on the first
pair of scans whose stamps are within 10 ms of each other (the ROS message_filters rule). The left sensor scans 20
times a second and the right one 25, so some scans have no partner: they are skipped, and counted.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
from examples.synced import cell
from examples.synced.msgs import Scan, ScanPair
from like_keras.synced import synced, tally


class Scanner(lk.Component):
    """A range sensor: one scan a step, stamped when it was taken."""

    scan = lk.Out(Scan)

    @dataclasses.dataclass(frozen=True)
    class Config:
        range_m: float = 1.0

    def forward(self):
        return Scan(stamp=self.now(), range_m=self.config.range_m)


class Width(lk.Component):
    left = lk.In(Scan)
    right = lk.In(Scan)
    pair = lk.Out(ScanPair)

    @synced(within=0.010)
    def forward(self, left, right):
        return ScanPair(left_stamp=left.stamp, right_stamp=right.stamp, left_m=left.range_m, right_m=right.range_m)


def main() -> None:
    system = lk.System("gate")
    left = system.add(Scanner(range_m=0.40), "left")
    right = system.add(Scanner(range_m=0.35), "right")
    width = system.add(Width(), "width", left=left.scan, right=right.scan)
    keeper, pairs = cell.keep(ScanPair)
    system.add(keeper, "keep", item=width.pair)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.left, hz=20)
    dep.place(system.right, hz=25)
    dep.place(system.width)
    dep.place(system.keep)
    dep.start(until=0.45)
    dep.stop()
    print("left scan at   right scan at   apart")
    for pair in pairs:
        print(f"{pair.left_stamp:10.3f} s   {pair.right_stamp:11.3f} s   {1e3 * abs(pair.left_stamp - pair.right_stamp):4.0f} ms")
    counted = tally(width)
    print(f"matched {counted['matched']}, skipped {counted['skipped'] or 'none'}")


if __name__ == "__main__":
    main()
