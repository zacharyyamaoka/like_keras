"""A mobile base, read like gym: `observation = base.update(base_velocity=action)`, a navigator choosing each action.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.mobile_base_nav

`DeliveryBase(lk.System)` is the environment: its drive interface (wheels + lidar, `hardware="twin"` or `"real"`,
swapped whole) and a `LandmarkLocalizer` that fuses wheel odometry with the lidar's view of known landmarks. One
`update(base_velocity=...)` is one step, and what it returns is the observation (`base_pose`, `lidar_scan`).
`WaypointNavigator` is the agent: a component of its own, called the same way. WHY the gym shape (Zach, 2026-11-29:
"If we can make the top level design look almost like gym is awesome"): the loop reads obs -> action -> obs, and
placed, the same two boxes are wired `base(navigator.o.base_velocity)` with no change to either.

STAND-IN: the twin's physics (a unicycle, wheel odometry 4 % long) and the lidar (landmark points, no clutter).
"""

from __future__ import annotations

import dataclasses
import math
from typing import NamedTuple

import numpy as np
from robot_msgs.control import BackendUnavailable
from robot_msgs.geometry import Pose2D, Twist, Vector3
from robot_msgs.sensor import PointCloud

import like_keras as lk
from like_keras.system import snapshot

DT = 0.1  # s per step
LANDMARKS = ((2.0, 0.0), (2.0, 2.0), (0.0, 2.0))  # map frame, metres: the posts the lidar sees


class TwinDriveHwi(lk.Component):
    """STAND-IN drive: integrates the commanded twist, reports wheel odometry that reads 4 % long, and a lidar."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        odometry_scale: float = 1.04  # the wheels' radius error: odometry drifts, the localizer must correct it
        lidar_range_m: float = 3.0

    @dataclasses.dataclass
    class State:
        true_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)  # the twin's ground truth: never sent as an estimate
        odometry: tuple[float, float, float] = (0.0, 0.0, 0.0)

    class DriveOut(NamedTuple):
        wheel_odometry: Pose2D
        lidar_scan: PointCloud

    def on_base_velocity(self, base_velocity: Twist) -> DriveOut:
        speed, turn = base_velocity.linear.x, base_velocity.angular.z
        x, y, heading = self.state.true_pose
        heading += turn * DT
        self.state.true_pose = (x + speed * math.cos(heading) * DT, y + speed * math.sin(heading) * DT, heading)
        odometry_x, odometry_y, _ = self.state.odometry
        travelled = speed * self.config.odometry_scale * DT
        self.state.odometry = (odometry_x + travelled * math.cos(heading), odometry_y + travelled * math.sin(heading),
                               heading)
        x, y, heading = self.state.true_pose
        seen = []
        for landmark_x, landmark_y in LANDMARKS:
            along, across = landmark_x - x, landmark_y - y
            if math.hypot(along, across) <= self.config.lidar_range_m:
                seen.append((along * math.cos(heading) + across * math.sin(heading),
                             -along * math.sin(heading) + across * math.cos(heading), 0.0))
        return self.DriveOut(wheel_odometry=Pose2D(x=self.state.odometry[0], y=self.state.odometry[1], theta=heading),
                             lidar_scan=PointCloud(points=np.array(seen).reshape(-1, 3)))


class RealDriveHwi(lk.Component):
    def activate(self) -> None:
        raise BackendUnavailable("the drive is real (wheel controllers + lidar): this example opens no device. "
                                 "Fix: hardware='twin'")

    class DriveOut(NamedTuple):
        wheel_odometry: Pose2D
        lidar_scan: PointCloud

    def on_base_velocity(self, base_velocity: Twist) -> DriveOut:
        raise BackendUnavailable("never reached")


HARDWARE = {"twin": TwinDriveHwi, "real": RealDriveHwi}


class LandmarkLocalizer(lk.Component):
    """Odometry for the motion, the lidar's landmarks to pull the estimate back: a fixed-gain correction.
    STAND-IN for a real SLAM / AMCL: the landmark map is given (Config), and only position is corrected."""

    lidar_scan = lk.In(PointCloud)

    @dataclasses.dataclass(frozen=True)
    class Config:
        correction_gain: float = 0.3
        landmarks: tuple[tuple[float, float], ...] = LANDMARKS

    @dataclasses.dataclass
    class State:
        pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
        last_odometry: tuple[float, float, float] = (0.0, 0.0, 0.0)
        corrections: int = 0

    def on_lidar_scan(self, lidar_scan: PointCloud) -> None:
        x, y, heading = self.state.pose
        offsets = []
        for along, across, _ in np.asarray(lidar_scan.points):
            seen_x = x + along * math.cos(heading) - across * math.sin(heading)
            seen_y = y + along * math.sin(heading) + across * math.cos(heading)
            nearest = min(self.config.landmarks, key=lambda mark: math.dist(mark, (seen_x, seen_y)))
            offsets.append((nearest[0] - seen_x, nearest[1] - seen_y))
        if offsets:
            gain = self.config.correction_gain
            self.state.pose = (x + gain * float(np.mean([o[0] for o in offsets])),
                               y + gain * float(np.mean([o[1] for o in offsets])), heading)
            self.state.corrections += 1

    class PoseOut(NamedTuple):
        base_pose: Pose2D

    def on_wheel_odometry(self, wheel_odometry: Pose2D) -> PoseOut:
        last_x, last_y, _ = self.state.last_odometry
        x, y, _ = self.state.pose
        self.state.pose = (x + wheel_odometry.x - last_x, y + wheel_odometry.y - last_y, wheel_odometry.theta)
        self.state.last_odometry = (wheel_odometry.x, wheel_odometry.y, wheel_odometry.theta)
        return self.PoseOut(base_pose=Pose2D(x=self.state.pose[0], y=self.state.pose[1], theta=self.state.pose[2]))


class DeliveryBase(lk.System):
    """The environment: a velocity in, the localized pose and the lidar scan out."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        hardware: str = "twin"
        localizer: LandmarkLocalizer.Config = LandmarkLocalizer.Config()

    class DeliveryBaseOut(NamedTuple):
        base_pose: Pose2D
        lidar_scan: PointCloud

    def __call__(self, base_velocity: Twist) -> DeliveryBaseOut:
        drive_hw, localizer = HARDWARE[self.config.hardware](), LandmarkLocalizer(config=self.config.localizer)
        drive_hw_out = drive_hw(base_velocity)
        # WHY scan before odometry: the correction lands on this step's prediction (callbacks run in definition order)
        localizer_out = localizer(drive_hw_out.lidar_scan, drive_hw_out.wheel_odometry)
        return self.DeliveryBaseOut(base_pose=localizer_out.base_pose, lidar_scan=drive_hw_out.lidar_scan)


class WaypointNavigator(lk.Component):
    """The agent: turn toward the next waypoint, drive, slow down on arrival, then the next."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        waypoints: tuple[tuple[float, float], ...] = ((1.5, 0.0), (1.5, 1.5), (0.0, 1.5))
        arrive_m: float = 0.08
        max_speed_m_s: float = 0.5
        turn_gain: float = 2.0

    @dataclasses.dataclass
    class State:
        waypoint_index: int = 0
        status: str = "driving"  # driving | arrived

    class VelocityOut(NamedTuple):
        base_velocity: Twist

    def on_base_pose(self, base_pose: Pose2D) -> VelocityOut:
        config, state = self.config, self.state
        if state.waypoint_index >= len(config.waypoints):
            state.status = "arrived"
            return self.VelocityOut(base_velocity=Twist())
        goal_x, goal_y = config.waypoints[state.waypoint_index]
        distance = math.hypot(goal_x - base_pose.x, goal_y - base_pose.y)
        if distance < config.arrive_m:
            state.waypoint_index += 1
            return self.VelocityOut(base_velocity=Twist())
        bearing = math.atan2(goal_y - base_pose.y, goal_x - base_pose.x) - base_pose.theta
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        speed = min(config.max_speed_m_s, distance) * max(0.0, math.cos(bearing))
        return self.VelocityOut(base_velocity=Twist(linear=Vector3(x=speed), angular=Vector3(z=config.turn_gain * bearing)))


def main() -> None:
    print("== DeliveryBase on the twin, gym-style: observation = base.update(base_velocity=action)")
    for gain in (0.0, 0.3):
        # gain 0: odometry alone, for comparison; the same base, another config
        base = DeliveryBase(localizer=LandmarkLocalizer.Config(correction_gain=gain))
        navigator = WaypointNavigator()
        observation = base.update(base_velocity=Twist())
        for step in range(400):
            action = navigator.update(base_pose=observation.base_pose).base_velocity
            observation = base.update(base_velocity=action)
            if navigator.state.status == "arrived":
                break
        true_x, true_y, _ = snapshot(base)["drive_hw"].true_pose
        believed = observation.base_pose
        label = "odometry only" if gain == 0.0 else f"landmarks, gain {gain}"
        print(f"  {label:<20} arrived after {step + 1} steps ({(step + 1) * DT:.1f} s); believes "
              f"({believed.x:.2f}, {believed.y:.2f}), truly at ({true_x:.2f}, {true_y:.2f}): "
              f"off by {math.dist((believed.x, believed.y), (true_x, true_y)) * 100:.1f} cm")
    print(f"  the localizer carries: {snapshot(base)['localizer']}")
    print("== the real drive, same wiring")
    try:
        DeliveryBase(hardware="real").update(base_velocity=Twist())
    except BackendUnavailable as error:
        print(f"  refused: {error}")


if __name__ == "__main__":
    main()
