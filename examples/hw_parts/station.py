"""The CAN 11 pendulum station as a part tree: `hw.pendulum.can11_hinge` (a servo) and `hw.link_camera` (a depth camera).

    hw = station.hardware_tree("mujoco")      # or "analytical": the same tree, another twin behind the servo
    seen = station.script(hw)                 # THE script; the same lines on lkp.attach_hardware(address, rd)

Every part is a stock one: the servo is robot_models' `HardwareInterfaceServo` over sim2real's MuJoCo twin of record or
its analytical twin (`HardwareInterface.from_robot_description`, the rack twin of record's parameters); the depth
camera is bam_ws intel_rgbd's `RealSenseDigitalTwin` (D435, MuJoCo cell scene) behind robot_models' `PartBase`, as
hardware_interface_agent's conformance probe wraps it (15/15 there). robot_components.hardware wraps them and holds no part logic.

The station description has no arm component yet (its servo hangs off the rack root), so `description()` groups the
servo under a `pendulum` arm here, as the S002 prototype does: hardware_interface_agent stock change S7.
"""

from __future__ import annotations

import dataclasses
import math
import os
import threading
from typing import Any

import numpy as np

assert os.environ.get("BAM_LANE_NO_DEVICES") == "1", "no device: run through examples/hw_parts/run.sh"

from robot_msgs.control import ServoCommand, ServoState
from robot_msgs.interaction import CommandRequest, UserResponse
from robot_msgs.sensor import CameraSettings
from robot_msgs.std import Header

import like_keras as lk
from robot_components import hardware as lkp

STEP_RAD = math.radians(5.0)  # the driver holds the joint 5 deg past where it found it
CAMERA_HZ = 10.0  # the D435 twin renders a frame in ~40 ms on this machine
SECONDS = 5.0  # the MuJoCo identify (350 plant steps) takes ~1.8 s of wall time and holds its group meanwhile


# ---------------------------------------------------------------------------------------------------- the description


def description() -> Any:
    """bam_rack_twin's CAN 11 station description, its servo (and the servo's insides) grouped under a `pendulum` arm."""
    from bam_rack_twin.description import station_description

    rd = station_description(11)
    by_id = {c.id: c for c in rd.components}
    servo = by_id["can11"]
    arm = dataclasses.replace(servo, id="pendulum", title="One-DOF pendulum arm (CAN 11)", type="arm", parameters={},
                              binds={}, part=None)
    components = [dataclasses.replace(c, parent="pendulum") if c.id == "can11" else c for c in rd.components]
    components.insert(components.index(next(c for c in components if c.id == "can11")), arm)
    return dataclasses.replace(rd, components=tuple(components))


# ---------------------------------------------------------------------------------------------------- the parts


def servo(backend: str) -> Any:
    """The CAN 11 hinge as a robot_models Servo on sim2real's twin of record: MuJoCo or analytical."""
    import robot_models.interfaces as rm
    from bam_rack_twin import schedule
    from robot_msgs.control import HardwareInterface
    from sim2real.hardware import AnalyticalConfig, MujocoConfig, pendulum

    config = {"mujoco": MujocoConfig, "analytical": AnalyticalConfig}[backend]()
    _, twin = schedule.record_twin(11)
    hw = HardwareInterface.from_robot_description(None, config, config=pendulum.ROBOT_CONFIG, parameters=twin)
    return rm.HardwareInterfaceServo(hw)


def d435_camera(name: str = "link_camera") -> Any:
    """bam_ws intel_rgbd's D435 twin as a robot_models rgbd Camera (manual exposure; its gain is in device units with no
    dB curve, so CameraSettings.gain is not supported). The wrapper of hardware_interface_agent probes/part_contracts.py.
    WHY the twin opens on the first read: MuJoCo's EGL context belongs to the thread that made it, and a part steps
    on its group's thread."""
    import robot_models.interfaces as rm
    from intel_rgbd.records import RgbdConfig
    from intel_rgbd.twin import RealSenseDigitalTwin
    from robot_msgs.sensor import CameraInfo, Image

    unit_s = 100e-6  # D435 colour exposure: one device unit is ~100 us (intel_rgbd records.py)

    class D435Twin(rm.PartBase):
        settings_type = CameraSettings
        UTILITIES = rm.camera.UTILITIES
        kind = "rgbd"

        def __init__(self, name: str) -> None:
            super().__init__(name)
            self._stored, self._twin, self._thread = RgbdConfig().manual(), None, None

        @property
        def twin(self) -> Any:
            import threading

            if self._twin is None or self._thread != threading.get_ident():
                config = self._stored
                if self._twin is not None:  # made on another thread: carry its live settings to this one
                    config = self._twin.read_back()
                    self._twin.stop()
                self._twin, self._thread = RealSenseDigitalTwin(seed=0), threading.get_ident()
                self._twin.start(config)
            return self._twin

        def _read(self) -> Any:
            frame = self.twin.capture()
            header = Header(stamp=frame.timestamp_s, frame_id=f"{self.name}_color_optical")
            return rm.RgbdFrame(color=Image(data=frame.rgb, encoding="rgb8", header=header),
                                depth=Image(data=np.asarray(frame.depth_m, dtype=np.float32), encoding="32FC1",
                                            header=header), header=header)

        def camera_info(self) -> CameraInfo:
            i = self.twin.description.color_intrinsics
            return CameraInfo(width=i.width, height=i.height, k=[[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]])

        def _settings(self) -> CameraSettings:
            color = self.twin.read_back().color
            return CameraSettings(exposure_time=color.exposure * unit_s, white_balance=color.white_balance_k,
                                  auto_exposure=color.auto_exposure, auto_white_balance=color.auto_white_balance,
                                  frame_rate=float(color.fps))

        def _apply(self, changes: dict) -> None:
            if "frame_rate" in changes:
                raise ValueError("frame_rate is a stream shape: it is fixed while streaming")
            mapping = {"exposure_time": ("exposure", 1 / unit_s), "white_balance": ("white_balance_k", 1.0)}
            color = {mapping[k][0] if k in mapping else k: round(v * mapping[k][1]) if k in mapping else v
                     for k, v in changes.items()}
            config = self.twin.read_back()
            self.twin.apply(dataclasses.replace(config, color=dataclasses.replace(config.color, **color)))

        def _reset(self) -> None:
            self.twin.hardware_reset()
            self.twin.start(self._stored)

        def _identify(self) -> dict:
            frame = self.read()
            return {"width": frame.color.width, "height": frame.color.height}

        def _close(self) -> None:
            if self._twin is not None:
                self._twin.stop()

    return D435Twin(name)


def hardware_tree(backend: str = "mujoco", *, name: str | None = None) -> lkp.PartTree:
    """The station's part tree on `backend`: one description, the parts it names, nothing else."""
    return lkp.hardware(description(), {"can11": lambda: servo(backend), "link_camera": d435_camera},
                        name=name, hz=CAMERA_HZ)


def close(hw: lkp.PartTree) -> None:
    lkp.close_parts(hw)


# ---------------------------------------------------------------------------------------------------- the script


class Driver(lk.Component):
    """Holds the joint STEP_RAD past where it first read it; after 1 s asks it to identify itself (the wiggle)."""

    joint_state = lk.In(ServoState)
    response = lk.In(UserResponse, fresh=True)
    command = lk.Out(ServoCommand)
    request = lk.Out(CommandRequest)

    def activate(self) -> None:
        self.states, self.responses, self.start, self.asked, self.t0 = [], [], None, False, None
        self.answered, self.times = threading.Event(), []

    def forward(self, joint_state, response):
        if response is not None:
            self.responses.append(response)
            if response.request_id == "identify-1" and response.status in ("done", "refused"):
                self.answered.set()
        if joint_state is None:
            return None, None
        self.states.append(joint_state)
        self.times.append(self.now())  # the driver's step time: one clock for every run (a twin stamps its own)
        if self.start is None:
            self.start, self.t0 = float(joint_state.position[0]), self.now()
        ask = None
        if not self.asked and self.now() - self.t0 > 1.0:
            self.asked = True
            ask = CommandRequest(header=Header(stamp=self.now()), request_id="identify-1", source="station.script",
                                 text="identify", verb="identify")
        command = ServoCommand(name=joint_state.name, position=np.array([self.start + STEP_RAD]), velocity=np.zeros(1))
        return command, ask


class Tuner(lk.Component):
    """Sets the depth camera's exposure to 4 ms once; keeps the settings it reads back."""

    settings = lk.In(CameraSettings, fresh=True)
    configure = lk.Out(CameraSettings)

    def activate(self) -> None:
        self.seen, self.sent = [], False

    def forward(self, settings):
        if settings is not None:
            self.seen.append(settings)
        if self.sent:
            return None
        self.sent = True
        return CameraSettings(exposure_time=0.004)


class Frames(lk.Component):
    """Counts the camera frames that reach it (in-process; attached, frames stay in the core)."""

    frame = lk.In(object, fresh=True)

    def activate(self) -> None:
        self.frames = []

    def forward(self, frame):
        if frame is not None:
            self.frames.append(type(frame).__name__)


def script(hw: lkp.PartTree, seconds: float = SECONDS) -> dict:
    """THE script: drive the hinge, identify it, tune the camera, count frames. Unchanged in-process and attached."""
    with lk.System("station_script") as cell:
        driver, tuner, frames = Driver(), Tuner(), Frames()
        joint_out = hw.pendulum.can11_hinge(command=driver.command, utility_request=driver.request)
        driver(joint_state=joint_out.read, response=joint_out.utility_response)
        camera_out = hw.link_camera(configure=tuner.configure)
        tuner(settings=camera_out.settings)
        frames(frame=camera_out.read)
    dep = lk.Deployment(cell)
    dep.place(cell.driver, cell.tuner, cell.frames, hz=50)
    lkp.place_parts(dep, cell.hw)
    dep.start()
    # WHY wait for the answer, not a fixed time: the MuJoCo identify (350 plant steps) takes ~1.8 s of wall time
    # unloaded and much longer on a busy host; the script runs at least `seconds`, then until it is answered (<= 60 s)
    threading.Event().wait(seconds)
    driver.answered.wait(60.0)
    dep.stop()
    return {"start": driver.start, "states": driver.states, "times": driver.times, "responses": driver.responses, "settings": tuner.seen,
            "frames": frames.frames}


def check(seen: dict, *, frames: bool) -> dict:
    """What the script must have done, on any backend; returns the numbers the report prints."""
    states = [float(s.position[0]) for s in seen["states"]]
    final = states[-1] - seen["start"]
    assert final > 0.3 * STEP_RAD, f"moved {math.degrees(final):.2f} deg toward a {math.degrees(STEP_RAD):.1f} deg step"
    done = [r for r in seen["responses"] if r.request_id == "identify-1" and r.status == "done"]
    assert done, [(r.status, r.text) for r in seen["responses"]]
    result = lkp.utility_result(done[-1])
    assert result.ok and result.values["ticks"] == 300 and 5.0 < result.values["peak_to_peak_deg"] < 15.0, result
    assert seen["settings"] and seen["settings"][-1].exposure_time == 0.004, seen["settings"][-1:]
    if frames:
        assert seen["frames"] and set(seen["frames"]) == {"RgbdFrame"}, seen["frames"][:3]
    else:
        assert not seen["frames"]
    return {"moved_deg": round(math.degrees(final), 3), "states": len(states), "identify": dict(result.values),
            "exposure_time": seen["settings"][-1].exposure_time, "frames": len(seen["frames"])}
