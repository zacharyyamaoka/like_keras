"""One like_keras component per robot part type, with the driver inside it: the outside contract, from the outside in.

    from like_keras.part_types import ServoComponent, CameraComponent, RgbdCameraComponent

    servo = ServoComponent(driver=GenericServo("hinge", model=...))     # or driver_moteus' MoteusServoPart: same class
    out = servo.update(command=ServoCommand(name=("hinge",), position=np.array([0.05])))
    out.servo_state, out.settings, out.diagnostics                      # robot_msgs messages, on typed ports

    camera = RgbdCameraComponent(driver=RealSenseCameraPart(...))       # GenericCamera(kind="rgbd") the same
    with lk.System("cell") as cell:                                     # wired like any component
        camera_out = camera(configure=tuner.configure)
        detector(image=camera_out.image, depth=camera_out.depth)

Zach, 2026-12-10: "for the outside contract, 100%, just working from the outside in as simple as possible, we should
just have the like keras component. And for each component, we should define like a camera component. And that's a
class that is subclassing component ... internally, you're now going to put the [moteus] driver basically within that.
... maybe you just make the ... drivers interchangeable. So if you just give it the [moteus] driver, it already
conforms ... And then internally, you're basically just forwarding ... the messages to and from the driver. And then
the component also does things like hold state. And ... we calculate the diagnostics in the component ... So the driver
kind of just provides the state, and then within the component, we can calculate diagnostics and stuff."

So each class here:
- **is a Component subclass with typed robot_msgs ports**, the same types robot_models' SERVO / CAMERA_RGB /
  CAMERA_RGBD contracts name (command and configure in; state, settings and diagnostics out; utilities as a request
  stream, as `like_keras.part` has them);
- **takes `driver=`**: any object with the calls of `ServoDriver` / `CameraDriver`, robot_models' part surface (PEP
  0005) minus `diagnostics()`. robot_models' generic driver (GenericServo, GenericCamera) is the reference; a vendor
  driver (driver_moteus, driver_realsense, driver_obsbot) conforms already, so swapping one is one argument;
- **forwards** each message to and from the driver untouched, **holds** the last state, settings and optics in its
  `State`, and **computes the diagnostics** from the driver's state with the pure rules `servo_finding` and
  `camera_finding` (a script can call them directly). It never asks the driver for its own diagnostics.

WHY no driver import, and no robot_models import (robot_models reports/contract-styles-2026-12-10.html, Proposal 1's
objection: robot_models must not import like_keras): the per-type components live here and depend only on robot_msgs
and a typing.Protocol, so robot_models and every driver stay free of like_keras, and like_keras of them.

Importing this module loads the standard library only; robot_msgs loads when a component runs (the lean core, A61).
`like_keras.part.part_component(part, contract)` is the older, generated path and still works.
"""

from __future__ import annotations

import dataclasses
import json
import time
from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

from like_keras.component import Component, In, Out, path

if TYPE_CHECKING:  # annotations only: robot_msgs loads when a component runs
    from robot_msgs.control import ServoCommand, ServoSettings, ServoState
    from robot_msgs.interaction import CommandRequest, UserResponse
    from robot_msgs.sensor import CameraInfo, CameraSettings, Image, RgbdFrame
    from robot_msgs.std import DiagnosticRecord

WRITE_DRY_RUN = (1.0,)  # CommandRequest.args of a dry run (like_keras.part's convention)

Finding = tuple[str, str, str]  # (level, code, message): one diagnostic rule's verdict; None is healthy


# ---------------------------------------------------------------------------------------------------- driver protocols


@runtime_checkable
class ServoDriver(Protocol):
    """What a ServoComponent needs from a driver: robot_models' servo outside (PEP 0005) minus diagnostics.
    `utilities()` / `run()` are used when present (the utility ports); `status()` names the diagnostics' mode."""

    name: str

    def read(self) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoSettings: ...

    def configure(self, changes: ServoSettings) -> ServoSettings: ...


@runtime_checkable
class CameraDriver(Protocol):
    """What a CameraComponent needs from a driver: robot_models' camera outside (PEP 0005) minus diagnostics. `read()`
    returns an Image, or an RgbdFrame (the component then sends its colour on `image` and its depth on `depth`)."""

    name: str

    def read(self) -> Image | RgbdFrame: ...

    def camera_info(self) -> CameraInfo: ...

    def settings(self) -> CameraSettings: ...

    def configure(self, changes: CameraSettings) -> CameraSettings: ...


DRIVER_CALLS = {ServoDriver: ("read", "command", "settings", "configure"),
                CameraDriver: ("read", "camera_info", "settings", "configure")}


# ---------------------------------------------------------------------------------------------------- diagnostic rules


def _first(values: Any) -> float | None:
    if values is None:
        return None
    flat = values.reshape(-1) if hasattr(values, "reshape") else list(values)
    return float(flat[0]) if len(flat) else None


def servo_finding(reading: ServoState | None, settings: ServoSettings | None, config: Any,
                  *, unchanged_steps: int) -> Finding | None:
    """The servo's health from its state alone: None when healthy, else the first rule that fires, worst first."""
    if reading is None:
        return "error", "NoState", "the driver returned no state"
    fault = _first(reading.fault)
    if fault:
        return "error", f"ServoFault.{int(fault)}", f"the driver reports fault {int(fault)}"
    temperature = _first(reading.temperature)
    if temperature is not None and temperature > config.max_temperature_c:
        return "warn", "OverTemperature", f"{temperature:.1f} C is over {config.max_temperature_c:.1f} C"
    if unchanged_steps >= config.stale_steps:
        return "warn", "StateStale", f"the state's stamp has not moved for {unchanged_steps} steps"
    effort, max_effort = _first(reading.effort), getattr(settings, "max_effort", None)
    if effort is not None and max_effort and abs(effort) >= config.saturation_fraction * max_effort:
        return "warn", "EffortSaturated", f"effort {effort:.3f} N.m is at its limit {max_effort:.3f} N.m"
    velocity, max_velocity = _first(reading.velocity), getattr(settings, "max_velocity", None)
    if velocity is not None and max_velocity and abs(velocity) > config.overspeed_fraction * max_velocity:
        return "warn", "OverSpeed", f"velocity {velocity:.3f} rad/s is over its limit {max_velocity:.3f} rad/s"
    return None


def camera_finding(image: Image | None, depth: Image | None, config: Any, *, unchanged_steps: int,
                   needs_depth: bool = False) -> Finding | None:
    """The camera's health from its frame alone: None when healthy, else the first rule that fires, worst first."""
    if image is None:
        return "error", "NoFrame", "the driver returned no frame"
    if needs_depth and depth is None:
        return "error", "NoDepth", "an RGBD camera's driver returned a frame without depth"
    if unchanged_steps >= config.stale_steps:
        return "warn", "FrameStale", f"the frame's stamp has not moved for {unchanged_steps} steps"
    data = image.data
    if data.size and data.min() == data.max():
        return "warn", "BlankImage", f"every pixel is {data.min()}: covered lens, dark scene or a dead stream"
    if depth is not None and depth.data.size:
        valid = float((depth.data > 0).mean())
        if valid < config.min_valid_depth_fraction:
            return "warn", "DepthMostlyInvalid", f"only {valid:.0%} of depth pixels are valid"
    return None


# ---------------------------------------------------------------------------------------------------- shared shell


class _DriverComponent(Component):
    """What every part-type component shares: the driver, the protocol check, the forwarding of calls (a refusal held
    and logged, never raised), the utility ports and the diagnostics record. Subclasses declare ports and `forward`."""

    _lk_protocol: type = ServoDriver

    def __init__(self, driver: Any = None, config: Any = None, **params: Any) -> None:
        Component.__init__(self, config, **params)
        self.__dict__["driver"] = driver

    def activate(self) -> None:
        driver = self.__dict__.get("driver")
        name = type(self).__name__
        if driver is None:
            raise RuntimeError(f"{path(self)} has no driver: build it with {name}(driver=...)")
        missing = [call for call in DRIVER_CALLS[self._lk_protocol] if not callable(getattr(driver, call, None))]
        if missing or not isinstance(getattr(driver, "name", None), str):
            raise TypeError(f"{name}(driver={type(driver).__name__}): the driver lacks {missing or ['name']} of "
                            f"{self._lk_protocol.__name__} ({', '.join(DRIVER_CALLS[self._lk_protocol])}, and a name)")
        self.__dict__["_lk_said"] = None
        self.__dict__["_lk_started"] = time.monotonic()

    def _call(self, what: str, call: Any, *args: Any, refusal: bool = True) -> tuple[Any, BaseException | None]:
        """One driver call. A refusal or fault is held in `state.refusal` (configure, command) and logged once, never
        raised: the group keeps serving its other ports, and the diagnostics say what state the driver is in."""
        try:
            return call(*args), None
        except Exception as error:  # noqa: BLE001  WHY: one bad command must not deactivate the part's group
            said = f"{what} refused: {type(error).__name__}: {error}"
            if refusal:
                self.state.refusal = said
            if said != self.__dict__.get("_lk_said"):
                self.__dict__["_lk_said"] = said
                self.log.error(said)
            return None, error

    def _utility(self, request: CommandRequest) -> UserResponse:
        """A utility request -> the driver's `run` -> a UserResponse ("done" or "refused"), as like_keras.part does."""
        from robot_msgs.interaction import UserResponse
        from robot_msgs.std import Header

        driver, name = self.driver, request.verb
        header = {"stamp": self.now(), "frame_id": driver.name}
        if not callable(getattr(driver, "run", None)):
            return UserResponse(header=Header(**header, meta={"utility": name}), request_id=request.request_id,
                                status="refused", text=f"{type(driver).__name__} offers no utilities")
        try:
            result = driver.run(name, dry_run=tuple(request.args[:1]) == WRITE_DRY_RUN)
        except (KeyError, ValueError, TypeError) as error:
            reason = error.args[0] if error.args else type(error).__name__
            return UserResponse(header=Header(**header, meta={"utility": name}), request_id=request.request_id,
                                status="refused", text=str(reason))
        meta = {"utility": result.name, "ok": json.dumps(result.ok), "dry_run": json.dumps(result.dry_run),
                **{f"value.{key}": json.dumps(value) for key, value in result.values.items()}}
        return UserResponse(header=Header(**header, meta=meta), request_id=request.request_id, status="done",
                            text=result.message)

    def _settings_after(self, configure: Any, ran: bool) -> Any:
        """Forward a configure; return the settings to publish (they may have changed), else None."""
        due = self.state.settings is None or ran
        if configure is not None:
            back, error = self._call("configure", self.driver.configure, configure)
            if error is None and back is not None:
                self.state.settings = back
                return back
            due = True  # a refused configure: what reads back now
        if not due:
            return None
        settings, _ = self._call("settings", self.driver.settings, refusal=False)
        if settings is not None:
            self.state.settings = settings
        return settings

    def _stamp(self, stamp: float | None) -> int:
        """Steps in a row the driver's stamp has not moved (0 when it moved)."""
        if stamp is not None and stamp == self.state.last_stamp:
            self.state.unchanged_steps += 1
        else:
            self.state.unchanged_steps = 0
        self.state.last_stamp = stamp
        return self.state.unchanged_steps

    def _diagnose(self, finding: Finding | None, read_error: BaseException | None) -> DiagnosticRecord:
        from robot_msgs.std import DiagnosticRecord, Header

        if read_error is not None:
            finding = "error", "ReadFailed", f"read() raised {type(read_error).__name__}: {read_error}"
        level, code, message = finding or ("ok", "", "")
        driver = self.driver
        status = getattr(driver, "status", None)
        mode = status() if callable(status) else "offline" if read_error is not None else "operational"
        period = self.period() or getattr(driver, "period_s", None) or 1.0
        record = DiagnosticRecord(header=Header(stamp=self.now()), path=driver.name, level=level, code=code,
                                  message=message, mode=mode, expected_period_s=float(period),
                                  uptime_s=max(0.0, time.monotonic() - self.__dict__["_lk_started"]))
        self.state.diagnostics = record
        self.health(level, code)
        return record

    def _outputs(self, values: dict[str, Any]) -> tuple[Any, ...]:
        return tuple(values.get(name) for name in type(self)._lk_outs)

    def __repr__(self) -> str:
        return f"{type(self).__name__}({path(self)!r}, driver={self.__dict__.get('driver')!r})"


# ---------------------------------------------------------------------------------------------------- the servo


class ServoComponent(_DriverComponent):
    """One servo on ports, any driver inside. `command` is latest (the newest command is applied every step, as a bus
    stream is); `configure` and `utility_request` are applied once. `settings` is published when it may have changed."""

    _lk_protocol = ServoDriver

    @dataclasses.dataclass(frozen=True)
    class Config:
        """The diagnostic rules' thresholds (the component's, never the driver's)."""

        max_temperature_c: float = 80.0  # WHY 80 C: moteus r4.11's derating starts at 50 C over a 30 C ambient
        saturation_fraction: float = 0.98  # |effort| at this fraction of max_effort or more: saturated
        overspeed_fraction: float = 1.1  # |velocity| over max_velocity by more than this: over speed
        stale_steps: int = 3  # steps in a row with the same state stamp: stale

    @dataclasses.dataclass
    class State:
        """What the component holds between steps (carried across a live replace, CONTRACT §15 A56)."""

        servo_state: Any = None  # the last ServoState forwarded
        settings: Any = None  # the last ServoSettings read back
        diagnostics: Any = None  # the last DiagnosticRecord computed
        refusal: str = ""  # this step's refused configure or command, "" when none
        last_stamp: float | None = None
        unchanged_steps: int = 0

    command = In("control/ServoCommand", optional=True)
    configure = In("control/ServoSettings", optional=True, fresh=True)
    utility_request = In("interaction/CommandRequest", optional=True, fresh=True)
    servo_state = Out("control/ServoState")
    settings = Out("control/ServoSettings")
    diagnostics = Out("std/DiagnosticRecord")
    utility_response = Out("interaction/UserResponse")

    def forward(self, command: ServoCommand | None, configure: ServoSettings | None,
                utility_request: CommandRequest | None) -> tuple[Any, ...]:
        driver, self.state.refusal = self.driver, ""
        response = self._utility(utility_request) if utility_request is not None else None
        settings = self._settings_after(configure, ran=response is not None)
        if command is not None:
            self._call("command", driver.command, command)
        reading, read_error = self._call("read", driver.read, refusal=False)
        if reading is not None:
            self.state.servo_state = reading
        unchanged = self._stamp(float(reading.header.stamp) if reading is not None else None)
        finding = servo_finding(reading, self.state.settings, self.config, unchanged_steps=unchanged)
        diagnostics = self._diagnose(finding, read_error)
        return self._outputs({"servo_state": reading, "settings": settings, "diagnostics": diagnostics,
                              "utility_response": response})


# ---------------------------------------------------------------------------------------------------- the cameras


class CameraComponent(_DriverComponent):
    """One camera on ports, any driver inside, optics only: `image` is the colour frame (an RGBD driver's colour too).
    `camera_info` and `settings` are published when they may have changed (the first step, a configure, a utility).

    WHY no gimbal here: a PTZ camera's pan and tilt are joints, not optics; GimbalJoints is going away, and a gimbal is
    a servo-type component beside this one when it is needed (the OBSBOT's twin drives them through JOINT_MODEL)."""

    _lk_protocol = CameraDriver
    _lk_needs_depth = False

    @dataclasses.dataclass(frozen=True)
    class Config:
        """The diagnostic rules' thresholds (the component's, never the driver's)."""

        stale_steps: int = 3  # steps in a row with the same frame stamp: stale
        min_valid_depth_fraction: float = 0.5  # fewer valid (> 0 m) depth pixels than this: mostly invalid

    @dataclasses.dataclass
    class State:
        """What the component holds between steps."""

        image: Any = None  # the last colour Image forwarded
        depth: Any = None  # the last depth Image (an RGBD driver's)
        camera_info: Any = None  # the optics, as last read
        settings: Any = None  # the last CameraSettings read back
        diagnostics: Any = None
        refusal: str = ""
        last_stamp: float | None = None
        unchanged_steps: int = 0

    configure = In("sensor/CameraSettings", optional=True, fresh=True)
    utility_request = In("interaction/CommandRequest", optional=True, fresh=True)
    image = Out("sensor/Image")
    camera_info = Out("sensor/CameraInfo")
    settings = Out("sensor/CameraSettings")
    diagnostics = Out("std/DiagnosticRecord")
    utility_response = Out("interaction/UserResponse")

    def activate(self) -> None:
        super().activate()
        kind = getattr(self.driver, "kind", None)
        if self._lk_needs_depth and kind is not None and kind != "rgbd":
            raise TypeError(f"{type(self).__name__}(driver={type(self.driver).__name__}): the driver's kind is "
                            f"{kind!r}, not 'rgbd'. Fix: CameraComponent(driver=...) for a colour-only camera")

    def forward(self, configure: CameraSettings | None, utility_request: CommandRequest | None) -> tuple[Any, ...]:
        self.state.refusal = ""
        response = self._utility(utility_request) if utility_request is not None else None
        changed = configure is not None or response is not None or self.state.camera_info is None
        settings = self._settings_after(configure, ran=response is not None)
        info = None
        if changed:
            info, _ = self._call("camera_info", self.driver.camera_info, refusal=False)
            if info is not None:
                self.state.camera_info = info
        frame, read_error = self._call("read", self.driver.read, refusal=False)
        image, depth = (frame.color, frame.depth) if hasattr(frame, "color") else (frame, None)
        if image is not None:
            self.state.image, self.state.depth = image, depth
        unchanged = self._stamp(float(image.header.stamp) if image is not None else None)
        finding = camera_finding(image, depth, self.config, unchanged_steps=unchanged,
                                 needs_depth=self._lk_needs_depth)
        diagnostics = self._diagnose(finding, read_error)
        return self._outputs({"image": image, "depth": depth, "camera_info": info, "settings": settings,
                              "diagnostics": diagnostics, "utility_response": response})


class RgbdCameraComponent(CameraComponent):
    """A CameraComponent with a `depth` port: an RGBD driver's frame, split into its colour `image` and its `depth`.
    A driver whose `kind` is not "rgbd" is refused at activate."""

    _lk_needs_depth = True

    depth = Out("sensor/Image")


__all__ = ["CameraComponent", "CameraDriver", "RgbdCameraComponent", "ServoComponent", "ServoDriver", "camera_finding",
           "servo_finding"]
