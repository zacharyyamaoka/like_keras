"""Component lifecycle, opt-in, on a running cell (CONTRACT §15 A88).

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.scenarios.managed_lifecycle

Three components share one deployment, each written at a different level of granularity:
- `Encoder`: forward only. It never hears about the lifecycle and behaves exactly as before A88.
- `Camera`: activate/deactivate only (today's two hooks): activate opens it, deactivate closes it.
- `Servo`: the full ROS 2 set, found by name: configure opens the port, activate enables torque, deactivate turns
  torque off with the port still open, cleanup closes the port, on_error decides whether a fault is recoverable.

The transcript shows start() configuring everything before activating anything (Nav2's order), the servo paused
alone while the encoder keeps counting, a manager pausing and resuming the servo and camera together, a bus fault
the servo recovers from through on_error, and stop() deactivating then cleaning up in reverse.

Zach, 2026-12-12: "the component doesn't need to do that. So we can still do the standard start/stop run etc. BUT if
this is like a lower level of granularity you can do"; "I like the 1 optional hooks that feels like what unity does.
we keep our fundamental classes pure". Sim only: no device is opened.
"""

from __future__ import annotations

import dataclasses
import time

import like_keras as lk

EVENTS: list[str] = []


class Encoder(lk.Component):
    """Forward only: counts ticks."""

    count = lk.Out(int)

    @dataclasses.dataclass
    class State:
        n: int = 0

    def forward(self):
        self.state.n += 1
        return self.state.n


class Camera(lk.Component):
    """Today's two hooks: activate opens the device, deactivate closes it."""

    count = lk.In(int)
    frame = lk.Out(int)

    def activate(self) -> None:
        EVENTS.append("camera.activate (open device)")

    def deactivate(self) -> None:
        EVENTS.append("camera.deactivate (close device)")

    def forward(self, count):
        return count  # None until the encoder's first count: None is not sent


class BusTimeout(RuntimeError):
    """The CAN bus did not answer in time: recoverable."""


class Servo(lk.Component):
    """The ROS 2 managed set, every hook optional and found by name."""

    count = lk.In(int)
    position = lk.Out(float)

    @dataclasses.dataclass
    class State:
        steps: int = 0
        fail_at: int = -1  # the step a bus timeout is injected at

    def configure(self) -> None:
        EVENTS.append("servo.configure (open CAN port)")

    def activate(self) -> None:
        EVENTS.append("servo.activate (torque on)")

    def deactivate(self) -> None:
        EVENTS.append("servo.deactivate (torque off, port stays open)")

    def cleanup(self) -> None:
        EVENTS.append("servo.cleanup (close CAN port)")

    def on_error(self, error) -> bool:
        EVENTS.append(f"servo.on_error({type(error).__name__}) -> {isinstance(error, BusTimeout)}")
        return isinstance(error, BusTimeout)

    def forward(self, count):
        self.state.steps += 1
        if self.state.steps == self.state.fail_at:
            raise BusTimeout("no reply from CAN id 11")
        return None if count is None else count * 0.001  # None: nothing heard from the encoder yet


def flush(title: str) -> None:
    print(f"\n# {title}")
    for event in EVENTS:
        print(f"  {event}")
    EVENTS.clear()


def show(deployment, encoder, servo) -> None:
    states = deployment.lifecycle.states()
    print("  states: " + ", ".join(f"{path.split('.')[-1]}={state}" for path, state in states.items()))
    print(f"  encoder steps {encoder.state.n}, servo steps {servo.state.steps}")


def main() -> None:
    system = lk.System("cell")
    encoder = system.add(Encoder(), "encoder")
    camera = system.add(Camera(), "camera", count=encoder.count)
    servo = system.add(Servo(), "servo", count=encoder.count)
    deployment = lk.Deployment(system)
    deployment.place(encoder, hz=200.0)
    deployment.place(camera, hz=100.0)
    deployment.place(servo, hz=200.0)
    print("lifecycle_hooks in the datasheet:",
          {path.split(".")[-1]: sheet["lifecycle_hooks"]
           for path, sheet in deployment.describe()["components"].items() if "lifecycle_hooks" in sheet})

    deployment.start()
    try:
        time.sleep(0.2)
        flush("start(): configure everything, then activate everything")
        show(deployment, encoder, servo)

        print("\n# lifecycle.set(servo, 'deactivate'): torque off, the encoder keeps counting")
        deployment.lifecycle.set(servo, "deactivate")
        before = (encoder.state.n, servo.state.steps)
        time.sleep(0.2)
        flush("events")
        print(f"  in 0.2 s: encoder +{encoder.state.n - before[0]} steps, servo +{servo.state.steps - before[1]} steps")
        deployment.lifecycle.set(servo, "activate")
        flush("lifecycle.set(servo, 'activate'): configure is not run again")

        arm = deployment.lifecycle.manager("arm", [camera, servo])
        arm.pause()
        flush("manager 'arm' pause(): deactivate in reverse order")
        show(deployment, encoder, servo)
        arm.resume()
        flush("manager 'arm' resume(): activate in order")

        try:
            deployment.lifecycle.set(servo, "cleanup")
        except lk.LifecycleRefused as refused:
            print(f"\n# an illegal transition is refused:\n  {refused}")

        servo.state.fail_at = servo.state.steps + 20
        time.sleep(0.3)
        flush("a bus timeout in forward: on_error -> True, back to unconfigured")
        show(deployment, encoder, servo)
        deployment.lifecycle.set(servo, "configure")
        deployment.lifecycle.set(servo, "activate")
        steps = servo.state.steps
        time.sleep(0.2)
        flush("configure + activate brings it back")
        print(f"  servo stepping again: +{servo.state.steps - steps} steps in 0.2 s")
    finally:
        deployment.stop()
    flush("stop(): deactivate in reverse, then clean up in reverse")


if __name__ == "__main__":
    main()
