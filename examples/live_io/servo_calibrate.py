"""3. Calibrate a servo: send a config, wait for the acknowledgement, step through a few angles with a sleep
between them.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.servo_calibrate

What to see: the recipe is the procedure as a technician would write it down. `sleep` is on the component's clock,
so on the logical clock the whole calibration takes no wall time and gives the same numbers every run.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
from examples.live_io.mock import say
from examples.live_io.msgs import Calibration, Reading, ServoAck, ServoConfig, Target
from like_keras.live_io import live_io

HZ = 20


class Calibrator(lk.Component):
    """Configures the servo, moves it to `steps` angles `step_deg` apart, and reports the mean offset it read."""

    ack = lk.In(ServoAck)
    reading = lk.In(Reading)
    servo_config = lk.Out(ServoConfig)
    target = lk.Out(Target)
    calibration = lk.Out(Calibration)

    @dataclasses.dataclass(frozen=True)
    class Config:
        kp: float = 10.0
        limit_deg: float = 90.0
        steps: int = 3
        step_deg: float = 30.0
        settle_s: float = 0.5

    @live_io
    def forward(self):
        config = self.config
        self.print(f"sending the config (kp {config.kp:g}, limit {config.limit_deg:g} deg)")
        self.o.servo_config.publish(ServoConfig(kp=config.kp, limit_deg=config.limit_deg))
        ack = self.wait_for(self.i.ack, timeout=0.5)
        if ack is None or not ack.ok:
            self.print(f"not configured: {'no answer within 0.5 s' if ack is None else ack.reason}")
            return
        self.print("configured")
        offsets = []
        for step in range(1, config.steps + 1):
            angle = step * config.step_deg
            self.o.target.publish(Target(angle_deg=angle))
            self.sleep(config.settle_s)
            read = self.i.reading.read().angle_deg
            self.print(f"asked for {angle:5.1f} deg, read {read:5.1f} deg")
            offsets.append(read - angle)
        offset = sum(offsets) / len(offsets)
        self.print(f"offset {offset:+.2f} deg over {len(offsets)} angles")
        self.o.calibration.publish(Calibration(offset_deg=offset, samples=len(offsets)))


class MockServo(lk.Component):
    """A first-order servo that reads `offset_deg` high. It accepts a config whose limit is at most 120 deg."""

    servo_config = lk.In(ServoConfig, fresh=True)
    target = lk.In(Target)
    ack = lk.Out(ServoAck)
    reading = lk.Out(Reading)

    @dataclasses.dataclass(frozen=True)
    class Config:
        offset_deg: float = 1.5
        mute: bool = False

    def activate(self):
        self.angle, self.kp = 0.0, 0.0

    def forward(self, servo_config, target):
        ack = None
        if servo_config is not None and not self.config.mute:
            ok = servo_config.limit_deg <= 120.0
            ack = ServoAck(ok=ok, reason="" if ok else f"limit {servo_config.limit_deg:g} deg is past 120 deg")
            self.kp = servo_config.kp if ok else 0.0
            say(self, "config accepted" if ok else f"config refused: {ack.reason}")
        if target is not None:
            self.angle += (target.angle_deg - self.angle) * min(1.0, self.kp * self.period())
        return ack, Reading(angle_deg=self.angle + self.config.offset_deg)


def bench(servo: dict | None = None, **calibrator) -> lk.System:
    system = lk.System("bench")
    calibrate = system.add(Calibrator(**calibrator), "calibrator")
    system.add(MockServo(**(servo or {})), "servo", servo_config=calibrate.servo_config, target=calibrate.target)
    system.wire(calibrate, ack=system.servo.ack, reading=system.servo.reading)
    return system


def run(until: float = 3.0, **options) -> None:
    system = bench(**options)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.calibrator, hz=HZ)
    dep.place(system.servo, hz=HZ)
    dep.start(until=until)
    dep.stop()


def main() -> None:
    print("A servo that reads 1.5 deg high:")
    run()
    print("\nA config the servo refuses:")
    run(limit_deg=150.0)
    print("\nA servo that never answers:")
    run(servo={"mute": True})


if __name__ == "__main__":
    main()
