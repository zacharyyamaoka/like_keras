"""2. Trigger a camera and wait for the frame, with a timeout and one retry.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io.camera_trigger

What to see: `shoot` is one request and one wait. The frame carries the tag of the trigger that asked for it, and
`where=` says which frame this wait is for, so a frame that arrives late (after its wait gave up) is skipped and is
never taken for the answer to the retry. Without the tag nobody could tell the two apart: that is the Correlation
Identifier of request-reply over one-way channels.
"""

from __future__ import annotations

import dataclasses

import like_keras as lk
from examples.live_io.mock import say
from examples.live_io.msgs import Frame, Trigger
from like_keras.live_io import live_io

HZ = 10


class Photographer(lk.Component):
    """Asks the camera for one frame; if none comes within 0.3 s it asks once more, then gives up."""

    frame = lk.In(Frame)
    trigger = lk.Out(Trigger)
    photo = lk.Out(Frame)

    def shoot(self, tag: int) -> Frame | None:
        self.print(f"trigger {tag}")
        self.o.trigger.publish(Trigger(tag))
        return self.wait_for(self.i.frame, timeout=0.3, where=lambda frame: frame.tag == tag)

    @live_io
    def forward(self):
        frame = self.shoot(tag=1)
        if frame is None:
            self.print("no frame within 0.3 s: one retry")
            frame = self.shoot(tag=2)
        if frame is None:
            self.print("the camera did not answer: giving up")
            return
        self.print(f"got frame {frame.tag} ({frame.pixels} px)")
        self.o.photo.publish(frame)


class MockCamera(lk.Component):
    """Answers each trigger with a frame `exposure_s` later. `drop_first` ignores that many triggers; `slow_first_s`
    makes the first frame take that long instead (a late reply); `dead` never answers."""

    trigger = lk.In(Trigger, fresh=True)
    frame = lk.Out(Frame)

    @dataclasses.dataclass(frozen=True)
    class Config:
        exposure_s: float = 0.1
        drop_first: int = 0
        slow_first_s: float = 0.0
        dead: bool = False

    def activate(self):
        self.seen, self.due = 0, []  # due: (the time the frame is ready, its tag)

    def forward(self, trigger):
        config = self.config
        if trigger is not None and not config.dead:
            self.seen += 1
            if self.seen <= config.drop_first:
                say(self, f"trigger {trigger.tag} lost")
            else:
                takes = config.slow_first_s if self.seen == 1 and config.slow_first_s else config.exposure_s
                self.due.append((self.now() + takes - 1e-9, trigger.tag))
        ready = [tag for at, tag in self.due if at <= self.now()]
        if not ready:
            return None
        self.due = [(at, tag) for at, tag in self.due if tag != ready[0]]
        say(self, f"frame {ready[0]} sent")
        return Frame(tag=ready[0], pixels=640 * 480)


def studio(**camera) -> lk.System:
    system = lk.System("studio")
    photographer = system.add(Photographer(), "photographer")
    system.add(MockCamera(**camera), "camera", trigger=photographer.trigger)
    system.wire(photographer, frame=system.camera.frame)
    return system


def run(until: float = 1.5, **camera) -> None:
    system = studio(**camera)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.photographer, hz=HZ)
    dep.place(system.camera, hz=HZ)
    dep.start(until=until)
    dep.stop()


def main() -> None:
    print("The camera answers:")
    run()
    print("\nThe first trigger is lost, the retry works:")
    run(drop_first=1)
    print("\nThe first frame is late (0.5 s): it arrives during the retry and is skipped:")
    run(slow_first_s=0.5)
    print("\nThe camera is dead:")
    run(dead=True)


if __name__ == "__main__":
    main()
