import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/Grasp")
@dataclasses.dataclass(frozen=True)
class Grasp:
    """What a grasp is found from: a frame, where the tool was when its shutter fired, and the belt reading held
    for that moment."""

    frame: int
    frame_stamp: float
    tool_m: float
    belt_stamp: float
    belt_m: float
