import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/Pairing")
@dataclasses.dataclass(frozen=True)
class Pairing:
    """What a consumer paired: a frame, and the joint reading it was given for it."""

    frame: int
    frame_stamp: float
    joints_stamp: float
    position_m: float
