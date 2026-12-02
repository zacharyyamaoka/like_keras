import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    """One camera frame. `stamp` is when the shutter fired, not when the frame arrived."""

    stamp: float
    number: int
