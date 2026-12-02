import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Frame")
@dataclasses.dataclass(frozen=True)
class Frame:
    """One camera frame: the `tag` of the trigger that asked for it, and its size."""

    tag: int
    pixels: int
