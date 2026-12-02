import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Trigger")
@dataclasses.dataclass(frozen=True)
class Trigger:
    """Ask a camera for one frame. `tag` comes back on the frame, so a reply can be told from a late one."""

    tag: int
