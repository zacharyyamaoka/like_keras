import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/ServoAck")
@dataclasses.dataclass(frozen=True)
class ServoAck:
    """A servo's answer to a config: accepted or not, and why not."""

    ok: bool
    reason: str = ""
