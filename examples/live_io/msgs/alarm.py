import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Alarm")
@dataclasses.dataclass(frozen=True)
class Alarm:
    """Raised when a level passes its limit."""

    percent: float
    limit: float
