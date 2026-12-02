import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Level")
@dataclasses.dataclass(frozen=True)
class Level:
    """How full a tank is, in percent."""

    percent: float
