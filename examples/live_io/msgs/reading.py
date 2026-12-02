import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Reading")
@dataclasses.dataclass(frozen=True)
class Reading:
    """The angle a servo reports, in degrees."""

    angle_deg: float
