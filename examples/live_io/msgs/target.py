import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Target")
@dataclasses.dataclass(frozen=True)
class Target:
    """The angle a servo is asked to go to, in degrees."""

    angle_deg: float
