import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Trajectory")
@dataclasses.dataclass(frozen=True)
class Trajectory:
    """A joint trajectory, reduced to what the pick step needs: its number and how long it takes."""

    number: int
    duration_s: float
