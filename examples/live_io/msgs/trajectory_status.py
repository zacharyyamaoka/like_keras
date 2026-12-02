import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/TrajectoryStatus")
@dataclasses.dataclass(frozen=True)
class TrajectoryStatus:
    """A trajectory controller's status, published every step as a level: the trajectory it is about and
    its state (idle, running, done or aborted)."""

    number: int
    state: str
