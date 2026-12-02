import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/BeltReading")
@dataclasses.dataclass(frozen=True)
class BeltReading:
    """How far the belt has travelled, in metres, at `stamp`."""

    stamp: float
    travel_m: float
