import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/Scan")
@dataclasses.dataclass(frozen=True)
class Scan:
    """One reading of a range sensor, stamped when it was taken."""

    stamp: float
    range_m: float
