import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/ScanPair")
@dataclasses.dataclass(frozen=True)
class ScanPair:
    """Two scans taken within a tolerance of each other."""

    left_stamp: float
    right_stamp: float
    left_m: float
    right_m: float
