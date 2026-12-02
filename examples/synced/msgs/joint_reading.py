from __future__ import annotations

import dataclasses

from examples.synced.msgs.catalogue import messages


@messages.message("synced/JointReading")
@dataclasses.dataclass(frozen=True)
class JointReading:
    """Where the tool was, in metres, at `stamp`. It says how to interpolate, so it can be matched with
    match="interpolate"."""

    stamp: float
    position_m: float

    def interpolate(self, other: JointReading, alpha: float) -> JointReading:
        return dataclasses.replace(self, position_m=self.position_m + alpha * (other.position_m - self.position_m))
