import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Calibration")
@dataclasses.dataclass(frozen=True)
class Calibration:
    """The result of a calibration: reported angle minus asked angle, averaged, in degrees."""

    offset_deg: float
    samples: int
