import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/ServoConfig")
@dataclasses.dataclass(frozen=True)
class ServoConfig:
    """What a servo is configured with before it moves."""

    kp: float
    limit_deg: float
