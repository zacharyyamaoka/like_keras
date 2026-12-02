import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/PickOutcome")
@dataclasses.dataclass(frozen=True)
class PickOutcome:
    """How a pick step ended: success, or the reason it failed."""

    success: bool
    reason: str = ""
