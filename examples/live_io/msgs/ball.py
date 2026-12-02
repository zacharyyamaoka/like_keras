import dataclasses

from examples.live_io.msgs.catalogue import messages


@messages.message("live_io/Ball")
@dataclasses.dataclass(frozen=True)
class Ball:
    """A ping-pong ball: `rally` counts the hits so far."""

    rally: int

    def __str__(self) -> str:
        return f"ball {self.rally}"
