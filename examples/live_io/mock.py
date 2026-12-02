"""What the examples' mock components share. A mock is an ordinary like_keras component (a plain `forward`); only
the component under study is written as a recipe."""

from __future__ import annotations

import dataclasses
import json

import like_keras as lk
from examples.live_io.msgs import Ball


def say(component: lk.Component, text: str) -> None:
    """A mock's line in an example's transcript, laid out as a recipe's `self.print` lays out its own. WHY not
    self.print: that belongs to a live_io step; a plain forward logs, and here it also shows its line."""
    print(f"t={component.now():.3f} s  {component.log.name}  {text}")
    component.log.info("%s", text)


class Scribe(lk.Component):
    """Writes every ball it receives to `path`, one JSON line each: the time it was sent and its number. It steps
    once per ball (a queue input in a rate-less group), so on the logical clock `sent` is exact on every backend."""

    ball = lk.In(Ball, queue=64)

    @dataclasses.dataclass(frozen=True)
    class Config:
        path: str

    def activate(self):
        self.file = open(self.config.path, "a", encoding="utf-8")

    def forward(self, ball):
        self.file.write(json.dumps({"sent": self.now(), "rally": ball.rally}) + "\n")
        self.file.flush()

    def deactivate(self):
        self.file.close()
