"""A tiny Python SDK over the same user stream: `Robot(variant=...)`, `robot.say(...)`, `robot.home()`, `robot.replies()`.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -c "from examples.user_text.sdk import Robot; r = Robot(variant=2); k = r.home(); r.step(2.0); print([x.text for x in r.replies()])"

The SDK holds no logic of its own: `say()` appends a line to the robot's user stream, exactly as the chat does, and
one method per skill (`home`, `swing`, `stop`, `estop`, ...) is generated from the ONE skills table, so the SDK, the
chat's slash commands and the CLI's verbs cannot drift. Nothing blocks: `step()` advances the twin, `replies()` reads
what the robot said since the last call; `wait_for()` is only a loop of the two.
"""

from __future__ import annotations

import importlib

from examples.user_text.common import DT, SKILLS, Driver, Frontend, ReplyLine, Skill

VARIANTS = {1: "v1_text_stream", 2: "v2_request_stream", 3: "v3_sensor_per_modality"}


def frontend_of(variant: int) -> Frontend:
    return importlib.import_module(f"examples.user_text.{VARIANTS[int(variant)]}").FRONTEND


def slash_line(verb: str, args: tuple[float, ...] = ()) -> str:
    """`("jog", (40,))` -> "/jog 40": the one spelling every front-end sends a command in."""
    return "/" + " ".join([verb, *(f"{arg:g}" for arg in args)])


class Robot:
    """One robot (a variant's System on the twin, or `hardware="real"`), spoken to as `source`."""

    def __init__(self, variant: int = 1, source: str = "zach", hardware: str = "twin",
                 angle_every_s: float = 0.5) -> None:
        self.driver = Driver(frontend_of(variant), hardware=hardware, angle_every_s=angle_every_s)
        self.source, self.read_replies = source, 0
        self.driver.run_for(2 * DT)  # its first joint reading, so the first /status can say where it is

    def say(self, text: str, source: str | None = None) -> str:
        """Append one line (slash command or free text) to the user stream. Returns the key its replies carry."""
        return self.driver.say(source or self.source, text)

    def request(self, verb: str, *args: float, source: str | None = None) -> str:
        if verb not in SKILLS:
            raise ValueError(f"no skill {verb!r}; the skills are {', '.join(SKILLS)}")
        return self.say(slash_line(verb, tuple(args)), source)

    def step(self, seconds: float = DT) -> None:
        """Advance the robot by `seconds` of ticks (at least one)."""
        self.driver.run_for(max(seconds, DT))

    def replies(self) -> list[ReplyLine]:
        """What the robot said since the last call."""
        new = self.driver.replies[self.read_replies:]
        self.read_replies = len(self.driver.replies)
        return new

    def wait_for(self, key: str, timeout_s: float = 5.0) -> list[ReplyLine]:
        """Tick until the request `key` is settled (done, refused or answered; running for a skill that never ends),
        or the timeout. Returns every reply to it."""
        for _ in range(round(timeout_s / DT)):
            about = [reply for reply in self.driver.replies if reply.about == key]
            verb = next((SKILLS[word] for reply in about for word in reply.text.split() if word in SKILLS), None)
            settled = {"done", "refused", "answer"} | ({"running"} if verb is not None and not verb.ends else set())
            if any(reply.text.split(":")[0] in settled for reply in about):
                return about
            self.driver.tick()
        return [reply for reply in self.driver.replies if reply.about == key]

    @property
    def angle_deg(self) -> float:
        return self.driver.angle_deg

    @property
    def transcript(self) -> list[str]:
        return self.driver.lines


def _skill_method(skill: Skill):
    def method(self: Robot, *args: float, source: str | None = None) -> str:
        return self.request(skill.verb, *args, source=source)

    method.__name__ = method.__qualname__ = skill.verb
    method.__doc__ = f"{skill.help}. Takes {skill.takes}." if skill.takes else f"{skill.help}."
    return method


for _skill in SKILLS.values():  # WHY generated: the SDK's methods ARE the skills table
    setattr(Robot, _skill.verb, _skill_method(_skill))
