"""One-shot CLI: one command onto the robot's user stream, then the replies until it settles.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.cli --variant 2 home

Its verbs are the ONE skills table (`home`, `swing`, `stop`, `estop`, `jog 40`, `status`, ...), the same as the chat's
slash commands and the SDK's methods. It sends the command as a slash line on the same stream (V2's edge turns it into
a CommandRequest), ticks the twin until the request is done, refused or answered, and prints the transcript.
"""

from __future__ import annotations

import argparse

from examples.user_text.common import SKILLS
from examples.user_text.sdk import Robot


def verbs() -> list[str]:
    return list(SKILLS)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Send one command to the pendulum twin over its user stream.")
    parser.add_argument("--variant", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--as", dest="source", default="zach")
    parser.add_argument("--wait", type=float, default=5.0, help="seconds of twin time to wait for it to settle")
    commands = parser.add_subparsers(dest="verb", required=True, metavar="command")
    for skill in SKILLS.values():
        command = commands.add_parser(skill.verb, help=skill.help)
        if skill.takes:
            command.add_argument("value", type=float, help=skill.takes)
    args = parser.parse_args(argv)
    robot = Robot(variant=args.variant, source=args.source)
    key = robot.request(args.verb, *((args.value,) if SKILLS[args.verb].takes else ()))
    robot.wait_for(key, timeout_s=args.wait)
    for line in robot.transcript:
        print(line)
    print(f"angle {robot.angle_deg:.1f}°")


if __name__ == "__main__":
    main()
