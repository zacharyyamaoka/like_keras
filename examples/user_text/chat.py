"""Chat with the pendulum: each line you type goes on the robot's user stream; it ticks at 50 Hz and prints replies.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.chat --variant 1

Slash commands like Claude Code's (`/home`, `/swing`, `/stop`, `/estop`, `/status`, `/jog 40`, `/help`, made from the
ONE skills table) or free text ("please go home", "where are you"). `@guest /swing` sends one line as another user;
`/as guest` switches who you are; `/quit` (or Ctrl-D) leaves. Piped stdin works too, for tests and replays: each line
is sent, then the twin runs `--every` seconds of simulated time (no waiting unless `--realtime`):

    printf '/status\\n@guest /swing\\nplease go home\\n' | env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python -m examples.user_text.chat --variant 2
"""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import time

from examples.user_text.common import DT, SKILLS
from examples.user_text.sdk import Robot


def slash_commands() -> list[str]:
    return [f"/{verb}" for verb in SKILLS]


class Chat:
    def __init__(self, robot: Robot, source: str) -> None:
        self.robot, self.source, self.printed, self.last_angle_line = robot, source, 0, ""
        self.quit = False

    def handle(self, line: str) -> None:
        """One typed line: a chat-only control (/as, /quit), or a line for the robot's stream."""
        line = line.strip()
        if not line:
            return
        if line in ("/quit", "/exit"):
            self.quit = True
            return
        if line.startswith("/as "):
            self.source = line.split(maxsplit=1)[1].strip()
            print(f"        (you are now {self.source})")
            return
        source = self.source
        if line.startswith("@") and " " in line:
            source, line = line[1:].split(" ", 1)
        self.robot.say(line, source=source)

    def flush(self, quiet_idle: bool) -> None:
        """Print the transcript lines the robot added since last time; while idle, drop repeated angle lines."""
        lines = self.robot.transcript
        for line in lines[self.printed:]:
            if " ..   " in line:
                angle_part = line.split(" ..   ", 1)[1]
                if quiet_idle and angle_part == self.last_angle_line:
                    continue
                self.last_angle_line = angle_part
            print(line, flush=True)
        self.printed = len(lines)


def main(argv: list[str] | None = None, stdin=None) -> None:
    parser = argparse.ArgumentParser(description="Chat with the pendulum twin over its user stream.")
    parser.add_argument("--variant", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--as", dest="source", default="zach", help="who you are (zach, goal_owner_agent, guest, ...)")
    parser.add_argument("--hz", type=float, default=1.0 / DT, help="robot tick rate when interactive")
    parser.add_argument("--every", type=float, default=1.0, help="piped: simulated seconds after each line")
    parser.add_argument("--linger", type=float, default=1.0, help="piped: simulated seconds after the last line")
    parser.add_argument("--realtime", action="store_true", help="piped: run at wall-clock speed")
    args = parser.parse_args(argv)
    stdin = stdin if stdin is not None else sys.stdin
    interactive = hasattr(stdin, "isatty") and stdin.isatty()
    robot = Robot(variant=args.variant, source=args.source, angle_every_s=1.0 if interactive else 0.5)
    chat = Chat(robot, args.source)
    print(f"== chat with the pendulum, variant {args.variant}, as {args.source}. Commands: "
          f"{' '.join(slash_commands())}; free text; @who line; /as who; /quit", flush=True)
    if not interactive:
        for line in stdin:
            chat.handle(line)
            if chat.quit:
                break
            run(robot, args.every, args.realtime)
            chat.flush(quiet_idle=False)
        run(robot, args.linger, args.realtime)
        chat.flush(quiet_idle=False)
        return
    lines: queue.Queue = queue.Queue()

    def read_lines() -> None:  # WHY a thread: the robot keeps ticking while you type
        for typed in stdin:
            lines.put(typed)
        lines.put("/quit")

    threading.Thread(target=read_lines, daemon=True).start()
    period, next_tick = 1.0 / args.hz, time.monotonic()
    while not chat.quit:
        while not lines.empty():
            chat.handle(lines.get())
        robot.step(DT)
        chat.flush(quiet_idle=True)
        next_tick += period
        time.sleep(max(0.0, next_tick - time.monotonic()))


def run(robot: Robot, seconds: float, realtime: bool) -> None:
    for _ in range(round(seconds / DT)):
        robot.step(DT)
        if realtime:
            time.sleep(DT)


if __name__ == "__main__":
    main()
