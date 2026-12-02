"""Run every live_io example on the logical clock, or rewrite README.md from what they print.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io
    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io --write-readme
"""

from __future__ import annotations

import contextlib
import importlib
import inspect
import io
import pathlib
import sys
import textwrap

EXAMPLES = ("rally", "camera_trigger", "servo_calibrate", "pick_step", "watch_loop", "helpers_that_wait", "three_ways")
HERE = pathlib.Path(__file__).parent
RUN = "env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.live_io"


def printed(name: str) -> str:
    """What example `name` prints, from a real run."""
    module = importlib.import_module(f"examples.live_io.{name}")
    with contextlib.redirect_stdout(io.StringIO()) as out:
        module.main()
    return out.getvalue().rstrip() + "\n"


def recipe_of(name: str) -> str:
    """The source of the example's recipe: its @live_io step and the helper functions written beside it."""
    module = importlib.import_module(f"examples.live_io.{name}")
    parts = []
    for owner in vars(module).values():
        if inspect.isclass(owner) and owner.__module__ == module.__name__ and "_lk_live" in vars(owner):
            members = [member for member in vars(owner).values()
                       if inspect.isfunction(member) and member.__module__ == module.__name__
                       and member.__name__ not in ("activate", "deactivate")]
            members.sort(key=lambda member: inspect.unwrap(member).__code__.co_firstlineno)
            parts += [textwrap.dedent(inspect.getsource(inspect.unwrap(member))).rstrip() for member in members]
    helpers = [inspect.getsource(member).rstrip() for member in vars(module).values()
               if inspect.isfunction(member) and member.__module__ == module.__name__
               and member.__code__.co_argcount and member.__code__.co_varnames[0] == "self"]
    return "\n\n".join([*helpers, *parts])


def readme() -> str:
    from examples.live_io.readme import HEAD, TAIL

    sections = []
    for index, name in enumerate(EXAMPLES, 1):
        module = importlib.import_module(f"examples.live_io.{name}")
        title, _, rest = (module.__doc__ or name).strip().partition("\n\n")
        title = " ".join(title.split())
        see = " ".join(rest.split("What to see:", 1)[1].split()) if "What to see:" in rest else ""
        see = see[:1].upper() + see[1:]
        code = "" if name == "three_ways" else f"```python\n{recipe_of(name)}\n```\n\n"
        sections.append(f"## {title.rstrip('.')}\n\n{see}\n\n```bash\n{RUN}.{name}\n```\n\n{code}"
                        f"It prints:\n\n```\n{printed(name)}```\n")
        assert title.startswith(f"{index}. "), title
    return HEAD + "\n".join(sections) + TAIL


def main() -> None:
    if "--write-readme" in sys.argv:
        (HERE / "README.md").write_text(readme(), encoding="utf-8")
        print(f"wrote {HERE / 'README.md'}")
        return
    for name in EXAMPLES:
        print(f"===== examples.live_io.{name}")
        print(printed(name))


if __name__ == "__main__":
    main()
