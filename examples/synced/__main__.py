"""Run every synced example on the logical clock, or rewrite README.md from what they print.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced
    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced --write-readme
"""

from __future__ import annotations

import contextlib
import importlib
import inspect
import io
import pathlib
import sys

EXAMPLES = ("frame_with_joints", "frame_with_belt", "two_sensors", "pairing_error")
HERE = pathlib.Path(__file__).parent
RUN = "env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced"


def printed(name: str) -> str:
    """What example `name` prints, from a real run."""
    module = importlib.import_module(f"examples.synced.{name}")
    with contextlib.redirect_stdout(io.StringIO()) as out:
        module.main()
    return out.getvalue().rstrip() + "\n"


def component_of(name: str) -> str:
    """The source of the example's synced component: the class whose inputs belong together."""
    module = importlib.import_module(f"examples.synced.{name}")
    return "\n\n\n".join(inspect.getsource(owner).rstrip() for owner in vars(module).values()
                         if inspect.isclass(owner) and owner.__module__ == module.__name__ and hasattr(owner, "_lk_sync"))


def about(name: str) -> tuple[str, str]:
    """(title, what to see) from the example's docstring."""
    doc = importlib.import_module(f"examples.synced.{name}").__doc__.strip()
    title, _, rest = doc.partition("\n\n")
    see = " ".join(rest.split("What to see:", 1)[1].split()) if "What to see:" in rest else ""
    return " ".join(title.split()).rstrip("."), see[:1].upper() + see[1:]


def readme() -> str:
    from examples.synced.readme import HEAD, TAIL

    sections = []
    for index, name in enumerate(EXAMPLES, 1):
        title, see = about(name)
        assert title.startswith(f"{index}. "), title
        code = component_of(name)
        code = f"```python\n{code}\n```\n\n" if code else ""
        sections.append(f"## {title}\n\n{see}\n\n```bash\n{RUN}.{name}\n```\n\n{code}It prints:\n\n```\n{printed(name)}```\n")
    return HEAD + "\n".join(sections) + TAIL


def main() -> None:
    if "--write-readme" in sys.argv:
        (HERE / "README.md").write_text(readme(), encoding="utf-8")
        print(f"wrote {HERE / 'README.md'}")
        return
    for name in EXAMPLES:
        print(f"===== examples.synced.{name}")
        print(printed(name))


if __name__ == "__main__":
    main()
