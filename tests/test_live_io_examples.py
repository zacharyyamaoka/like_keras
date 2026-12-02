"""Every live_io example runs, and examples/live_io/README.md shows what each one really prints.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_live_io_examples.py

The README is generated (`python -m examples.live_io --write-readme`): each example's recipe is its source and each
output block is a real run, so a change that moves an example's output fails here until the README is written again.
"""

from __future__ import annotations

import importlib

import pytest

from examples.live_io import __main__ as runner
from like_keras.live_io import how

README = runner.HERE / "README.md"


@pytest.mark.parametrize("name", runner.EXAMPLES)
def test_an_example_prints_what_the_readme_shows(name):
    printed = runner.printed(name)
    assert printed.strip(), "an example that prints nothing shows nothing"
    assert f"```\n{printed}```" in README.read_text(encoding="utf-8")


def test_the_readme_is_the_generated_one():
    assert README.read_text(encoding="utf-8") == runner.readme(), "run: python -m examples.live_io --write-readme"


def test_every_example_recipe_is_built_not_threaded():
    """The examples are what gets copied: each recipe in them is one the build step can follow."""
    for name in runner.EXAMPLES:
        module = importlib.import_module(f"examples.live_io.{name}")
        for owner in vars(module).values():
            if isinstance(owner, type) and owner.__module__ == module.__name__ and hasattr(owner, "_lk_live"):
                assert how(owner).runs_as in ("generator", "your own yield"), f"{name}.{owner.__name__}: {how(owner)}"
