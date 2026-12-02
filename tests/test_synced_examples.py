"""Every synced example runs, and examples/synced/README.md shows what each one really prints.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_synced_examples.py

The README is generated (`python -m examples.synced --write-readme`): each component is its source and each output
block is a real run, so a change that moves an example's output fails here until the README is written again.
"""

from __future__ import annotations

import pytest

from examples.synced import __main__ as runner

README = runner.HERE / "README.md"


@pytest.mark.parametrize("name", runner.EXAMPLES)
def test_an_example_prints_what_the_readme_shows(name):
    printed = runner.printed(name)
    assert printed.strip(), "an example that prints nothing shows nothing"
    assert f"```\n{printed}```" in README.read_text(encoding="utf-8")


def test_the_readme_is_the_generated_one():
    assert README.read_text(encoding="utf-8") == runner.readme(), "run: python -m examples.synced --write-readme"


def test_the_side_by_side_example_shows_the_old_ways_worse_than_every_synced_rule():
    """The known truth, read back from what the example prints: typical error in mm per way of pairing."""
    typical = {}
    for line in runner.printed("pairing_error").splitlines():
        parts = line.split()
        if len(parts) >= 5 and parts[-1] == "mm" and parts[-3] == "mm":
            typical[" ".join(parts[:-5])] = float(parts[-4])
    assert len(typical) == 5
    before = [value for who, value in typical.items() if who.startswith("before")]
    after = [value for who, value in typical.items() if who.startswith("synced")]
    assert len(before) == 2 and len(after) == 3 and min(before) > 2 * max(after)
