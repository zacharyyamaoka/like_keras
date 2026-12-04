"""A Deployment is named `deployment`, never `dep`, where Zach reads it first.

WHY (Zach, /rate bad 2026-12-04, rate note `rate - Dec 4 2026, 4.37.14AM.md`): "Please stop using the dep. I don't
know what dep stands for make that more informative". The README is the page he and every new agent read first, so it
is pinned to zero; the rest of the repo is a ratchet (legacy `dep` may only go down; rename it when you touch it), and
the frozen ruler under kpi/ is left out because builders may not edit it.
"""

from __future__ import annotations

import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
DEP = re.compile(r"\bdep\b")
LEGACY_CEILING = 899  # src/ + examples/ + tests/ + docs/ (.py, .md) on 2026-12-04; lower it whenever you rename some


def count(paths) -> int:
    return sum(len(DEP.findall(path.read_text(errors="ignore"))) for path in paths)


def test_readme_names_a_deployment_deployment():
    hits = [line for line in (ROOT / "README.md").read_text().splitlines() if DEP.search(line)]
    assert hits == [], f"README.md still says `dep`: {hits[:3]}"


def test_legacy_dep_only_goes_down():
    files = [p for folder in ("src", "examples", "tests", "docs") for p in (ROOT / folder).rglob("*")
             if p.suffix in {".py", ".md"} and p.is_file() and p.name != pathlib.Path(__file__).name
             and ".venv" not in p.parts]  # WHY: an example's own env (uv run --directory) holds third-party code
    assert count(files) <= LEGACY_CEILING, "new `dep` added: name a Deployment `deployment`"
