"""The language line (CONTRACT §15 A66): which side of a node runs, its Python reference or its C++ side.

like_keras names no domain and imports no robot package for this. Which C++ side a node has comes from installed
packages, through the entry-point group `like_keras.implementations` (the pattern `like_keras.catalogue` uses):

    [project.entry-points."like_keras.implementations"]
    robot_msgs = "robot_msgs.language:find"

Each entry names a `find(python, language) -> dict | None`, asked with a node's "module:qualname" and the word asked
("cpp"): a plain dict {"python", "language", "target", "arguments", "parity", "why"}; "target" is "" with "why" filled
when the row exists but does not count; None when the package declares no row for it. The rows themselves live in each
package's own robot-sdk.toml (`[[implementations]]`, read by robot_msgs.language).

Importing this module loads the standard library only.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Any

GROUP = "like_keras.implementations"
WORDS = ("python", "cpp")
NO_FINDER = f"no implementation finder is installed (entry-point group {GROUP!r} is empty)"


def finders() -> list[tuple[str, Callable[..., Any]]]:
    """(entry-point name, find) for every finder installed. WHY read per call, never cached: the group is read once
    per Deployment, so a package installed or a row added between two Deployments is seen by the second."""
    import importlib.metadata

    return [(point.name, point.load()) for point in importlib.metadata.entry_points(group=GROUP)]


def word(value: object) -> str:
    """`value` if it is a language word, else ValueError naming it and both words."""
    if value not in WORDS:
        raise ValueError(f"language {value!r} is not a language word. Fix: use one of {', '.join(map(repr, WORDS))}")
    return value  # type: ignore[return-value]


def asked(line: str | Mapping[str, str], node_path: str) -> str:
    """The word a word or a mapping asks of the node at `node_path` (below the top, "box.inner.third"): its own key,
    else its nearest dotted ancestor's (`box.inner_tail` is not under `box.inner`), else "*", else python."""
    if isinstance(line, str):
        return line
    parts = node_path.split(".")
    for end in range(len(parts), 0, -1):
        key = ".".join(parts[:end])
        if key in line:
            return line[key]
    return line.get("*", "python")


def find(python: str, language: str, installed: list[tuple[str, Callable[..., Any]]]) -> tuple[str, str]:
    """(target, why) for the node whose reference is `python`: target "" when the reference keeps running. The first
    finder whose row counts wins; else the first row's why; else no row."""
    if not installed:
        return "", NO_FINDER
    rows = [row for _, finder in installed if (row := finder(python, language)) is not None]
    for row in rows:
        if row.get("target"):
            return row["target"], row.get("why", "")
    if rows:
        return "", rows[0].get("why") or f"the {language} row for {python} does not count"
    names = ", ".join(name for name, _ in installed)
    return "", f"no C++ implementation declared for {python} (asked the finders installed: {names})"
