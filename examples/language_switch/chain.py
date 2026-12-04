"""The language line (CONTRACT §15 A68) as running code: the same chain run twice, once in Python, once in C++.

    source -> gain (k = 3) -> sink        each in a group of its own, 10 Hz in lockstep, on inproc

    python -m examples.language_switch.chain      # "python", then "cpp"; fails unless both sent the same bytes

Run it from the repository root, after cmake has built build/kpi/libcpp_gain.so. It needs a robot_msgs that has
`robot_msgs.language` (the reader of the rows).

- The one line is `language=` on the Deployment: `"python"` or `"cpp"`. Nothing else differs between the two runs.
- Which C++ side a node has is not written here. It is the `[[implementations]]` row of this repository's own
  robot-sdk.toml (the gain: kpi/tasks/cpp_gain/gain.cpp, held equal by kpi/polyglot/test_polyglot.py), read by
  `robot_msgs.language.find`, which like_keras reaches through the entry-point group `like_keras.implementations`.
- The source and the sink have no row, as new Python work has none: asked for C++ they stay Python and say why.

The parts are the polyglot chain's, used read-only (kpi/polyglot/parts.py).
"""

from __future__ import annotations

import hashlib
import importlib.metadata
import pathlib
import tempfile

import like_keras as lk
from like_keras import implementations

from kpi.polyglot.parts import JointGain, JointSink, JointSource

FIND = "robot_msgs.language:find"
K = 3.0  # WHY 3: neither side's default (2.0), so the numbers show the C++ side ran with the declared node's params
UNTIL = 1.95


def chain(language: str, sent: pathlib.Path) -> lk.Deployment:
    with lk.System("language_switch") as s:
        source, gain, sink = JointSource(), JointGain(k=K), JointSink(path=str(sent))
        gain(input=source.output)
        sink(input=gain.output)
    deployment = lk.Deployment(s, realtime=False, language=language)  # THE LINE: "python" | "cpp"
    deployment.place(source, process="source", hz=10)
    deployment.place(gain, process="gain", hz=10)  # WHY a group of its own: one group holds one language (CONTRACT §5.1)
    deployment.place(sink, process="sink")
    return deployment


def finder() -> str:
    """How like_keras finds `robot_msgs.language.find` in this process: robot_msgs' installed entry point, else one
    registered here. WHY registered here: a robot_msgs installed before `robot_msgs.language` existed lists nothing in
    the group, and like_keras imports no robot package to look; this is that package's one pyproject line, for this
    process only."""
    if any(point.value == FIND for point in importlib.metadata.entry_points(group=implementations.GROUP)):
        return "robot_msgs' installed entry point"
    installed = importlib.metadata.entry_points
    point = importlib.metadata.EntryPoint(name="robot_msgs", value=FIND, group=implementations.GROUP)
    importlib.metadata.entry_points = lambda **query: (
        [*installed(**query), point] if query.get("group") == implementations.GROUP else installed(**query))
    return "an entry point registered by this script (the installed robot_msgs lists none yet)"


def run(language: str, directory: pathlib.Path) -> dict:
    """The chain for `UNTIL` logical seconds with this word on the line: its datasheet rows and the bytes it sent."""
    sent = directory / f"{language}.jsonl"
    deployment = chain(language, sent)
    sheet = deployment.describe()["components"]
    try:
        deployment.start(until=UNTIL)
    finally:
        deployment.stop()
    return {"language": language, "sheet": sheet, "sent": sent.read_bytes()}


def report(result: dict) -> str:
    """describe()'s rows for one run: what was asked of each node, the language that ran, and why."""
    sheet, sent = result["sheet"], result["sent"].splitlines()
    switched = [node for node, entry in sheet.items() if entry.get("bound_by", "").startswith("language=")]
    lines = [f'language="{result["language"]}": {len(switched)} of {len(sheet)} nodes ran C++']
    for node, entry in sheet.items():
        asked = entry.get("asked", "python")
        lines.append(f"  {node:<22} asked {asked:<7} language {entry['language']:<7} {entry['impl']}")
        if "why" in entry:
            lines.append(f"  {'':<22} why: {entry['why']}")
    digest = hashlib.sha256(result["sent"]).hexdigest()[:16]
    lines.append(f"  sent {len(sent)} messages, sha256 {digest}; the third: {sent[2].decode()}")
    return "\n".join(lines)


def differs(python: dict, cpp: dict) -> str:
    """Why the two runs do not show the switch; "" when they do."""
    gain = cpp["sheet"]["language_switch.gain"]
    if any(entry["language"] != "python" for entry in python["sheet"].values()):
        return 'language="python" ran a node that is not Python'
    # WHY before the bytes: two runs that both ran Python are equal too, and prove nothing about C++
    if gain["language"] != "native":
        return f'language="cpp" left the gain in Python: {gain.get("why")}'
    if len(cpp["sent"].splitlines()) < 15 or cpp["sent"] != python["sent"]:
        return "the two runs sent different bytes"
    return ""


def main() -> None:
    print(f"finder: {finder()}")
    with tempfile.TemporaryDirectory(prefix="language_switch-") as scratch:
        python, cpp = (run(language, pathlib.Path(scratch)) for language in ("python", "cpp"))
    print(report(python))
    print(report(cpp))
    problem = differs(python, cpp)
    if problem:  # WHY not `assert`: python -O must not turn a failed comparison into a pass
        raise SystemExit(f"FAIL: {problem}")
    print(f"same outputs: {len(cpp['sent'].splitlines())} messages, byte for byte, with the gain in Python and in C++")


if __name__ == "__main__":
    main()
