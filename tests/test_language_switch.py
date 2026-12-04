"""CONTRACT §15 A68, the language line: `lk.Deployment(system, ..., bind=None, *, language=None, strict=False)`.

One line switches a deployment between each node's Python reference and its C++ side (Zach, 2026-12-02: "With 1 click
I want to be able to switch between running the code stack in cpp or python ... for the same inputs we get the same
outputs"; "eventually in a stable system most things in cpp and then the new things in python"). Committed failing
first: Deployment takes no `language` yet. What must hold:

- `language=None` and `"python"` change nothing: the datasheet is today's, with or without `bind=`, strict or not.
- `"cpp"` asks every node for its C++ side. Which side that is comes from the finders installed in the entry-point
  group `like_keras.implementations`: each a `find(python, language) -> dict | None`, asked with the node's
  "module:qualname"; robot_msgs registers `robot_msgs.language:find`. like_keras imports no robot package for it.
  The group and the rows are read for each Deployment: nothing is kept from one Deployment to the next.
- a node whose row counts runs the row's target in its place: `bound_by: "language=cpp"`, and `role`, the reference
  it stands in for, as a node bound by `bind=` has. A Component class, or a compiled block named by its .so path, is
  built with the declared node's params; a zero-argument function is called and returns the component
  (`lk.native(...)`). A compiled block is for a node placed in a group of its own. The target passes the port check
  `bind=` uses: name, direction, type, schema hash.
- every other node asked for C++ stays the declared Python node and its describe() row says so: `asked: "cpp"` and
  a `why` (no finder installed, no row, a row that does not count, ports that do not fit). Never silent.
  `strict=True` makes each of those one entry of the failure list describe() and start() raise.
- `bind=` wins: a node it binds, and everything under a box it binds, is not touched by `language`.
- a mapping names nodes by path (`{"*": "cpp", "arm.io": "python"}`): a node's own key, else its nearest dotted
  ancestor's, else "*", else python. An object with `choose(node_path, "module:qualname")` is a line too (robot_msgs'
  `Language`). A word other than "python" or "cpp" is refused when the Deployment is made.
- the same system sends the same numbers in Python and in C++ (the polyglot chain of kpi/polyglot).

All on the inproc backend. The tests that open a .so (the native row, the schema-hash case, the same-numbers run) read
build/kpi (cmake -S . -B build && cmake --build build): without it they fail, never skip.

    PYTHONPATH=src:<robot_msgs with robot_msgs.language>/src python -m pytest -q tests/test_language_switch.py
"""

from __future__ import annotations

import dataclasses
import importlib
import json
import pathlib
import re
import sys
import textwrap

import pytest
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

import like_keras as lk
from kpi.polyglot.parts import JointGain, JointSink, JointSource
from like_keras.record import read

REPO = pathlib.Path(__file__).resolve().parents[1]
BUILD = REPO / "build" / "kpi"
GROUP = "like_keras.implementations"
COUNTS = "C++ counts: {} is declared in /repo/robot-sdk.toml and held equal by test_cpp_parity.py"
NO_PARITY = 'no file matches parity = "tests/test_cpp_parity*.py" beside /repo/robot-sdk.toml'
GAIN = "kpi.polyglot.parts:JointGain"
K = 3.0  # neither side's default (2.0): the numbers and the datasheet show whose params ran


def me(name: str) -> str:
    """ "module:qualname" of something this file defines: what a node is asked by, and what a row names."""
    return f"{__name__}:{name}"


def built(name: str) -> pathlib.Path:
    path = BUILD / f"lib{name}.so"
    assert path.exists(), f"{path} is not built: cmake -S {REPO} -B {REPO / 'build'} && cmake --build {REPO / 'build'}"
    return path


# ---------------------------------------------------------------- the Python references and their C++ sides
# WHY each "C++ side" here adds to the stamp: it is a Python class standing in for a ctypes adapter, and a test tells
# which side ran from what was sent (1000 s for the clock, 10 s for the relay, 100 s for the sink).


class Clock(lk.Component):
    value = lk.Out(Header)

    def forward(self):
        return Header(stamp=self.now())


class ClockCpp(lk.Component):
    value = lk.Out(Header)

    def forward(self):
        return Header(stamp=1000.0 + self.now())


class Fixed(lk.Component):
    """A test double, bound with `bind=`."""

    value = lk.Out(Header)

    def forward(self):
        return Header(stamp=42.0)


class Relay(lk.Component):
    value = lk.In(Header)
    out = lk.Out(Header)

    def forward(self, value):
        return value


class RelayCpp(lk.Component):
    value = lk.In(Header)
    out = lk.Out(Header)

    def forward(self, value):
        return None if value is None else Header(stamp=value.stamp + 10.0)


class Sink(lk.Component):
    value = lk.In(Header)
    out = lk.Out(Header)

    def forward(self, value):
        return value


class SinkCpp(lk.Component):
    value = lk.In(Header)
    out = lk.Out(Header)

    def forward(self, value):
        return None if value is None else Header(stamp=value.stamp + 100.0)


class Scale(lk.Component):
    value = lk.In(Header)
    out = lk.Out(Header)

    @dataclasses.dataclass(frozen=True)
    class Params:
        k: float = 2.0

    def forward(self, value):
        return None if value is None else Header(stamp=self.params.k * value.stamp)


class ScaleCpp(lk.Component):
    """Scale's other side: the same params with another default, and 500 s added so a test sees it ran."""

    value = lk.In(Header)
    out = lk.Out(Header)

    @dataclasses.dataclass(frozen=True)
    class Params:
        k: float = 1.0

    def forward(self, value):
        return None if value is None else Header(stamp=self.params.k * value.stamp + 500.0)


EVERY = {me("Clock"): me("ClockCpp"), me("Relay"): me("RelayCpp"), me("Sink"): me("SinkCpp")}


# The polyglot gain (kpi/polyglot/parts.py: JointGain, input and output of sensor/JointState) and what a row may name
# for it. A zero-argument function returning the component is how a package names a compiled block.


def gain_so() -> lk.Component:
    return lk.native(built("cpp_gain"), config={"k": K})


def gain_built_against_another_robot_msgs() -> lk.Component:
    return lk.native(built("fake_native_skew"))  # kpi/miswire: JointGain's ports with another schema hash


class TakesK(lk.Component):
    """JointGain's params, so each class below can be built with the declared node's and only its ports differ."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        k: float = 2.0


class GainOutRenamed(TakesK):
    input = lk.In(JointState)
    out = lk.Out(JointState)

    def forward(self, input):
        return input


class GainOutIsAnInput(TakesK):
    input = lk.In(JointState)
    output = lk.In(JointState)

    def forward(self, input, output):
        return None


class GainOutIsAHeader(TakesK):
    input = lk.In(JointState)
    output = lk.Out(Header)

    def forward(self, input):
        return None


MISFITS = [
    pytest.param("GainOutRenamed", r"no port 'output'", id="name"),
    pytest.param("GainOutIsAnInput", r"output is In\[sensor/JointState\], the node's is Out\[sensor/JointState\]",
                 id="direction"),
    pytest.param("GainOutIsAHeader", r"output is Out\[std/Header\], the node's is Out\[sensor/JointState\]", id="type"),
    pytest.param("gain_built_against_another_robot_msgs", r"schema hash 0123456789abcdef", id="schema-hash"),
]


# ---------------------------------------------------------------- the systems


def line() -> lk.System:
    """source -> relay -> sink, three classes: one node for each answer a finder can give."""
    with lk.System("cell") as s:
        source, relay, sink = Clock(), Relay(), Sink()
        relay(value=source.value)
        sink(value=relay.out)
        s.expose(sink.out)
    return s


def boxed() -> lk.System:
    """source -> box(relay -> sink) -> tail: a node path can bind the whole box."""
    with lk.System("cell") as s:
        source = Clock()
        with lk.System("box") as box:
            relay, sink = Relay(), Sink()
            sink(value=relay.out)
            box.expose(relay.value, sink.out)
        box(value=source.value)
        tail = Sink()
        tail(value=box.out)
        s.expose(tail.out)
    return s


def nested() -> lk.System:
    """source -> box.first -> box.inner.second -> box.inner.third -> box.inner_tail: four Relays, one class, one row;
    only the line tells them apart. `inner_tail` is no node of `inner`, though its path starts with the same letters."""
    with lk.System("cell") as s:
        source = Clock()
        with lk.System("box") as box:
            first = Relay()
            with lk.System("inner") as inner:
                second, third = Relay(), Relay()
                third(value=second.out)
                inner.expose(second.value, third.out)
            inner(value=first.out)
            inner_tail = Relay()
            inner_tail(value=inner.out)
            box.expose(first.value, inner_tail.out)
        box(value=source.value)
        s.expose(box.out)
    return s


def deployed(system: lk.System, bind: dict | None = None, **language) -> lk.Deployment:
    """One group at 10 Hz in lockstep, as tests/test_p5_bind.py; `language` is language= and strict=."""
    deployment = lk.Deployment(system, realtime=False, bind=bind, **language)
    deployment.place(system, hz=10)
    return deployment


def stamps(deployment: lk.Deployment, path: pathlib.Path, until: float = 0.5) -> list[float]:
    from like_keras import codec

    deployment.record(path)
    deployment.start(until=until)
    deployment.stop()
    channels, messages = read(path)
    return [codec.decode(frame, Header).stamp for channel, _, frame in messages if channels[channel][0] == "cell.out"]


def chain(path: pathlib.Path, **language) -> tuple[lk.System, lk.Deployment]:
    """The polyglot chain (kpi/polyglot/test_polyglot.py): source -> gain (k = 3) -> sink, each in a group of its own,
    in lockstep. WHY the declared nodes are placed: placing a node means what runs there (tests/test_p5_bind.py), and
    a native .so needs a group of its own, which the gain has here whichever side runs."""
    s = lk.System("chain")
    source = s.add(JointSource(), "source")
    gain = s.add(JointGain(k=K), "gain", input=source.output)
    sink = s.add(JointSink(path=str(path)), "sink", input=gain.output)
    deployment = lk.Deployment(s, realtime=False, **language)
    deployment.place(source, process="source", hz=10)
    deployment.place(gain, process="gain", hz=10)
    deployment.place(sink, process="sink")
    return s, deployment


def problems(call) -> list[str]:
    """The entries of the failure list `call` (describe or start) raises: the `- <problem>` lines of its ValueError."""
    with pytest.raises(ValueError) as refused:
        call()
    return [entry[2:] for entry in str(refused.value).splitlines() if entry.startswith("- ")]


# ---------------------------------------------------------------- finders: what an installed package supplies


def rows(counting: dict[str, str], not_counting: dict[str, str] | None = None):
    """A finder with these rows, answering as robot_msgs.language.find does: the row as a plain dict, `target` ""
    with the `why` when the row exists but does not count, None when there is no row."""

    def find(python: str, language: str = "cpp") -> dict | None:
        row = {"python": python, "language": language, "arguments": {}, "parity": []}
        if language == "python":
            return {**row, "target": python, "why": "the line says python"}
        if python in counting:
            target = counting[python]
            return {**row, "target": target, "parity": ["tests/test_cpp_parity.py"], "why": COUNTS.format(target)}
        if python in (not_counting or {}):
            return {**row, "target": "", "why": not_counting[python]}
        return None

    return find


@pytest.fixture(autouse=True)
def installed(monkeypatch):
    """The entry points of the group `like_keras.implementations` as this test installs them (none to begin with),
    patched as tests/test_catalogue.py patches the catalogues': `installed(find)` is what a package's
    `[project.entry-points."like_keras.implementations"]` does."""
    import importlib.metadata

    points: list = []

    class Point:
        group = GROUP

        def __init__(self, name: str, finder) -> None:
            self.name, self.value, self._finder = name, f"{finder.__module__}:{finder.__qualname__}", finder

        def load(self):
            return self._finder

    def install(finder, name: str = "rows"):
        points.append(Point(name, finder))
        return finder

    real = importlib.metadata.entry_points
    monkeypatch.setattr(importlib.metadata, "entry_points",
                        lambda **query: list(points) if query.get("group") == GROUP else real(**query))
    return install


# ---------------------------------------------------------------- python, or no line at all


@pytest.mark.parametrize(("language", "strict"), [(None, False), ("python", False), (None, True), ("python", True)])
def test_no_language_and_python_change_nothing(language, strict, installed):
    installed(rows(EVERY))  # every node has a C++ side that counts: python must not take one
    today = deployed(line()).describe()
    assert "asked" not in today["components"]["cell.source"]
    assert deployed(line(), language=language, strict=strict).describe() == today
    profile = {Clock: Fixed()}
    bound = deployed(line(), profile).describe()
    assert bound["components"]["cell.source"]["bound_by"] == "bind[Clock]"
    assert deployed(line(), profile, language=language, strict=strict).describe() == bound


# ---------------------------------------------------------------- cpp: each node by its own row


def test_cpp_runs_each_node_whose_row_counts_and_says_why_the_rest_stay_python(tmp_path, installed):
    installed(rows({me("Clock"): me("ClockCpp")}, {me("Relay"): NO_PARITY}))  # and no row at all for Sink
    system = line()
    deployment = deployed(system, language="cpp")
    sheet = deployment.describe()["components"]
    assert {node: row["impl"] for node, row in sheet.items()} == {
        "cell.source": me("ClockCpp"), "cell.relay": me("Relay"), "cell.sink": me("Sink")}
    assert {node: row["asked"] for node, row in sheet.items()} == dict.fromkeys(sheet, "cpp")
    assert sheet["cell.source"]["bound_by"] == "language=cpp"
    assert COUNTS.format(me("ClockCpp")) in sheet["cell.source"]["why"]
    for node in ("cell.relay", "cell.sink"):  # asked for C++, runs Python, and the row says why
        assert sheet[node]["language"] == "python" and sheet[node].get("bound_by") != "language=cpp", sheet[node]
    assert NO_PARITY in sheet["cell.relay"]["why"]
    assert "no C++ implementation" in sheet["cell.sink"]["why"]
    assert isinstance(system.source, ClockCpp) and isinstance(system.relay, Relay) and isinstance(system.sink, Sink)
    assert stamps(deployment, tmp_path / "run.mcap")[:3] == [1000.0 + 0.0, 1000.0 + 0.1, 1000.0 + 0.2]


def test_strict_makes_each_node_that_would_not_run_cpp_one_problem_of_describe_and_start(installed):
    installed(rows({me("Clock"): me("ClockCpp")}, {me("Relay"): NO_PARITY}))
    deployment = deployed(line(), language="cpp", strict=True)  # made without a refusal: the problems are describe()'s
    for refused_by in (deployment.describe, lambda: deployment.start(until=0.3)):
        entries = problems(refused_by)
        assert len(entries) == 2, entries  # the relay and the sink; the source runs C++ as asked
        relay = [entry for entry in entries if NO_PARITY in entry]
        sink = [entry for entry in entries if NO_PARITY not in entry]
        assert len(relay) == 1 and re.search(r"\brelay\b", relay[0]), entries
        assert len(sink) == 1 and re.search(r"\bsink\b", sink[0]) and "no C++ implementation" in sink[0], entries
    deployment.stop()


def test_strict_is_satisfied_when_every_node_runs_what_was_asked(tmp_path, installed):
    installed(rows(EVERY))
    deployment = deployed(line(), language="cpp", strict=True)
    sheet = deployment.describe()["components"]
    assert {row["bound_by"] for row in sheet.values()} == {"language=cpp"}
    assert stamps(deployment, tmp_path / "run.mcap")[:2] == [1000.0 + 10.0 + 100.0, 1000.0 + 0.1 + 10.0 + 100.0]


def test_with_no_finder_installed_cpp_runs_python_and_every_row_says_so(tmp_path):
    system = line()
    deployment = deployed(system, language="cpp")
    sheet = deployment.describe()["components"]
    assert {node: row["impl"] for node, row in sheet.items()} == {
        "cell.source": me("Clock"), "cell.relay": me("Relay"), "cell.sink": me("Sink")}
    for node, row in sheet.items():
        assert row["asked"] == "cpp" and row["language"] == "python", node
        assert "no implementation finder is installed" in row["why"], node
        assert row.get("bound_by") != "language=cpp", node
    assert stamps(deployment, tmp_path / "run.mcap")[:3] == [0.0, 0.1, 0.2]
    strict = deployed(line(), language="cpp", strict=True)
    for refused_by in (strict.describe, lambda: strict.start(until=0.3)):
        with pytest.raises(ValueError, match="no implementation finder is installed"):
            refused_by()
    strict.stop()


# ---------------------------------------------------------------- bind= wins


@pytest.mark.parametrize(("key", "how"), [("source", 'bind["source"]'), (Clock, "bind[Clock]")],
                         ids=["node-path", "class"])
def test_bind_wins_over_language_for_the_node_it_binds(key, how, tmp_path, installed):
    installed(rows({**EVERY, me("Fixed"): me("ClockCpp")}))  # the bound double has a C++ side too: not taken either
    system = line()
    deployment = deployed(system, {key: Fixed()}, language="cpp")
    sheet = deployment.describe()["components"]
    assert {node: (row["impl"], row["bound_by"]) for node, row in sheet.items()} == {
        "cell.source": (me("Fixed"), how),
        "cell.relay": (me("RelayCpp"), "language=cpp"),
        "cell.sink": (me("SinkCpp"), "language=cpp"),
    }
    assert isinstance(system.source, Fixed)
    assert stamps(deployment, tmp_path / "run.mcap")[:2] == [42.0 + 10.0 + 100.0] * 2


def test_bind_wins_for_everything_under_a_box_it_binds(tmp_path, installed):
    installed(rows(EVERY))
    with lk.System("spare") as spare:  # what is bound in the box's place: the same two classes, both with rows
        relay, sink = Relay(), Sink()
        sink(value=relay.out)
        spare.expose(relay.value, sink.out)
    deployment = deployed(boxed(), {"box": spare}, language="cpp")
    sheet = deployment.describe()["components"]
    assert {node: (row["impl"], row["bound_by"]) for node, row in sheet.items()} == {
        "cell.source": (me("ClockCpp"), "language=cpp"),
        "cell.box.relay": (me("Relay"), 'bind["box"]'),
        "cell.box.sink": (me("Sink"), 'bind["box"]'),
        "cell.tail": (me("SinkCpp"), "language=cpp"),
    }
    assert stamps(deployment, tmp_path / "run.mcap")[:2] == [1000.0 + 100.0, 1000.0 + 0.1 + 100.0]


def test_strict_does_not_ask_the_leaves_of_a_box_bind_replaced(installed):
    # WHY: bind wins for everything under a box it binds (A68), so a leaf inside the DECLARED box is never asked for
    # C++. Here the declared box's relay has no row: if the line still asked it, strict=True would report a false
    # language_not_run for a node that is not even running. Without this test that rule could be dropped unseen.
    installed(rows({me("Clock"): me("ClockCpp"), me("Sink"): me("SinkCpp")}))  # Relay: no row
    with lk.System("spare") as spare:
        relay, sink = Relay(), Sink()
        sink(value=relay.out)
        spare.expose(relay.value, sink.out)
    deployment = deployed(boxed(), {"box": spare}, language="cpp", strict=True)
    sheet = deployment.describe()["components"]
    assert sheet["cell.box.relay"]["bound_by"] == 'bind["box"]'


# ---------------------------------------------------------------- the line as a mapping, and as an object


@pytest.mark.parametrize(
    ("language", "cpp", "first_stamp"),
    [
        ({"*": "python", "box": "cpp", "box.inner.third": "python"}, {"box.first", "box.inner.second", "box.inner_tail"},
         0.0 + 30.0),
        ({"*": "cpp", "box": "python", "box.inner": "cpp"}, {"source", "box.inner.second", "box.inner.third"},
         1000.0 + 20.0),
        ({"box.inner": "cpp"}, {"box.inner.second", "box.inner.third"}, 0.0 + 20.0),
    ],
    ids=["a-box-except-one-node", "an-inner-box-inside-a-python-box", "no-star-means-python"],
)
def test_a_mapping_names_nodes_and_the_nearest_dotted_ancestor_wins(language, cpp, first_stamp, tmp_path, installed):
    installed(rows(EVERY))  # every node has a C++ side that counts: only the line decides
    system = nested()
    deployment = deployed(system, language=language)
    sheet = deployment.describe()["components"]
    assert {node.removeprefix("cell.") for node, row in sheet.items() if row.get("bound_by") == "language=cpp"} == cpp
    for node, row in sheet.items():
        asked = "cpp" if node.removeprefix("cell.") in cpp else "python"
        assert row["impl"].endswith("Cpp") == (asked == "cpp"), node
        assert row.get("asked", "python") == asked, node
    assert isinstance(system.box.inner.second, RelayCpp)
    assert stamps(deployment, tmp_path / "run.mcap")[0] == first_stamp


@dataclasses.dataclass(frozen=True)
class Choice:
    """What a line's choose() hands back: the fields of robot_msgs.language.Choice."""

    part: str
    asked: str
    language: str  # what runs: "python" or "cpp"
    target: str
    why: str
    parity: tuple[str, ...] = ()
    arguments: dict = dataclasses.field(default_factory=dict)

    def load(self):
        module, _, name = self.target.partition(":")
        return getattr(importlib.import_module(module), name)


class Line:
    """Neither a word nor a mapping: an object with choose(node_path, "module:qualname"), as robot_msgs' Language is.
    It decides by node path, and keeps what it was offered."""

    def __init__(self, **cpp: str) -> None:
        self.cpp, self.offered = cpp, []

    def choose(self, part: str, python: str, **_) -> Choice:
        self.offered.append((part, python))
        if part in self.cpp:
            return Choice(part, "cpp", "cpp", self.cpp[part], COUNTS.format(self.cpp[part]), ("tests/test_cpp_parity.py",))
        return Choice(part, "cpp", "python", python, "no C++ implementation declared in /repo/robot-sdk.toml")


def test_an_object_with_choose_is_a_line_and_needs_no_finder(tmp_path):
    system = line()
    chooser = Line(source=me("ClockCpp"), sink=me("SinkCpp"))
    deployment = deployed(system, language=chooser)
    sheet = deployment.describe()["components"]
    assert {node: (row["impl"], row["asked"]) for node, row in sheet.items()} == {
        "cell.source": (me("ClockCpp"), "cpp"), "cell.relay": (me("Relay"), "cpp"), "cell.sink": (me("SinkCpp"), "cpp")}
    assert sheet["cell.source"]["bound_by"] == sheet["cell.sink"]["bound_by"] == "language=cpp"
    assert COUNTS.format(me("SinkCpp")) in sheet["cell.sink"]["why"]
    assert "no C++ implementation declared in /repo/robot-sdk.toml" in sheet["cell.relay"]["why"]  # the object's own
    assert sheet["cell.relay"].get("bound_by") != "language=cpp"
    # each node was offered by its path below the top and its own "module:qualname"
    assert {("source", me("Clock")), ("relay", me("Relay")), ("sink", me("Sink"))} <= set(chooser.offered)
    assert stamps(deployment, tmp_path / "run.mcap")[:2] == [1000.0 + 100.0, 1000.0 + 0.1 + 100.0]


@pytest.mark.parametrize("language", ["rust", "CPP", {"*": "cpp", "source": "julia"}],
                         ids=["a-word", "another-case", "a-word-in-a-mapping"])
def test_a_word_other_than_python_or_cpp_is_refused_when_the_deployment_is_made(language):
    word = language if isinstance(language, str) else language["source"]
    with pytest.raises(ValueError) as refused:
        lk.Deployment(line(), realtime=False, language=language)
    message = str(refused.value)
    assert word in message and "python" in message and "cpp" in message, message


# ---------------------------------------------------------------- what a row's target may be


def test_a_row_naming_a_component_class_builds_it_with_the_declared_nodes_params(tmp_path, installed):
    installed(rows({me("Scale"): me("ScaleCpp")}))
    with lk.System("cell") as s:
        source, scale = Clock(), Scale(k=K)
        scale(value=source.value)
        s.expose(scale.out)
    declared = s.scale
    deployment = deployed(s, language="cpp")
    entry = deployment.describe()["components"]["cell.scale"]
    assert entry["impl"] == me("ScaleCpp") and entry["params"] == {"k": K}  # not ScaleCpp's own default
    assert entry["bound_by"] == "language=cpp" and entry["role"] == me("Scale") and entry["asked"] == "cpp"
    assert isinstance(s.scale, ScaleCpp) and s.scale is not declared and s.scale.params.k == K
    assert stamps(deployment, tmp_path / "run.mcap")[1:3] == [K * 0.1 + 500.0, K * 0.2 + 500.0]


def test_a_row_naming_a_function_that_returns_a_native_so_runs_it_in_the_nodes_own_group(tmp_path, installed):
    installed(rows({GAIN: me("gain_so")}))
    system, deployment = chain(tmp_path / "out.jsonl", language="cpp")
    sheet = deployment.describe()
    entry = sheet["components"]["chain.gain"]
    assert entry["language"] == "native" and entry["bound_by"] == "language=cpp" and entry["role"] == GAIN
    assert entry["impl"] == str(built("cpp_gain")) and entry["params"] == {"k": K} and entry["asked"] == "cpp"
    assert [(group["language"], group["order"]) for group in sheet["groups"] if group["process"] == "gain"] == [
        ("native", ["chain.gain"])]
    assert not isinstance(system.gain, JointGain)


def test_a_row_naming_a_so_builds_that_block_with_the_declared_nodes_params(tmp_path, installed):
    library = built("cpp_gain")
    installed(rows({GAIN: str(library)}))  # as robot_msgs.language.find names a compiled block: its absolute path
    path = tmp_path / "out.jsonl"
    _, deployment = chain(path, language="cpp")
    entry = deployment.describe()["components"]["chain.gain"]
    assert entry["language"] == "native" and entry["impl"] == str(library) and entry["bound_by"] == "language=cpp"
    assert entry["params"] == {"k": K} and entry["role"] == GAIN  # the declared node's k, not the block's own 2.0
    deployment.start(until=0.95)
    deployment.stop()
    sent = [json.loads(row)["position"] for row in path.read_text().splitlines()]
    assert sent[2] == [K * 2, K * (-0.5 * 2), K * (0.1 * 2)]  # the third message, times the declared node's k


@pytest.mark.parametrize(("target", "wrong"), MISFITS)
def test_a_target_whose_ports_do_not_fit_leaves_the_python_node_and_says_which_port(target, wrong, tmp_path, installed):
    installed(rows({GAIN: me(target)}))
    system, deployment = chain(tmp_path / "out.jsonl", language={"*": "python", "gain": "cpp"})
    entry = deployment.describe()["components"]["chain.gain"]
    assert entry["impl"] == GAIN and entry["language"] == "python" and entry["params"] == {"k": K}
    assert entry["asked"] == "cpp" and re.search(wrong, entry["why"]), entry["why"]
    assert entry.get("bound_by") != "language=cpp"
    assert isinstance(system.gain, JointGain)


@pytest.mark.parametrize(("target", "wrong"), MISFITS)
def test_strict_refuses_a_target_whose_ports_do_not_fit_as_one_problem(target, wrong, tmp_path, installed):
    installed(rows({GAIN: me(target)}))
    _, deployment = chain(tmp_path / "out.jsonl", language={"*": "python", "gain": "cpp"}, strict=True)
    for refused_by in (deployment.describe, lambda: deployment.start(until=0.5)):
        entries = problems(refused_by)  # the source and the sink were asked for python, and run it
        assert len(entries) == 1 and re.search(r"\bgain\b", entries[0]) and re.search(wrong, entries[0]), entries
    deployment.stop()


# ---------------------------------------------------------------- the same numbers out


def test_the_polyglot_chain_sends_the_same_numbers_in_python_and_in_cpp(tmp_path, installed):
    installed(rows({GAIN: me("gain_so")}))
    ran, sent = {}, {}
    for language in ("python", "cpp"):  # the one line
        path = tmp_path / f"{language}.jsonl"
        _, deployment = chain(path, language=language)
        ran[language] = {node: row["language"] for node, row in deployment.describe()["components"].items()}
        deployment.start(until=1.95)
        deployment.stop()
        sent[language] = [json.loads(row) for row in path.read_text().splitlines()]
    # WHY checked first: two runs that both ran Python are equal too, and prove nothing about C++
    assert ran["python"] == {"chain.source": "python", "chain.gain": "python", "chain.sink": "python"}
    assert ran["cpp"] == {"chain.source": "python", "chain.gain": "native", "chain.sink": "python"}
    assert len(sent["cpp"]) >= 15 and sent["cpp"] == sent["python"]
    assert sent["cpp"][2]["position"] == [K * 2, K * (-0.5 * 2), K * (0.1 * 2)]  # the third message, times the gain's k


# ---------------------------------------------------------------- the real finder: robot_msgs.language


@pytest.fixture
def package(tmp_path, monkeypatch):
    """A throwaway source checkout that declares one row, importable for this test only: its package holds a Clock
    with no row, and Scale with ScaleCpp as its `cpp`; tests/test_parity.py names both sides."""
    name = "lk_language_rows"
    files = {
        "robot-sdk.toml": f"""
            [[implementations]]
            python = "{name}.parts:Scale"
            cpp    = "{name}.parts_cpp:ScaleCpp"
            parity = "tests/test_parity.py"
            """,
        f"src/{name}/__init__.py": "",
        f"src/{name}/parts.py": """
            import dataclasses

            import like_keras as lk
            from robot_msgs.std import Header


            class Clock(lk.Component):
                value = lk.Out(Header)

                def forward(self):
                    return Header(stamp=self.now())


            class Scale(lk.Component):
                value = lk.In(Header)
                out = lk.Out(Header)

                @dataclasses.dataclass(frozen=True)
                class Params:
                    k: float = 2.0

                def forward(self, value):
                    return Header(stamp=self.params.k * value.stamp)
            """,
        f"src/{name}/parts_cpp.py": """
            import dataclasses

            import like_keras as lk
            from robot_msgs.std import Header


            class ScaleCpp(lk.Component):
                value = lk.In(Header)
                out = lk.Out(Header)

                @dataclasses.dataclass(frozen=True)
                class Params:
                    k: float = 1.0

                def forward(self, value):
                    return Header(stamp=self.params.k * value.stamp)
            """,
        "tests/test_parity.py": f"""
            from robot_msgs.std import Header

            from {name}.parts import Scale
            from {name}.parts_cpp import ScaleCpp


            def test_both_sides_send_the_same_stamp():
                value = Header(stamp=0.25)
                assert ScaleCpp(k=3.0)(value=value) == Scale(k=3.0)(value=value)
            """,
    }
    for file, text in files.items():
        (tmp_path / file).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / file).write_text(textwrap.dedent(text).lstrip())
    monkeypatch.syspath_prepend(str(tmp_path / "src"))
    yield importlib.import_module(f"{name}.parts")
    for module in [module for module in sys.modules if module == name or module.startswith(f"{name}.")]:
        del sys.modules[module]


def scaled(parts) -> lk.System:
    with lk.System("cell") as s:
        clock, scale = parts.Clock(), parts.Scale(k=K)
        scale(value=clock.value)
        s.expose(scale.out)
    return s


def test_the_real_finder_reads_the_row_a_package_declares_in_its_own_robot_sdk_toml(package, tmp_path, installed):
    import robot_msgs.language

    installed(robot_msgs.language.find, name="robot_msgs")  # what robot_msgs' own entry point registers
    manifest = (tmp_path / "robot-sdk.toml").as_posix()
    system = scaled(package)
    deployment = deployed(system, language="cpp")
    sheet = deployment.describe()["components"]
    scale, clock = sheet["cell.scale"], sheet["cell.clock"]
    assert scale["impl"] == "lk_language_rows.parts_cpp:ScaleCpp" and scale["params"] == {"k": K}
    assert scale["bound_by"] == "language=cpp" and scale["asked"] == "cpp" and manifest in scale["why"]
    assert type(system.scale).__name__ == "ScaleCpp"
    assert clock["impl"] == "lk_language_rows.parts:Clock" and clock["asked"] == "cpp"  # new Python work: no row yet
    assert "no C++ implementation" in clock["why"] and clock.get("bound_by") != "language=cpp"
    assert stamps(deployment, tmp_path / "run.mcap")[1:3] == [K * 0.1, K * 0.2]

    (tmp_path / "tests" / "test_parity.py").unlink()  # the row stays, and nothing holds the two sides equal any more
    again = deployed(scaled(package), language="cpp").describe()["components"]["cell.scale"]
    assert again["impl"] == "lk_language_rows.parts:Scale" and again["asked"] == "cpp"
    assert "parity" in again["why"] and manifest in again["why"], again["why"]
    refused = problems(deployed(scaled(package), language={"scale": "cpp"}, strict=True).describe)
    assert len(refused) == 1 and "parity" in refused[0], refused


def test_the_real_language_object_is_a_line_and_keeps_the_record_of_every_node(package, tmp_path):
    from robot_msgs.language import Language

    chosen = Language("cpp")
    system = scaled(package)
    deployment = deployed(system, language=chosen)  # no finder installed: the object reads the rows itself
    sheet = deployment.describe()["components"]
    assert sheet["cell.scale"]["impl"] == "lk_language_rows.parts_cpp:ScaleCpp"
    assert sheet["cell.scale"]["bound_by"] == "language=cpp" and sheet["cell.scale"]["params"] == {"k": K}
    assert sheet["cell.clock"]["impl"] == "lk_language_rows.parts:Clock" and sheet["cell.clock"]["asked"] == "cpp"
    assert (tmp_path / "robot-sdk.toml").as_posix() in sheet["cell.clock"]["why"]
    record = {row["part"]: (row["asked"], row["ran"]) for row in chosen.rows()}
    assert record["scale"] == ("cpp", "cpp") and record["clock"] == ("cpp", "python"), record
