"""CONTRACT §15 A61: message catalogues. like_keras names no domain; robot_msgs is the first catalogue, not the only.

Committed failing first. What must hold:
- `like_keras.catalogue` loads the standard library only, and a catalogue of plain frozen dataclasses registers types
  by registry name; two catalogues claiming one name are refused, naming both.
- catalogues are found through the entry-point group `like_keras.catalogues`, and robot_msgs without any entry point
  (the built-in adapter), so robot code is unchanged.
- a material-flow System runs, records and replays in a process where importing robot_msgs raises.
- only the robot adapter modules import robot_* (an AST walk).
- like_keras's own facility types are used only when no catalogue supplies `std/*`, and their wire layout is
  robot_msgs' (equal schema hashes: robot_msgs is the oracle).
- the project has no runtime dependency; `robot` and `wire` are extras; the frozen lean-core gate stays green.
"""

from __future__ import annotations

import ast
import dataclasses
import json
import pathlib
import subprocess
import sys
import tomllib

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SRC = REPO / "src" / "like_keras"
FACILITIES = ("std/Header", "std/LogRecord", "std/DiagnosticRecord", "std/Metrics")
# The robot adapter: the two modules that put robot_models parts and a robot_msgs HardwareInterface on ports, and
# the catalogue's built-in robot_msgs adapter (used when robot_msgs declares no entry point).
ROBOT_ADAPTER = {"part.py", "hardware_interface.py", "catalogue.py"}
# Never imported by any module of like_keras, the robot adapter included (CONTRACT §15 A73): robot_models and the driver
# packages depend on like_keras, never the other way.
NEVER_IMPORTED = ("robot_models", "driver_")


def run(code: str, *arguments: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-c", code, *arguments], cwd=REPO, text=True, capture_output=True,
                          env={"PYTHONPATH": f"{REPO / 'src'}:{REPO}", "PATH": "/usr/bin:/bin"}, timeout=120)


@pytest.fixture
def catalogue():
    """The module, with whatever a test registers taken out again."""
    from like_keras import catalogue

    before = dict(catalogue._catalogues)
    yield catalogue
    catalogue._catalogues.clear()
    catalogue._catalogues.update(before)
    catalogue._changed(discovered=False)  # look again: a test may have discovered under a patched entry-point list


def test_catalogue_module_is_standard_library_only():
    done = run("import sys, like_keras.catalogue; "
               "print(sorted({name.split('.')[0] for name in sys.modules} & {'robot_msgs', 'numpy', 'robot_models'}))")
    assert done.returncode == 0, done.stderr
    assert done.stdout.strip() == "[]"


def test_plain_dataclasses_register_by_name(catalogue):
    flow = catalogue.register(catalogue.Catalogue("flow_test", version="0.1"))

    @flow.message("flowtest/Bale")
    @dataclasses.dataclass(frozen=True)
    class Bale:
        mass_kg: float
        material: str

    assert Bale.type_name == "flowtest/Bale"
    assert catalogue.lookup("flowtest/Bale") is Bale
    assert catalogue.is_message(Bale) and catalogue.is_message(Bale(1.0, "pet"))
    assert not catalogue.is_message(dict) and not catalogue.is_message(3.0)
    assert catalogue.owner(Bale) is flow
    assert catalogue.from_dict(catalogue.to_dict(Bale(2.5, "pet"))) == Bale(2.5, "pet")
    with pytest.raises(KeyError):
        catalogue.lookup("flowtest/Nothing")

    from like_keras.component import is_message, message_type, type_name

    assert message_type("flowtest/Bale") is Bale and is_message(Bale) and type_name(Bale) == "flowtest/Bale"


def test_two_catalogues_claiming_one_name_are_refused(catalogue):
    one = catalogue.register(catalogue.Catalogue("one_msgs"))
    two = catalogue.register(catalogue.Catalogue("two_msgs"))
    for owner in (one, two):
        owner.message("shared/Thing")(dataclasses.make_dataclass("Thing", [("x", float)], frozen=True))
    with pytest.raises(LookupError) as refused:
        catalogue.lookup("shared/Thing")
    assert "one_msgs" in str(refused.value) and "two_msgs" in str(refused.value)


def test_entry_point_group_is_discovered(catalogue, monkeypatch):
    """An installed package declares `[project.entry-points."like_keras.catalogues"]`; what it names is a Catalogue,
    a plain dict of the same fields (so the package never imports like_keras), or a function returning either."""
    import importlib.metadata

    @dataclasses.dataclass(frozen=True)
    class Deal:
        value: float

    Deal.type_name = "crm/Deal"

    class Point:
        name, group = "crm_msgs", "like_keras.catalogues"

        def load(self):
            return lambda: {"name": "crm_msgs", "version": "1.2", "types": lambda: {"crm/Deal": Deal}}

    real = importlib.metadata.entry_points
    monkeypatch.setattr(importlib.metadata, "entry_points",
                        lambda **query: [Point()] if query.get("group") == "like_keras.catalogues" else real(**query))
    catalogue._catalogues.clear()
    catalogue._changed(discovered=False)
    assert catalogue.lookup("crm/Deal") is Deal
    assert catalogue.owner(Deal).name == "crm_msgs" and catalogue.owner(Deal).version == "1.2"
    assert "crm_msgs" in catalogue.catalogues()


def test_robot_msgs_is_a_catalogue_and_robot_code_is_unchanged(catalogue):
    robot_msgs = pytest.importorskip("robot_msgs")
    from robot_msgs.control import ServoState

    from like_keras import codec
    from like_keras.component import is_message, message_type

    assert "robot_msgs" in catalogue.catalogues()
    assert catalogue.owner(ServoState).name == "robot_msgs"
    assert catalogue.owner(ServoState).version == robot_msgs.__version__
    assert message_type("control/ServoState") is ServoState and is_message(ServoState)
    for name in FACILITIES:  # robot_msgs supplies std/*: its classes win over like_keras's own
        assert catalogue.lookup(name) is robot_msgs.message_types()[name]
    state = ServoState(name=("j1",), position=[0.5], fault=[3])  # fault: the catalogue's int64 table
    assert codec.decode(codec.lkf(state), ServoState) == state


def test_own_facility_types_have_robot_msgs_layout(catalogue):
    """The oracle: with robot_msgs present, like_keras's own std/* types hash as robot_msgs' do, child for child."""
    robot_msgs = pytest.importorskip("robot_msgs")
    from like_keras import codec

    own = catalogue.FALLBACK.types()
    assert sorted(own) == sorted(FACILITIES)
    for name in FACILITIES:
        theirs = robot_msgs.message_types()[name]
        assert own[name] is not theirs
        assert codec.preimage(own[name]) == codec.preimage(theirs), name
        assert codec.schema_hash(own[name]) == codec.schema_hash(theirs), name


def test_only_the_robot_adapter_imports_robot_packages():
    found = {}
    for path in sorted(SRC.rglob("*.py")):
        for node in ast.walk(ast.parse(path.read_text())):
            names = [alias.name for alias in node.names] if isinstance(node, ast.Import) else (
                [node.module or ""] if isinstance(node, ast.ImportFrom) else [])
            if any(name.split(".")[0].startswith("robot_") for name in names):
                found.setdefault(str(path.relative_to(SRC)), node.lineno)
    assert set(found) <= ROBOT_ADAPTER, f"domain-free modules import a robot package: {found}"


def imported_roots(source: str) -> set[str]:
    """Every absolute import's top package in `source`, a lazy one inside a function included (an AST walk), and every
    string passed to importlib.import_module / __import__."""
    roots = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Import):
            roots.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            roots.add(node.module.split(".")[0])
        elif (isinstance(node, ast.Call) and getattr(node.func, "attr", getattr(node.func, "id", "")) in
              ("import_module", "__import__") and node.args and isinstance(node.args[0], ast.Constant)
              and isinstance(node.args[0].value, str)):
            roots.add(node.args[0].value.split(".")[0])
    return roots


def never_imported(src: pathlib.Path = SRC) -> dict[str, list[str]]:
    found = {}
    for path in sorted(src.rglob("*.py")):
        bad = sorted(root for root in imported_roots(path.read_text()) if root.startswith(NEVER_IMPORTED))
        if bad:
            found[str(path.relative_to(src))] = bad
    return found


# WHY one known exception, pinned exactly: part.py's two lazy `robot_models.interfaces` imports (contract_of,
# utility_result) predate A73 and leave with part.py itself in A75. Any other file, or a driver_* import anywhere, is red.
UNTIL_A75 = {"part.py": ["robot_models"]}


def test_like_keras_imports_neither_robot_models_nor_a_driver():
    """CONTRACT §15 A73 (Zach, 2026-12-10: "like_keras 100% shouldn't import robot_models like keras is indepdent
    package"): no module of src/like_keras imports robot_models or a driver_* package, not even lazily, except
    part.py's pre-A73 lookup that A75 removes."""
    assert never_imported() == UNTIL_A75


@pytest.mark.parametrize("planted", ["from robot_models.interfaces import CONTRACTS\n",
                                     "def f():\n    import driver_moteus\n",
                                     "import importlib\nimportlib.import_module('robot_models.components')\n"])
def test_the_import_check_goes_red_on_a_planted_import(tmp_path, planted):
    (tmp_path / "part.py").write_text(planted)
    assert list(never_imported(tmp_path)) == ["part.py"]


def test_material_flow_runs_without_robot_msgs():
    """The domain-free proof: importing robot_msgs or robot_models raises, and the plant still runs, logs, reports
    health and metrics, crosses the codec, records and replays."""
    done = run("import sys\n"
               "sys.modules['robot_msgs'] = sys.modules['robot_models'] = None\n"
               "import runpy\n"
               "runpy.run_path(sys.argv[1], run_name='__main__')\n"
               "assert sys.modules['robot_msgs'] is None\n", str(REPO / "examples" / "material_flow" / "plant.py"))
    assert done.returncode == 0, done.stderr[-3000:]
    summary = json.loads(done.stdout.strip().splitlines()[-1])
    assert summary["robot_msgs_loaded"] is False
    assert summary["facility_types_from"] == ["like_keras"]
    assert "plant.baler.bale: flow/Bale" in summary["ports"] and "plant.sorter.stream: flow/Stream" in summary["ports"]
    assert [bale["number"] for bale in summary["bales"]] == list(range(1, len(summary["bales"]) + 1))
    assert len(summary["bales"]) >= 10 and {bale["material"] for bale in summary["bales"]} == {"pet"}
    assert summary["log"] and all(row["path"] == "plant.baler" and row["level"] == 20 for row in summary["log"])
    assert ["ok", "operational"] in summary["health"]
    assert summary["metrics"] and summary["metrics"][0]["path"] == "plant.sorter" and summary["metrics"][0]["sorted_kg"] > 0
    assert summary["round_trip"] is True
    assert summary["replayed"] and summary["replayed"] == summary["bales"][: len(summary["replayed"])]
    assert len(summary["replayed"]) >= len(summary["bales"]) - 1


def test_robot_adapter_says_which_extra_is_missing():
    done = run("import sys\n"
               "sys.modules['robot_msgs'] = None\n"
               "try:\n"
               "    import like_keras.hardware_interface\n"
               "except ImportError as missing:\n"
               "    print(missing)\n")
    assert done.returncode == 0, done.stderr
    assert "like_keras[robot]" in done.stdout


def test_no_runtime_dependency_and_the_lean_gate_is_green():
    project = tomllib.loads((REPO / "pyproject.toml").read_text())["project"]
    assert project["dependencies"] == []
    extras = project["optional-dependencies"]
    assert any(spec.startswith("robot-msgs") for spec in extras["robot"])
    assert any(spec.startswith("numpy") for spec in extras["wire"])
    gate = subprocess.run([sys.executable, str(REPO / "kpi" / "deps.py")], text=True, capture_output=True, timeout=120)
    assert gate.returncode == 0 and json.loads(gate.stdout)["pass"] is True, gate.stdout + gate.stderr
