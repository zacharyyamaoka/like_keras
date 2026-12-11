"""CONTRACT §15 A75: the bare Component. like_keras declares no port on it; every domain declares its own.

Zach, 2026-12-10: "the base like keras Component shouldn't declare any ports by default in my view that should be
completely up to the domain. What I am suggesting is a RobotComponent that defines all of the standard ports for the
robotics domain"; "I just want to keep it completely empty though. maybe someone wants to call them something else
for example in robotics domain we call health like dx"; "yes go fully domain owned get rid of facilities";
"RobotComponent actually 100% needs to [live] in our domain because we get the robot_msgs and like keras should not
depend on robot_msgs!!!".

Committed failing first, read-only for the build that turns it green. What must hold:
- `lk.Component` has zero ports; like_keras has no `Facilities` base and no FACILITY_PORTS; a domain may name its own
  ports `health`, `metrics` or `dx`, and they are ordinary ports;
- what the runtime used to write to log/health/metrics reaches a component only through domain-neutral hooks that name
  no port (`runtime_report`, `log_record`, `forward_raised`), and the component sends on ports it declared (`send`);
- no module of src/like_keras imports robot_* or driver_*, lazily or not, with no exception; part.py and
  hardware_interface.py are gone (robot_components owns them), and so is the `robot` extra;
- robot_msgs is reached only as a catalogue, through its entry point (no built-in adapter);
- the material-flow plant runs with robot_msgs blocked, on only the ports it declares itself.
"""

from __future__ import annotations

import ast
import json
import pathlib
import subprocess
import sys
import tomllib

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
SRC = REPO / "src" / "like_keras"


def run(code: str, *arguments: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-c", code, *arguments], cwd=REPO, text=True, capture_output=True,
                          env={"PYTHONPATH": f"{REPO / 'src'}:{REPO}", "PATH": "/usr/bin:/bin"}, timeout=180)


# ---------------------------------------------------------------------------------------------------- the bare Component


def test_component_declares_no_ports():
    import like_keras as lk
    from like_keras import component

    assert lk.Component._lk_ports == {}
    assert lk.Component._lk_outs == () and lk.Component._lk_ins == ()
    assert not hasattr(component, "FACILITY_PORTS")
    assert not hasattr(lk, "Facilities") and not hasattr(component, "Facilities")
    for name in ("health", "metrics"):
        assert name not in vars(lk.Component), name

    class Gain(lk.Component):
        x = lk.In(float)
        y = lk.Out(float)

        def forward(self, x):
            return 2.0 * x

    assert set(Gain._lk_ports) == {"x", "y"}
    assert Gain().outputs._fields == ("y",)
    assert Gain()(x=1.5) == 3.0


def test_a_domain_names_its_own_ports_health_metrics_or_dx():
    import like_keras as lk

    class Station(lk.Component):
        health = lk.Out(str)
        metrics = lk.Out(float)
        dx = lk.Out(str)

        def forward(self):
            return "fine", 1.0, "dx-fine"

    assert set(Station._lk_ports) == {"health", "metrics", "dx"}
    assert Station().update() == Station.Outputs("fine", 1.0, "dx-fine")
    assert Station().outputs._fields == ("health", "metrics", "dx")


# ---------------------------------------------------------------------------------------------------- the hooks


def test_the_runtime_reaches_a_component_only_through_hooks_that_name_no_port():
    """What used to be health (an exception in forward, a logged error, a stale input) and metrics (step times) now
    reaches the component through runtime_report / log_record / forward_raised, and goes out only on ports the
    component declared, by `send`."""
    import like_keras as lk

    class Pulse(lk.Component):
        tick = lk.Out(float)

        def forward(self):
            return self.now()

    class Watched(lk.Component):
        tick = lk.In(float)
        notes = lk.Out(str)  # the domain's own name and type: no log, health or metrics anywhere

        def forward(self, tick):
            if tick is not None and tick >= 2.0:
                raise RuntimeError("boom")
            if tick is not None and tick == 1.0:
                self.log.error("refused once")
            return None

        def log_record(self, record):
            self.send("notes", f"log {record.levelname}: {record.getMessage()}")

        def runtime_report(self, report):
            words = [report.mode, report.error or report.logged_error or "-", f"steps={report.numbers['steps']:g}"]
            self.send("notes", "report " + " | ".join(words))

        def forward_raised(self, error):
            self.send("notes", f"raised: {error}")

    class Keep(lk.Component):
        notes = lk.In(str, queue=64)

        def activate(self):
            self.notes = []

        def forward(self, notes):
            self.notes.append(notes)

    with lk.System("hooks") as system:
        pulse, watched, keep = Pulse(), Watched(), Keep()
        watched(tick=pulse.tick)
        keep(notes=watched.notes)
    deployment = lk.Deployment(system, realtime=False)
    deployment.place(system.pulse, system.watched, hz=1)
    deployment.place(system.keep)
    deployment.start(until=4.5)
    deployment.stop()
    notes = keep.notes
    reports = [note for note in notes if note.startswith("report ")]

    assert "log ERROR: refused once" in notes, notes
    assert "raised: boom" in notes, notes
    assert any(note.startswith("log ERROR: forward raised") for note in notes), notes
    assert any("refused once" in row for row in reports), reports
    assert any("RuntimeError: boom" in row for row in reports), reports
    assert any(row.startswith("report operational") and "steps=" in row for row in reports), reports
    for leaf in (pulse, watched, keep):
        assert not {"log", "health", "metrics"} & set(type(leaf)._lk_ports), type(leaf)._lk_ports


def test_send_refuses_a_port_the_component_did_not_declare():
    import like_keras as lk

    class Quiet(lk.Component):
        out = lk.Out(str)

        def forward(self):
            self.send("health", "ok")

    with pytest.raises(ValueError, match="health"):
        Quiet()()


# ---------------------------------------------------------------------------------------------------- no robot imports


def imported_roots(source: str) -> set[str]:
    """Every absolute import's top package, a lazy one inside a function included, and every string passed to
    importlib.import_module / __import__."""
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


def robot_imports(src: pathlib.Path = SRC) -> dict[str, list[str]]:
    found = {}
    for path in sorted(src.rglob("*.py")):
        bad = sorted(root for root in imported_roots(path.read_text()) if root.startswith(("robot_", "driver_")))
        if bad:
            found[str(path.relative_to(src))] = bad
    return found


def test_no_like_keras_module_imports_a_robot_package():
    assert robot_imports() == {}


@pytest.mark.parametrize("planted", ["import robot_msgs\n", "def f():\n    from robot_msgs.std import Header\n",
                                     "import importlib\nimportlib.import_module('robot_models.interfaces')\n",
                                     "def f():\n    import driver_moteus\n"])
def test_the_robot_import_gate_goes_red_on_a_planted_import(tmp_path, planted):
    (tmp_path / "any_module.py").write_text(planted)
    assert list(robot_imports(tmp_path)) == ["any_module.py"]


def test_the_robot_adapter_left_like_keras():
    assert not (SRC / "part.py").exists() and not (SRC / "hardware_interface.py").exists()
    extras = tomllib.loads((REPO / "pyproject.toml").read_text())["project"].get("optional-dependencies", {})
    assert "robot" not in extras
    from like_keras import catalogue

    assert not hasattr(catalogue, "_robot_msgs"), "robot_msgs is a catalogue through its entry point only"


def test_robot_msgs_is_still_a_catalogue_through_its_entry_point():
    pytest.importorskip("robot_msgs")
    import importlib.metadata

    from like_keras import catalogue

    assert "robot_msgs" in {point.name for point in importlib.metadata.entry_points(group=catalogue.GROUP)}
    assert "robot_msgs" in catalogue.catalogues()


# ---------------------------------------------------------------------------------------------------- material flow


def test_material_flow_runs_with_only_its_own_declared_ports():
    """The domain-free proof: importing robot_msgs or robot_models raises; the plant runs, says what happened and how
    each station is doing on ports it declared itself (its own names and types), crosses the codec, records and
    replays. No port of any component is a like_keras-given one."""
    done = run("import sys\n"
               "sys.modules['robot_msgs'] = sys.modules['robot_models'] = None\n"
               "import runpy\n"
               "runpy.run_path(sys.argv[1], run_name='__main__')\n"
               "assert sys.modules['robot_msgs'] is None\n", str(REPO / "examples" / "material_flow" / "plant.py"))
    assert done.returncode == 0, done.stderr[-3000:]
    summary = json.loads(done.stdout.strip().splitlines()[-1])
    assert summary["robot_msgs_loaded"] is False
    assert summary["std_types_loaded"] is False, "no std/* type is looked up by a plant that declares none"
    ports = summary["ports"]
    assert "plant.baler.bale: flow/Bale" in ports and "plant.sorter.stream: flow/Stream" in ports
    assert all(line.split(": ")[0].rpartition(".")[2] not in ("log", "health", "metrics") for line in ports), ports
    assert summary["undeclared_ports"] == [], "every port of every leaf is one its class declares itself"
    assert [bale["number"] for bale in summary["bales"]] == list(range(1, len(summary["bales"]) + 1))
    assert len(summary["bales"]) >= 10 and {bale["material"] for bale in summary["bales"]} == {"pet"}
    assert summary["notes"] and all(row["station"] == "plant.baler" for row in summary["notes"])
    assert any(row["text"].startswith("bale 1 tied") for row in summary["notes"]), summary["notes"]
    status = summary["status"]
    assert any(row["station"] == "plant.sorter" and row["mode"] == "operational" and row["condition"] == "running"
               for row in status), status
    assert any(row["station"] == "plant.sorter" and row["numbers"].get("sorted_kg", 0) > 0 for row in status), status
    assert summary["round_trip"] is True
    assert summary["replayed"] and summary["replayed"] == summary["bales"][: len(summary["replayed"])]
    assert len(summary["replayed"]) >= len(summary["bales"]) - 1
