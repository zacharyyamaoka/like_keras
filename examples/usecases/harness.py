"""Run one use case on one backend and judge the communication, nothing else.

    python -m examples.usecases                                  # the list
    python -m examples.usecases pick_loop                        # in one process (inproc), 4 s, a table
    python -m examples.usecases pick_loop --backend dora         # one OS process per `process=`, over dora

A use case is a module in this folder with two functions (its wiring and its placement) and mock boxes:

    def system() -> lk.System: ...                     # the wiring, as it will read with the real components
    def place(dep: lk.Deployment, cell) -> None: ...   # which process and which rate each part runs at

Optional: `SECONDS` (how long to run, default 4), `BACKENDS` (default both), `drive(dep, cell, seconds)` (what
happens while it runs, default: sleep) and `check(report) -> list[str]` (problems only this use case can name).

What is judged, the same on every backend (`problems`):
1. every box in a group with `hz=` stepped at that rate (0.9x to 1.02x), on its own clock (a loop asked for 500 Hz
   or more that held half of it is reported as TIMING: see TIMING_FROM_HZ);
2. every box in a rate-less group stepped at least once;
3. every wired input held a value at least once (the receiving side counted it);
4. every box deactivated (its report exists): the stop was clean in every process;
5. every box published `metrics` and `health` to a tap in another group, no health record says `error`, and the
   facility's step count agrees with the box's own;
6. the boxes ran in as many OS processes as the placement names (dora), or in one (inproc);
7. nothing of the deployment is still running after `stop()`.
"""

from __future__ import annotations

import importlib
import json
import os
import pathlib
import pkgutil
import shutil
import time
from typing import Any

import like_keras as lk
from examples.usecases import mock

NOT_USECASES = ("mock", "harness", "__main__")
RATE_LOW, RATE_HIGH = 0.9, 1.02
# A rate miss is a TIMING problem, not a communication one, when the loop was asked for 500 Hz or more and still
# held half of it. WHY (measured 2026-12-02, workstation at load average 30-37, the rack powered): every Python
# loop up to 500 Hz held its rate on both backends; a 1 kHz Python loop held 926-999 Hz on inproc and 740-940 Hz as a
# dora node (its process also encodes and decodes every frame under the GIL, and the cores were oversubscribed; five
# boxes in one 1 kHz group were the 740). The ruler does the same with its `timing` marker: such limits are asserted
# only when KPI_TIER=timing (a quiet host). A loop that fast belongs in C++ (lk.native), outside the GIL at a
# real-time priority. WHY a floor at all: a loop at a tenth of its rate is blocked on something, which is wrong
# on any host.
TIMING_FROM_HZ, TIMING_FLOOR = 500.0, 0.5
TIMING = "timing: "
MONITOR = "monitor"  # the process the taps run in: every facility record crosses a process to reach them


def names() -> list[str]:
    """Every use case in this folder, by module name."""
    folder = str(pathlib.Path(__file__).parent)
    return sorted(module.name for module in pkgutil.iter_modules([folder]) if module.name not in NOT_USECASES)


def load(name: str):
    return importlib.import_module(f"examples.usecases.{name}")


def title(name: str) -> str:
    return (load(name).__doc__ or name).strip().splitlines()[0]


def build(name: str, backend_name: str = "inproc"):
    """(deployment, the use case's System, the report folder): the use case under two taps, placed, not started."""
    module = load(name)
    backend = importlib.import_module(f"like_keras.backends.{backend_name}")
    top = f"uc_{name}"
    folder = mock.report_dir(top)
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(parents=True)
    with lk.System(top) as probe:
        cell = module.system()
        # what the use case exposes stays the deployment's boundary (the attach socket serves the TOP System's ports)
        boundary = [*cell.i, *(port for port in cell.o if port.name not in mock.FACILITY_PORTS)]
        if boundary:
            probe.expose(*boundary)
        metrics = mock.MetricsTap(path=str(folder / "metrics.jsonl"))
        health = mock.HealthTap(path=str(folder / "health.jsonl"))
        metrics.batch_wire(".metrics", [cell])
        health.batch_wire(".health", [cell])
    dep = lk.Deployment(probe, backend=backend)
    module.place(dep, cell)
    dep.place(metrics, process=MONITOR)
    dep.place(health, process=MONITOR)
    return dep, cell, folder


def run(name: str, backend_name: str = "inproc", seconds: float | None = None) -> dict[str, Any]:
    """Run the use case for `seconds` of real time and return what every box counted, beside what was asked."""
    module = load(name)
    seconds = seconds if seconds is not None else getattr(module, "SECONDS", 4.0)
    dep, cell, folder = build(name, backend_name)
    sheet = dep.describe()
    begun = time.monotonic()
    dep.start()
    started = time.monotonic()
    try:
        drive = getattr(module, "drive", None)
        if drive is None:
            time.sleep(seconds)
        else:
            drive(dep, cell, seconds)
    finally:
        stopping = time.monotonic()
        dep.stop()
    stopped = time.monotonic()
    report = {
        "usecase": name,
        "title": title(name),
        "backend": backend_name,
        "system": sheet["system"],
        "seconds": seconds,
        "start_s": started - begun,
        "stop_s": stopped - stopping,
        "groups": sheet["groups"],
        "edges": [{"src": edge["src"], "dst": edge["dst"], "crosses": edge.get("crosses")} for edge in sheet["edges"]],
        "policies": {edge["dst"]: policy(sheet, edge["dst"]) for edge in sheet["edges"]},
        "boxes": boxes(sheet, folder),
        "health_errors": [row for row in rows(folder / "health.jsonl") if row["level"] == "error"],
        "leftover": leftover(sheet["system"]),
    }
    check = getattr(module, "check", None)
    report["problems"] = problems(report) + (list(check(report)) if check else [])
    return report


def policy(sheet: dict, port: str) -> str:
    """How an input takes its values, as text: `queue 2`, `latest`, `latest, stale 0.1 s`."""
    leaf, _, name = port.rpartition(".")
    spec = sheet["components"][leaf]["ports"][name]
    return (f"queue {spec['queue']}" if spec["queue"] else "latest") + (f", stale {spec['stale']:g} s" if spec["stale"] else "")


def rows(path: pathlib.Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def boxes(sheet: dict, folder: pathlib.Path) -> dict[str, dict]:
    """Per leaf of the use case (the taps left out): what the placement asked and what the box and the facilities
    counted."""
    taps = {path for path, entry in sheet["components"].items() if entry["impl"].startswith(mock.__name__ + ":")}
    wired: dict[str, list[str]] = {}
    for edge in sheet["edges"]:
        leaf, _, port = edge["dst"].rpartition(".")
        wired.setdefault(leaf, []).append(port)
    last_metrics: dict[str, dict] = {}
    for row in rows(folder / "metrics.jsonl"):
        last_metrics[row["path"]] = row
    healthy = {row["path"] for row in rows(folder / "health.jsonl")}
    found: dict[str, dict] = {}
    for group in sheet["groups"]:
        for leaf in group["order"]:
            if leaf in taps:
                continue
            config = sheet["components"][leaf].get("params", {})
            file = folder / f"{leaf}.json"
            own = json.loads(file.read_text()) if file.exists() else None
            found[leaf] = {
                "process": group["process"],
                "want_hz": group["hz"],
                "work_s": config.get("work_s", 0.0),
                "wired": sorted(set(wired.get(leaf, []))),  # a fan-in input is one input, however many writers
                "own": own,
                "metrics": last_metrics.get(leaf),
                "health": leaf in healthy,
            }
    return found


def leftover(system: str) -> list[int]:
    """The pids of processes still running a node of the deployment `system` (dora hosts and its gateway)."""
    plan = f"/build/like_keras/{system}/plan.json"
    pids = []
    for entry in pathlib.Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            argv = (entry / "cmdline").read_bytes().decode(errors="replace")
        except OSError:
            continue
        if "like_keras.backends.dora" in argv and plan in argv:
            pids.append(int(entry.name))
    return pids


def problems(report: dict) -> list[str]:
    """What is wrong with the run, one line each; empty when the communication did what the placement says."""
    found = []
    pids, processes = set(), set()
    for leaf, box in report["boxes"].items():
        own, want = box["own"], box["want_hz"]
        if own is None:
            found.append(f"{leaf}: no report, so it never deactivated (process {box['process']})")
            continue
        pids.add(own["pid"])
        processes.add(box["process"])
        if want and box["work_s"] < 1.0 / want:
            if not RATE_LOW * want <= own["hz"] <= RATE_HIGH * want:
                soft = want >= TIMING_FROM_HZ and TIMING_FLOOR * want <= own["hz"] <= RATE_HIGH * want
                found.append(f"{TIMING if soft else ''}{leaf}: stepped at {own['hz']:.1f} Hz, placed at {want:g} Hz")
        elif own["steps"] < 1:
            found.append(f"{leaf}: never stepped")
        for port in box["wired"]:
            if not own["seen"].get(port):
                found.append(f"{leaf}.{port}: wired, but it never held a value")
        if box["metrics"] is None:
            found.append(f"{leaf}: no metrics record reached the tap")
        elif abs(own["steps"] - box["metrics"]["steps"]) > max(2.0, 1.5 * own["hz"]):
            found.append(f"{leaf}: metrics say {box['metrics']['steps']:.0f} steps, the box counted {own['steps']}")
        if not box["health"]:
            found.append(f"{leaf}: no health record reached the tap")
    for row in report["health_errors"]:
        found.append(f"{row['path']}: health error {row['code']}: {row['message']}")
    expected = len(processes) if report["backend"] == "dora" else 1
    if pids and len(pids) != expected:
        found.append(f"{len(pids)} OS processes ran the boxes, the placement names {expected}")
    if report["leftover"]:
        found.append(f"still running after stop(): pids {report['leftover']}")
    return found


def hard(problems_found: list[str]) -> list[str]:
    """The problems that are wrong on any host; the rest are timing misses (see TIMING_FROM_HZ)."""
    return [line for line in problems_found if not line.startswith(TIMING)]


def table(report: dict) -> str:
    """The run as text: per box its process, the rate asked and measured, and what its inputs received."""
    lines = [
        f"{report['usecase']} on {report['backend']}: {report['title']}",
        f"  ran {report['seconds']:g} s; start() {report['start_s']:.2f} s, stop() {report['stop_s']:.2f} s; "
        f"{len({box['own']['pid'] for box in report['boxes'].values() if box['own']})} OS process(es)",
        f"  {'box':<28} {'process':<12} {'asked':>8} {'measured':>10} {'steps':>7}  inputs received",
    ]
    for leaf, box in report["boxes"].items():
        own = box["own"] or {"hz": 0.0, "steps": 0, "seen": {}}
        asked = f"{box['want_hz']:g} Hz" if box["want_hz"] else "on msg"
        seen = ", ".join(f"{port} {own['seen'].get(port, 0)}" for port in box["wired"]) or "-"
        short = leaf.split(".", 1)[1] if "." in leaf else leaf
        lines.append(f"  {short:<28} {box['process']:<12} {asked:>8} {own['hz']:>7.1f} Hz {own['steps']:>7}  {seen}")
    lines += [f"  PROBLEM {line}" for line in hard(report["problems"])]
    lines += [f"  TIMING  {line[len(TIMING):]}" for line in report["problems"] if line.startswith(TIMING)]
    if not hard(report["problems"]):
        lines.append("  ok: no problems" if not report["problems"] else "  ok: the communication is right; the "
                     "timing above needs a quiet host or a C++ box (lk.native)")
    return "\n".join(lines)
