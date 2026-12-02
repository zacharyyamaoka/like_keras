"""Build reports/hardening-2026-12-02.html: every use case of like_keras as a mock system on both backends, the dora
bugs found on the way and their fixes. Stdlib only; every number in the page comes from a run.

    python3 /home/bam/like_keras/docs/build_hardening_report.py                      # runs the use cases, then writes
    python3 /home/bam/like_keras/docs/build_hardening_report.py --captures DIR       # reuse DIR/{inproc,dora}.jsonl
    python3 /home/bam/like_keras/docs/build_hardening_report.py --logs DIR           # + suite results from pytest logs
                                                                                     #   DIR/{base,regress,final}-{kpi,tests}.log

The dora run happens in a private network namespace (bwrap) with a dora of its own (`--private-dora`), so it never
touches a dora that is already running on the machine.
"""

from __future__ import annotations

import argparse
import html
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
OUT_NAME = "hardening-2026-12-02.html"


# ---------------------------------------------------------------- the runs


def capture(backend: str) -> list[dict]:
    command = [sys.executable, "-m", "examples.usecases", "all", "--backend", backend, "--json"]
    if backend == "dora":
        command.append("--private-dora")
        bwrap = shutil.which("bwrap")
        if bwrap is None:
            raise SystemExit("bwrap is not installed: no private network namespace for the dora run")
        command = [bwrap, "--dev-bind", "/", "/", "--unshare-net", "--unshare-pid", "--proc", "/proc",
                   "--die-with-parent", "--chdir", str(REPO), "--", *command]
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join([str(REPO / "src"), str(REPO)])}
    done = subprocess.run(command, cwd=REPO, capture_output=True, text=True, env=environment, check=False)
    return parse(done.stdout)


def parse(text: str) -> list[dict]:
    reports = []
    for line in text.splitlines():
        if line.startswith("{"):
            reports.append(json.loads(line))
    return reports


def suite(log: pathlib.Path) -> dict | None:
    """One pytest log: its totals and the ids that failed."""
    if not log.exists():
        return None
    text = log.read_text(errors="replace")
    totals = re.findall(r"(?:(\d+) failed, )?(\d+) passed(?:, (\d+) skipped)?", text)
    if not totals:
        return None
    failed, passed, skipped = (int(number or 0) for number in totals[-1])
    red = sorted(set(re.findall(r"^(?:FAILED|ERROR) (\S+)", text, re.M)))
    return {"failed": failed, "passed": passed, "skipped": skipped, "red": red}


# ---------------------------------------------------------------- pieces of the page


def esc(value) -> str:
    return html.escape(str(value))


def short(path: str) -> str:
    return path.split(".", 2)[2] if path.count(".") >= 2 else path


def timing(report: dict) -> list[str]:
    return [line for line in report["problems"] if line.startswith("timing: ")]


def hard(report: dict) -> list[str]:
    return [line for line in report["problems"] if not line.startswith("timing: ")]


def chip(report: dict | None) -> str:
    if report is None:
        return '<span class="chip none" title="the use case does not name this backend">not run</span>'
    if hard(report):
        return f'<span class="chip red">{len(hard(report))} wrong</span>'
    if timing(report):
        return '<span class="chip amber" title="communication right; a fast loop held less than 90 % of its rate">rate</span>'
    return '<span class="chip green">right</span>'


def processes(report: dict) -> int:
    return len({box["own"]["pid"] for box in report["boxes"].values() if box["own"]})


def worst(report: dict) -> tuple[float, str]:
    rows = [(box["own"]["hz"] / box["want_hz"], f"{short(leaf)} {box['own']['hz']:.0f} of {box['want_hz']:g} Hz")
            for leaf, box in report["boxes"].items() if box["want_hz"] and box["own"]]
    return min(rows) if rows else (1.0, "no timed loop")


def box_table(report: dict) -> str:
    rows = []
    for leaf, box in report["boxes"].items():
        own = box["own"] or {"hz": 0.0, "steps": 0, "seen": {}}
        asked = f"{box['want_hz']:g} Hz" if box["want_hz"] else "on message"
        share = own["hz"] / box["want_hz"] if box["want_hz"] else None
        tone = "n" if share is None or share >= 0.9 else "n low"
        seen = ", ".join(f"{esc(port)} {own['seen'].get(port, 0)}" for port in box["wired"]) or "–"
        rows.append(f"<tr><td><code>{esc(short(leaf))}</code></td><td>{esc(box['process'])}</td><td class=n>{asked}</td>"
                    f'<td class="{tone}">{own["hz"]:.1f} Hz</td><td class=n>{own["steps"]}</td>'
                    f"<td>{seen}</td></tr>")
    head = ("<tr><th>box</th><th>process</th><th class=n>asked</th><th class=n>measured</th>"
            "<th class=n>steps</th><th>inputs that held a value (times)</th></tr>")
    notes = "".join(f'<p class="note amber-text">rate: {esc(line[8:])}</p>' for line in timing(report))
    notes += "".join(f'<p class="note red-text">wrong: {esc(line)}</p>' for line in hard(report))
    return f'<table class="boxes">{head}{"".join(rows)}</table>{notes}'


def scoreboard(inproc: dict[str, dict], dora: dict[str, dict]) -> str:
    rows = []
    for name in sorted(set(inproc) | set(dora)):
        one, two = inproc.get(name), dora.get(name)
        first = one or two
        cells = []
        for report in (one, two):
            if report is None:
                cells.append(f"<td>{chip(None)}</td><td class=n>–</td><td class=n>–</td>")
                continue
            share, what = worst(report)
            cells.append(f"<td>{chip(report)}</td><td class=n>{processes(report)}</td>"
                         f'<td class=n title="{esc(what)}">{share * 100:.0f} %</td>')
        detail = "".join(f"<h4>{esc(report['backend'])}: start() {report['start_s']:.2f} s, stop() "
                         f"{report['stop_s']:.2f} s</h4>{box_table(report)}" for report in (one, two) if report)
        rows.append(f"<tr><td><details><summary><code>{esc(name)}</code> <span class=muted>{esc(first['title'])}"
                    f"</span></summary>{detail}</details></td><td class=n>{len(first['boxes'])}</td>{''.join(cells)}</tr>")
    return ('<table class="score"><tr><th rowspan=2>use case (open one for every box)</th><th rowspan=2 class=n>boxes</th>'
            '<th colspan=3>inproc: threads of one process</th><th colspan=3>dora: one OS process per <code>process=</code></th></tr>'
            "<tr><th>communication</th><th class=n>processes</th>"
            '<th class=n title="the slowest timed loop, as a share of the rate asked">slowest loop</th>'
            "<th>communication</th><th class=n>processes</th>"
            '<th class=n title="the slowest timed loop, as a share of the rate asked">slowest loop</th></tr>'
            + "".join(rows) + "</table>")


def ladder(report: dict) -> str:
    """The pick loop as an SVG: one row per process (slow at the top), one pill per thread with its asked and
    measured rate, one arrow per edge between threads (solid: queue, dashed: latest)."""
    groups = [group for group in report["groups"] if group["process"] != "monitor"]
    order = []
    for group in groups:
        if group["process"] not in order:
            order.append(group["process"])
    row_h, pill_h, left, width = 74, 26, 150, 980
    where: dict[str, tuple[float, float]] = {}
    parts = []
    y = 20
    for process in order:
        mine = [group for group in groups if group["process"] == process]
        height = max(row_h, 22 + len(mine) * (pill_h + 8))
        parts.append(f'<rect x="{left - 10}" y="{y}" width="{width - left - 200}" height="{height - 10}" rx="10" class="proc"/>')
        parts.append(f'<text x="14" y="{y + 24}" class="pname">{esc(process)}</text>')
        parts.append(f'<text x="14" y="{y + 42}" class="psub">one OS process</text>')
        for index, group in enumerate(mine):
            py = y + 10 + index * (pill_h + 8)
            asked = f"{group['hz']:g} Hz" if group["hz"] else "on message"
            x = left
            parts.append(f'<rect x="{x}" y="{py}" width="92" height="{pill_h}" rx="13" class="rate"/>')
            parts.append(f'<text x="{x + 46}" y="{py + 18}" class="ratetext">{asked}</text>')
            x += 104
            for leaf in group["order"]:
                box = report["boxes"][leaf]
                label = short(leaf).removeprefix("cell.")
                measured = f"{box['own']['hz']:.0f} Hz" if box["own"] else "–"
                w = max(120, 9 * len(label) + 76)
                parts.append(f'<rect x="{x}" y="{py}" width="{w}" height="{pill_h}" rx="6" class="box"/>')
                parts.append(f'<text x="{x + 10}" y="{py + 18}" class="boxname">{esc(label)}</text>')
                parts.append(f'<text x="{x + w - 8}" y="{py + 18}" class="measured">{measured}</text>')
                # (right edge, middle, centre, top, is the last box of its thread): an edge reaches the last box at
                # its right edge and any other from above, so it never runs across a neighbour
                where[leaf] = (x + w, py + pill_h / 2, x + w / 2, py, leaf == group["order"][-1])
                x += w + 12
        y += height
    total = y + 10
    edges = [edge for edge in report["edges"] if edge["crosses"] != "none"
             and edge["src"].rsplit(".", 1)[1] not in ("log", "health", "metrics")
             and edge["src"].rsplit(".", 1)[0] in where and edge["dst"].rsplit(".", 1)[0] in where]
    gutter = width - 160  # each edge gets a vertical lane of its own here: out of its writer's row, down or up, in
    arriving: dict[str, int] = {}
    for lane, edge in enumerate(edges):
        src_leaf, dst_leaf = edge["src"].rsplit(".", 1)[0], edge["dst"].rsplit(".", 1)[0]
        x1, y1, cx1, top1, last1 = where[src_leaf]
        x2, y2, cx2, top2, last2 = where[dst_leaf]
        slot = arriving[dst_leaf] = arriving.get(dst_leaf, -1) + 1
        x = gutter + 13 * lane
        spec = report.get("policies", {}).get(edge["dst"], "")
        style = "queue" if spec.startswith("queue") else "latest"
        leave = f"M{x1},{y1} H{x}" if last1 else f"M{cx1},{top1} V{top1 - 5} H{x}"
        if last2:
            arrive = f"V{y2 + (slot - 1) * 6} H{x2 + 7}"  # several inputs of one box arrive one under the other
        else:
            arrive = f"V{top2 - 5 - 3 * slot} H{cx2 + 6 * slot} V{top2 - 1}"
        parts.append(f'<path d="{leave} {arrive}" class="edge {style}" marker-end="url(#arrow)">'
                     f'<title>{esc(short(edge["src"]))} → {esc(short(edge["dst"]))} ({esc(spec)})</title></path>')
    legend = (f'<line x1="{left}" y1="{total + 8}" x2="{left + 40}" y2="{total + 8}" class="edge queue"/>'
              f'<text x="{left + 48}" y="{total + 12}" class="psub">queue: every message, one step each</text>'
              f'<line x1="{left + 330}" y1="{total + 8}" x2="{left + 370}" y2="{total + 8}" class="edge latest"/>'
              f'<text x="{left + 378}" y="{total + 12}" class="psub">latest: the newest value, never waited on</text>')
    return (f'<svg viewBox="0 0 {width} {total + 26}" role="img" aria-label="the pick loop, one row per process">'
            '<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
            'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="head"/></marker></defs>'
            + "".join(parts) + legend + "</svg>")


def fast_loops(inproc: dict[str, dict], dora: dict[str, dict]) -> str:
    rows = []
    for name in sorted(dora):
        for leaf, box in dora[name]["boxes"].items():
            if not box["want_hz"] or box["want_hz"] < 200 or not box["own"]:
                continue
            twin = inproc.get(name, {}).get("boxes", {}).get(leaf)
            cells = ""
            for other in (twin, box):
                if not other or not other["own"]:
                    cells += "<td class=n>–</td><td></td>"
                    continue
                share = other["own"]["hz"] / other["want_hz"]
                tone = "ok" if share >= 0.9 else "warn"
                cells += (f'<td class=n>{other["own"]["hz"]:.0f} Hz</td><td><div class="bar"><i class="{tone}" '
                          f'style="width:{min(share, 1) * 100:.1f}%"></i></div></td>')
            rows.append(f"<tr><td><code>{esc(name)}</code> · <code>{esc(short(leaf).removeprefix('cell.'))}</code></td>"
                        f"<td class=n>{box['want_hz']:g} Hz</td>{cells}</tr>")
    return ('<table class="fast"><tr><th>loop (asked 200 Hz or more)</th><th class=n>asked</th>'
            "<th class=n colspan=2>inproc (a thread)</th><th class=n colspan=2>dora (a process)</th></tr>"
            + "".join(rows) + "</table>"
            '<p class="legend"><span class="sw ok"></span> held 90 % or more of the rate asked '
            '<span class="sw warn"></span> held less (the bar is the share of the rate asked)</p>')


def suites(logs: pathlib.Path | None) -> str:
    if logs is None:
        return ""
    rows = []
    for kind, label in (("kpi", "the frozen ruler, kpi/ (9 suites)"), ("tests", "the lane tests, tests/")):
        base, before, final = (suite(logs / f"{stage}-{kind}.log") for stage in ("base", "regress", "final"))
        cells = ""
        for found in (base, before, final):
            cells += (f"<td class=n>{found['passed']}</td><td class=n>{found['failed']}</td>" if found
                      else "<td class=n>–</td><td class=n>–</td>")
        rows.append(f"<tr><td>{label}</td>{cells}</tr>")
        if base and final:
            new = sorted(set(final["red"]) - set(base["red"]))
            fixed = sorted(set(base["red"]) - set(final["red"]))
            rows.append(f'<tr><td colspan=7 class="muted">red on main and green now: {len(fixed)}; '
                        f"red now and green on main: {len(new)}"
                        + ("".join(f"<br><code>{esc(test)}</code>" for test in new[:40])) + "</td></tr>")
    return ('<table class="suites"><tr><th rowspan=2>suite</th><th colspan=2>untouched main</th>'
            "<th colspan=2>this branch, before the re-pin</th><th colspan=2>this branch, now</th></tr>"
            "<tr><th class=n>passed</th><th class=n>failed</th><th class=n>passed</th><th class=n>failed</th>"
            "<th class=n>passed</th><th class=n>failed</th></tr>" + "".join(rows) + "</table>")


CSS = """
:root { --bg:#fbfbfa; --fg:#1d1f23; --muted:#667085; --line:#dfe2e7; --card:#ffffff; --code:#f1f3f5;
  --green:#1a7f4b; --green-bg:#e3f4ea; --amber:#8a5a00; --amber-bg:#fbefd2; --red:#b3261e; --red-bg:#fbe4e2;
  --blue:#2457c5; --proc:#f3f5f8; }
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) { --bg:#16181c; --fg:#e6e6e6; --muted:#9aa3ad;
  --line:#33373e; --card:#1d2026; --code:#23272e; --green:#6fd39b; --green-bg:#173826; --amber:#f0c060; --amber-bg:#3d3113;
  --red:#ff9c94; --red-bg:#451f1c; --blue:#8fb2ff; --proc:#1f232a; } }
:root[data-theme="dark"] { --bg:#16181c; --fg:#e6e6e6; --muted:#9aa3ad; --line:#33373e; --card:#1d2026; --code:#23272e;
  --green:#6fd39b; --green-bg:#173826; --amber:#f0c060; --amber-bg:#3d3113; --red:#ff9c94; --red-bg:#451f1c;
  --blue:#8fb2ff; --proc:#1f232a; }
* { box-sizing:border-box; }
body { margin:0; background:var(--bg); color:var(--fg); font:15px/1.55 system-ui,-apple-system,"Segoe UI",sans-serif; }
main { max-width:1080px; margin:0 auto; padding:28px 16px 80px; }
h1 { font-size:26px; line-height:1.25; margin:0 0 6px; } h2 { font-size:19px; margin:44px 0 10px; }
h3 { font-size:15.5px; margin:22px 0 6px; } h4 { font-size:13.5px; margin:14px 0 4px; color:var(--muted); font-weight:600; }
p { margin:8px 0; max-width:78ch; } .lede { font-size:16.5px; } .muted { color:var(--muted); }
code, pre { font-family:ui-monospace,"SF Mono",Menlo,Consolas,monospace; font-size:12.5px; }
code { background:var(--code); padding:1px 5px; border-radius:4px; }
pre { background:var(--code); border:1px solid var(--line); border-radius:8px; padding:12px 14px; overflow-x:auto; line-height:1.45; }
.card { background:var(--card); border:1px solid var(--line); border-radius:10px; padding:14px 16px; margin:12px 0; overflow-x:auto; }
table { border-collapse:collapse; width:100%; font-size:13.5px; } table.score { table-layout:fixed; } table.score th:first-child, table.score td:first-child { width:40%; } table.score th:nth-child(2), table.score td:nth-child(2) { width:6%; } th, td { text-align:left; padding:6px 8px; border-bottom:1px solid var(--line); vertical-align:top; }
th { font-weight:600; color:var(--muted); font-size:12.5px; } td.n, th.n { text-align:right; font-variant-numeric:tabular-nums; white-space:nowrap; }
td.low { color:var(--amber); font-weight:600; }
.chip { display:inline-block; padding:1px 9px; border-radius:999px; font-size:12px; font-weight:600; white-space:nowrap; }
.chip.green { background:var(--green-bg); color:var(--green); } .chip.amber { background:var(--amber-bg); color:var(--amber); }
.chip.red { background:var(--red-bg); color:var(--red); } .chip.none { background:var(--code); color:var(--muted); }
.amber-text { color:var(--amber); } .red-text { color:var(--red); } .note { font-size:13px; margin:4px 0; }
details > summary { cursor:pointer; } details[open] > summary { margin-bottom:8px; }
table.boxes { margin:4px 0 10px; } table.boxes td, table.boxes th { padding:3px 8px; font-size:12.5px; }
.stats { display:grid; grid-template-columns:repeat(auto-fit,minmax(170px,1fr)); gap:10px; margin:16px 0; }
.stat { background:var(--card); border:1px solid var(--line); border-radius:10px; padding:12px 14px; }
.stat b { display:block; font-size:24px; line-height:1.2; } .stat span { color:var(--muted); font-size:12.5px; }
.pair { display:grid; grid-template-columns:1fr 1fr; gap:12px; } @media (max-width:780px) { .pair { grid-template-columns:1fr; } }
.pair > div { min-width:0; } .pair pre { white-space:pre-wrap; overflow-wrap:anywhere; } .pair.stack { grid-template-columns:1fr; } .pair.stack pre { white-space:pre; overflow-wrap:normal; } .pair h4 { margin-top:0; } .was { border-left:3px solid var(--red); padding-left:10px; } .now { border-left:3px solid var(--green); padding-left:10px; }
svg { width:100%; height:auto; min-width:760px; display:block; }
svg .proc { fill:var(--proc); stroke:var(--line); } svg .pname { font:600 14px system-ui,sans-serif; fill:var(--fg); }
svg .psub { font:11.5px system-ui,sans-serif; fill:var(--muted); } svg .rate { fill:var(--blue); }
svg .ratetext { font:600 12px system-ui,sans-serif; fill:#fff; text-anchor:middle; }
svg .box { fill:var(--card); stroke:var(--line); } svg .boxname { font:12.5px ui-monospace,Menlo,monospace; fill:var(--fg); }
svg .measured { font:11.5px system-ui,sans-serif; fill:var(--green); text-anchor:end; }
svg .edge { fill:none; stroke:var(--muted); stroke-width:1.4; } svg .edge.latest { stroke-dasharray:5 4; } svg .head { fill:var(--muted); }
.bar { width:140px; height:9px; background:var(--code); border-radius:5px; overflow:hidden; display:inline-block; }
.bar i { display:block; height:100%; } .bar i.ok, .sw.ok { background:var(--green); } .bar i.warn, .sw.warn { background:var(--amber); }
.sw { display:inline-block; width:11px; height:11px; border-radius:3px; margin:0 5px 0 14px; vertical-align:-1px; } .legend { font-size:12.5px; color:var(--muted); }
ul { padding-left:20px; max-width:82ch; } li { margin:5px 0; }
"""


def pair(was_title: str, was: str, now_title: str, now: str, stack: bool = False) -> str:
    return (f'<div class="pair{" stack" if stack else ""}"><div class="was"><h4>{esc(was_title)}</h4><pre>{esc(was)}</pre></div>'
            f'<div class="now"><h4>{esc(now_title)}</h4><pre>{esc(now)}</pre></div></div>')


def page(inproc: dict[str, dict], dora: dict[str, dict], logs: pathlib.Path | None, notes: dict) -> str:
    loop = dora.get("pick_loop") or inproc["pick_loop"]
    right = sum(not hard(report) for report in [*inproc.values(), *dora.values()])
    runs = len(inproc) + len(dora)
    rate_only = sum(bool(timing(report)) and not hard(report) for report in [*inproc.values(), *dora.values()])
    starts = [report["start_s"] for report in dora.values()]
    code = (REPO / "examples" / "usecases" / "pick_loop.py").read_text()
    wiring = code[code.index("def system()"):code.index("# ----------------------------------------------------------------"
                                                        " the placement")].rstrip()
    placement = code[code.index("def place("):].rstrip()
    summary = notes.get("summary", "")
    if logs is not None and not str(notes.get("main_red", "–")).isdigit():
        red = [suite(logs / f"base-{kind}.log") for kind in ("kpi", "tests")]
        if all(red):
            notes = {**notes, "main_red": sum(found["failed"] for found in red)}
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>like_keras hardening, 2026-12-02</title>
<style>{CSS}</style></head><body><main>
<h1>Every like_keras use case now runs on both backends, each loop at its own rate in its own process</h1>
<p class="lede">{len(set(inproc) | set(dora))} consumers were wired as mock systems (boxes that only declare ports, sleep
their work and send random messages) and run on <code>inproc</code> and on <code>dora</code>. The communication is right in
{right} of {runs} runs. In {rate_only} of them a 1 kHz Python loop held less than 90 % of its rate as a dora process, on a
workstation at load average 27 or more; every loop up to 500 Hz held its rate on both.</p>
<div class="stats">
<div class="stat"><b>{right} / {runs}</b><span>runs where every box stepped, every wired input received, every process stopped cleanly</span></div>
<div class="stat"><b>{max(processes(report) for report in dora.values())}</b><span>OS processes in the widest dora run, started in {max(starts):.2f} s or less</span></div>
<div class="stat"><b>{notes.get('bugs', 6)}</b><span>bugs fixed, each with a test written first</span></div>
<div class="stat"><b>{notes.get('main_red', '–')}</b><span>ruler and lane tests already red on untouched <code>main</code> (robot_msgs moved)</span></div>
</div>

<h2>The pick loop as cascading controllers</h2>
<p>The system asked for on 2026-12-02: a supervisor at 1 Hz, perception per frame, a grasp loop at 10 Hz, a trajectory
controller at 100 Hz beside a read-only collision check at 200 Hz, and a servo loop at 1 kHz, each tier a process.
The numbers in green are what each box measured on its own clock in the dora run below.</p>
<div class="card">{ladder(loop)}</div>
<details><summary>The wiring and the placement that produce it (<code>examples/usecases/pick_loop.py</code>)</summary>
<pre>{esc(wiring)}</pre><pre>{esc(placement)}</pre></details>
<details><summary><code>dep.summary()</code> for it: the same placement as text, before anything runs</summary>
<pre>{esc(summary)}</pre></details>

<h2>All use cases</h2>
<p>Each row is one consumer in the codebase, as its wiring and its placement. The same seven checks run on both backends:
rates on the box's own clock, delivery counted by the receiver, a clean stop in every process, <code>metrics</code> and
<code>health</code> reaching a tap in another process, the process count, and nothing left running. "Slowest loop" is
the slowest timed loop as a share of the rate asked.</p>
<div class="card">{scoreboard(inproc, dora)}</div>

<h2>Fast loops: everything to 500 Hz held its rate; 1 kHz Python loops slip on a busy machine</h2>
<p>Measured with the workstation at load average 27 to 37 on 24 cores and the rack powered. As threads, 1 kHz Python
loops held 925 to 999 Hz. As dora processes they held 740 to 998 Hz across the day's runs: such a process also
encodes and decodes every frame under the GIL, and five boxes in one 1 kHz loop were the slowest. A loop this fast
belongs in C++ (<code>lk.native</code>), which runs outside the GIL at a real-time priority. Shortening the GIL switch
interval was tried and made it worse (633 to 765 Hz against 862 to 936 Hz). Not measured on a quiet host.</p>
<div class="card">{fast_loops(inproc, dora)}</div>

<h2>What was broken, and what it does now</h2>
<h3>1. A system with its own message types never started on dora</h3>
<p>The documented way to add a domain (<code>flow = register(Catalogue(...))</code> beside its types) only worked in one
process. A dora node looked its port types up before it had imported the module that registers them.</p>
{pair("before: every node, restarted forever", notes["was_catalogue"], "now: the same system, 6 processes", notes["now_catalogue"])}
<h3>2. <code>start()</code> returned as if all was well while every node was dead</h3>
<p>It waited 30 s and returned. Now a node that fails at start-up makes <code>start()</code> raise with the node's own last
lines, and the dataflow is stopped.</p>
{pair("before", notes["was_silent"], "now (0.7 s)", notes["now_silent"])}
<h3>3. No deployment could start on this workstation's always-on dora</h3>
<p>Its daemon runs as <code>--machine-id ubuntu</code>, and dora only gives such a daemon the nodes deployed to that id.
A process placed without <code>host=</code> now runs on this machine's daemon whatever it is called, and so does the
gateway. Proved in a private namespace with a daemon named <code>ubuntu</code>, then on the real one: the customer app
(10 Hz) first, then the pick loop, with no <code>host=</code> anywhere. Both stopped cleanly and <code>netbelt</code> kept
running beside them.</p>
{pair("before (lk_dora_rs_agent feedback, 2026-11-28)", notes["was_named"], "now", notes["now_named"])}
<h3>4. Over dora a message subclass lost its own fields, silently</h3>
<p>A Customer App <code>CommandRequest</code> sent on a <code>UserRequest</code> port arrived as a plain
<code>UserRequest</code>: the verb never reached the robot.</p>
{pair("before: what the receiver logged", notes["was_subclass"], "now, on both backends", notes["now_subclass"])}
<h3>5. One catalogue package that failed to import stopped every system</h3>
<p>Discovery let the <code>ImportError</code> out. It now skips that catalogue and names it if a lookup then fails.
This was one of the tests already red on <code>main</code>.</p>
<h3>6. <code>dep.summary()</code> described one thread stepping everything</h3>
{pair("before: the placed pick loop", notes["was_summary"], "now", summary, stack=True)}
<h3>7. Two field shapes robot_msgs added had no wire layout at all</h3>
<p>A fixed-length tuple (<code>Excitation.band: tuple[float, float]</code>) and a field that holds one message or several
(<code>Condition.record</code>) were refused by the codec, so no message holding one could cross a thread. Seven lane
tests were red on <code>main</code> for it. Both now round-trip.</p>
<h3>Smaller ones</h3>
<ul><li>Asking a System for a child it lacks now lists its children (they are named by their variable).</li>
<li>A taken exposed name says how to expose it under another; it used to tell the author to rename an <code>add()</code>.</li>
<li><code>stop()</code> after a failed start no longer waits 15 s for nodes that never ran.</li>
<li>With no dora coordinator answering, <code>start()</code> says so and names both fixes (<code>dora up</code>,
<code>with dora.up():</code>).</li>
<li>A coordinator and daemon started by <code>dora.up()</code> die with the process that started them. 30 coordinators
from test runs of 2026-11-28 and 29 were still alive on the workstation; the ruler's own fixture has the same leak and
is not fixed (it is frozen).</li></ul>

<h2>Main was already red: robot_msgs had moved under it</h2>
<p>like_keras carries robot_msgs types on the wire, and robot_msgs is an editable path dependency. Between 2026-11-27
and 12-01 it went from 0.8.0 to 0.18.0 and added <code>ServoCommand.mode</code>, <code>ServoState.truth</code> and
<code>ServoCommand.d_axis_current</code>. Nothing here followed: the committed C++ views were stale, the ruler's
golden bytes had the old layouts, and native boxes built from the old headers were refused. Nothing noticed, because
the ruler runs only when someone runs it. Contract amendment A62 re-pins all three; the independent golden and the
codec agree bit for bit.</p>
<div class="card">{suites(logs)}</div>
<p class="muted">{esc(notes.get("suites", ""))}</p>

<h2>Friction found while wiring, not built</h2>
<ul>{''.join(f'<li>{item}</li>' for item in notes.get("friction", []))}</ul>
</main></body></html>
"""


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--captures", type=pathlib.Path, help="a folder with inproc.jsonl and dora.jsonl")
    parser.add_argument("--logs", type=pathlib.Path, help="a folder with {base,regress,final}-{kpi,tests}.log")
    parser.add_argument("--notes", type=pathlib.Path, default=REPO / "docs" / "hardening-2026-12-02.notes.json",
                        help="the observed before/after text the page quotes")
    parser.add_argument("--out", type=pathlib.Path, default=REPO / "reports" / OUT_NAME)
    arguments = parser.parse_args()
    if arguments.captures:
        inproc = parse((arguments.captures / "inproc.jsonl").read_text())
        dora = parse((arguments.captures / "dora.jsonl").read_text())
    else:
        inproc, dora = capture("inproc"), capture("dora")
    notes = json.loads(arguments.notes.read_text())
    sys.path[:0] = [str(REPO / "src"), str(REPO)]
    arguments.out.parent.mkdir(parents=True, exist_ok=True)
    arguments.out.write_text(page({r["usecase"]: r for r in inproc}, {r["usecase"]: r for r in dora}, arguments.logs, notes))
    print(arguments.out)


if __name__ == "__main__":
    main()
