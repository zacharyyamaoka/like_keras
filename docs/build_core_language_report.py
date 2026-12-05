"""Builds reports/core-language-switch-2026-12-04.html: the five-bar always-on core's Python/C++ line, with its evidence.

    python3 /home/bam/like_keras/docs/build_core_language_report.py

Reads the evidence under reports/media/core-language-2026-12-04/ (ab.json: the lockstep A/B pick; core-*.out: the
real core's ready line asked python and cpp). Standard library only; writes one self-contained page.
"""

from __future__ import annotations

import html
import json
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "reports" / "media" / "core-language-2026-12-04"
OUT = ROOT / "reports" / "core-language-switch-2026-12-04.html"


def ready(name: str) -> dict:
    line = next(line for line in (EVIDENCE / name).read_text().splitlines() if line.startswith('{"ready"'))
    return json.loads(line)["language"]


def rows_table(language: dict) -> str:
    body = [f"<tr><td><code>{html.escape(n.split('.', 1)[-1])}</code></td><td>node</td><td class='{v['ran']}'>{v['ran']}</td>"
            f"<td>{html.escape(v.get('why', '') or '')}</td></tr>" for n, v in sorted(language["nodes"].items())]
    body += [f"<tr><td><code>{html.escape(r['part'])}</code> (inside controller)</td><td>part</td>"
             f"<td class='{r['ran']}'>{r['ran']}</td><td>{html.escape(r['why'])}</td></tr>" for r in language["parts"]]
    return ("<table><tr><th>what</th><th>level</th><th>ran</th><th>why</th></tr>" + "".join(body) + "</table>")


SEAM = """<svg viewBox="0 0 760 230" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="the language line's seam">
<style>text{font:13px system-ui;fill:var(--fg)} .b{fill:var(--card);stroke:var(--line);rx:8}
.hot{stroke:var(--accent);stroke-width:2} line{stroke:var(--line);stroke-width:1.5;marker-end:url(#a)}</style>
<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0L10,5L0,10z" fill="var(--line)"/></marker></defs>
<rect class="b hot" x="10" y="90" width="170" height="50"/><text x="22" y="112">core.py: LANGUAGE = "cpp"</text><text x="22" y="130">or --language cpp</text>
<rect class="b" x="240" y="20" width="220" height="50"/><text x="252" y="42">lk.Deployment(language=)</text><text x="252" y="60">every node (A68)</text>
<rect class="b" x="240" y="160" width="220" height="50"/><text x="252" y="182">Controller(language=)</text><text x="252" y="200">parts inside a node</text>
<rect class="b" x="520" y="90" width="230" height="50"/><text x="532" y="112">robot_msgs.language</text><text x="532" y="130">reads each package's robot-sdk.toml</text>
<rect class="b hot" x="520" y="170" width="230" height="45"/><text x="532" y="190">JointTrajectoryControllerCpp ✓</text><text x="532" y="207">JointCommandControllerCpp ✓</text>
<line x1="180" y1="108" x2="238" y2="50"/><line x1="180" y1="125" x2="238" y2="180"/>
<line x1="460" y1="45" x2="518" y2="105"/><line x1="460" y1="185" x2="518" y2="125"/><line x1="635" y1="140" x2="635" y2="168"/>
</svg>"""


def box_section() -> str:
    """The headline once the box flew it: the N95 on the real arm, Python IK vs robot_reach's C++ IK, from n95_real_arm.json
    (the mini PC session's numbers for its first cpp session against the python cycles before it)."""
    path = EVIDENCE / "n95_real_arm.json"
    if not path.is_file():
        return ""
    d = json.loads(path.read_text())
    pw, lp = d["plan_wall_s"], d["look_plus_plan_s"]
    return f"""<h2>Headline: on the N95, real arm</h2>
<p class="verdict"><b>On the box, planning a pick dropped from {pw['python']['median']:.2f} s to {pw['cpp']['median']:.2f} s (median),
and its long tail is gone: mean {pw['python']['mean']:.2f} s → {pw['cpp']['mean']:.2f} s.</b> One switch, <code>ROBOT_LANGUAGE=cpp</code>,
moved the arm's IK into robot_reach's C++ twin. {d['errors']} errors. Look + plan per pick: {lp['python']['median']:.2f} s → {lp['cpp']['median']:.2f} s.</p>
<div class="k"><div><b>{pw['python']['median']:.2f} → {pw['cpp']['median']:.2f} s</b>planning per pick, median</div>
<div><b>{pw['python']['mean']:.2f} → {pw['cpp']['mean']:.2f} s</b>planning per pick, mean</div>
<div><b>p90 {pw['python']['p90']:.2f} s → max {pw['cpp']['max']:.2f} s</b>the slow picks</div>
<div><b>{lp['python']['median']:.2f} → {lp['cpp']['median']:.2f} s</b>look + plan, median</div></div>
<table><tr><th></th><th>Python IK</th><th>C++ IK</th></tr>
<tr><td>planning per pick (plan_wall_s), median</td><td>{pw['python']['median']:.2f} s</td><td class="cpp">{pw['cpp']['median']:.2f} s</td></tr>
<tr><td>planning per pick, mean</td><td>{pw['python']['mean']:.2f} s</td><td class="cpp">{pw['cpp']['mean']:.2f} s</td></tr>
<tr><td>slowest picks</td><td>p90 {pw['python']['p90']:.2f} s</td><td class="cpp">max {pw['cpp']['max']:.2f} s</td></tr>
<tr><td>look + plan, median</td><td>{lp['python']['median']:.2f} s</td><td class="cpp">{lp['cpp']['median']:.2f} s</td></tr></table>
<p class="muted">{html.escape(d['box'])}. C++: session {html.escape(d['cpp_session'])}; Python: {html.escape(d['python_baseline'])}.
Parity on the box: {html.escape(d['parity_on_box'])}. Language report: "{html.escape(d['language_report'])}". The earlier
twin-only proof on the box was 1.27–1.47 s per plan. One C++ session so far.</p>{n95_stage_table()}"""


def n95_stage_table() -> str:
    """Per look on the box, from its two bam_trace profiles (docs/n95_trace_stages.py -> n95/n95_stages.json)."""
    path = EVIDENCE / "n95" / "n95_stages.json"
    if not path.is_file():
        return ""
    d = json.loads(path.read_text())
    py, cpp = d["python"], d["cpp"]
    def row(stage):
        b, c = py[stage], cpp[stage]
        hot = " class='cpp'" if stage.startswith("grasp plan") else ""
        return (f"<tr><td>{html.escape(stage)}</td><td>{b['median']:.2f} s</td><td{hot}>{c['median']:.2f} s</td>"
                f"<td>{b['mean']:.2f} s</td><td{hot}>{c['mean']:.2f} s</td></tr>")
    rows = "".join(row(k) for k in py if k != "looks")
    return f"""<h3>Per stage on the box, per look</h3>
<p><b>The grasp plan, where the IK lives, went {py['grasp plan (arm IK + legs + checks)']['median']:.2f} s → {cpp['grasp plan (arm IK + legs + checks)']['median']:.2f} s
(median). Detect is now the biggest stage on the N95, at about 1 s a look.</b> Detect doesn't call the IK, so its 0.83 → 1.11 s swing is not the
switch; the cause isn't traced (each run saw a different belt). It is bam_rack_twin's height-map perception (<code>heightmap_grasp.detect</code>), so it is
the next thing to speed up, not a stable robot-sdk package.</p>
<table><tr><th>stage, per look</th><th>Python, median</th><th>C++, median</th><th>Python, mean</th><th>C++, mean</th></tr>{rows}</table>
<p class="muted">{py['looks']} Python looks vs {cpp['looks']} C++ looks, real arm. Box runs
<code>pick_loop_full_arm_repick_real_20261205T060301Z</code> (Python) and <code>…T064147Z</code> (C++), same pin and flags. Stage times
are the direct children of <code>heightmap_pick._plan_look</code> in the box's profile traces.</p>"""


def ik_section() -> str:
    """The headline: the mini PC's own pick (bam_rack_twin pick_loop_v1, twin) with its arm IK in Python vs robot_reach's C++ twin,
    per stage, from ik_ab_evidence.json (scratch copy of the box's pin + the one-line hook; workstation, all cores and taskset 0-3)."""
    path = EVIDENCE / "ik_ab_evidence.json"
    if not path.is_file():
        return ""
    d = json.loads(path.read_text())
    st, mb, eq = d["per_stage"], d["microbench_us_per_call"], d["bit_equality"]
    stages = [("plan_wall_s (every cycle, every run)", "planning per pick (what the box logs)", 1.0),
              ("ik_s_per_look (normal-look runs, median)", "arm IK per look", 1.0),
              ("plan_grasp_s (normal-look runs, median)", "grasp plan (IK + legs + checks)", 1.0),
              ("legs_s (normal-look runs, median)", "leg tapes", 1.0),
              ("detect_s (normal-look runs, median)", "detect (heightmap)", 1.0),
              ("camera_trigger_s (normal-look runs, median)", "camera trigger", 1.0)]
    def cell(key, base, new):
        b, c = st[base].get(key), st[new].get(key)
        if b is None or c is None:
            return "<td>–</td><td>–</td><td></td>"
        ratio = f"{b / c:.1f}×" if c else ""
        hot = " class='cpp'" if key.startswith(("plan_wall", "ik_", "plan_grasp")) else ""
        return f"<td>{b:.3f} s</td><td{hot}>{c:.3f} s</td><td>{ratio}</td>"
    rows = "".join(f"<tr><td>{label}</td>{cell(key, 'base all', 'cpp all')}{cell(key, 'base c4', 'cpp c4')}</tr>" for key, label, _ in stages)
    shadow = next(v for k, v in eq.items() if k.startswith("solve_shadow"))
    pw_b, pw_c = st["base all"]["plan_wall_s (every cycle, every run)"], st["cpp all"]["plan_wall_s (every cycle, every run)"]
    return f"""<h2>Per stage on the workstation: the mini PC's pick, Python vs C++</h2>
<p class="verdict"><b>The arm's IK in C++ halves a pick's planning: {pw_b:.2f} s → {pw_c:.2f} s, bit-equal plans.</b> The C++ IK solve
takes {mb['all_cores']['cpp_solve_wrapper_us']:.0f} µs against {mb['all_cores']['python_solve_us']:.0f} µs in Python. It is the box's own program
(bam_rack_twin <code>pick_loop_v1</code>, twin, the <code>armhold-next26</code> pin, box flags) in a scratch copy, with one hook line that
points <code>full_arm_pan.solve</code> at robot_reach's <code>five_bar_pan</code>. <code>ROBOT_LANGUAGE=cpp</code> picks its C++ twin.
Measured on the workstation; the N95 numbers are the headline above.</p>
<table><tr><th>stage</th><th>Python</th><th>C++</th><th></th><th>Python, 4 cores</th><th>C++, 4 cores</th><th></th></tr>{rows}</table>
<p class="muted">Interleaved runs on a loaded host (load 56–93 on 24 CPUs). Detect and the camera trigger don't touch the IK, so their swings
are noise. The per-look rows use only looks that needed ~810 IK calls; a missed cycle walks ~4,240 and would swamp the median. Equality:
{shadow['calls']} of {shadow['calls']} <code>fp.solve</code> calls in a C++ twin pick matched the pinned IK in every field, and 3 of 3 plans,
replanned in-process with each IK, are bit-equal (47,877 values). Plus 5,000 recorded solves and 20,000 random targets: 0 differ.
robot_reach <code>9e05dbc</code> (same IK as <code>4cee491</code>, which the box pins).</p>"""


def planning_section() -> str:
    """The box's own pick program (bam_rack_twin pick_loop_v1, twin, armhold-next26 pin): per-stage wall time and the share of planning
    per package, from minipc_planning_stages.json (workstation, all cores and taskset 0-3, BAM_PICK_LEARNED_GRASP unset)."""
    path = EVIDENCE / "minipc_planning_stages.json"
    if not path.is_file():
        return ""
    d = json.loads(path.read_text())
    runs, share = d["runs"], d["package_share_owner_attribution"]
    rows = "".join(
        f"<tr><td>{html.escape(stage)}</td><td>{runs['all_cores'][stage]['median']:.2f} s</td>"
        f"<td>{runs['taskset_0-3'].get(stage, {}).get('median', float('nan')):.2f} s</td></tr>"
        for stage in runs["all_cores"])
    pkg = share["all_cores"]["plan_look (detect + plan)"]
    stable = ("robot_msgs", "robot_models", "robot_reach", "robot_collision", "robot_trajectories", "robot_controllers", "sim2real")
    bars = "".join(
        f"<tr><td><code>{html.escape(name.split('/')[-1] if name.startswith('other:') else name)}</code></td><td>{100 * v:.1f} %</td>"
        f"<td><div style='background:var(--accent);height:10px;width:{max(1, round(300 * v))}px'></div></td></tr>"
        for name, v in sorted(pkg.items(), key=lambda kv: -kv[1]))
    in_stable = sum(v for k, v in pkg.items() if k in stable)
    return f"""<h2>Why the IK: where the pick's planning time went before</h2>
<p class="verdict" style="border-left-color:var(--py)"><b>Before the IK moved, {100 * in_stable:.1f} % of a pick's planning ran in
the stable robot-sdk packages, so their C++ could not move the pick time.</b> The box runs bam_rack_twin's <code>pick_loop_v1</code>
(the <code>armhold-next26</code> pin, <code>ARM_MODE=twin</code>), not the like_keras core above. 93 % of its planning is
bam_rack_twin's own code. The largest pieces are the arm's IK (<code>full_arm_pan</code>, ~810 solves a pick) and the camera trigger's
silhouette checks.</p>
<p>The box's own command was rerun on the workstation in-process, with all cores and with 4 cores (<code>taskset -c 0-3</code>)
standing in for the N95. The host was at load ~50, so read the numbers as ±30 %. On the box the same plan is 1.27–1.47 s.</p>
<table><tr><th>stage, median per pick</th><th>all cores</th><th>4 cores</th></tr>{rows}</table>
<h3>Share of the plan step by package</h3><table><tr><th>package</th><th>share</th><th></th></tr>{bars}</table>
<p><b>Faster without C++:</b> the env sets <code>BAM_PICK_LEARNED_GRASP=off</code>, but the code reads "off" as a model name and runs a
failing scorer every look (+3.2 s a pick where rgb_grasp_loop is installed). I've sent this to the mini PC session.
<b>The C++ that pays:</b> the arm's IK (~0.4 s a pick on the workstation), now in robot_reach (the headline above).</p>"""


def main() -> None:
    ab = json.loads((EVIDENCE / "ab.json").read_text())
    py, cpp = ready("core-python.out"), ready("core-cpp.out")
    types = next(r for r in ab["cpp"]["rows"] if "jtc_type" in r)
    jtc_cpp, jcc_cpp = types["jtc_type"], types.get("jcc_type", "?")
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Core Language Switch</title><style>
:root{{--bg:#fbfaf7;--fg:#1d1d1b;--muted:#6b6a65;--card:#fff;--line:#c9c6bd;--accent:#2f6fde;--ok:#1f7a3d;--py:#8a6d1f}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151514;--fg:#ecebe6;--muted:#a3a19a;--card:#1f1f1d;--line:#4a4944;--accent:#6c9cff;--ok:#5fcf86;--py:#e0bf5f}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui;max-width:920px;margin:0 auto;padding:24px 16px}}
h1{{font-size:26px;margin:0 0 4px}} h2{{font-size:18px;margin-top:32px}} .muted{{color:var(--muted)}}
.verdict{{background:var(--card);border-left:4px solid var(--ok);padding:12px 16px;border-radius:6px}}
table{{border-collapse:collapse;width:100%;font-size:13px;display:block;overflow-x:auto}} td,th{{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}}
.cpp{{color:var(--ok);font-weight:600}} .python{{color:var(--py)}} code,pre{{font:12.5px ui-monospace,monospace}}
pre{{background:var(--card);border:1px solid var(--line);padding:10px;border-radius:6px;overflow-x:auto}} svg{{width:100%;height:auto}}
.k{{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:10px}} .k div{{background:var(--card);border:1px solid var(--line);border-radius:6px;padding:10px}}
.k b{{display:block;font-size:22px}}
</style></head><body>
<h1>Mini PC stack: Python ↔ C++</h1><p class="muted">2026-12-04 · like_keras <code>abfef99</code> · robot_msgs <code>857bc3c</code> · robot_controllers <code>c978bb9</code> · robot_reach <code>4cee491</code> · box pin next33</p>
{box_section()}{ik_section()}{planning_section()}
<h2>The like_keras core's switch</h2>
<p class="verdict"><b>One line switches the like_keras five-bar core to C++, and the C++ answers bit for bit. That core is not what the mini PC runs today (see the next section).</b> <code>LANGUAGE = "cpp"</code> in
<code>examples/bam_fb_arm/core.py</code> (or <code>--language cpp</code>) asks every node and every part inside one. Today two
parts inside the controller node have C++ twins: the joint trajectory controller (JTC) and the joint command controller
(jcc). Both run C++, and a 600-tick lockstep pick is bit-identical to the Python run. The 6 nodes have no C++ side yet.
They stay Python, and each one's row says so.</p>
<div class="k"><div><b>{cpp['ran_cpp']} of {cpp['of']}</b>ran C++ on the core, asked cpp</div>
<div><b>{'identical' if ab['bit_identical'] else 'DIFFERENT'}</b>{ab['ticks']} lockstep ticks, Python vs C++ JTC</div>
<div><b>{ab['python']['wall_s']} s / {ab['cpp']['wall_s']} s</b>wall, Python / C++ (the loop's Python dominates)</div>
<div><b>0.5 / 1.6 µs</b>C++ tick alone, JTC / jcc (Python jcc: 65–98 µs)</div></div>
<h2>The seam</h2>{SEAM}
<p>One word, two levels. Node level: <code>lk.Deployment(system, language=)</code> (like_keras CONTRACT §15 A68) swaps a whole
component for its C++ side. Part level: the Controller builds its JTC through <code>robot_msgs.language</code>. Which C++ side
counts is never written in the core. It comes from each package's own <code>[[implementations]]</code> row in
<code>robot-sdk.toml</code>, and only with a parity test and a working compiler on the machine. Otherwise the part runs
Python and says why.</p>
<h2>The real core, asked cpp (ready line)</h2>{rows_table(cpp)}
<h2>The real core, asked python</h2>{rows_table(py)}
<h2>A/B: the same pick, both languages</h2>
<p><code>example.trace_wired({ab['ticks']})</code>: inproc lockstep at 100 Hz on the MuJoCo twin. Every joint position the arm kept is compared.
Python ran the Python JTC and jcc; C++ ran <code>{html.escape(jtc_cpp)}</code> and <code>{html.escape(jcc_cpp)}</code>.
Result: <b>{'bit-identical' if ab['bit_identical'] else 'different'}</b>, and the arm moved. The robot_controllers parity suite
(1,812 tests) and robot_msgs' jcc parity tests hold the twins equal on every call. The jcc tests rerun 16 existing test files on both sides in lockstep, plus 100 fuzz seeds, and changing the C++ on purpose turns them red.</p>
<pre>{html.escape(json.dumps({k: ab[k] for k in ('ticks', 'bit_identical', 'moved')}))}
{html.escape(chr(10).join(r['part'] + ' ran ' + r['ran'] + ': ' + r['why'] for r in ab['cpp']['rows'] if 'part' in r))}</pre>
<h2>What is done, what is next</h2>
<ul>
<li><b>Done:</b> the language line on robot_msgs main (0.21.0, 2,549 tests). The like_keras node-level line (A68) and the core's
<code>LANGUAGE</code> line with tests. The C++ JTC twin brought back to parity with main's Python law (amendment 14). The C++ JointCommandController (robot_msgs 0.22.0). All landed.</li>
<li><b>Next, for more of the core in C++:</b> the other nodes need C++ sides: the hardware/servo bus, the tick source, the
ControllerManager/JointCommandController (robot_msgs), and the recorder. The highest payoff is the whole 100 Hz controller
node as one C++ component (<code>lk.native</code>). Measured why: the C++ jcc tick takes 1.6 µs, but through its Python wrapper it takes 47–108 µs. Building the
Python <code>ServoCommand</code> takes about 45 µs a tick, so the speed only shows once the whole tick stays in C++. A separate C++ ControllerManager in robot_msgs was ruled out: it can't
include the JTC header (robot_controllers depends on robot_msgs, not the other way round).</li>
<li><b>Not landed:</b> robot_bt's C++ engine switch (<code>scripts/engine-switch</code>, conflicts with main in its C++ runner). The
behaviour tree sits outside the core, so the core doesn't need it.</li>
<li><b>robot_sdk_cpp_agent</b> (port the whole SDK as pure C++, scored on zero differences): its scoring tool is frozen, but
0 of 1,717 functions are ported. Its first step is robot_thermal.</li>
</ul></body></html>"""
    OUT.write_text(page)
    print(OUT)


if __name__ == "__main__":
    main()
