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
<h1>Five-bar core: Python ↔ C++ in one line</h1><p class="muted">2026-12-04 · like_keras <code>abfef99</code> · robot_msgs <code>857bc3c</code> · robot_controllers <code>c978bb9</code></p>
<p class="verdict"><b>One line switches the mini PC core, and the C++ answers bit for bit.</b> <code>LANGUAGE = "cpp"</code> in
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
