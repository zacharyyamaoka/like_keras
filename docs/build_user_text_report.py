"""Build the user-text-stream report (examples/user_text): three boundary variants, run live, plotted and compared.

    env -u VIRTUAL_ENV uv run --directory /home/bam/like_keras python docs/build_user_text_report.py

Runs each variant's scripted session on the pendulum twin (nothing is replayed from a file), draws the joint angle over
time as inline SVG with every user input marked, and writes /home/bam/like_keras/reports/user-text-stream-2026-11-29.html.
"""

from __future__ import annotations

import html
import pathlib
import re
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO)]

from examples.user_text.common import SESSION, SESSION_END_S, run_session  # noqa: E402
from examples.user_text.v1_text_stream import TextFrontend  # noqa: E402
from examples.user_text.v2_request_stream import RequestFrontend  # noqa: E402
from examples.user_text.v3_sensor_per_modality import ModalityFrontend  # noqa: E402

OUT = REPO / "reports" / "user-text-stream-2026-11-29.html"
VAULT = "obsidian://open?vault=zach_brain&file="
NOTES = {
    "LLM-facing robot APIs, prior art": "Projects/robot_msgs/Robot Text Interface — LLM-Facing Robot APIs, Prior Art (2026-11-29)",
    "Updating the robot for lifelong learning, tiers": "Projects/like keras/Updating the Robot for Lifelong Learning — Tiers and Prior Art (2026-11-29)",
    "Robot top-level API, body + mind + copy (Nov 28)": "Projects/robot_msgs/Robot — Top-Level API and Domain Names, 5 + 5 Proposals (2026-11-28)",
    "Daily note, Nov 29": "Sources/Daily Notes/Daily Note - Nov 29 2026",
}
VARIANTS = (
    ("V1", "UserTextStream — text only", TextFrontend(),
     "One input <code>user_text</code> (who, when, a string). Slash commands and free text are both just text; the robot "
     "parses inside. Replies stream out as text."),
    ("V2", "UserRequest stream — typed, text is one kind", RequestFrontend(),
     "One input <code>user_requests</code> carrying <code>TextRequest</code> | <code>CommandRequest</code> | "
     "<code>TeleopRequest</code>, each with the sender's <code>request_id</code>. Out: <code>UserResponse</code> with a "
     "lifecycle: received → accepted / refused → running → done."),
    ("V3", "One sensor per modality", ModalityFrontend(),
     "Three inputs: <code>user_text</code>, <code>teleop</code> (velocity samples) and <code>estop</code> (a button). "
     "Replies stream out as text."),
)


def plot(ticks, width=760, height=200) -> str:
    """Joint angle (deg) vs time, torque-off shaded, each scripted user input a tick mark on the time axis."""
    left, right, top, bottom = 44, 10, 10, 34
    span_x, low, high = SESSION_END_S, -60.0, 60.0
    def x(t): return left + (width - left - right) * t / span_x
    def y(a): return top + (height - top - bottom) * (high - max(low, min(high, a))) / (high - low)
    parts = []
    off = [r.stamp for r in ticks if not r.torque_on]
    if off:
        parts.append(f'<rect x="{x(off[0]):.1f}" y="{top}" width="{x(off[-1]) - x(off[0]):.1f}" '
                     f'height="{height - top - bottom}" class="off"/><text x="{x(off[0]) + 4:.1f}" y="{top + 12}" '
                     f'class="lbl">torque off (e-stop)</text>')
    for value in (-45, 0, 45):
        parts.append(f'<line x1="{left}" x2="{width - right}" y1="{y(value):.1f}" y2="{y(value):.1f}" class="grid"/>'
                     f'<text x="{left - 6}" y="{y(value) + 4:.1f}" class="ax" text-anchor="end">{value}°</text>')
    for second in range(0, int(span_x) + 1):
        parts.append(f'<text x="{x(second):.1f}" y="{height - bottom + 14}" class="ax" text-anchor="middle">{second} s</text>')
    path = " ".join(f"{'M' if i == 0 else 'L'}{x(r.stamp):.1f},{y(r.angle_deg):.1f}" for i, r in enumerate(ticks))
    parts.append(f'<path d="{path}" class="angle"/>')
    for event in SESSION:
        kind = "estop" if "estop" in event.text else "stop" if event.text == "stop" else "ev"
        parts.append(f'<line x1="{x(event.at_s):.1f}" x2="{x(event.at_s):.1f}" y1="{height - bottom}" '
                     f'y2="{height - bottom + 5}" class="{kind}"><title>{event.at_s:.2f} s {html.escape(event.source)}: '
                     f'{html.escape(event.text)}</title></line>')
    for t, label in ((0.3, "go home"), (1.6, "swing"), (3.6, "stop"), (4.4, "jog"), (6.2, "e-stop"), (7.0, "reset")):
        parts.append(f'<text x="{x(t) + 2:.1f}" y="{height - 4}" class="lbl">{label}</text>')
    return (f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="joint angle over time">'
            + "".join(parts) + "</svg>")


def colour(line: str) -> str:
    escaped = html.escape(line)
    for word, cls in (("refused", "bad"), ("done", "ok"), ("accepted", "ok"), ("received", "dim"), ("torque OFF", "bad")):
        escaped = escaped.replace(word, f'<span class="{cls}">{word}</span>')
    escaped = re.sub(r"^( *[\d.]+ s  in )", r'<span class="in">\1</span>', escaped)
    return escaped


def readme_table() -> str:
    text = (REPO / "examples/user_text/README.md").read_text()
    rows = [line for line in text.split("## Comparison", 1)[1].splitlines() if line.startswith("|")]
    def cells(row): return [c.strip() for c in row.strip("|").split("|")]
    def inline(s): return re.sub(r"`([^`]+)`", r"<code>\1</code>", re.sub(r"\*([^*]+)\*", r"<em>\1</em>", html.escape(s)))
    head, body = cells(rows[0]), [cells(r) for r in rows[2:]]
    return ("<table><tr>" + "".join(f"<th>{inline(c)}</th>" for c in head) + "</tr>"
            + "".join("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in r) + "</tr>" for r in body) + "</table>")


def main() -> None:
    sections = []
    for key, title, frontend, blurb in VARIANTS:
        result = run_session(frontend)
        estop_part = [l for l in result.lines if 6.15 <= float(l.split()[0]) <= 7.05]
        sections.append(f"""
<section class="variant"><h3>{key} · {html.escape(title)}</h3><p>{blurb}</p>
{plot(result.ticks)}
<details><summary>Full transcript ({len(result.lines)} lines)</summary><pre>{"<br>".join(colour(l) for l in result.lines)}</pre></details>
<p class="sub">The e-stop moment:</p><pre>{"<br>".join(colour(l) for l in estop_part)}</pre></section>""")
    first = run_session(TextFrontend()).lines[:12]
    links = " · ".join(f'<a href="{VAULT}{html.escape(path)}">{html.escape(name)}</a>' for name, path in NOTES.items())
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>User Text Stream</title><style>
:root{{--bg:#fbfaf7;--fg:#1d1d1b;--dim:#77736b;--line:#d9d5cc;--card:#fff;--accent:#2f6fb2;--ok:#2e7d4f;--bad:#b23a2f;--off:#f3dcd8}}
@media (prefers-color-scheme:dark){{:root:not([data-theme="light"]){{--bg:#161614;--fg:#e9e6df;--dim:#9a958b;--line:#3a3833;--card:#1f1e1b;--accent:#7fb0e6;--ok:#7cc79a;--bad:#ec8a80;--off:#4a2a26}}}}
:root[data-theme="dark"]{{--bg:#161614;--fg:#e9e6df;--dim:#9a958b;--line:#3a3833;--card:#1f1e1b;--accent:#7fb0e6;--ok:#7cc79a;--bad:#ec8a80;--off:#4a2a26}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;max-width:980px;margin:0 auto;padding:24px 16px}}
h1{{font-size:24px;margin:0 0 4px}} h2{{font-size:18px;margin:28px 0 8px}} h3{{margin:0 0 4px;font-size:16px}}
.verdict{{font-size:17px;font-weight:600;border-left:4px solid var(--accent);padding:6px 12px;background:var(--card)}}
.variant{{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:14px;margin:14px 0}}
pre{{font:12px/1.45 ui-monospace,monospace;overflow-x:auto;background:var(--bg);border:1px solid var(--line);padding:8px;border-radius:6px;white-space:pre}}
svg{{width:100%;height:auto}} .angle{{fill:none;stroke:var(--accent);stroke-width:1.8}} .grid{{stroke:var(--line)}}
.ax,.lbl{{fill:var(--dim);font-size:10px}} .off{{fill:var(--off)}} .ev{{stroke:var(--dim);stroke-width:1.5}}
.stop{{stroke:var(--ok);stroke-width:2.5}} .estop{{stroke:var(--bad);stroke-width:2.5}}
.ok{{color:var(--ok)}} .bad{{color:var(--bad)}} .dim,.sub{{color:var(--dim)}} .in{{font-weight:600}}
table{{border-collapse:collapse;width:100%;font-size:13px;display:block;overflow-x:auto}} td,th{{border:1px solid var(--line);padding:6px;vertical-align:top;text-align:left}}
code{{font-size:12.5px}} a{{color:var(--accent)}} li{{margin:3px 0}}
</style></head><body>
<h1>The user as a sensor: three boundary variants</h1>
<p class="sub">like_keras <code>examples/user_text/</code> · main @ c690daa · pendulum twin, 50 Hz · 2026-11-29</p>
<p class="verdict">All three run the same session and pass the same 37 tests. Recommendation: V2's single typed stream with a reply lifecycle, keeping the raw text in every request; V3's separate wire only for the physical e-stop button.</p>

<h2>What the first output looks like</h2>
<p>Typed into the chat or sent from the CLI or SDK, it all lands on one stream. The robot reads it on its next tick and streams back a receipt, then a decision:</p>
<pre>{"<br>".join(colour(l) for l in first)}</pre>

<h2>The three variants, run live</h2>
<p class="sub">Blue line: joint angle. Ticks on the time axis: each user input (green = soft stop, red = e-stop; hover for the text). The soft stop at 3.6 s slows to rest over about 0.3 s instead of dropping torque; the e-stop at 6.2 s cuts torque on the tick it arrives, even with Zach's <code>/home</code> queued on the same tick.</p>
{"".join(sections)}

<h2>Comparison</h2>{readme_table()}

<h2>What the prior art says</h2>
<ul>
<li><b>"User = sensor" is what the newest robot models do.</b> π0.5, GR00T and Helix feed the instruction in as part of the observation on every step; Inner Monologue puts human lines and the robot's own feedback into one text log.</li>
<li><b>Every system that ships wraps the text in a typed envelope</b> (ROS 2 actions, Spot, Viam, MCP, Claude Code's stream-json): id, who sent it, and a lifecycle. That favours V2.</li>
<li><b>Stops:</b> your "stop is a request" is a Category 2 protective stop in IEC 60204-1 / ISO 10218, which is allowed, but only on top of a Category 0/1 e-stop that does not go through software. So the behaviour-tree e-stop is a software stop; the physical button and the bus guard stay below it.</li>
<li><b>Several users, one stream:</b> Spot-style leases inside the mind, one owner per part of the body, with sub-leases.</li>
<li><b>Multi-robot:</b> a cell robot has one text inbox and passes typed sub-requests to each child robot's own stream; replies come back tagged with the parent request's id.</li>
</ul>
<p>Vault notes: {links}</p>

<h2>Decision surface</h2>
<ul>
<li><b>Done and proved:</b> three variants, chat REPL, CLI and SDK all on one skills table; 53 tests pass (38 user-text + 15 scenario tests). The first 37 were checked against five deliberate breaks, and each one went red. V2's transcripts (scripted session and piped chat) are byte-identical before and after the move to robot_msgs.</li>
<li><b>Decided for you:</b> e-stop latches until an operator sends <code>/reset</code>; anyone, including the guest, may e-stop; anyone with motion permission may soft-stop, whatever their priority; undo: <code>git revert c690daa</code> in like_keras.</li>
<li><b>Decided for you:</b> V2 is the default pick, so its types now live in <code>robot_msgs.interaction</code> (robot_msgs <code>64789ef</code>): <code>UserRequest</code> (<code>header</code>, the sender's <code>request_id</code>, <code>source</code>, the raw <code>text</code> on every kind) with <code>TextRequest</code>, <code>CommandRequest</code> and <code>TeleopRequest</code> (<code>name</code> + <code>velocity</code> in rad/s; the edge converts degrees), and <code>UserResponse</code> (status received / accepted / refused / running / done, plus answer for a query). Only the per-tick <code>UserResponses</code> batch stays in the example. Revertable: revert that robot_msgs commit and the like_keras commit that switched V2.</li>
<li><b>Left:</b> your confirmation of V2 (the move to robot_msgs is cheap to undo if you pick V1 or V3); an LLM fallback for free text that outputs the same typed request. The stream stays an input of the robot's own <code>lk.System</code>; front-ends append to it from outside.</li>
<li><b>like_keras gaps found:</b> a port sends one message per step (replies are batched); <code>update()</code> returns an old output again (a <code>seq</code> number works around it); there's no queue input that also ticks, so a placed dora run could drop messages; a system input can't be typed as a union.</li>
<li><b>Needs you:</b> confirm V2 (already applied as the default) or pick V1 / V3.</li>
</ul>
</body></html>"""
    OUT.write_text(page)
    print(OUT, f"{OUT.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
