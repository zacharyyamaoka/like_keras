"""Build reports/synced-inputs-2026-12-02.html: inputs that belong together in time (like_keras.synced, CONTRACT §15
A65). Stdlib only. Every pairing, error, refusal and example output on the page comes from a run made while it is
built; the suite results come from docs/synced/checks-2026-12-02.json.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B docs/build_synced_report.py
"""

from __future__ import annotations

import dataclasses
import json
import pathlib
import statistics
import sys
import tempfile

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO), str(REPO / "docs")]

import like_keras as lk  # noqa: E402
from build_live_io_report import CSS, esc, rich  # noqa: E402  (one stylesheet for both reports)
from examples.synced import __main__ as runner  # noqa: E402
from examples.synced import cell  # noqa: E402
from examples.synced.msgs import Frame, JointReading, Pairing  # noqa: E402
from like_keras.live_io import live_io  # noqa: E402

OUT = REPO / "reports" / "synced-inputs-2026-12-02.html"
DOCS = REPO / "docs" / "synced"
COLOURS = {"latest_input": "#b3261e", "one_of_each": "#d98200", "latest": "#0072b2", "nearest": "#56b4e9",
           "interpolate": "#009e73"}


# ---------------------------------------------------------------- runs made for this page


def measured(seconds: float = 40.0) -> dict:
    """The five ways for `seconds`: per way, every pairing as (frame, frame stamp, joints stamp, error in mm)."""
    with tempfile.TemporaryDirectory() as folder:
        system = cell.build(transcript=folder)
        dep = cell.place(lk.Deployment(system, realtime=False), system)
        dep.start(until=seconds)
        dep.stop()
        found = {}
        for file in sorted(pathlib.Path(folder).glob("*.jsonl")):
            rows = [Pairing(**json.loads(line)) for line in file.read_text().splitlines()]
            found[file.stem] = [(row.frame, row.frame_stamp, row.joints_stamp, cell.error_mm(row)) for row in rows]
    return found


@dataclasses.dataclass(frozen=True)
class Mode:
    stamp: float
    name: str


@dataclasses.dataclass(frozen=True)
class Count:
    value: int


def refusals() -> dict[str, str]:
    """The real text of three refusals, each raised here."""
    found = {}
    try:
        type("Grasp", (lk.Component,), {"frame": lk.In(Frame, queue=4),
                                        "mode": lk.In(Mode, at="frame", match="interpolate"),
                                        "forward": lambda self, frame, mode: None})
    except TypeError as refused:
        found['match="interpolate" on a type that does not say how, when the class is made'] = str(refused)

    class Counter(lk.Component):
        count = lk.Out(Count)

        def forward(self):
            return Count(1)

    Bad = type("Grasp", (lk.Component,), {"frame": lk.In(Frame, queue=4), "count": lk.In(Count, at="frame"),
                                          "forward": lambda self, frame, count: None})
    system = lk.System("cell")
    _, cable = cell.sources(system)
    counter = system.add(Counter(), "counter")
    system.add(Bad(), "grasp", frame=cable.arrived, count=counter.count)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.arm, system.camera, system.cable, system.counter, system.grasp, hz=100)
    try:
        dep.describe()
    except ValueError as refused:
        found["a synced input whose type carries no stamp, at describe()"] = str(refused)

    def recipe(self):
        self.sleep(1)

    try:
        type("Mixed", (lk.Component,), {"frame": lk.In(Frame), "joints": lk.In(JointReading, at="frame"),
                                        "forward": live_io(recipe)})
    except TypeError as refused:
        found["a synced input on a @live_io step, when the class is made"] = str(refused)
    return {title: text.replace(str(REPO) + "/", "") for title, text in found.items()}


# ---------------------------------------------------------------- one frame, to scale


def timeline(found: dict, frame: int) -> str:
    """One frame on a time axis, to scale: the joint readings, the shutter, the arrival, and the reading each way
    pairs with the frame. Drawn from the run's own pairings."""
    rows = {who: next(row for row in pairings if row[0] == frame) for who, pairings in found.items()}
    shutter = rows["interpolate"][1]
    arrival = shutter + cell.CAMERA_DELAY_S
    start, end = shutter - 0.025, arrival + 0.045
    width, left, right, axis = 940, 30, 20, 176
    scale = (width - left - right) / (end - start)

    def x(t: float) -> float:
        return left + (t - start) * scale

    parts = [f'<line x1="{left}" y1="{axis}" x2="{width - right}" y2="{axis}" class="lane"/>']
    tick = round(start * cell.ARM_HZ)
    while tick / cell.ARM_HZ <= end:
        t = tick / cell.ARM_HZ
        if t >= start:
            parts.append(f'<line x1="{x(t):.1f}" y1="{axis - 7}" x2="{x(t):.1f}" y2="{axis + 7}" class="reading"/>')
        tick += 1
    parts.append(f'<text x="{left}" y="{axis + 26}" class="tick" style="text-anchor:start">joint readings, one every '
                 f'{1000 // cell.ARM_HZ} ms</text>')
    for t, label, klass in ((shutter, "the shutter fires: the frame's stamp", "shutter"),
                            (arrival, f"the frame arrives, {1e3 * cell.CAMERA_DELAY_S:.0f} ms later", "arrival")):
        parts.append(f'<line x1="{x(t):.1f}" y1="34" x2="{x(t):.1f}" y2="{axis + 10}" class="{klass}"/>'
                     f'<text x="{x(t):.1f}" y="24" class="mark {klass}">{label}</text>')
    order = ("interpolate", "nearest", "latest", "one_of_each", "latest_input")
    for index, who in enumerate(order):
        _, _, stamp, error = rows[who]
        y = 50 + index * 23
        parts.append(f'<line x1="{x(stamp):.1f}" y1="{y}" x2="{x(stamp):.1f}" y2="{axis}" stroke="{COLOURS[who]}" '
                     f'stroke-width="1.5" stroke-dasharray="3 3"/><circle cx="{x(stamp):.1f}" cy="{y}" r="5" '
                     f'fill="{COLOURS[who]}"/>')
        anchor, dx = ("start", 9) if x(stamp) < width - 330 else ("end", -9)
        parts.append(f'<text x="{x(stamp) + dx:.1f}" y="{y + 4}" class="pick" style="text-anchor:{anchor}">'
                     f'{esc(cell.TITLES[who])}: {1e3 * (stamp - shutter):+.1f} ms, {error:.2f} mm off</text>')
    return (f'<figure><svg viewBox="0 0 {width} {axis + 36}" role="img" aria-label="One frame on a time axis">'
            + "".join(parts) + f"</svg><figcaption>Frame {frame} of the run, to scale. Each dot is the joint reading one "
            "way of pairing gave this frame; the number is how far that reading's stamp is from the shutter, and how far "
            "the tool really was from where the reading says.</figcaption></figure>")


def error_bars(found: dict) -> str:
    rows = []
    for who in cell.CONSUMERS:
        errors = [row[3] for row in found[who]]
        rows.append({"who": who, "title": cell.TITLES[who], "frames": len(errors),
                     "typical": statistics.mean(errors), "worst": max(errors)})
    most = max(row["worst"] for row in rows)
    bars = "".join(
        f'<div class="errrow"><div class="errname">{rich(row["title"])}</div><div class="errbars">'
        f'<div class="bar"><i style="width:{max(0.3, 78 * row["typical"] / most):.2f}%;background:{COLOURS[row["who"]]}"></i>'
        f'<b>{row["typical"]:.2f} mm typical</b></div>'
        f'<div class="bar"><i style="width:{max(0.3, 78 * row["worst"] / most):.2f}%;background:{COLOURS[row["who"]]};opacity:.45"></i>'
        f'<b>{row["worst"]:.2f} mm worst</b></div></div></div>' for row in rows)
    table = "".join(f"<tr><td>{rich(row['title'])}</td><td>{row['frames']}</td><td>{row['typical']:.3f}</td>"
                    f"<td>{row['worst']:.3f}</td></tr>" for row in rows)
    return (f'<div class="chart">{bars}</div><details><summary>The numbers</summary><table><thead><tr><th>How a frame is '
            f'paired with the joints</th><th>Frames</th><th>Typical (mm)</th><th>Worst (mm)</th></tr></thead><tbody>{table}'
            '</tbody></table></details>')


SEAM = '''<figure><svg viewBox="0 0 940 230" role="img" aria-label="What changed in when a component steps">
<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto">
<path d="M0,0 L10,5 L0,10 z" class="head plain"/></marker></defs>
<rect x="10" y="14" width="440" height="200" class="box old"/><text x="230" y="40" class="boxtitle">a component with queue inputs, as before</text>
<text x="230" y="62" class="boxtext">steps when EVERY queue holds a message</text><text x="230" y="80" class="boxtext">takes ONE from each</text>
<rect x="40" y="100" width="150" height="34" class="q"/><text x="115" y="122" class="boxtext">frames: 1 waiting</text>
<rect x="40" y="146" width="150" height="34" class="q"/><text x="115" y="168" class="boxtext">joints: 8 waiting</text>
<line x1="192" y1="117" x2="298" y2="140" class="flow" marker-end="url(#arrow)"/><line x1="192" y1="163" x2="298" y2="146" class="flow" marker-end="url(#arrow)"/>
<rect x="300" y="122" width="130" height="42" class="box old"/><text x="365" y="141" class="boxtext">forward(frame,</text><text x="365" y="156" class="boxtext">the OLDEST joints)</text>
<text x="230" y="202" class="boxtext">paired by arrival order; the other 7 wait or are dropped</text>
<rect x="490" y="14" width="440" height="200" class="box new"/><text x="710" y="40" class="boxtitle">a component with synced inputs (new)</text>
<text x="710" y="62" class="boxtext">steps when ANY of them holds a message</text><text x="710" y="80" class="boxtext">reads each of them WHOLE, then matches on stamps</text>
<rect x="520" y="100" width="150" height="34" class="q"/><text x="595" y="122" class="boxtext">frames: 1 waiting</text>
<rect x="520" y="146" width="150" height="34" class="q"/><text x="595" y="168" class="boxtext">joints: 8 waiting</text>
<line x1="672" y1="117" x2="778" y2="140" class="flow" marker-end="url(#arrow)"/><line x1="672" y1="163" x2="778" y2="146" class="flow" marker-end="url(#arrow)"/>
<rect x="780" y="122" width="130" height="42" class="box new"/><text x="845" y="141" class="boxtext">forward(frame,</text><text x="845" y="156" class="boxtext">joints AT its stamp)</text>
<text x="710" y="202" class="boxtext">one call per step, as before; nothing is missed between steps</text>
</svg><figcaption>The one change underneath (CONTRACT section 5.2 gains a third rule). It lives in <code>inproc.Box</code>, which
the dora Python host runs too, so no file of the dora backend changed.</figcaption></figure>'''

EXTRA_CSS = '''
.reading{stroke:#56606b;stroke-width:1.5}.shutter{stroke:#009e73;stroke-width:2}.arrival{stroke:#b3261e;stroke-width:2}
.mark{font-size:12px;font-weight:600;text-anchor:middle}.mark.shutter{fill:#0a7d4f;stroke:none}.mark.arrival{fill:#b3261e;stroke:none}
.pick{font-size:12px;fill:#1b1f24;paint-order:stroke;stroke:#fff;stroke-width:5px;stroke-linejoin:round}
.ways td:first-child{width:46%}.ways code{white-space:pre-wrap;word-break:break-word}.q{fill:#fff;stroke:#aab3bc;stroke-width:1.2;rx:5}
.errrow{display:grid;grid-template-columns:230px 1fr;gap:10px;align-items:center;margin:8px 0}.errname{font-size:14px;font-weight:600}
.errbars .bar{margin:2px 0}
'''

WAYS = [
    ('joints = lk.In(JointState, at="frame", match="interpolate", within=0.020)',
     "The rule on the port. `frame` leads: the function runs once per message on it, and `joints` is given as it was at that "
     "message's stamp. `forward(self, frame, joints)` is unchanged."),
    ('@synced(on="frame", joints="interpolate", belt="latest", within=0.020)',
     "The same rule above `forward`. It sets the port options and nothing else. An input it does not name stays a plain "
     "latest input."),
    ('@synced(joints="interpolate", within=0.020)  above  on_frame(self, frame, joints)',
     "The same on a callback: that callback's own input leads. Each callback may say its own rule: different things on "
     "different functions."),
    ("@synced(within=0.010)", "No lead. The function runs on the first set, one message from each input, whose stamps are within "
     "10 ms of each other (the ROS message_filters rule)."),
]

RULES = [
    ('"latest"', "The last reading at or before the stamp.", "Never."),
    ('"nearest"', "The reading closest to the stamp, before or after.", "For the first reading at or after the stamp."),
    ('"interpolate"', "A reading for exactly the stamp, between the readings either side. The type says how: "
     "`interpolate(self, other, alpha)`, as robot_msgs' `Pose` and `Transform` have.", "As nearest."),
    ("a function", "`rule(lead, readings, within)` returns the value, `None`, or `WAIT`. For a match on an id such as a "
     "camera trigger's tag.", "When it returns `WAIT`."),
]

DECIDED = [
    ("Which stamp", "`header.stamp`, or a `stamp` field on a message with no header. A type with neither is refused by "
     "`describe()` and `start()`, saying why.",
     "test_the_stamp_is_header_stamp_when_the_message_has_a_header, test_a_type_with_no_stamp_is_refused_by_the_checks_saying_why"),
    ("No match", "The lead is skipped and counted on the `metrics` port as `skipped.<input>`. Never silently.",
     "test_a_lead_with_no_match_is_skipped_and_counted, test_skipped_leads_are_counted_on_the_metrics_port"),
    ("How much is remembered", "`queue=n` messages per input: 64 for a matched input, 8 for a lead, unless given. A reading no "
     "later lead can use is forgotten at once. A lead waits for a later reading only until more leads are waiting than its "
     "queue holds; then the oldest is skipped and counted.",
     "test_what_is_remembered_is_bounded_by_queue, test_readings_no_later_frame_can_use_are_forgotten, test_a_lead_does_not_wait_for_ever"),
    ("Which types can be interpolated", "Those with an `interpolate` method. On any other it is refused when the class is "
     "made.", "test_interpolate_needs_a_type_that_says_how"),
    ("Nothing missed between steps", "A synced component reads every message that arrived since its last step, at 100 Hz, "
     "at 10 Hz or with no rate at all, and gets the same pairs.",
     "test_no_reading_is_missed_however_slowly_the_component_steps (100 Hz, 10 Hz, rate-less)"),
    ("One call per step", "One frame per sender step, as before. A second decided lead is called in a step of its own.",
     "test_the_function_runs_once_per_step_and_the_next_match_waits_for_the_next_step"),
    ("The same pairs everywhere", "On every run, at every step rate, on inproc and on dora. `describe()` shows each "
     "input's rule.", "test_the_same_pairs_at_every_step_rate_and_on_every_run, test_describe_shows_each_inputs_rule, "
     "tests/test_synced_backends.py (7 cases)"),
    ("With @live_io", "Refused when the class is made, with the fix: match in one component and wire it into the recipe.",
     "test_a_recipe_and_a_synced_step_do_not_mix"),
]


def checks() -> str:
    path = DOCS / "checks-2026-12-02.json"
    if not path.exists():
        return "<p class='warn'>NOT VERIFIED: docs/synced/checks-2026-12-02.json is missing, so no suite result is shown.</p>"
    data = json.loads(path.read_text())
    body = "".join(
        f"<tr><td>{esc(row['what'])}</td><td class='{'ok' if row['green'] else 'bad'}'>{esc(row['result'])}</td>"
        f"<td>{esc(row.get('note', ''))}</td></tr>" for row in data["rows"])
    return (f"<div class='scroll'><table><thead><tr><th>What ran</th><th>Result</th><th>Note</th></tr></thead><tbody>{body}"
            f"</tbody></table></div><p class='muted'>{esc(data['where'])}</p>")


def page() -> str:
    found = measured()
    typical = {who: statistics.mean(row[3] for row in rows) for who, rows in found.items()}
    examples = []
    for name in runner.EXAMPLES:
        title, see = runner.about(name)
        code = runner.component_of(name)
        code = f'<pre class="py">{esc(code)}</pre>' if code else ""
        examples.append(f'<details{" open" if name == "frame_with_joints" else ""}><summary>{rich(title)}</summary>'
                        f'<p>{rich(see)}</p><pre>{esc(runner.RUN)}.{name}</pre>{code}<h4>It prints</h4>'
                        f'<pre>{esc(runner.printed(name))}</pre></details>')
    refused = "".join(f"<h4>{esc(title)}</h4><pre class='refusal'>{esc(text)}</pre>" for title, text in refusals().items())
    ways = "".join(f"<tr><td><code>{esc(code)}</code></td><td>{rich(what)}</td></tr>" for code, what in WAYS)
    rules = "".join(f"<tr><td><code>{esc(name)}</code></td><td>{rich(what)}</td><td>{rich(waits)}</td></tr>"
                    for name, what, waits in RULES)
    decided = "".join(f"<tr><td><b>{esc(title)}</b><br>{rich(text)}</td><td class='muted tests'>{esc(tests)}</td></tr>"
                      for title, text, tests in DECIDED)
    notes = json.loads((DOCS / "report-notes.json").read_text()) if (DOCS / "report-notes.json").exists() else {}
    surface = "".join(f"<h3>{esc(title)}</h3><ul>{''.join(f'<li>{item}</li>' for item in items)}</ul>"
                      for title, items in notes.get("decision_surface", {}).items())
    component = runner.component_of("frame_with_joints")
    return f'''<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Synced inputs in like_keras (2026-12-02)</title><style>{CSS}{EXTRA_CSS}</style></head><body><main>
<h1>A like_keras step can be a pure function of inputs that belong together in time</h1>
<p class="verdict lede">{notes.get("verdict", "")}</p>
<p class="muted">like_keras, 2026-12-02. Zach: "I like your first proposal, a lead input with the rule written on the port ... I do like
number 2, where we do it using the sync thing decorator on the function ... we can just support different ways of matching things
together". Every pairing, error, refusal and example output below comes from a run made while this page was built. The cell is a
mock with a known truth, not a measurement of the real one.</p>

<h2>The rule, and what it does to one frame</h2>
<pre class="py">{esc(component)}</pre>
<p class="muted">examples/synced/frame_with_joints.py. <code>frame</code> leads; <code>joints</code> is given as it was at the frame's
stamp. The body is a pure function.</p>
<div class="two"><div><p><b>Why the stamp and not the arrival.</b> The frame reaches the component {1e3 * cell.CAMERA_DELAY_S:.0f} ms after its shutter
fired. Paired with whatever joints the component holds then, the reading is from the wrong moment: for a tool at up to 0.5 m/s that
is {typical["latest_input"]:.0f} mm on average in this mock cell. Matched on the frame's stamp, it is
{typical["latest"]:.1f} mm with <code>latest</code>, {typical["nearest"]:.1f} mm with <code>nearest</code> and
{typical["interpolate"]:.3f} mm with <code>interpolate</code>.</p></div>
<div><p><b>It only holds when the stamp is the shutter time.</b> A camera that stamps its frames on arrival, as the D435 does in the pick
loop today, makes every rule as wrong as the first row. That fix is out of scope here and worth more than any rule.</p></div></div>
{timeline(found, 8)}
<h3>Forty seconds, 599 frames</h3>
{error_bars(found)}

<h2>Three ways to say it, one mechanism</h2>
<table class="ways"><tbody>{ways}</tbody></table>
<p>The names <code>synced</code>, <code>at</code>, <code>match</code> and <code>within</code> are the ones on the page you approved; none
had to change. The decorator is <code>from like_keras.synced import synced</code>: a module, not a top-level name, as
<code>live_io</code> is.</p>
<h3>The rules</h3>
<p>Each is judged against the lead's stamp. <code>within=</code> is how far, in seconds, a reading's stamp may be from it.</p>
<table><thead><tr><th><code>match=</code></th><th>What the function is given</th><th>Does it wait?</th></tr></thead><tbody>{rules}</tbody></table>

<h2>What was decided, and the tests that hold it</h2>
<div class="scroll"><table><thead><tr><th>Decision</th><th>Tests (tests/test_synced.py)</th></tr></thead><tbody>{decided}</tbody></table></div>
<h3>What a refusal says</h3>
<p>Each of these was raised while this page was built.</p>{refused}

<h2>The one change underneath</h2>
{SEAM}

<h2>The examples</h2>
<p>Four, each one line to run, on a mock arm, camera and belt. Their components and outputs here are the ones in
<code>examples/synced/README.md</code>, which a test regenerates and compares.</p>
{"".join(examples)}

<h2>Proof</h2>
{checks()}

<h2>Where this leaves you</h2>
{surface}
</main></body></html>'''


def main() -> None:
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(page(), encoding="utf-8")
    print(f"wrote {OUT}  ({OUT.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
