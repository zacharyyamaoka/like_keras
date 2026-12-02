"""Build reports/live-io-2026-12-02.html: a like_keras step written as a recipe (like_keras.live_io, CONTRACT §15 A63).
Stdlib only. Every transcript, refusal and `how()` line on the page comes from a run made while it is built; the
timing comes from docs/live_io/measure-*.json (examples/live_io/measure.py), the suite results from
docs/live_io/checks-2026-12-02.json.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B docs/build_live_io_report.py
"""

from __future__ import annotations

import html
import importlib
import json
import pathlib
import re
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO)]

import like_keras as lk  # noqa: E402
from examples.live_io import __main__ as runner  # noqa: E402
from examples.live_io import rally  # noqa: E402
from examples.live_io.msgs import Ball  # noqa: E402
from like_keras.live_io import how, live_io  # noqa: E402

OUT = REPO / "reports" / "live-io-2026-12-02.html"
DOCS = REPO / "docs" / "live_io"
COLOURS = {"a state machine (today's API)": "#56606b", "your own yield (the back door)": "#0072b2",
           "a recipe, built (a generator underneath)": "#009e73", "a recipe, on a thread": "#d55e00"}
SHORT = {"a state machine (today's API)": "state machine", "your own yield (the back door)": "your own yield",
         "a recipe, built (a generator underneath)": "recipe, built", "a recipe, on a thread": "recipe, on a thread"}


def esc(value) -> str:
    return html.escape(str(value))


def rich(text: str) -> str:
    """Escaped text with `code` spans."""
    return re.sub(r"`([^`]+)`", r"<code>\1</code>", esc(text))


# ---------------------------------------------------------------- recipes this page runs to show a refusal or a fallback


def naps_on_the_wall_clock(self):
    self.o.ball_out.publish(Ball(1))
    time.sleep(0.1)


def waits_inside_a_lambda(self):
    wait = lambda: self.wait_for(self.i.ball_back, timeout=1.0)  # noqa: E731
    self.o.ball_out.publish(Ball(1))
    self.print(f"got {wait()} back")


def ping_with(recipe, **options) -> type:
    return type("Ping", (lk.Component,), {"ball_back": lk.In(Ball), "ball_out": lk.Out(Ball),
                                          "forward": live_io(recipe, **options), "__module__": __name__})


def refusals() -> dict[str, str]:
    """The real text of four refusals, each raised here."""
    found = {}
    try:
        ping_with(naps_on_the_wall_clock)
    except TypeError as refused:
        found["time.sleep in a recipe, when the class is made"] = str(refused)
    try:
        type("Queued", (lk.Component,), {"goal": lk.In(Ball, queue=4), "forward": live_io(rally.Ping.forward.__wrapped__)})
    except TypeError as refused:
        found["a queue input on a recipe, when the class is made"] = str(refused)
    system = rally.court(groups=2)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.pong, hz=10)
    dep.place(system.ping)
    try:
        dep.describe()
    except ValueError as refused:
        found["a recipe in a group without hz, at describe()"] = str(refused)
    system = lk.System("court")
    ping = system.add(ping_with(waits_inside_a_lambda, threaded=False)(), "ping")
    system.add(rally.Pong(), "pong", ball_in=ping.ball_out)
    system.wire(ping, ball_back=system.pong.ball_back)
    dep = lk.Deployment(system, realtime=False)
    dep.place(system.ping, hz=10)
    dep.place(system.pong, hz=10)
    try:
        dep.describe()
    except ValueError as refused:
        found["threaded=False on a recipe the build step cannot follow, at describe()"] = str(refused)
    return {title: text.replace(str(REPO) + "/", "") for title, text in found.items()}


def hows() -> list[tuple[str, str]]:
    helpers = importlib.import_module("examples.live_io.helpers_that_wait")
    three = importlib.import_module("examples.live_io.three_ways")
    return [("examples/live_io/rally.py, Ping", str(how(rally.Ping))),
            ("examples/live_io/helpers_that_wait.py, Sweep", str(how(helpers.Sweep))),
            ("a recipe that waits inside a lambda", str(how(ping_with(waits_inside_a_lambda)))),
            ("examples/live_io/three_ways.py, PingYield", str(how(three.PingYield)))]


# ---------------------------------------------------------------- the rally, drawn from what it printed


def rows(printed: str, heading: str) -> list[tuple[float, str, str]]:
    """(time, who, text) of one section of the rally example's output."""
    section = printed.split(heading, 1)[1].split("\n\n", 1)[0]
    found = []
    for line in section.splitlines():
        match = re.fullmatch(r"t=([0-9.]+) s  court\.(\w+)  (.*)", line)
        if match:
            found.append((float(match.group(1)), match.group(2), match.group(3)))
    return found


def timeline(events: list[tuple[float, str, str]], title: str, ticks: int = 7) -> str:
    """Two lanes to scale: each ball as an arrow from the step that sent it to the step that saw it. Inside one tick
    Ping's step is drawn left of Pong's, which is the order one group runs them in."""
    width, left, cell, top = 760, 70, 96, 34
    lane = {"ping": top + 26, "pong": top + 116}
    offset = {"ping": 0.28, "pong": 0.72}

    def x(seconds: float, who: str) -> float:
        return left + (round(seconds * 10) + offset[who]) * cell

    sent, parts = {}, []
    for index in range(ticks + 1):
        at = left + index * cell
        parts.append(f'<line x1="{at}" y1="{top}" x2="{at}" y2="{top + 142}" class="grid"/>')
        if index < ticks:
            parts.append(f'<text x="{at + cell / 2}" y="{top - 8}" class="tick">t = {index / 10:.1f} s</text>')
    for who, y in lane.items():
        parts.append(f'<text x="{left - 12}" y="{y + 5}" class="who">{who.title()}</text>')
        parts.append(f'<line x1="{left}" y1="{y}" x2="{left + ticks * cell}" y2="{y}" class="lane"/>')
    for seconds, who, text in events:
        hit = re.search(r"hit(?:ting)? ball (\d+)", text)
        got = re.search(r"got ball (\d+)", text)
        if got and int(got.group(1)) in sent:
            from_x, from_who = sent.pop(int(got.group(1)))
            to_x = x(seconds, who)
            parts.append(f'<line x1="{from_x:.0f}" y1="{lane[from_who]}" x2="{to_x:.0f}" y2="{lane[who]}" '
                         f'class="ball {from_who}" marker-end="url(#head-{from_who})"/>')
            middle_x, middle_y = (from_x + to_x) / 2, (lane[from_who] + lane[who]) / 2
            parts.append(f'<circle cx="{middle_x:.0f}" cy="{middle_y:.0f}" r="11" class="dot {from_who}"/>'
                         f'<text x="{middle_x:.0f}" y="{middle_y + 4:.0f}" class="number">{got.group(1)}</text>')
        if hit:
            sent[int(hit.group(1))] = (x(seconds, who), who)
        if hit or got:
            parts.append(f'<circle cx="{x(seconds, who):.0f}" cy="{lane[who]}" r="4" class="step {who}"/>')
    return (f'<figure><svg viewBox="0 0 {width} {top + 160}" role="img" aria-label="{esc(title)}">'
            '<defs><marker id="head-ping" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
            'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="head ping"/></marker>'
            '<marker id="head-pong" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
            'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="head pong"/></marker></defs>'
            + "".join(parts) + f"</svg><figcaption>{esc(title)}</figcaption></figure>")


SEAM = '''<figure><svg viewBox="0 0 760 300" role="img" aria-label="Where live_io sits: above forward, below every backend">
<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto">
<path d="M0,0 L10,5 L0,10 z" class="head plain"/></marker></defs>
<rect x="10" y="20" width="200" height="74" class="box old"/><text x="110" y="46" class="boxtitle">a backend steps a group</text>
<text x="110" y="66" class="boxtext">inproc, dora, the eager call</text><text x="110" y="82" class="boxtext">unchanged</text>
<rect x="270" y="20" width="220" height="74" class="box new"/><text x="380" y="46" class="boxtitle">forward(**inputs)</text>
<text x="380" y="66" class="boxtext">1. note what arrived</text><text x="380" y="82" class="boxtext">2. run the recipe to its next pause</text>
<rect x="550" y="20" width="200" height="74" class="box old"/><text x="650" y="46" class="boxtitle">returns what it published</text>
<text x="650" y="66" class="boxtext">one frame per sender step,</text><text x="650" y="82" class="boxtext">as before</text>
<line x1="210" y1="57" x2="268" y2="57" class="flow" marker-end="url(#arrow)"/><line x1="490" y1="57" x2="548" y2="57" class="flow" marker-end="url(#arrow)"/>
<line x1="330" y1="94" x2="210" y2="168" class="flow" marker-end="url(#arrow)"/><line x1="430" y1="94" x2="550" y2="168" class="flow" marker-end="url(#arrow)"/>
<rect x="40" y="170" width="320" height="110" class="box new"/><text x="200" y="196" class="boxtitle">built: a generator underneath (the default)</text>
<text x="200" y="218" class="boxtext">the build step wrote yield from at each pause</text>
<text x="200" y="236" class="boxtext">next(generator): one thread, a pause costs YIELD_US µs</text>
<text x="200" y="254" class="boxtext">for a recipe whose pauses it can all see</text>
<rect x="400" y="170" width="320" height="110" class="box new"/><text x="560" y="196" class="boxtitle">on a thread that takes turns</text>
<text x="560" y="218" class="boxtext">the recipe's own thread; only one side ever runs</text>
<text x="560" y="236" class="boxtext">two semaphores: a pause costs THREAD_US µs, more under load</text>
<text x="560" y="254" class="boxtext">for any Python the build step cannot follow</text>
</svg><figcaption>The seam that changed. A live_io class's <code>forward</code> is the only new thing a backend runs, and it
looks like any other forward from outside. Pause costs: the medians of 50,000 pauses on the idle runner.</figcaption></figure>'''


def pause_costs() -> dict:
    """One pause, from the kept measurements: idle medians, and the thread's 99.9th percentile under load."""
    def kept(name: str) -> dict:
        found = sorted(DOCS.glob(f"measure-{name}-*.json"))
        return json.loads(found[-1].read_text())["one_pause"] if found else {}

    idle, loaded = kept("github-runner-idle"), kept("github-runner-loaded")
    if not idle or not loaded:
        return {"yield": "?", "thread": "?", "thread_idle_tail": "?", "thread_loaded_tail": "?"}
    return {"yield": f"{idle['yield']['median_us']:.2f}", "thread": f"{idle['thread']['median_us']:.0f}",
            "thread_idle_tail": f"{idle['thread']['p999_us']:.0f}", "thread_loaded_tail": f"{loaded['thread']['p999_us']:,.0f}"}


# ---------------------------------------------------------------- timing, from the kept measurement


def charts() -> str:
    found = sorted(DOCS.glob("measure-*.json"))
    if not found:
        return "<p class='warn'>No measurement in docs/live_io/ yet.</p>"
    out = []
    for path in found:
        data = json.loads(path.read_text())
        key = path.stem
        for row in data["real_time"]:
            row["missed_pct"] = 100 * row["missed_total"] / max(1, row["ticks_total"])
        any_missed = any(row["missed_total"] for row in data["real_time"])
        table = "".join(
            f"<tr><td><span class='swatch' style='background:{COLOURS[row['style']]}'></span>{esc(row['style'])}</td>"
            f"<td>{row['hz']} Hz</td><td>{row['p50_us']:.1f}</td><td>{row['p99_us']:.0f}</td><td>{row['worst_us']:,.0f}</td>"
            f"<td>{row['late_p99_us']:.0f}</td><td>{row['missed_total']} of {row['ticks_total']:,} "
            f"({100 * row['missed_total'] / max(1, row['ticks_total']):.2f} %)</td>"
            f"<td>{min(row['missed'])} to {max(row['missed'])}</td></tr>" for row in data["real_time"])
        logical = "".join(
            f"<tr><td><span class='swatch' style='background:{COLOURS[label]}'></span>{esc(label)}</td>"
            f"<td>{cost['cpu_us_per_tick']:.2f}</td><td>{cost['cpu_us_per_tick'] / next(iter(data['logical_clock'].values()))['cpu_us_per_tick']:.1f}x</td></tr>"
            for label, cost in data["logical_clock"].items())
        pause = data["one_pause"]
        pauses = "".join(
            f"<tr><td>{label}</td><td>{pause[name]['median_us']:.2f}</td><td>{pause[name]['p99_us']:.1f}</td>"
            f"<td>{pause[name]['p999_us']:.1f}</td><td>{pause[name]['worst_us']:,.0f}</td></tr>"
            for name, label in (("yield", "a generator's <code>yield</code>"), ("thread", "a hand-over between two threads")))
        out.append(f'''
<h3>{esc(data.get("label") or data["host"])}: {data["cores"]} cores{f", {data['spinners']} busy processes beside it" if data.get("spinners") else ""}, load average {data["load_before"]} to {data["load_after"]}</h3>
<p class="muted">{esc(data["when"])}. {data["repeats"]} runs of {data["seconds"]:g} s per row, the four ways interleaved. Python
{esc(data["python"])}. <code>docs/live_io/{esc(path.name)}</code></p>
<div class="chart" data-key="{key}"><div class="controls">
<label>Show <select data-role="metric">{'<option value="missed_pct" selected>ticks missed</option>' if any_missed else ''}<option value="p50_us">step, median</option><option value="p99_us">step, 99th percentile</option>
<option value="worst_us">worst step</option><option value="late_p99_us">how late a tick started, 99th percentile</option></select></label>
<label>Scale <select data-role="scale"><option value="linear">linear</option><option value="log">log</option></select></label>
</div><div class="bars"></div><div class="legend">{"".join(f"<span><span class='swatch' style='background:{colour}'></span>{esc(SHORT[label])}</span>" for label, colour in COLOURS.items())}</div></div>
<script type="application/json" id="data-{key}">{json.dumps(data["real_time"])}</script>
<details><summary>All the numbers for this host</summary>
<div class="scroll"><table><thead><tr><th>How Ping is written</th><th>Rate</th><th>Step, median (µs)</th><th>Step, 99th pct (µs)</th>
<th>Worst step (µs)</th><th>Tick late, 99th pct (µs)</th><th>Ticks missed, all runs</th><th>Per run</th></tr></thead><tbody>{table}</tbody></table></div>
<div class="two"><div><h4>The whole rally on the logical clock, per tick</h4>
<table><thead><tr><th>How Ping is written</th><th>CPU (µs)</th><th>Against the state machine</th></tr></thead><tbody>{logical}</tbody></table>
<p class="muted">No sleeping, 20,000 ticks: Ping, Pong and the runtime together. The machine's load moves this far less than it moves the wall clock.</p></div>
<div><h4>One pause and resume, alone ({pause["pauses"]:,} of each)</h4>
<table><thead><tr><th></th><th>Median (µs)</th><th>99th pct</th><th>99.9th pct</th><th>Worst</th></tr></thead><tbody>{pauses}</tbody></table>
<p class="muted">Every pause timed on its own. The slow ones are what make a tick late.</p></div></div></details>''')
    return "".join(out)


def reading() -> str:
    """The README's own sentences about the kept measurements (made from their numbers), as HTML."""
    from examples.live_io.readme import reading as sentences

    items = [line[2:] for line in sentences(sorted(DOCS.glob("measure-*.json"))).splitlines() if line.startswith("- ")]
    return "<ul>" + "".join(f"<li>{re.sub(r'[*][*](.+?)[*][*]', r'<b>\\1</b>', rich(item))}</li>" for item in items) + "</ul>"


def checks() -> str:
    path = DOCS / "checks-2026-12-02.json"
    if not path.exists():
        return "<p class='warn'>NOT VERIFIED: docs/live_io/checks-2026-12-02.json is missing, so no suite result is shown.</p>"
    data = json.loads(path.read_text())
    body = "".join(
        f"<tr><td>{esc(row['what'])}</td><td class='{'ok' if row['green'] else 'bad'}'>{esc(row['result'])}</td>"
        f"<td>{esc(row.get('note', ''))}</td></tr>" for row in data["rows"])
    return (f"<div class='scroll'><table><thead><tr><th>What ran</th><th>Result</th><th>Note</th></tr></thead><tbody>{body}"
            f"</tbody></table></div><p class='muted'>{esc(data['where'])}</p>")


# ---------------------------------------------------------------- the page


CSS = '''
:root{--ink:#1b1f24;--muted:#5d6670;--line:#d9dee3;--soft:#f5f7f9;--ping:#0072b2;--pong:#d55e00;--new:#e7f5ef;--ok:#0a7d4f;--bad:#b3261e}
*{box-sizing:border-box}body{margin:0;background:#fff;color:var(--ink);font:16px/1.55 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:980px;margin:0 auto;padding:28px 20px 80px}h1{font-size:30px;line-height:1.2;margin:0 0 8px}
h2{font-size:22px;margin:44px 0 10px;padding-top:14px;border-top:1px solid var(--line)}h3{font-size:18px;margin:26px 0 6px}h4{font-size:15px;margin:14px 0 6px}
p{margin:8px 0}.lede{font-size:18px}.muted{color:var(--muted);font-size:14px}.warn{background:#fff4e5;border-left:4px solid #d98200;padding:8px 12px}
code{font:13.5px/1.45 ui-monospace,SFMono-Regular,Menlo,monospace;background:var(--soft);padding:1px 4px;border-radius:4px}
pre{font:13px/1.5 ui-monospace,SFMono-Regular,Menlo,monospace;background:#0f1720;color:#e6edf3;padding:12px 14px;border-radius:8px;overflow:auto;margin:8px 0}
pre.py{background:var(--soft);color:var(--ink);border:1px solid var(--line)}pre.refusal{background:#fff4f2;color:#5c1410;border:1px solid #f1c6c0;white-space:pre-wrap}
.two{display:grid;grid-template-columns:1fr 1fr;gap:18px}.two>div{min-width:0}@media(max-width:820px){.two{grid-template-columns:1fr}}
table{border-collapse:collapse;width:100%;font-size:14px;margin:8px 0}th,td{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}
th{font-weight:600;color:var(--muted)}.scroll{overflow-x:auto}.ok{color:var(--ok);font-weight:600}.bad{color:var(--bad);font-weight:600}
figure{margin:14px 0}figcaption{color:var(--muted);font-size:14px;margin-top:4px}svg{width:100%;height:auto;display:block}
.grid{stroke:var(--line);stroke-width:1}.lane{stroke:#aab3bc;stroke-width:2}.tick{font-size:11px;fill:var(--muted);text-anchor:middle}
.who{font-size:13px;font-weight:600;text-anchor:end}.ball{stroke-width:2.5;fill:none}.ball.ping{stroke:var(--ping)}.ball.pong{stroke:var(--pong)}
.head.ping,.dot.ping,.step.ping{fill:var(--ping)}.head.pong,.dot.pong,.step.pong{fill:var(--pong)}.head.plain{fill:#56606b}
.number{font-size:11px;font-weight:700;fill:#fff;text-anchor:middle}.box{rx:8;stroke:#aab3bc;stroke-width:1.5}.box.old{fill:#fff}.box.new{fill:var(--new);stroke:#009e73}
.boxtitle{font-size:13px;font-weight:700;text-anchor:middle}.boxtext{font-size:12px;fill:var(--muted);text-anchor:middle}.flow{stroke:#56606b;stroke-width:1.5}
.swatch{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:6px;vertical-align:-1px}
.chart{border:1px solid var(--line);border-radius:8px;padding:12px 14px;margin:10px 0}.controls{display:flex;gap:18px;flex-wrap:wrap;font-size:14px;margin-bottom:8px}
.controls select{font:inherit;padding:2px 6px}.group{display:grid;grid-template-columns:70px 1fr;gap:4px 10px;align-items:center;margin:10px 0}
.group .rate{font-weight:600;font-size:14px;grid-row:span 4}.bar{display:flex;align-items:center;gap:8px;height:18px}.bar i{display:block;height:14px;border-radius:2px;min-width:2px}
.bar b{font-weight:500;font-size:13px;white-space:nowrap}.legend{display:flex;gap:16px;flex-wrap:wrap;font-size:13px;color:var(--muted);margin-top:6px}
details{border:1px solid var(--line);border-radius:8px;padding:8px 12px;margin:10px 0}summary{cursor:pointer;font-weight:600}
ul{padding-left:20px;margin:6px 0}li{margin:4px 0}.verdict{background:var(--new);border-left:4px solid #009e73;padding:10px 14px;border-radius:0 8px 8px 0}
.calls td:first-child{white-space:nowrap}.tests{width:38%;font-size:12.5px;word-break:break-word}
'''

JS = '''
const colours = %s;
document.querySelectorAll(".chart").forEach(chart => {
  const rows = JSON.parse(document.getElementById("data-" + chart.dataset.key).textContent);
  const metric = chart.querySelector('[data-role="metric"]'), scale = chart.querySelector('[data-role="scale"]');
  const bars = chart.querySelector(".bars");
  function draw() {
    const name = metric.value, log = scale.value === "log";
    const most = Math.max(...rows.map(row => row[name]), 1e-9), least = Math.max(0.01, Math.min(...rows.map(row => row[name])) / 2);
    const share = value => log ? Math.log(Math.max(value, least) / least) / Math.log(most / least) : value / most;
    bars.innerHTML = "";
    for (const hz of [...new Set(rows.map(row => row.hz))]) {
      const group = document.createElement("div"); group.className = "group";
      group.innerHTML = `<div class="rate">${hz} Hz</div>` + rows.filter(row => row.hz === hz).map(row =>
        `<div class="bar"><i style="width:${(share(row[name]) * 78).toFixed(1)}%%;background:${colours[row.style]}"></i>` +
        `<b>${name === "missed_pct" ? row[name].toFixed(2) + " %% of ticks" : (row[name] >= 100 ? Math.round(row[name]).toLocaleString() : row[name].toFixed(1)) + " µs"}</b></div>`).join("");
      bars.appendChild(group);
    }
  }
  metric.onchange = scale.onchange = draw; draw();
});
'''

CALLS = [
    ("self.o.<port>.publish(value)", "Sends on that line. The step ends there and the thread is handed over, so a listener can run. "
     "The recipe carries on from the next line at its next step."),
    ("self.o.<port>.publish(value, hand_over=False)", "Sets the value and keeps going. It leaves at the recipe's next pause."),
    ("self.i.<port>.read()", "What the input holds right now. It never waits."),
    ("self.wait_for(self.i.<port>, timeout=s)", "Gives the thread back until a new value arrives, and returns it; None once the "
     "timeout has passed. `where=` says which value this wait is for."),
    ("self.sleep(seconds)", "Gives the thread back for that long on the component's clock: the same number of steps in real time and "
     "in simulation."),
    ("self.print(...)", "One line on stdout with the step's time, and one record on the component's log port."),
    ("the back door", "In a step that is a generator: `self.o.<port>.value = x`, `self.i.<port>.value`, and `yield` to end the step."),
]

RULES = [
    ("1. A reply is never visible in the step that asked for it", "One hand-over is enough when the other component shares the group "
     "and not enough across groups, so a recipe waits for the value, never for steps.",
     "test_a_reply_is_never_visible_in_the_step_that_asked, test_a_rally_reads_top_to_bottom (both placements)"),
    ("2. A recipe touches the world only through the live calls", "time.sleep, the wall clock, print, open, input, threads, "
     "processes, sockets and a `while True:` with no pause are refused when the class is made, with the line and the fix; the "
     "functions it hands self to are checked when the recipe is first needed. A sleep hidden inside a library call cannot be seen.",
     "test_what_a_recipe_may_not_touch_is_refused_at_class_creation (7 cases), test_a_helper_that_breaks_the_rule_is_refused_before_anything_runs"),
    ("3. A recipe starts at the first step after activate(), and runs once", "A recipe that serves requests is a `while True:` whose "
     "first line waits for one. A request arriving mid-job does not interrupt: the input keeps the newest, and the next wait_for "
     "returns it at once.", "test_a_recipe_starts_at_the_first_step_and_runs_once, test_a_new_trigger_waits_for_the_running_job_and_only_the_newest_is_kept, test_activate_starts_the_recipe_from_the_top_again"),
    ("4. A halt raises inside a parked recipe", "stop(), a live remove, or the group stopping after an error raise Halted on the "
     "parked line, so its finally runs, before the component's own deactivate(). A halted recipe cannot wait, and what it publishes "
     "is not sent. No thread is left behind.", "test_stop_raises_inside_a_parked_recipe_so_its_finally_runs, test_a_halted_recipe_cannot_wait, test_a_group_that_stops_halts_its_parked_recipes, test_halt_reaches_a_parked_generator_too"),
    ("5. An exception surfaces in the step that was waiting for it", "As a plain forward's would: the group stops and health says "
     "why. The traceback names the recipe's own file and line, built or threaded.",
     "test_an_exception_surfaces_in_the_step_that_was_waiting_for_it, test_an_eager_call_raises_the_recipes_exception_with_the_recipes_own_line"),
    ("6. A recipe needs a rate", "In a group without hz it is refused by describe() and start(), saying why. For the same reason "
     "In(queue=n) on a recipe is refused when the class is made.",
     "test_a_recipe_in_a_rate_less_group_is_refused_saying_why, test_a_live_io_class_is_checked_when_it_is_made"),
    ("7. A late reply is the next arrival, unless the recipe says which one it wants", "New means arrived since the last wait_for on "
     "this port returned: arrivals are counted, values never compared. A reply that will be retried carries the request's number, "
     "and where= skips the late one without restarting the timeout.",
     "test_new_means_arrived_since_the_last_wait_for_returned, test_a_late_reply_is_the_next_arrival_unless_the_recipe_says_which_it_wants, test_where_skips_a_late_reply_and_takes_the_one_asked_for, test_where_times_out_when_only_the_late_reply_comes"),
    ("8. One frame per sender step", "Unchanged (CONTRACT section 5.5): a publish that hands over ends the step, so it is that "
     "step's frame. A second publish on one port in one step, and publish(None), are refused.",
     "test_one_value_per_output_per_step, test_values_set_in_one_step_leave_together"),
    ("9. The same behaviour everywhere", "The eager call, inproc and dora, real time and the logical clock. An eager call has no "
     "clock, so every timed wait there is one call long.",
     "tests/test_live_io_backends.py (13 cases, both backends), test_the_eager_call_steps_a_recipe_one_call_at_a_time, test_real_time_gives_the_same_lines_as_the_logical_clock, test_ten_runs_on_the_logical_clock_are_identical"),
]


def page() -> str:
    printed = runner.printed("rally")
    one, two = rows(printed, "one group (one thread):"), rows(printed, "two groups (two threads):")
    recipe = runner.recipe_of("rally")
    transcript = lambda found: "\n".join(f"t={at:.3f} s  {who:<4}  {text}" for at, who, text in found)  # noqa: E731
    examples = []
    for name in runner.EXAMPLES:
        module = importlib.import_module(f"examples.live_io.{name}")
        title, _, rest = module.__doc__.strip().partition("\n\n")
        title = " ".join(title.split())
        see = " ".join(rest.split("What to see:", 1)[1].split()) if "What to see:" in rest else ""
        code = "" if name == "three_ways" else f'<pre class="py">{esc(runner.recipe_of(name))}</pre>'
        examples.append(f'<details{" open" if name == "camera_trigger" else ""}><summary>{rich(title.rstrip("."))}</summary>'
                        f'<p>{rich(see[:1].upper() + see[1:])}</p><pre>{esc(runner.RUN)}.{name}</pre>'
                        f'{code}<h4>It prints</h4><pre>{esc(runner.printed(name))}</pre></details>')
    refused = "".join(f"<h4>{esc(title)}</h4><pre class='refusal'>{esc(text)}</pre>" for title, text in refusals().items())
    said = "".join(f"<tr><td>{esc(what)}</td><td><code>{esc(text)}</code></td></tr>" for what, text in hows())
    calls = "".join(f"<tr><td><code>{esc(call)}</code></td><td>{rich(what)}</td></tr>" for call, what in CALLS)
    rules = "".join(f"<tr><td><b>{rich(title)}</b><br>{rich(text)}</td><td class='muted tests'>{esc(tests)}</td></tr>"
                    for title, text, tests in RULES)
    notes = json.loads((DOCS / "report-notes.json").read_text()) if (DOCS / "report-notes.json").exists() else {}
    pause = pause_costs()
    surface = "".join(f"<h3>{esc(title)}</h3><ul>{''.join(f'<li>{item}</li>' for item in items)}</ul>"
                      for title, items in notes.get("decision_surface", {}).items())
    return f'''<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>live_io: a like_keras step written as a recipe (2026-12-02)</title><style>{CSS}</style></head><body><main>
<h1>A like_keras step can now be written as a recipe, read from the top</h1>
<p class="verdict lede">{notes.get("verdict", "")}</p>
<p class="muted">like_keras, 2026-12-02. Zach: "you are just writing the recipe"; "we want to be as declarative as possible (we can always
have the backdoor of writing the more high performance code ourselves, or generating it)". Every transcript, refusal and number below
comes from a run; nothing on this page is typed by hand except the words around them.</p>

<h2>The recipe, and what it does in both placements</h2>
<div class="two"><div><pre class="py">{esc(recipe)}</pre>
<p class="muted">examples/live_io/rally.py. The same source runs in one group and in two, on inproc and on dora.</p></div>
<div><h4>Ping and Pong in one group</h4><pre>{esc(transcript(one))}</pre></div></div>
{timeline(one, "One group (one thread), to scale. Pong runs in the tick Ping published in, so each exchange takes one tick. Blue: Ping's ball. Orange: Pong's return.")}
<div class="two"><div><h4>Ping and Pong in two groups</h4><pre>{esc(transcript(two))}</pre></div>
<div><p><b>Why the times differ and the recipe does not.</b> Across groups every edge is one tick late (CONTRACT section 5.4), so the
same rally takes twice as long. One hand-over after a publish shows the reply on one thread and misses it on two. So the recipe waits
for the ball with <code>wait_for</code> and never counts ticks, and moving Ping to another thread or process stays a one-line change
of placement.</p></div></div>
{timeline(two, "Two groups (two threads), to scale. Every edge is one tick late, so each exchange takes two ticks.")}

<h2>The calls</h2>
<table class="calls"><tbody>{calls}</tbody></table>
<p><code>self.i</code> and <code>self.o</code> are the ports like_keras already had. Outside a step they still name ports for wiring,
exactly as before; a component without <code>@live_io</code> is unchanged. <b>hand_over</b>: Zach asked for
<code>publish(yield=True)</code>; <code>yield</code> is a Python keyword and cannot name an argument, so the name says what happens.</p>

<h2>The nine rules, each decided and tested</h2>
<div class="scroll"><table><thead><tr><th>The rule</th><th>The tests that hold it (tests/test_live_io.py)</th></tr></thead><tbody>{rules}</tbody></table></div>
<h3>What a refusal says</h3>
<p>Each of these was raised while this page was built.</p>{refused}

<h2>How a recipe is run: built by default, a thread when it must</h2>
<p>The brief asked to weigh a build step that writes the <code>yield</code> in against the spike's turn-taking thread, and to ship
whichever is correct on every backend. <b>Both are correct on every backend, because both sit above <code>forward</code></b>, and each
is right where the other is not, so both ship behind one decorator and the recipe's source does not say which.</p>
{SEAM.replace("YIELD_US", pause["yield"]).replace("THREAD_US", pause["thread"])}
<div class="scroll"><table><thead><tr><th></th><th>Built: a generator underneath</th><th>On a thread that takes turns</th></tr></thead><tbody>
<tr><td>What it can run</td><td>A recipe whose every pause it can see: on the recipe's own lines, and in the functions <code>self</code> is handed to (followed by reading their source)</td><td>Any Python: a pause inside a lambda, a comprehension, behind <code>functools.partial</code>, in a library that calls back</td></tr>
<tr><td>When it cannot</td><td>It says so before anything runs and the recipe goes to the thread; with <code>threaded=False</code> it is refused instead, naming the line</td><td>Never; it only costs more</td></tr>
<tr><td>One pause</td><td>{pause["yield"]} µs</td><td>{pause["thread"]} µs on an idle machine (99.9th percentile {pause["thread_idle_tail"]} µs); under load its 99.9th percentile is {pause["thread_loaded_tail"]} µs</td></tr>
<tr><td>Halt</td><td><code>Halted</code> thrown into the generator; nothing to leak</td><td><code>Halted</code> raised on the recipe's thread, then the thread is joined</td></tr>
<tr><td>Debugging</td><td>One thread; tracebacks and breakpoints on the lines you wrote</td><td>A second thread in the debugger, parked</td></tr>
</tbody></table></div>
<h3>What <code>how()</code> says</h3>
<table><tbody>{said}</tbody></table>

<h2>What it costs</h2>
<p>One endless rally written four ways, Ping and Pong in one group, so Ping hits a ball on every tick. The real-time numbers are
like_keras's own, read from Ping's <code>metrics</code> port.</p>
{charts()}
<h3>How to read it</h3>{reading()}

<h2>The examples</h2>
<p>Seven, each one line to run, mocks only. Their recipes and outputs here are the ones in <code>examples/live_io/README.md</code>,
which a test regenerates and compares.</p>
{"".join(examples)}

<h2>Proof</h2>
{checks()}

<h2>Where this leaves you</h2>
{surface}
</main><script>{JS % json.dumps(COLOURS)}</script></body></html>'''


def main() -> None:
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(page(), encoding="utf-8")
    print(f"wrote {OUT}  ({OUT.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
