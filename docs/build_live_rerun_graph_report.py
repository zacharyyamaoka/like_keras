"""Build the live Rerun graph report from the evidence docs/capture_live_rerun_graph.py wrote.

    PYTHONPATH=/home/bam/like_keras/src python3 /home/bam/like_keras/docs/build_live_rerun_graph_report.py --media /home/bam/like_keras/reports/media/live-rerun-graph-2026-12-04 --tests /path/to/pytest-tail.txt --out /home/bam/like_keras/reports/live-rerun-graph-2026-12-04.html

The page is text and one inline SVG; the hero video and screenshots stay in the (gitignored) media folder beside it,
linked relatively, so the committed page is small.
"""

from __future__ import annotations

import argparse
import collections
import html
import json
import pathlib

from like_keras import record

DIAGRAM = """<svg viewBox="0 0 900 330" role="img" aria-label="sources and compute emit on ports; the data recorder is the one sink; MCAP and Rerun are backends behind it">
<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0L10,5L0,10z" fill="currentColor"/></marker></defs>
<g font-size="13" fill="currentColor">
<text x="20" y="24" font-weight="600">sources</text><text x="250" y="24" font-weight="600">compute</text>
<text x="500" y="24" font-weight="600">sink (one, wired from outside)</text><text x="745" y="24" font-weight="600">backends</text>
<rect x="20" y="45" width="170" height="44" rx="6" class="box"/><text x="32" y="72">bus (twin) · 100 Hz</text>
<rect x="250" y="45" width="170" height="44" rx="6" class="box"/><text x="262" y="72">jtc · guard · 100 Hz</text>
<rect x="250" y="110" width="170" height="44" rx="6" class="box"/><text x="262" y="137">planner · 20 Hz</text>
<path d="M190,67H250" class="wire" marker-end="url(#a)"/><path d="M335,110V89" class="wire" marker-end="url(#a)"/>
<text x="20" y="190" class="note">every Out, log, health, metrics:</text><text x="20" y="207" class="note">run.subscribe(leaf, port, sink)</text>
<path d="M105,89V170H500" class="tap" marker-end="url(#a)"/><path d="M335,154V170" class="tap"/>
<rect x="500" y="140" width="200" height="64" rx="8" class="sink"/><text x="512" y="166" font-weight="600">DataRecorder</text>
<text x="512" y="186">deployment.recorder slot</text>
<rect x="745" y="95" width="135" height="44" rx="6" class="box"/><text x="757" y="122">Mcap(path)</text>
<rect x="745" y="155" width="135" height="44" rx="6" class="box"/><text x="757" y="182">Rerun(web_port)</text>
<rect x="745" y="215" width="135" height="44" rx="6" class="box dim"/><text x="757" y="242">next: Groot2, …</text>
<path d="M700,160L745,120" class="wire" marker-end="url(#a)"/><path d="M700,172H745" class="wire" marker-end="url(#a)"/>
<path d="M700,186L745,232" class="wire dash" marker-end="url(#a)"/>
<text x="20" y="262" class="note">attached instead: a viewer process = System(lk.attach(address)) + its own Deployment(recorder=DataRecorder(...)):</text>
<text x="20" y="280" class="note">the graph is fetched read-only from the attach socket (DESCRIBE, no lease), the exposed Outs light up.</text>
<text x="20" y="310" class="note">rerun is imported only in like_keras/rerun_view.py, when a Rerun backend opens. No component or script imports it.</text>
</g></svg>"""


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--media", required=True)
    parser.add_argument("--tests", default="", help="the tail of the pytest run")
    parser.add_argument("--out", required=True)
    parser.add_argument("--sha", default="")
    arguments = parser.parse_args(argv)
    media, out = pathlib.Path(arguments.media), pathlib.Path(arguments.out)
    rel = f"media/{media.name}"  # WHY fixed: the page lives in reports/, its media in the gitignored reports/media/
    run = json.loads((media / "run.json").read_text())
    channels, messages = record.read(media / "live.mcap")
    counts = collections.Counter(channels[channel][0] for channel, _, _ in messages)
    times = collections.defaultdict(list)
    for channel, publish, _ in messages:
        times[channels[channel][0]].append(publish)
    rows = []
    for topic, count in sorted(counts.items(), key=lambda kv: -kv[1]):
        span = (max(times[topic]) - min(times[topic])) / 1e9 if count > 1 else 0.0
        rate = f"{(count - 1) / span:.1f}" if span > 0 else "–"
        rows.append(f"<tr><td><code>{html.escape(topic)}</code></td><td>{count:,}</td><td>{rate}</td></tr>")
    tests = html.escape(pathlib.Path(arguments.tests).read_text()[-1500:]) if arguments.tests else "not run"
    shots = [s for s in run["shots"] if s["file"].startswith("shot-")]
    gallery = "".join(f'<figure><img src="{rel}/{s["file"]}" alt="live graph at {s["t_s"]} s" loading="lazy">'
                      f"<figcaption>{s['t_s']} s after the page opened</figcaption></figure>" for s in shots)
    command = "bash /home/bam/like_keras/examples/pendulum/live_graph.sh"
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Live Rerun graph</title><style>
:root{{--bg:#fbfbfa;--fg:#1d1d1f;--muted:#666;--line:#d6d6d6;--card:#fff;--accent:#c98a00;--sink:#2f6f4f}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151516;--fg:#ececec;--muted:#a0a0a0;--line:#3a3a3c;--card:#1e1e20;--accent:#ffbe28;--sink:#6fc39a}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0 auto;max-width:1100px;padding:24px 16px}}
h1{{font-size:24px;margin:0 0 6px}} h2{{font-size:18px;margin:32px 0 8px}} .muted,.note{{color:var(--muted)}}
video,img{{max-width:100%;border:1px solid var(--line);border-radius:6px;display:block}}
pre{{background:var(--card);border:1px solid var(--line);border-radius:6px;padding:10px;overflow-x:auto;white-space:pre-wrap;overflow-wrap:anywhere}}
table{{border-collapse:collapse;width:100%}} td,th{{border-bottom:1px solid var(--line);padding:4px 8px;text-align:left;overflow-wrap:anywhere}} code{{overflow-wrap:anywhere}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:12px}} figure{{margin:0}} figcaption{{color:var(--muted);font-size:13px}}
svg{{width:100%;height:auto;color:var(--fg)}} .box{{fill:var(--card);stroke:var(--line)}} .dim{{opacity:.5}}
.sink{{fill:var(--card);stroke:var(--sink);stroke-width:2}} .wire{{stroke:currentColor;fill:none}} .dash{{stroke-dasharray:4 4}}
.tap{{stroke:var(--accent);fill:none;stroke-width:2}} svg .note{{fill:var(--muted)}} code{{font-size:13px}}
</style></head><body>
<h1>Live component graph in Rerun, through the data recorder</h1>
<p><b>A running like_keras system draws itself in Rerun: boxes, ports lighting up with count and rate as messages fire.</b>
Inline or attached, the same lines; no component, script or example imports rerun. {html.escape(arguments.sha)}</p>
<video src="{rel}/hero.mp4" poster="{rel}/{shots[0]['file'] if shots else ''}" autoplay muted loop playsinline controls>
<img src="{rel}/hero.gif" alt="the live graph, recorded"></video>
<p class="muted">Hero: 16 s of the real web viewer (headless Chromium, software-rendered) on the pendulum TWIN. The amber
ports carry the 100 Hz loop; <code>trajectory</code> lights for a second each time the planner sends a plan. Box labels
say <i>warn Overrun</i> when the machine is loaded (load average ~44 while recording): that is the box's own health
record, shown truthfully. <a href="{rel}/hero.gif">GIF</a> · <a href="{rel}/viewer.webm">full recording</a></p>
<h2>Run it</h2><pre>{command}</pre>
<p class="muted">Prints <code>{{"ready": true, "web": "http://127.0.0.1:9096/?url=..."}}</code>; open that address. Twin only: no CAN bus,
camera or serial port. <code>--mcap run.mcap</code> records the same messages; <code>examples.pendulum.viewer --address
unix:/run/user/1000/like_keras/pendulum_live.sock</code> attaches a second, read-only view.</p>
<h2>The seam</h2>{DIAGRAM}
<pre>from like_keras.data_recorder import DataRecorder, Mcap, Rerun

deployment = lk.Deployment(system, recorder=DataRecorder(Mcap("run.mcap"), Rerun(web_port=9096)))
deployment.place(system.pendulum, hz=100)
deployment.start()</pre>
<h2>Screens</h2><div class="grid">{gallery}
<figure><img src="{rel}/attached.png" alt="attached viewer" loading="lazy"><figcaption>Attached
(<code>examples/pendulum/viewer.py</code> on the live socket): the same graph, fetched read-only; <code>state</code> and
<code>safe</code> (exposed as <code>command</code>) light up, the internal ports say <i>not seen from here</i>.</figcaption></figure></div>
<h2>What reached the MCAP backend in this run</h2>
<p class="muted">Read back from <code>live.mcap</code> with <code>like_keras.record.read</code>; rate = messages over the span
of their stamps. The Rerun backend gets the same stream (pinned by <code>tests/test_data_recorder.py</code>, read back with
<code>rerun rrd print</code>).</p>
<table><tr><th>port</th><th>messages</th><th>per second</th></tr>{''.join(rows)}</table>
<h2>Decided for you</h2><ul>
<li>The recorder is <b>subscribed</b> to the run through the existing <code>run.subscribe</code> seam, not wired with
ports and not placed: it never appears in <code>describe()</code> (the datasheet hash is unchanged). Undo: revert the commit.</li>
<li>It records <b>every</b> Out of every box (log, health, metrics too), not only edges between threads, so a one-thread
loop still lights up. <code>deployment.record(path)</code> keeps its old selection.</li>
<li>Under <b>dora</b> the recorder slot is refused with a fix: attach from a viewer of its own. Rates and fading use the
run's clock; angles are shown in degrees (joint-named <code>position</code>/<code>velocity</code>).</li>
<li>The old viewer's 2D pendulum drawing is <b>dropped</b>: it was domain Rerun code inside an example. The generic plots
(measured <code>bus.state</code> over commanded <code>guard.safe</code>) replace it.</li>
<li>Components in a column, ports beside them (right going down, left coming back up): text never overlaps.</li></ul>
<h2>Not done</h2><ul>
<li>Attached, only exposed ports are seen; internal ports of the remote deployment say so instead of showing 0. Remote
box health over the attach socket's facility stream is not drawn yet.</li>
<li>The BT tree inside the graph (robot_bt's <code>bt/...</code>) is not fed live; the entity paths match so it composes
once a BT component emits its ticks on a port.</li>
<li>A dora-placed deployment cannot hold the recorder itself (see above).</li></ul>
<h2>Tests</h2><pre>{tests}</pre>
</body></html>"""
    out.write_text(page)
    print(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
