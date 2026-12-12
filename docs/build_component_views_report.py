"""The handoff report for A83-A86 (per-component views over the data recorder): one self-contained page, screenshots
inlined, written to the main checkout's reports/media/ (gitignored: it carries the pictures).

    python3 /home/bam/like_keras/docs/build_component_views_report.py

Reads reports/media/component-views-2026-12-11/ (docs/capture_component_views.sh writes it) and
docs/measurements/recorder-lazy.json.
"""

from __future__ import annotations

import base64
import html
import json
import pathlib

REPO = pathlib.Path(__file__).resolve().parents[1]
MAIN = pathlib.Path("/home/bam/like_keras")
MEDIA = MAIN / "reports/media/component-views-2026-12-11"
OUT = MAIN / "reports/media/component-views-2026-12-11.html"

SHOTS = [
    ("rerun-first.png", "What the viewer opens on: one tab per component (top row), its Overview first; like_keras's own "
     "live graph is the last tab, beside them. The backend sent this blueprint itself (A84)."),
    ("rerun-jtc-dx.png", "pendulum.jtc, Dx: its own health records over time (components/pendulum.jtc/health) and its "
     "runtime metrics, one line per name (components/pendulum.jtc/metrics/<name>), no other component's (A83)."),
    ("rerun-jtc-logs.png", "pendulum.jtc, Logs: its own log stream (components/pendulum.jtc/log; empty: it logged nothing "
     "in this run). The tab stays where it was clicked: a first capture jumped back to the first component's Overview, "
     "because each re-sent blueprint is made active; the backend now re-sends only a changed one (fc9451d)."),
    ("rerun-bus-state.png", "pendulum.bus, State: position, velocity and effort from its own state, in degrees, "
     "drawn from the samples the recorder handed the views once the port spoke (graph.samples())."),
    ("rerun-bus-dx.png", "pendulum.bus, Dx: the health fields of its own state (temperature, fault code)."),
]


def main() -> int:
    lazy = json.loads((REPO / "docs/measurements/recorder-lazy.json").read_text())
    fox = json.loads((MEDIA / "foxglove.json").read_text())
    figures = "".join(
        f'<figure><img src="data:image/png;base64,{base64.b64encode((MEDIA / name).read_bytes()).decode()}" '
        f'alt="{html.escape(name)}"><figcaption>{html.escape(text)}</figcaption></figure>' for name, text in SHOTS)
    rows = "".join(f"<tr><td><code>{html.escape(topic)}</code></td><td><code>{html.escape(schema)}</code></td></tr>"
                   for topic, schema in sorted(fox["channels"].items()))
    lazy_rows = "".join(f"<tr><td>{html.escape(r['message'])}</td><td>{r['us_per_message_0_subscribers']}</td>"
                        f"<td>{r['us_per_message_1_subscriber']}</td></tr>" for r in lazy["rows"])
    page = f"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Component views over the recorder</title><style>
:root{{--bg:#fff;--fg:#1d1d1f;--muted:#666;--line:#ddd}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151515;--fg:#eee;--muted:#aaa;--line:#333}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;max-width:1100px;margin:0 auto;padding:16px}}
img{{max-width:100%;border:1px solid var(--line)}} figcaption,.muted{{color:var(--muted)}} table{{border-collapse:collapse}}
td,th{{border:1px solid var(--line);padding:3px 8px;text-align:left}} code{{font-size:13px}}</style></head><body>
<h1>Per-component views over like_keras's data recorder (A83-A86)</h1>
<p><b>robot_component_viz's tabs (Overview, State, Config, Logs, Dx, Command) now come from the recorder itself</b>:
<code>Rerun(views=robot_component_viz.rerun:recorder_views)</code> puts one tab per component first in every blueprint
it sends; each component's health, log, metrics and text have their own entity path; Foxglove sends pictures as
foxglove.RawImage and logs as foxglove.Log, and takes client messages into exposed inputs when asked
(<code>client_publish=True</code>, off by default). like_keras imports nothing of robot_component_viz.</p>
<p class="muted">Pendulum twin, <code>examples/pendulum/live_graph.sh --live both</code>, Rerun's web viewer in Chrome on
a private Xvfb (software rasteriser). Captured by <code>docs/capture_component_views.sh</code>.</p>
<h2>Rerun</h2>{figures}
<h2>Foxglove: what a raw foxglove.sdk.v1 client is offered</h2>
<p>Capabilities: <code>{html.escape(json.dumps(fox["capabilities"]))}</code> (client publish on in this run). Log ports are
<code>foxglove.Log</code>; every other port its codec JSON. The pendulum exposes no input, so nothing there is writable;
the write itself is proved in <code>tests/test_recorder_component_views.py</code>. Foxglove in the app: NOT VERIFIED IN
APP (app.foxglove.dev needs a sign-in).</p><table><tr><th>channel</th><th>schema</th></tr>{rows}</table>
<h2>Lazy: cost per message, 0 vs 1 subscriber</h2>
<p class="muted">{html.escape(lazy["what"])}; {html.escape(lazy["measured"])}, foxglove-sdk {lazy["foxglove_sdk"]};
committed at <code>docs/measurements/recorder-lazy.json</code>.</p>
<table><tr><th>message</th><th>µs/msg, 0 subscribers</th><th>µs/msg, 1 subscriber</th></tr>{lazy_rows}</table>
</body></html>"""
    OUT.write_text(page)
    print(OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
