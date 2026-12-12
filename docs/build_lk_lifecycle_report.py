"""Build reports/lk-lifecycle-2026-12-11.html: `lk run / start / stop / status` (CONTRACT A79) on the real devices.

    python3 /home/bam/like_keras/docs/build_lk_lifecycle_report.py EVIDENCE_DIR

EVIDENCE_DIR holds what the verification run captured: evidence.json (shas, test counts, the status rows, the D405
stop/start through RobotDx's API, the sudo line) and the PNG / JPEG screenshots named in it. Stdlib only; images are inlined.
"""

from __future__ import annotations

import base64
import html
import json
import sys
from pathlib import Path

OUT = Path("/home/bam/like_keras/reports/lk-lifecycle-2026-12-11.html")  # the main checkout, even from a worktree


def image(folder: Path, name: str, alt: str) -> str:
    data = base64.b64encode((folder / name).read_bytes()).decode()
    mime = "image/jpeg" if name.lower().endswith((".jpg", ".jpeg")) else "image/png"
    return f'<figure><img alt="{html.escape(alt)}" src="data:{mime};base64,{data}"><figcaption>{html.escape(alt)}</figcaption></figure>'


def table(rows: list[dict], columns: list[str]) -> str:
    head = "".join(f"<th>{html.escape(c)}</th>" for c in columns)
    body = "".join("<tr>" + "".join(f"<td><code>{html.escape(str(r.get(c) if r.get(c) is not None else '—'))}</code></td>"
                                    for c in columns) + "</tr>" for r in rows)
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def main(folder: Path) -> Path:
    evidence = json.loads((folder / "evidence.json").read_text())
    e = lambda text: html.escape(str(text))  # noqa: E731
    shots = "".join(image(folder, shot["file"], shot["caption"]) for shot in evidence["screenshots"])
    flip = evidence["d405_flip"]
    flip_rows = "".join(f"<tr><td>{e(step['step'])}</td><td><code>{e(step['request'])}</code></td><td><code>{e(step['state'])}</code></td>"
                        f"<td><code>{e(step.get('pid'))}</code></td><td>{e(step.get('why') or '')}</td></tr>" for step in flip)
    tests = "".join(f"<li><b>{e(name)}</b>: {e(result)}</li>" for name, result in evidence["tests"].items())
    shas = "".join(f"<li><b>{e(repo)}</b> <code>{e(sha)}</code></li>" for repo, sha in evidence["shas"].items())
    decided = "".join(f"<li>{e(item)}</li>" for item in evidence["decided"])
    open_issues = "".join(f"<li>{e(item)}</li>" for item in evidence["observed_issues"])
    left = "".join(f"<li>{e(item)}</li>" for item in evidence["left"])
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>lk lifecycle verbs</title>
<style>
:root {{ --bg:#fbfbfa; --fg:#1d1d1f; --muted:#6b6b70; --line:#e3e3e0; --ok:#1f7a3a; --card:#ffffff; --code:#f2f2ef; }}
@media (prefers-color-scheme: dark) {{ :root:not([data-theme="light"]) {{ --bg:#151516; --fg:#ececec; --muted:#a0a0a6; --line:#333336; --ok:#5fcf80; --card:#1e1e20; --code:#262628; }} }}
body {{ margin:0; background:var(--bg); color:var(--fg); font:15px/1.55 system-ui, sans-serif; }}
main {{ max-width:1100px; margin:0 auto; padding:24px 16px 64px; }}
h1 {{ font-size:26px; margin:0 0 6px; }} h2 {{ font-size:19px; margin:34px 0 10px; border-bottom:1px solid var(--line); padding-bottom:4px; }}
.verdict {{ background:var(--card); border:1px solid var(--line); border-left:4px solid var(--ok); padding:12px 14px; border-radius:6px; }}
code {{ background:var(--code); padding:1px 4px; border-radius:3px; font-size:13px; word-break:break-all; }}
pre {{ background:var(--code); padding:10px; border-radius:6px; overflow-x:auto; font-size:13px; white-space:pre-wrap; word-break:break-all; }}
table {{ border-collapse:collapse; width:100%; font-size:13px; }} .wrap {{ overflow-x:auto; }}
th, td {{ border:1px solid var(--line); padding:5px 7px; text-align:left; vertical-align:top; }}
figure {{ margin:14px 0; }} img {{ max-width:100%; border:1px solid var(--line); border-radius:6px; }}
figcaption {{ color:var(--muted); font-size:13px; }}
.muted {{ color:var(--muted); }}
</style></head><body><main>
<h1>lk run / start / stop / status</h1>
<p class="muted">like_keras CONTRACT §15 A79 · robot_drivers PEP 0006 "superseded" · io-monitor PEP 0019 · 2026-12-11</p>
<div class="verdict"><b>{e(evidence['verdict'])}</b></div>
<h2>Landed</h2><ul>{shas}</ul>
<h2>The four devices, now started by <code>lk start</code></h2>
{table(evidence['status_rows'], ['name', 'state', 'pid', 'unit', 'why'])}
<p class="muted">From <code>lk status --json</code>. <code>usb:0483:5740:12038DC8</code> is the belt's dora node (pid 3212): <code>held-by-other</code>, never touched.</p>
<h2>RobotDx (io-monitor main) with the new buttons</h2>
{shots}
<h2>D405: Stop, then Start, through RobotDx's API</h2>
<table><thead><tr><th>step</th><th>request</th><th>state</th><th>pid</th><th>why</th></tr></thead><tbody>{flip_rows}</tbody></table>
<h2>Tests</h2><ul>{tests}</ul>
<h2>The one sudo line (Zach runs it)</h2>
<p>It replaces the installed auto-start rules with node permissions only (plugdev 0660, ModemManager kept off ttys). Auto-start is already off without it: the <code>lk-owner@</code> / <code>lk-plug@</code> user templates are removed.</p>
<pre>{e(evidence['sudo'])}</pre>
<h2>Decided for you</h2><ul>{decided}</ul>
<h2>Observed, not fixed here</h2><ul>{open_issues}</ul>
<h2>Left</h2><ul>{left}</ul>
</main></body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    return OUT


if __name__ == "__main__":
    print(main(Path(sys.argv[1])))
