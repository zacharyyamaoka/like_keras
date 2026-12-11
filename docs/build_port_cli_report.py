"""Build reports/port-cli-2026-12-10.html: `lk pub` / `lk echo` / `lk call` and the attach TCP listener (CONTRACT §15
A74, proposed). Every terminal session in the page is run here, against an inproc deployment of the test Board
(tests/test_port_cli.py), by the real CLI as a fresh process; the latency table is kpi/bench/port_cli_latency.py's JSON.

Inproc only, no device, no dora:

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- /home/bam/like_keras/.venv/bin/python /home/bam/like_keras/docs/build_port_cli_report.py --latency LATENCY.json --out /home/bam/like_keras/reports/port-cli-2026-12-10.html

`--suite BRANCH.txt MAIN.txt` adds the full-suite comparison (pytest -q outputs).
"""

from __future__ import annotations

import argparse
import html
import json
import os
import pathlib
import re
import shlex
import socket
import subprocess
import sys
import tempfile
import uuid

REPO = pathlib.Path(__file__).resolve().parents[1]
for source in (REPO / "src", REPO):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

ZACH = ("yes ros2 topic pub is exactly kinda like the use case type thing, we can defintly take their syntax. it allows "
        "us to manually tap into any wire. ... Ok what do I want to be able to do? send commands to any port, read data "
        "from any port. It would also be nice like to be able to kinda to a communciaton pattern like get/set etc where "
        "its gonna emit an ok or something so instead of having to do like two things you can kinda like just send the "
        "thing once and then the other things will automatically come back. ... we should kinda use as much as possible "
        "the stock lk stuff, beacuse eventually that can even allow you to like communciate to any robot anywhere in the "
        "world basically ... ideally we are kinda like transport indepdent and location indepdent type thing.")


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def sessions() -> list[tuple[str, str, list[tuple[str, str, int]]]]:
    """(title, note, [(shown command, output, exit code)]) per block, each command run as its own process."""
    import like_keras as lk
    from tests.test_port_cli import Board

    port = free_port()
    os.environ["LK_ATTACH_TCP"] = f"127.0.0.1:{port}"
    rows = pathlib.Path(tempfile.mkdtemp()) / "rows.jsonl"
    system = lk.System(f"board_{uuid.uuid4().hex[:6]}")
    box = system.add(Board(path=str(rows)), "box")
    system.expose(box.target, box.utility_request, box.set_request, box.utility_response, box.set_response,
                  box.counter, box.seen)
    deployment = lk.Deployment(system)
    deployment.place(system.box, hz=100)
    sheet = deployment.describe()
    unix, tcp = sheet["attach"]["socket"], sheet["attach"]["tcp"]
    deployment.start()
    blocks = []

    def lk_run(*words: str, env: dict | None = None, shown_env: str = "") -> tuple[str, str, int]:
        process = subprocess.run([sys.executable, "-m", "like_keras.cli", *words], capture_output=True, text=True,
                                 env={**os.environ, "PYTHONPATH": f"{REPO / 'src'}", **(env or {})}, timeout=30)
        shown = (shown_env + " " if shown_env else "") + "lk " + " ".join(shlex.quote(word) for word in words)
        return shown, (process.stdout + process.stderr).rstrip(), process.returncode

    try:
        blocks.append(("lk ls: the same deployment on both addresses", "describe() names both; the TCP one is what "
                       "a second machine on the LAN would dial (with an allowlist).",
                       [lk_run("ls", tcp)]))
        blocks.append(("lk pub: fire and forget (ros2 topic pub)", "Flow YAML or JSON, built into the port's type "
                       "from DESCRIBE; header stamped now. --once is the default; -r with --times / --for repeats.",
                       [lk_run("pub", unix, "box.target", "{name: [j1], position: [1.25]}"),
                        lk_run("pub", tcp, "box.target", "{name: [j1], position: [2.5]}", "-r", "20", "--times", "5")]))
        blocks.append(("lk echo: read any output (ros2 topic echo)", "Stock SUB, no lease, one strict-JSON object a "
                       "line. $LK_AT stands in for the address.",
                       [lk_run("echo", "box.counter", "-n", "3", env={"LK_AT": unix}, shown_env="LK_AT=" + unix),
                        lk_run("echo", tcp, "box.counter", "--field", "header.stamp", "--once")]))
        blocks.append(("lk call: get/set in one command (ros2 service call)", "utility_request pairs with "
                       "utility_response and matches by request_id; set_request / set_response carry no id, so the "
                       "reply is the first value after the write.",
                       [lk_run("call", tcp, "box.utility_request", "{verb: double, args: [21]}"),
                        lk_run("call", unix, "box.set_request", "{name: [j1], position: [1.5]}")]))
        blocks.append(("Stream back while sending", "pub --echo streams outputs back on the same connection.",
                       [lk_run("pub", unix, "box.target", "{name: [j1], position: [6.5]}", "-r", "10", "--for", "0.3",
                               "--echo", "box.seen")]))
        blocks.append(("Refusals and exit codes", "2 refused (names what is there), 3 no gateway / no answer.",
                       [lk_run("pub", unix, "box.nope", "{position: [1]}"),
                        lk_run("call", unix, "box.utility_request", "{verb: fail}"),
                        lk_run("call", unix, "box.target", "{name: [j1], position: [1]}", "--reply",
                               "box.set_response", "--timeout", "0.3"),
                        lk_run("echo", f"tcp:127.0.0.1:{free_port()}", "box.counter", "--once")]))
    finally:
        deployment.stop()
    probe = subprocess.run([sys.executable, "-c", "import importlib\nattach = importlib.import_module('like_keras.attach')\nfor bind, allow in (('0.0.0.0:7447',"
                            " ''), ('192.168.1.10:7447', ''), ('8.8.8.8:7447', '8.8.8.0/24')):\n    try:\n        "
                            "attach.tcp_listen(bind, allow)\n    except ValueError as error:\n        print(error)\n"
                            "print(attach.tcp_listen('192.168.1.10:7447', '192.168.1.0/24'))"],
                           capture_output=True, text=True, env={**os.environ, "PYTHONPATH": str(REPO / "src")})
    blocks.append(("A TCP bind that is not explicit and private is refused", "attach.tcp_listen, which the deployment "
                   "calls on $LK_ATTACH_TCP / $LK_ATTACH_ALLOW before it binds anything.",
                   [("LK_ATTACH_TCP=0.0.0.0:7447 | 192.168.1.10:7447 (no allowlist) | 8.8.8.8:7447 | "
                     "192.168.1.10:7447 + LK_ATTACH_ALLOW=192.168.1.0/24", (probe.stdout + probe.stderr).rstrip(), probe.returncode)]))
    return blocks


# ---------------------------------------------------------------------------------------------------- rendering


def highlight_json(text: str) -> str:
    out = []
    for line in text.splitlines():
        escaped = html.escape(line)
        escaped = re.sub(r"(&quot;[^&]*?&quot;)(\s*:)", r'<span class="k">\1</span>\2', escaped)
        escaped = re.sub(r"(:\s*)(&quot;.*?&quot;)", r'\1<span class="s">\2</span>', escaped)
        escaped = re.sub(r"(?<![\w.])(-?\d+(?:\.\d+)?(?:e-?\d+)?)(?![\w.])", r'<span class="n">\1</span>', escaped)
        escaped = re.sub(r"\b(true|false|null)\b", r'<span class="b">\1</span>', escaped)
        out.append(escaped)
    return "\n".join(out)


def highlight_command(command: str) -> str:
    escaped = html.escape(command)
    escaped = re.sub(r"^(LK_AT=\S+ )?lk (\w+)", lambda m: (f'<span class="e">{m.group(1)}</span>' if m.group(1)
                                                            else "") + f'<span class="c">lk {m.group(2)}</span>',
                     escaped)
    escaped = re.sub(r"( )(--?[a-z]+)", r'\1<span class="f">\2</span>', escaped)
    escaped = re.sub(r"(&#x27;.*?&#x27;)", r'<span class="s">\1</span>', escaped)
    return escaped


def terminal(runs: list[tuple[str, str, int]]) -> str:
    parts = []
    for command, output, code in runs:
        parts.append(f'<span class="p">$</span> {highlight_command(command)}\n{highlight_json(output)}\n'
                     f'<span class="x">[exit {code}]</span>')
    return '<pre class="term">' + "\n\n".join(parts) + "</pre>"


DIAGRAM = """<svg viewBox="0 0 760 230" role="img" aria-label="CLI to attach server to deployment">
<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto">
<path d="M0,0 L10,5 L0,10 z" fill="currentColor"/></marker></defs>
<g font-size="13" fill="currentColor">
<rect x="10" y="20" width="170" height="190" rx="8" class="box"/>
<text x="95" y="45" text-anchor="middle" font-weight="600">shell</text>
<text x="30" y="80">lk pub</text><text x="30" y="110">lk echo</text><text x="30" y="140">lk call</text>
<text x="30" y="170">lk send / attach</text><text x="30" y="195" class="dim">ports.PortClient</text>
<rect x="270" y="40" width="180" height="60" rx="8" class="box"/>
<text x="360" y="66" text-anchor="middle">unix:$XDG_RUNTIME_DIR/</text><text x="360" y="84" text-anchor="middle">like_keras/&lt;system&gt;.sock</text>
<rect x="270" y="130" width="180" height="60" rx="8" class="box"/>
<text x="360" y="156" text-anchor="middle">tcp:HOST:PORT</text><text x="360" y="174" text-anchor="middle" class="dim">loopback, or LAN + allowlist</text>
<rect x="540" y="20" width="210" height="190" rx="8" class="box"/>
<text x="645" y="45" text-anchor="middle" font-weight="600">deployment</text>
<text x="560" y="78">attach server (one thread)</text>
<text x="560" y="102" class="dim">inproc, or dora's gateway</text>
<text x="560" y="135">exposed In  ← WRITE + lease</text>
<text x="560" y="160">exposed Out → SUB / DATA</text>
<text x="560" y="190" class="dim">same frames on both</text>
<line x1="180" y1="90" x2="268" y2="70" stroke="currentColor" marker-end="url(#a)"/>
<line x1="180" y1="140" x2="268" y2="160" stroke="currentColor" marker-end="url(#a)"/>
<line x1="450" y1="70" x2="538" y2="90" stroke="currentColor" marker-end="url(#a)"/>
<line x1="450" y1="160" x2="538" y2="140" stroke="currentColor" marker-end="url(#a)"/>
<text x="224" y="118" text-anchor="middle" class="dim">HELLO DESCRIBE</text>
<text x="224" y="132" text-anchor="middle" class="dim">SUB WRITE LEASE</text>
</g></svg>"""


def latency_table(latency: dict) -> str:
    measures = list(next(iter(latency["ms"].values())))
    head = "<tr><th>measure</th>" + "".join(f"<th>{kind} median</th><th>{kind} p99</th>" for kind in latency["ms"]) + "</tr>"
    rows = []
    for measure in measures:
        cells = "".join(f"<td>{latency['ms'][kind][measure]['median']:.2f}</td><td>{latency['ms'][kind][measure]['p99']:.2f}</td>"
                        for kind in latency["ms"])
        n = latency["ms"]["unix"][measure]["n"]
        rows.append(f"<tr><td>{html.escape(measure)} <span class='dim'>(n={n})</span></td>{cells}</tr>")
    return f"<table>{head}{''.join(rows)}</table>"


def suite_table(branch: str, main: str) -> str:
    def counts(path: str) -> str:
        lines = [line for line in pathlib.Path(path).read_text().splitlines() if re.search(r"\d+ (passed|failed)", line)]
        return html.escape(lines[-1] if lines else "?")

    return (f"<table><tr><th>tree</th><th>tests/ (not dora, native, timing)</th></tr><tr><td>origin/main</td>"
            f"<td>{counts(main)}</td></tr><tr><td>lane/port-cli</td><td>{counts(branch)}</td></tr></table>")


CSS = """
:root{--bg:#fbfaf7;--fg:#1d1d1f;--dim:#6b6b70;--line:#dcd9d2;--card:#fff;--term:#1e1f24;--tfg:#e6e6e6;
--k:#8ab4f8;--s:#a8d58b;--n:#f2b880;--b:#d7a1f9;--c:#7fd6c2;--f:#f0c674;--ok:#2e7d32}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#16171a;--fg:#e8e8ea;--dim:#9a9aa2;
--line:#33343a;--card:#1d1e22;--term:#0f1013}}
body{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0}
main{max-width:980px;margin:0 auto;padding:24px 16px 64px}
h1{font-size:24px;margin:0 0 4px}h2{font-size:18px;margin:36px 0 8px;border-bottom:1px solid var(--line);padding-bottom:4px}
h3{font-size:15px;margin:22px 0 4px}.dim{color:var(--dim)}
.verdict{background:var(--card);border-left:4px solid var(--ok);padding:12px 16px;border-radius:6px;margin:14px 0}
.term{background:var(--term);color:var(--tfg);padding:12px 14px;border-radius:8px;overflow-x:auto;font:12.5px/1.5
ui-monospace,Menlo,monospace;white-space:pre-wrap;overflow-wrap:anywhere}
.term .k{color:var(--k)}.term .s{color:var(--s)}.term .n{color:var(--n)}.term .b{color:var(--b)}
.term .c{color:var(--c);font-weight:600}.term .f{color:var(--f)}.term .p,.term .x,.term .e{color:#8b8b93}
table{border-collapse:collapse;width:100%;margin:8px 0;font-size:14px}th,td{border:1px solid var(--line);
padding:5px 8px;text-align:left}th{background:var(--card)}code{font:13px ui-monospace,Menlo,monospace}
svg{width:100%;max-width:760px;display:block;margin:8px 0}svg .box{fill:var(--card);stroke:var(--line)}
svg .dim{fill:var(--dim)}blockquote{margin:8px 0;padding:8px 14px;border-left:3px solid var(--line);color:var(--dim)}
"""


def page(blocks, latency: dict, suite: str) -> str:
    unix_call = latency["ms"]["unix"]["call"]["median"]
    tcp_call = latency["ms"]["tcp"]["call"]["median"]
    unix_ack = latency["ms"]["unix"]["write+ack"]["median"]
    tcp_ack = latency["ms"]["tcp"]["write+ack"]["median"]
    process_call = latency["ms"]["unix"]["process lk call"]["median"]
    body = [f"""<h1>Port CLI: lk pub · lk echo · lk call</h1>
<p class="dim">like_keras, CONTRACT §15 A74 (proposed) · branch <code>lane/port-cli</code>, not merged · 2026-12-10</p>
<div class="verdict"><b>Any exposed port is now reachable from a shell, ros2-style, on the stock attach frames, over
the unix socket or a new loopback/LAN TCP listener with identical answers.</b> Write+ack is {unix_ack:.2f} ms on unix
vs {tcp_ack:.2f} ms on TCP; a request/reply call is {unix_call:.1f} ms vs {tcp_call:.1f} ms (a 1 kHz component);
a whole <code>lk call</code> process is ~{process_call:.0f} ms, nearly all interpreter start. Not yet: anything off the
LAN (no auth or encryption; a relay or Zenoh is the next step).</div>
<blockquote>Zach, 2026-12-10: “{html.escape(ZACH)}”</blockquote>
<h2>How it is wired</h2>{DIAGRAM}
<p>No new frame kind. A write is acknowledged by sending a <code>HELLO</code> right after it: the server answers frames in
order, so a <code>REFUSED</code> for the write arrives before that HELLO's reply. <code>lk send</code> / <code>lk attach</code>
keep their part grammar and tests and reach TCP through the same <code>attach.request</code>.</p>
<h2>ros2 → lk</h2>
<table><tr><th>ros2</th><th>lk</th><th>notes</th></tr>
<tr><td><code>ros2 topic pub /t T '{{...}}' --once</code></td><td><code>lk pub [ADDR] comp.port '{{...}}'</code></td>
<td>type comes from DESCRIBE, not the command line; --once default; -r, --times, --for, --hold</td></tr>
<tr><td><code>ros2 topic echo /t --once --field a.b</code></td><td><code>lk echo [ADDR] comp.port --once --field a.b</code></td>
<td>-n N; one strict-JSON object a line</td></tr>
<tr><td><code>ros2 service call /s T '{{...}}'</code></td><td><code>lk call [ADDR] comp.X_request '{{...}}'</code></td>
<td>pairs with X_response; --reply for any other output; matched by request_id when both types carry it</td></tr>
<tr><td><code>ros2 action send_goal --feedback</code></td><td><code>lk pub ... --echo comp.out</code></td>
<td>stream back while sending, one connection</td></tr>
<tr><td>DDS discovery / ROS_DOMAIN_ID</td><td><code>unix:</code> / <code>tcp:HOST:PORT</code> / <code>$LK_AT</code></td>
<td>explicit address; discovery is out of scope (relay / Zenoh later)</td></tr></table>
<h2>Real sessions</h2><p class="dim">Each command below was run as its own process against an inproc deployment of the
test Board (100 Hz), at build time.</p>"""]
    for title, note, runs in blocks:
        body.append(f"<h3>{html.escape(title)}</h3><p class='dim'>{html.escape(note)}</p>{terminal(runs)}")
    body.append(f"""<h2>Latency, unix vs TCP loopback</h2>
<p class="dim">kpi/bench/port_cli_latency.py: one 1 kHz component answering utility_request; milliseconds. Python
{html.escape(latency.get('python', ''))}, loaded workstation (not the timing tier).</p>{latency_table(latency)}
<p><b>Reading it:</b> the transport difference is tens of microseconds; the call time is dominated by the component's
period and the server's step; a fresh process pays the interpreter and import start. A long-lived session (a Python
<code>PortClient</code>, or <code>lk attach</code>) pays only the call column. The first bench run read ~50 ms for every round trip: the client
kept reading to the end of its 50 ms slice after the reply had arrived. Fixed (<code>PortClient.pump(early=True)</code>)
and re-measured: these are the after numbers.</p>
<h2>Tests</h2><p><code>tests/test_port_cli.py</code>: 34 written first (d959820), all green, plus one regression test
added after the latency bench found <code>lk pub</code> at a request type missing its request_id.</p>{suite}
<p class="dim">The failures common to both trees are load-sensitive usecase rates and pre-existing names/view checks,
identical on origin/main.</p>
<h2>Deferred</h2><ul><li>Reaching a robot off the LAN: a relay both ends dial, or a Zenoh router carrying these frames
(TLS, access control, discovery), plus a client identity for the lease holder.</li>
<li>A stdin <code>lk tap</code> session: <code>pub --echo</code> covered the use case more simply.</li>
<li>YAML block (multi-line) data: flow YAML and JSON only.</li></ul>""")
    return ("<!doctype html><html lang=en><head><meta charset=utf-8><meta name=viewport "
            "content='width=device-width,initial-scale=1'><title>Port CLI</title><style>" + CSS + "</style></head><body><main>"
            + "".join(body) + "</main></body></html>")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--latency", required=True)
    parser.add_argument("--suite", nargs=2, metavar=("BRANCH", "MAIN"))
    parser.add_argument("--out", default=str(pathlib.Path.home() / "like_keras" / "reports" / "port-cli-2026-12-10.html"))
    arguments = parser.parse_args()
    latency = json.loads(pathlib.Path(arguments.latency).read_text())
    suite = suite_table(*arguments.suite) if arguments.suite else ""
    pathlib.Path(arguments.out).write_text(page(sessions(), latency, suite))
    print(arguments.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
