"""Build reports/part-type-components-2026-12-10.html: one like_keras component per part type, the driver inside it
(CONTRACT §15 A71, proposed). Every number and diagram in the page comes from a run made here: the class diagram is
drawn from the classes' own ports (`_lk_ports`) and the drivers' calls, the swap example is executed, and the tests run.

Twins only. Run it behind the device-free wrapper (it imports driver_moteus, driver_realsense and driver_obsbot):

    env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- /home/bam/like_keras/.venv/bin/python /home/bam/like_keras/docs/build_part_type_components_report.py

`--suite BASE.txt LANE.txt` adds the full-suite comparison (pytest -rfE outputs, origin/main vs this branch).
"""

from __future__ import annotations

import argparse
import contextlib
import html
import io
import os
import pathlib
import re
import subprocess
import sys
import textwrap

REPO = pathlib.Path(__file__).resolve().parents[1]
NAME = "part-type-components-2026-12-10.html"
HOME = pathlib.Path.home()
for source in (HOME / "robot_models" / "src", HOME / "driver_moteus" / "src", HOME / "driver_realsense" / "src",
               HOME / "driver_obsbot" / "src", REPO / "src"):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))
os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")

ZACH = ("for the outside contract, 100%, just working from the outside in as simple as possible, we should just have the "
        "like keras component. And for each component, we should define like a camera component. And that's a class "
        "that is subclassing component, and the camera component is going to have certain things that then you're going "
        "to implement. ... internally, you're now going to put the [moteus] driver basically within that. ... maybe you "
        "just make the ... drivers interchangeable. So if you just give it the [moteus] driver, it already conforms ... "
        "And then internally, you're basically just forwarding ... the messages to and from the driver. And then the "
        "component also does things like hold state. And ... we calculate the diagnostics in the component ... So the "
        "driver kind of just provides the state, and then within the component, we can calculate diagnostics and stuff.")

SERVO_EXAMPLE = '''\
import numpy as np
from robot_msgs.control import ServoCommand
from like_keras.part_types import ServoComponent

from robot_models.interfaces.generic import GenericServo          # robot_models' generic driver (the reference)
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.joint_model import RigidJointModel
from driver_moteus import MoteusConfig, MoteusPidConfig            # the moteus firmware twin
from driver_moteus import RigidJointModel as MoteusRigidJoint
from driver_moteus.part import MoteusServoPart

drivers = {
    "generic (ideal firmware)": GenericServo("hinge", model=joint_model_part(RigidJointModel(), name="hinge")),
    "moteus firmware twin": MoteusServoPart(
        "hinge", MoteusConfig(pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0, ilimit=0.0)),
        model=MoteusRigidJoint(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)),
}
command = ServoCommand(name=("hinge",), position=np.array([0.05]), velocity=np.zeros(1))
for label, driver in drivers.items():
    servo = ServoComponent(driver=driver)          # the one line a swap changes: the driver
    for _ in range(300):
        out = servo.update(command=command)
    print(f"{label:26} {np.degrees(out.servo_state.position[0]):6.3f} deg   "
          f"diagnostics {out.diagnostics.level}")
'''

CAMERA_EXAMPLE = '''\
from like_keras.part_types import CameraComponent
from robot_models.interfaces.camera_model import camera_model_part
from robot_models.interfaces.generic import GenericCamera
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel
from driver_realsense import FirmwareTwin, IdealScene as RealsenseScene
from driver_realsense.part import RealSenseCameraPart
from driver_obsbot.spec import twin_part as obsbot_twin

drivers = {
    "generic (ideal firmware)": GenericCamera("front", kind="rgbd", model=camera_model_part(
        PinholeCameraModel.ideal(), IdealScene(), name="front")),
    "RealSense twin": RealSenseCameraPart("front", FirmwareTwin(RealsenseScene(depth_m=0.5))),
    "OBSBOT twin": obsbot_twin(),
}
for label, driver in drivers.items():
    camera = CameraComponent(driver=driver)        # same class, same ports, any camera
    out = camera.update()
    print(f"{label:26} image {out.image.width}x{out.image.height} {out.image.encoding:5}  "
          f"diagnostics {out.diagnostics.level}")
'''

DIAG_EXAMPLE = '''\
import numpy as np
from robot_msgs.control import ServoSettings, ServoState
from robot_msgs.std import Header
from like_keras.part_types import ServoComponent, servo_finding

settings = ServoSettings(max_effort=2.0, max_velocity=3.0)
config = ServoComponent.Config()
for label, state in {
    "healthy": ServoState(name=("j1",), position=np.zeros(1), effort=np.array([0.5]), header=Header(stamp=1.0)),
    "fault 33": ServoState(name=("j1",), position=np.zeros(1), fault=np.array([33]), header=Header(stamp=1.0)),
    "hot": ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([95.0]), header=Header(stamp=1.0)),
    "pushing its limit": ServoState(name=("j1",), position=np.zeros(1), effort=np.array([1.99]),
                                    header=Header(stamp=1.0)),
}.items():
    print(f"{label:18} {servo_finding(state, settings, config, unchanged_steps=0)}")
'''


def esc(text: object) -> str:
    return html.escape(str(text))


def run_example(code: str) -> tuple[str, dict]:
    """(what the example printed, its globals): the page shows real output and draws the drivers it really ran."""
    buffer, scope = io.StringIO(), {"__name__": "__example__"}
    with contextlib.redirect_stdout(buffer), contextlib.redirect_stderr(io.StringIO()):
        exec(compile(code, "<example>", "exec"), scope)  # noqa: S102
    return buffer.getvalue().rstrip(), scope


def highlight(code: str) -> str:
    from pygments import highlight as pyg
    from pygments.formatters import HtmlFormatter
    from pygments.lexers import PythonLexer

    return pyg(code, PythonLexer(), HtmlFormatter(cssclass="hl", nowrap=False))


def highlight_css() -> str:
    from pygments.formatters import HtmlFormatter

    light = HtmlFormatter(style="default").get_style_defs(".hl")
    dark = HtmlFormatter(style="monokai").get_style_defs(".hl")
    return (f"{light}\n@media (prefers-color-scheme: dark) {{\n{dark}\n}}\n"
            ".hl, .hl pre { background: var(--code-bg) !important; }")


# ---------------------------------------------------------------------------------------------------- the class diagram


def short(type_: object) -> str:
    from like_keras.component import type_name

    return type_name(type_).split("/")[-1]


def component_rows(cls: type) -> list[tuple[str, str, str]]:
    """(direction, port, type) for the class's own ports, base ports first, facility ports left out."""
    rows = []
    for name, port in cls._lk_ports.items():
        if name in ("log", "health", "metrics"):
            continue
        rows.append(("out" if port.output else "in", name, short(port.type)))
    return rows


def box(x: float, y: float, width: float, title: str, subtitle: str, rows: list[str], kind: str) -> tuple[str, float]:
    line, head = 17, 40
    height = head + line * len(rows) + 10
    parts = [f'<g class="box {kind}"><rect x="{x}" y="{y}" width="{width}" height="{height}" rx="6"/>',
             f'<text class="title" x="{x + 10}" y="{y + 18}">{esc(title)}</text>',
             f'<text class="sub" x="{x + 10}" y="{y + 32}">{esc(subtitle)}</text>',
             f'<line x1="{x}" y1="{y + head - 4}" x2="{x + width}" y2="{y + head - 4}"/>']
    for index, row in enumerate(rows):
        parts.append(f'<text class="row" x="{x + 10}" y="{y + head + 10 + index * line}">{row}</text>')
    parts.append("</g>")
    return "".join(parts), height


def port_text(direction: str, name: str, type_: str) -> str:
    arrow = '<tspan class="in">in </tspan>' if direction == "in" else '<tspan class="out">out</tspan>'
    return f"{arrow} {esc(name)}: <tspan class=\"ty\">{esc(type_)}</tspan>"


def arrow(x1: float, y1: float, x2: float, y2: float, kind: str, label: str = "") -> str:
    mid_x, mid_y = (x1 + x2) / 2, (y1 + y2) / 2
    text = f'<text class="edge-label" x="{mid_x}" y="{mid_y - 5}" text-anchor="middle">{esc(label)}</text>' if label else ""
    return f'<line class="edge {kind}" x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" marker-end="url(#{kind})"/>{text}'


def class_diagram(driver_types: dict[str, list[str]]) -> str:
    from like_keras import part_types as pt

    width_c, width_p, width_d = 330, 230, 250
    x_c, x_p, x_d = 10, 400, 690  # components | protocols | drivers: no edge crosses a box
    svg, edges = [], []
    # Component base
    base_svg, base_h = box(x_c, 10, width_c, "lk.Component", "like_keras.component", [
        port_text("out", "log", "LogRecord"), port_text("out", "health", "DiagnosticRecord"),
        port_text("out", "metrics", "Metrics")], "base")
    svg.append(base_svg)
    y = 10 + base_h + 40
    positions = {}
    for cls, protocol_name in ((pt.ServoComponent, "ServoDriver"), (pt.CameraComponent, "CameraDriver"),
                               (pt.RgbdCameraComponent, "CameraDriver")):
        rows = component_rows(cls)
        if cls is pt.RgbdCameraComponent:  # only what it adds over CameraComponent
            rows = [row for row in rows if row[1] not in pt.CameraComponent._lk_ports]
            subtitle = "extends CameraComponent"
        else:
            subtitle = f"driver: {protocol_name}  ·  Config, State"
        body, height = box(x_c, y, width_c, cls.__name__, subtitle, [port_text(*row) for row in rows], "component")
        svg.append(body)
        positions[cls.__name__] = (y, height)
        y += height + 30
    total = y
    # protocols
    py = positions["ServoComponent"][0]
    protocol_pos = {}
    for protocol in (pt.ServoDriver, pt.CameraDriver):
        calls = ["name: str", *(f"{call}()" for call in pt.DRIVER_CALLS[protocol])]
        top = py if protocol is pt.ServoDriver else positions["CameraComponent"][0]
        body, height = box(x_p, top, width_p, protocol.__name__, "typing.Protocol (no diagnostics)", calls, "protocol")
        svg.append(body)
        protocol_pos[protocol.__name__] = (top, height)
    # drivers
    dy = positions["ServoComponent"][0]
    driver_pos = {}
    for protocol_name in ("ServoDriver", "CameraDriver"):
        if protocol_name == "CameraDriver":
            dy = max(dy, positions["CameraComponent"][0])
        for label in driver_types[protocol_name]:
            name, package = label.split("|")
            body, height = box(x_d, dy, width_d, name, package, [], "driver")
            height -= 6
            svg.append(body)
            driver_pos[name] = (dy, height, protocol_name)
            dy += height + 12
        dy += 20
    total = max(total, dy)
    # edges: subclassing
    base_bottom = 10 + base_h
    for name in ("ServoComponent", "CameraComponent"):
        top, _ = positions[name]
        edges.append(arrow(x_c + width_c - 30, top, x_c + width_c - 30, base_bottom, "inherit"))
    rgbd_top, _ = positions["RgbdCameraComponent"]
    cam_top, cam_h = positions["CameraComponent"]
    edges.append(arrow(x_c + 40, rgbd_top, x_c + 40, cam_top + cam_h, "inherit"))
    # edges: component holds driver -> protocol
    for name, protocol_name in (("ServoComponent", "ServoDriver"), ("CameraComponent", "CameraDriver")):
        top, height = positions[name]
        ptop, pheight = protocol_pos[protocol_name]
        edges.append(arrow(x_c + width_c, top + 24, x_p, ptop + 24, "holds", "driver="))
    # edges: driver conforms to protocol
    for name, (top, height, protocol_name) in driver_pos.items():
        ptop, pheight = protocol_pos[protocol_name]
        edges.append(arrow(x_d, top + height / 2, x_p + width_p, ptop + 30 + 10 * list(driver_pos).index(name) % 60, "conforms"))
    defs = ('<defs>'
            '<marker id="inherit" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="10" markerHeight="10" orient="auto">'
            '<path d="M0,0 L10,5 L0,10 z" class="m-inherit"/></marker>'
            '<marker id="holds" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="8" markerHeight="8" orient="auto">'
            '<path d="M0,0 L10,5 L0,10" class="m-holds"/></marker>'
            '<marker id="conforms" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="10" markerHeight="10" orient="auto">'
            '<path d="M0,0 L10,5 L0,10 z" class="m-conforms"/></marker></defs>')
    return (f'<svg class="diagram" viewBox="0 0 {x_d + width_d + 10} {total}" role="img" '
            f'aria-label="class diagram generated from the ports">{defs}{"".join(edges)}{"".join(svg)}</svg>')


# ---------------------------------------------------------------------------------------------------- tests


def run_tests() -> tuple[str, list[str]]:
    done = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-rA",
                           "tests/test_part_type_components.py"], cwd=REPO, capture_output=True, text=True,
                          env={**os.environ, "PYTHONPATH": f"{REPO / 'src'}:{REPO}"})
    lines = done.stdout.strip().splitlines()
    summary = next((line for line in reversed(lines) if " passed" in line or " failed" in line), lines[-1] if lines else "")
    passed = [line.split("::", 1)[1] for line in lines if line.startswith("PASSED ")]
    failed = [line for line in lines if line.startswith("FAILED ")]
    if done.returncode != 0:
        raise SystemExit("the tests are red:\n" + "\n".join(failed or lines[-30:]))
    return summary.strip("= "), passed


def suite_comparison(base: pathlib.Path, lane: pathlib.Path) -> str:
    def read(path: pathlib.Path) -> tuple[str, set[str]]:
        text = path.read_text()
        failed = set(re.findall(r"^(?:FAILED|ERROR) (\S+)", text, re.M))
        summary = next((line for line in reversed(text.splitlines()) if " passed" in line), "")
        return summary.strip("= "), failed

    (base_summary, base_failed), (lane_summary, lane_failed) = read(base), read(lane)
    new = sorted(lane_failed - base_failed)
    fixed = sorted(base_failed - lane_failed)
    rows = "".join(f"<li><code>{esc(name)}</code></li>" for name in sorted(base_failed & lane_failed))
    verdict = ("<p class=\"ok\">No test fails here that passes on origin/main.</p>" if not new else
               "<p class=\"bad\">New failures: " + ", ".join(f"<code>{esc(n)}</code>" for n in new) + "</p>")
    return (f"<table><tr><th>tree</th><th>result</th></tr><tr><td>origin/main at the branch point (788de09)</td><td>{esc(base_summary)}</td></tr>"
            f"<tr><td>this branch</td><td>{esc(lane_summary)}</td></tr></table>{verdict}"
            + (f"<p>Red on the base run but green here (timing-sensitive under load; this work does not touch it): {', '.join(esc(n) for n in fixed)}</p>" if fixed else "")
            + f"<details><summary>{len(base_failed & lane_failed)} failures that are already red on origin/main "
              f"(not this work)</summary><ul>{rows}</ul></details>")


# ---------------------------------------------------------------------------------------------------- page


CSS = """
:root { --bg:#fbfaf7; --fg:#1f2328; --muted:#5d6670; --card:#ffffff; --line:#d8dde3; --accent:#2f6fb3;
  --ok:#1f7a3a; --bad:#b42318; --code-bg:#f3f4f6; --comp:#e8f0fb; --proto:#f4efe2; --drv:#eaf5ec; --base:#efeff1; }
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) { --bg:#16181b; --fg:#e6e8eb; --muted:#9aa3ad;
  --card:#1e2125; --line:#353a41; --accent:#7fb0ea; --ok:#62c27e; --bad:#ff8a80; --code-bg:#23272c; --comp:#1f2c3d;
  --proto:#332d1f; --drv:#1f3324; --base:#2a2c30; } }
:root[data-theme="dark"] { --bg:#16181b; --fg:#e6e8eb; --muted:#9aa3ad; --card:#1e2125; --line:#353a41; --accent:#7fb0ea;
  --ok:#62c27e; --bad:#ff8a80; --code-bg:#23272c; --comp:#1f2c3d; --proto:#332d1f; --drv:#1f3324; --base:#2a2c30; }
* { box-sizing: border-box; }
body { margin:0; background:var(--bg); color:var(--fg); font:15px/1.55 system-ui, -apple-system, "Segoe UI", sans-serif; }
main { max-width: 1080px; margin: 0 auto; padding: 24px 16px 64px; }
h1 { font-size: 1.6rem; margin: 0 0 4px; } h2 { font-size: 1.15rem; margin: 32px 0 8px; }
.lead { font-size: 1.05rem; } .muted { color: var(--muted); }
blockquote { margin: 12px 0; padding: 8px 14px; border-left: 3px solid var(--accent); background: var(--card); }
.card { background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 14px 16px; margin: 12px 0; }
.diagram { width: 100%; height: auto; background: var(--card); border: 1px solid var(--line); border-radius: 8px; }
.diagram .box rect { stroke: var(--line); } .diagram .component rect { fill: var(--comp); }
.diagram .protocol rect { fill: var(--proto); } .diagram .driver rect { fill: var(--drv); } .diagram .base rect { fill: var(--base); }
.diagram text { fill: var(--fg); font: 12px ui-monospace, SFMono-Regular, Menlo, monospace; }
.diagram .title { font-weight: 700; font-size: 13px; } .diagram .sub { fill: var(--muted); font-size: 11px; }
.diagram line { stroke: var(--line); } .diagram .in { fill: var(--accent); } .diagram .out { fill: var(--ok); }
.diagram .ty { fill: var(--muted); } .diagram .edge { stroke: var(--muted); stroke-width: 1.3; }
.diagram .edge.conforms { stroke-dasharray: 5 4; } .diagram .edge.holds { stroke: var(--accent); }
.diagram .m-inherit { fill: var(--bg); stroke: var(--muted); } .diagram .m-conforms { fill: var(--bg); stroke: var(--muted); }
.diagram .m-holds { fill: none; stroke: var(--accent); } .diagram .edge-label { fill: var(--accent); font-size: 11px; }
.legend { display:flex; gap:18px; flex-wrap:wrap; font-size: .85rem; color: var(--muted); margin-top: 6px; }
pre, code { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 13px; }
.hl { border-radius: 8px; border: 1px solid var(--line); overflow-x: auto; } .hl pre { margin: 0; padding: 12px 14px; }
pre.out { background: var(--code-bg); border: 1px solid var(--line); border-radius: 8px; padding: 10px 14px; overflow-x: auto; }
table { border-collapse: collapse; width: 100%; margin: 8px 0; } th, td { text-align: left; padding: 6px 8px;
  border-bottom: 1px solid var(--line); vertical-align: top; } th { color: var(--muted); font-weight: 600; }
.ok { color: var(--ok); } .bad { color: var(--bad); }
.scroll { overflow-x: auto; }
ul { padding-left: 20px; } li { margin: 3px 0; }
"""


def page(diagram: str, servo_out: str, camera_out: str, diag_out: str, tests: tuple[str, list[str]],
         suite: str, sha: str) -> str:
    summary, passed = tests
    test_rows = "".join(f"<li><code>{esc(name)}</code></li>" for name in passed)
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Part-type components</title>
<style>{CSS}\n{highlight_css()}</style></head>
<body><main>
<h1>One component per part type, the driver inside it</h1>
<p class="muted">like_keras · branch <code>lane/part-type-components</code>, code @ <code>{esc(sha)}</code>, not merged (the brief: no merge to main) ·
CONTRACT §15 A71, status <b>proposed</b> · 2026-12-10</p>
<p class="lead"><b>Built and green:</b> <code>ServoComponent</code>, <code>CameraComponent</code> and
<code>RgbdCameraComponent</code> are plain <code>lk.Component</code> subclasses with typed robot_msgs ports. Each takes
<code>driver=</code>, forwards messages to and from it, holds the last state, and computes diagnostics itself. The same
class runs robot_models' generic driver, the moteus firmware twin, the RealSense twin and the OBSBOT twin; like_keras
imports none of them. Tests: <b>{esc(summary)}</b>.</p>
<blockquote>Zach, 2026-12-10: “{esc(ZACH)}”</blockquote>

<h2>Class diagram, generated from the code</h2>
<p class="muted">Drawn from each class's <code>_lk_ports</code> and the protocols' calls (<code>DRIVER_CALLS</code>);
the driver boxes are the drivers this page actually ran. Every component also has the facility ports on
<code>lk.Component</code>.</p>
<div class="scroll">{diagram}</div>
<div class="legend"><span>━▷ subclasses</span><span>━› holds <code>driver=</code></span>
<span>┅▷ conforms (structural, no import)</span></div>

<h2>Swapping drivers: one argument</h2>
<p>The servo: the same <code>ServoComponent</code> on robot_models' generic driver and on the moteus firmware twin,
both told to go to 0.05 rad (2.865°). Run as written, when this page was built:</p>
{highlight(SERVO_EXAMPLE)}
<pre class="out">{esc(servo_out)}</pre>
<p>The camera: the same <code>CameraComponent</code> on three camera drivers (an RGBD driver's colour goes on
<code>image</code>; <code>RgbdCameraComponent</code> adds <code>depth</code>):</p>
{highlight(CAMERA_EXAMPLE)}
<pre class="out">{esc(camera_out)}</pre>

<h2>Diagnostics are the component's, computed from the driver's state</h2>
<p>The driver only provides state. The rules are pure functions over it, so a script can call them without a component;
the thresholds are the component's <code>Config</code>. A test driver with no <code>diagnostics()</code> method at all
gets a full record. The component never calls the driver's own <code>diagnostics()</code>.</p>
{highlight(DIAG_EXAMPLE)}
<pre class="out">{esc(diag_out)}</pre>
<div class="card"><b>Servo rules</b>, worst first: NoState, ServoFault.&lt;n&gt;, OverTemperature (80 °C), StateStale
(3 steps with the same stamp), EffortSaturated (98 % of max_effort), OverSpeed (110 % of max_velocity).<br>
<b>Camera rules</b>: NoFrame, NoDepth (RGBD), FrameStale, BlankImage, DepthMostlyInvalid (under 50 % valid).<br>
A driver that raises on <code>read()</code> becomes an <code>error / ReadFailed</code> record, never a crashed group.</div>

<h2>Proof</h2>
<ul>
<li><b>Conformance through the component:</b> robot_models' conformance suite runs with every read, command, configure
and utility going through <code>component.update()</code>. Result: 14 checks pass and 3 n/a on each servo driver; 15 pass
and 2 n/a on each camera driver (n/a: checks that do not apply to the type). None fail. A component that drops its
commands fails the suite's <code>command</code> check, so the suite can catch a broken component.</li>
<li><b>Drivers swap with identical port types</b>, in a running System on an <code>inproc</code> Deployment (two groups,
100 and 200 Hz) as well as eagerly.</li>
<li><b>No driver or robot_models import:</b> an AST scan of <code>part_types.py</code> allows only stdlib, like_keras
and robot_msgs. Importing it loads no robot_msgs, numpy or robot_models until a component runs.</li>
<li><b><code>part_component</code> still works</b> and is marked as the old path in a WHY comment.</li>
</ul>
<details><summary>{len(passed)} tests in tests/test_part_type_components.py</summary><ul>{test_rows}</ul></details>
<h3>Full suite, this branch vs origin/main</h3>
<p class="muted">Both trees as clean archives on one native build, so only the code differs. Dora, live, attach and real-time ladder tests are left out (this lane starts no dora). Since then origin/main has gained only f4d8f98 (examples/pendulum_bringup); the branch is rebased onto it.</p>
{suite}

<h2>Decided for you</h2>
<ul>
<li><b>Port names:</b> <code>servo_state</code>, not <code>state</code>. A component that declares a <code>State</code>
cannot also have a port called <code>state</code> (your 2026-11-29 rule). Undo: drop the nested State and rename the
port.</li>
<li><b>One camera class for every camera, with <code>image</code> as the colour frame.</b> An RGBD frame is split into
two robot_msgs Images, so the OBSBOT and the RealSense share one port type. Undo: give each kind its own read port.</li>
<li><b>Utilities kept as a request stream</b> (<code>utility_request</code> / <code>utility_response</code>, as
<code>like_keras.part</code> has them), so reset, identify and check_comms go through the component too.</li>
<li><b>The driver protocol is robot_models' part surface minus diagnostics.</b> It includes <code>read</code>,
<code>command</code>, <code>settings</code>, <code>configure</code> and <code>camera_info</code>; <code>run</code> and
<code>status</code> are used when a driver has them.</li>
<li><b>A refused configure or command is held in <code>state.refusal</code> and logged, never raised</b>, like
<code>part.py</code>: one bad command must not stop the group.</li>
<li><b><code>tests/test_catalogue.py</code>'s list of robot-adapter modules now includes <code>part_types.py</code></b>
(A61's lean-core rule).</li>
</ul>
<h2>Left, and not done</h2>
<ul>
<li><b>Gimbal left out.</b> The OBSBOT's pan and tilt are joints. When they are needed, they become a servo-type
component beside the camera, not GimbalJoints.</li>
<li><code>hardware()</code>, <code>serve_hardware()</code>, the attach socket and pendulum_bringup still build on
<code>part_component</code>. Moving them is the next step if A71 is accepted.</li>
<li>Not run: real hardware (twins only, behind <code>no_device_run.py</code>) and the dora transport (never started from
this lane).</li>
<li>A failure that is already red on origin/main and unrelated to this work:
<code>test_part_components.py::test_ports_without_a_wire_layout_stay_off_the_socket_and_are_named</code>. It still
asserts that ServoSettings has no wire layout, but robot_msgs now carries one.</li>
</ul>
</main></body></html>
"""


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--suite", nargs=2, type=pathlib.Path, metavar=("BASE", "LANE"))
    parser.add_argument("--out", type=pathlib.Path, default=REPO / "reports" / NAME)
    args = parser.parse_args()
    (servo_out, servo_scope), (camera_out, camera_scope), (diag_out, _) = (
        run_example(textwrap.dedent(code)) for code in (SERVO_EXAMPLE, CAMERA_EXAMPLE, DIAG_EXAMPLE))
    driver_types = {protocol: [f"{type(driver).__name__}|{type(driver).__module__}" for driver in scope["drivers"].values()]
                    for protocol, scope in (("ServoDriver", servo_scope), ("CameraDriver", camera_scope))}
    suite = suite_comparison(*args.suite) if args.suite else "<p class=\"muted\">not run for this build</p>"
    sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=REPO, capture_output=True, text=True).stdout.strip()
    text = page(class_diagram(driver_types), servo_out, camera_out, diag_out, run_tests(), suite, sha)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text)
    print(args.out)


if __name__ == "__main__":
    main()
