"""Build reports/a75-bare-component-2026-12-10.html: CONTRACT §15 A75 (the bare Component), what changed and the proof.

    python3 /home/bam/like_keras/docs/build_a75_report.py

Self-contained HTML (no network). The numbers are the runs recorded in RUNS below (device-free, Landlock wrapper).
"""

from __future__ import annotations

import html
import pathlib

OUT = pathlib.Path("/home/bam/like_keras/reports/a75-bare-component-2026-12-10.html")

COMPONENT_BEFORE = '''class Component:
    """A black box: typed `In`/`Out` class attributes, a `forward`, frozen `Params`. Every component also has the
    facility ports `log` (LogRecord), `health` (DiagnosticRecord) and `metrics` (Metrics), never declared."""

    log = Out("std/LogRecord")  # the class's port; on an instance `self.log` is the logger that feeds it
    health = Out("std/DiagnosticRecord")
    metrics = Out("std/Metrics")
    ...
    # the runtime filled them: inproc._health() / _metrics() once a second,
    # log.error -> ErrorLogged, an exception in forward -> Exception, self.health(level, code)'''

COMPONENT_AFTER = '''class Component:
    """... It has exactly the ports it declares: like_keras gives it none (CONTRACT §15 A75). What the runtime sees
    of it reaches it through three hooks that name no port, and it sends on its own ports with `send`."""

    def send(self, port, value): ...                 # on one of ITS outputs, from outside forward
    def runtime_report(self, report): ...           # ~1 Hz: RuntimeReport(path, now, mode, uptime_s, numbers,
                                                    #   stale_inputs, overruns, warning, logged_error, error)
    def log_record(self, record): ...               # every line self.log takes (a stdlib logging.LogRecord)
    def forward_raised(self, error): ...            # before the group stops (§5.7)

lk.Out(T, monitor=True)   # a stream lk top / the attach monitor channel / the dora gateway read: no reserved name'''

ROBOT_BEFORE = '''    set_config = In(object, optional=True, fresh=True)
    request = In("interaction/CommandRequest", optional=True, fresh=True)
    current_state = Out(object)
    current_config = Out(object)
    diagnostics = Out("std/DiagnosticRecord")
    status = Out(str)
    response = Out("interaction/UserResponse")
    # + lk.Component's log / health / metrics

    def _diagnose(self, finding, error):
        ...
        self.state.diagnostics = record
        self.health(level, code)          # lk's facility, set from diagnostics
        return record'''

ROBOT_AFTER = '''    set_config = In(object, optional=True, fresh=True)
    request = In("interaction/CommandRequest", optional=True, fresh=True)
    control = In(bool, optional=True, fresh=True)          # (the cell lane, landed beside A75)
    current_state = Out(object)
    current_config = Out(object)
    diagnostics = Out("std/DiagnosticRecord", monitor=True)  # its health ("dx"), rolled up
    status = Out(str)
    response = Out("interaction/UserResponse")
    log = Out("std/LogRecord", monitor=True)    # self.log stands for it in wiring
    metrics = Out("std/Metrics", monitor=True)

    def log_record(self, record):        # each line -> log; an error -> ErrorLogged at once
    def runtime_report(self, report):    # hold runtime_condition(report); send metrics; idle/dead -> diagnostics
    def forward_raised(self, error):     # Exception, for good, sent now
    def _rolled(self, record):           # worse wins, tie keeps the component's code, Exception always wins (A22)'''

SWEEP = [
    # repo, files, what, landed, pushed
    ("like_keras", "src (13), tests (19 + 2 new), kpi (8 + reporting.py), examples (17 + log_port.py), CONTRACT, README, "
     "pyproject, uv.lock, robot-sdk.toml", "the amendment; part.py / hardware_interface.py / _std.py deleted",
     "e0e1ba9 (tests first) … 4a8279b", "yes, origin/main"),
    ("robot_components", "robot.py, reporting.py (new), hardware.py + hardware_interface.py (moved), __init__.py, "
     "tests (3 moved + 1 new + 3 edited), README, PEP 0005, ws.toml, test.yml, robot-sdk.toml, pyproject, uv.lock",
     "RobotComponent's own log/metrics, diagnostics roll-up, the hardware tree", "8aa0b6d (tests first) … d0d32c2",
     "yes, origin/main"),
    ("sim2real", "hardware/remote.py, hardware/conformance.py, hwi/backends.py, hwi/checkouts.py, paths.py, "
     "tests/test_hardware_interface.py", "attached HardwareInterface from robot_components", "3a732a2",
     "local main only (main diverges from origin: peers' unpushed commits)"),
    ("robot_diagnostics", "examples/plot_05, plot_06", "no self.health; diagnostics is the health", "ab262db",
     "yes"),
    ("robotparts", "tools/part_component.py, tests/component/test_part_component.py",
     "part_component from robot_components.hardware", "1cba3516", "yes"),
    ("driver_computer", "tests/test_like_keras.py, pyproject.toml, uv.lock", "D3 test on robot_components.hardware",
     "b307e16", "yes"),
    ("joint_command_controller_agent", "tests/test_hwi_compat.py, tests/run_hwi_compat.sh",
     "attached_hardware_interface from robot_components", "dd9e98b", "yes"),
    ("hardware_interface_agent", "probes/pendulum_backends.py, probes/run.sh",
     "serve_hardware_interface from robot_components", "a9850c9", "yes"),
    ("robot_dashboards", "docs/proposals/robot-viewer-2026-11-29/capture_station.py", "import moved", "2b403b0",
     "yes"),
    ("robot_bt", "tests/test_record.py", "robot_msgs.std instead of like_keras._std", "0273bfa", "yes"),
    ("bam_dev_pkgs", "bam_robot_descriptions/hardware/pendulum_can11_{read_only,adapter_read_only,command}_check.py",
     "part_component from robot_components.hardware", "b9e67836d", "yes, origin/main"),
    ("driver_moteus, driver_realsense, driver_obsbot", "not edited (the jidoka session owns them)",
     "see 'What the three drivers must change'", "-", "-"),
]

RUNS = [
    ("like_keras tests/ (main checkout, f2d1faa+)", "724 passed, 4 failed, 72 skipped",
     "all 4 red at base 3249f11: 3 test_dora_first_class (bwrap cannot make user namespaces on this host), "
     "test_trajectory_names (the committed C++ views are stale at base). Every native test builds and passes here."),
    ("like_keras kpi/ -m 'not dora' (main checkout)", "204 passed, 3 failed, 91 skipped",
     "blackbox static rules and churn 'dora named' are red at base 3249f11 with the same text; "
     "test_clients_cannot_hurt_the_node failed at host load 54 and passes alone (rerun, load 56); worktree run: 205 "
     "passed, the base's 2 red. 91 skipped = dora / native / timing tiers, as at base"),
    ("like_keras A75 acceptance (tests/test_a75_bare_component.py)", "12 passed", "7 red before the build"),
    ("robot_components tests/", "140 passed, 1 failed",
     "test_ports_without_a_wire_layout_…: red at base in like_keras (ServoSettings now has a wire layout); moved as is"),
    ("robot_components A75 acceptance (tests/test_a75_robot_ports.py)", "11 passed", "red at collection before"),
    ("sim2real test_hardware_interface", "37 passed, 5 skipped", "base 38 passed, 4 skipped"),
    ("robotparts component gate", "7 passed", "base 7 passed"),
    ("driver_computer D3", "3 passed", ""),
    ("joint_command_controller_agent hwi compat", "12 passed", ""),
    ("robot_diagnostics examples 05, 06", "both run", "health printed from the diagnostics rollup"),
    ("robot_bt tests -m 'not dora'", "3210 passed, 0 failed", "base: 1 failed (robot_skills wiring tree)"),
    ("like_keras examples hw_parts + hw_backends", "17 passed, 11 failed", "identical 11 at base (robot_models env)"),
]


def code(text: str) -> str:
    return f"<pre><code>{html.escape(text)}</code></pre>"


def table(head: list[str], rows: list[tuple]) -> str:
    out = ['<div style="overflow-x:auto"><table><thead><tr>', *(f"<th>{html.escape(h)}</th>" for h in head), "</tr></thead><tbody>"]
    for row in rows:
        out.append("<tr>" + "".join(f"<td>{html.escape(str(cell))}</td>" for cell in row) + "</tr>")
    return "".join(out) + "</tbody></table></div>"


def build() -> str:
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>A75 bare Component</title>
<style>
:root {{ --bg:#fbfbf8; --fg:#1d1d1b; --muted:#666; --line:#ddd; --code:#f1f0ea; --ok:#1d7a3a; --warn:#9a6a00; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg:#17181a; --fg:#e8e6e0; --muted:#a0a0a0; --line:#333;
  --code:#22242a; --ok:#5ccf7d; --warn:#e0b050; }} }}
body {{ background:var(--bg); color:var(--fg); font:15px/1.5 system-ui, sans-serif; margin:0 auto; max-width:1100px;
  padding:24px 16px; }}
h1 {{ font-size:24px; margin:0 0 6px; }} h2 {{ font-size:18px; margin:28px 0 8px; border-bottom:1px solid var(--line); }}
.verdict {{ font-weight:600; }} .muted {{ color:var(--muted); }}
pre {{ background:var(--code); padding:12px; overflow-x:auto; border-radius:6px; font-size:12.5px; line-height:1.4; }}
.pair {{ display:grid; grid-template-columns:1fr 1fr; gap:12px; }} @media (max-width:800px) {{ .pair {{ grid-template-columns:1fr; }} }}
.pair > div {{ min-width:0; }} .pair h3 {{ font-size:14px; margin:4px 0; }}
table {{ border-collapse:collapse; width:100%; font-size:13px; }} th, td {{ border-bottom:1px solid var(--line);
  padding:6px 8px; text-align:left; vertical-align:top; }} th {{ font-weight:600; }}
li {{ margin:3px 0; }}
</style></head><body>
<h1>like_keras A75: the bare Component</h1>
<p class="verdict">lk.Component declares zero ports; the robotics domain declares its own on RobotComponent; the robot
adapter moved to robot_components. Landed on like_keras main (4a8279b) and robot_components main (d0d32c2), pushed;
eight caller repos migrated. The C++ ABI v1 still carries its own log/health/metrics streams (a later amendment).</p>
<p class="muted">Zach, 2026-12-10: “the base like keras Component shouldn't declare any ports by default … completely up
to the domain”; “maybe someone wants to call them something else for example in robotics domain we call health like
dx”; “yes go fully domain owned get rid of facilities”; “like keras should not depend on robot_msgs!!!”</p>

<h2>Component, before and after</h2>
<div class="pair"><div><h3>before (3249f11)</h3>{code(COMPONENT_BEFORE)}</div>
<div><h3>after (A75)</h3>{code(COMPONENT_AFTER)}</div></div>

<h2>RobotComponent, before and after</h2>
<div class="pair"><div><h3>before (robot_components 35152e4)</h3>{code(ROBOT_BEFORE)}</div>
<div><h3>after (d0d32c2)</h3>{code(ROBOT_AFTER)}</div></div>

<h2>What else moved in the core</h2>
<ul>
<li><b>No reserved names.</b> FACILITY_PORTS, _Health, the health/metrics builders in inproc, the System/Deployment
facility special cases and like_keras._std are gone. `self.log` stays: a stdlib logger with no port behind it.</li>
<li><b>Fan-in by name (A21).</b> A System's port it does not expose is that output of every leaf inside that has one:
<code>cell.diagnostics</code>, <code>batch_wire(".log", [cell])</code>. A Deployment's declared diagnostics/logs are
backed by the same-name port.</li>
<li><b>Monitor flag.</b> <code>Out(T, monitor=True)</code>; datasheet <code>"monitor": true</code> only when set, so
existing datasheets and hashes are unchanged. lk top, the attach monitor channel, the dora gateway, describe() and the
data recorder's graph read it; rerun_view tells records by their fields.</li>
<li><b>Monitor tail (step_values).</b> Monitor ports declared after the data outputs may be left out of what forward
returns (one data output: the bare value), so adding a log port never changes a forward's return.</li>
<li><b>No robot imports.</b> The AST gate covers all of src/like_keras with no exception; robot_msgs is reached
only through its <code>like_keras.catalogues</code> entry point (built-in adapter removed); the <code>robot</code>
extra is gone.</li>
<li><b>Reference domains.</b> kpi measures criterion 9 through <code>kpi/support/reporting.py</code> (the facilities'
exact rule rebuilt from the hooks; A22's combination test passes unchanged in its assertions); examples use
<code>examples/log_port.py</code>; material_flow reports on <code>flow/Note</code> and
<code>flow/StationStatus</code>.</li>
</ul>

<h2>Sweep: repo → files changed</h2>
{table(["repo", "files", "what", "landed", "pushed"], SWEEP)}

<h2>Tests (device-free)</h2>
{table(["suite", "result", "notes"], RUNS)}

<h2>What the three drivers must change (not edited here)</h2>
<ul>
<li><b>driver_moteus:</b> <code>from like_keras.part import …</code> / <code>from like_keras import part as lkp</code>
→ <code>robot_components.hardware</code> in examples/plot_03, plot_04 (and docs/gallery copies), tests/test_part_real_command.py,
test_part_real_backend.py, test_fdcanusb_part.py, test_d3_like_keras_arm.py; add <code>robot-components</code> (with
robot-diagnostics, robot-state-machine, robot-drivers path sources) to the dev group. bam_dev_pkgs' pendulum CAN 11
checks run in this venv and already import robot_components.hardware.</li>
<li><b>driver_realsense:</b> examples/plot_02 (+ docs copy) import; part.py docstring; pyproject dev
<code>like_keras[robot]</code> → <code>like_keras</code> + <code>robot-components</code> (the extra no longer exists).</li>
<li><b>driver_obsbot:</b> examples/plot_02 (+ docs copy) import; tests/test_d3_like_keras.py
<code>importorskip("like_keras.part")</code> → <code>robot_components.hardware</code>; part.py docstring; dev group.</li>
<li>Any of their components that called <code>self.health(…)</code> or wired <code>.health</code>/<code>.metrics</code>
now declare those ports (or use robot_components.reporting.Reports).</li>
</ul>

<h2>Decided for you (each undoable with git revert)</h2>
<ul>
<li>Hooks, not a base: <code>runtime_report</code>, <code>log_record</code>, <code>forward_raised</code> + <code>send</code>;
names chosen to avoid the <code>on_&lt;input&gt;</code> callback convention.</li>
<li><code>self.log</code> kept as a stdlib logger: logging is Python's, not a port; hundreds of call sites unchanged.</li>
<li><code>like_keras._std</code> deleted (no core port needs a std type).</li>
<li>RobotComponent's log port is named <code>log</code> (keeps recorded topics and <code>self.log</code> wiring), health
is <code>diagnostics</code>; metrics kept (lk top reads it).</li>
<li>A warning reaches RobotComponent's diagnostics through the 1 Hz report only; an error at once (the cell lane's
disabled-refusal warning must leave eager diagnostics ok).</li>
<li>Moved module named <code>robot_components.hardware</code> (part.py there already holds PartComponent); its generated
class renamed <code>ContractPart</code>.</li>
<li>ServedHardwareInterface declares diagnostics/log/metrics so a core still reports on lk.facilities.</li>
<li>robot_components re-exports eagerly again except the status machine (lazy), so the hardware tree imports without
python-statemachine and robot_sdk's box lint still resolves the classes.</li>
<li>kpi (the ruler) edited: its Python subjects declare one line of reporting ports; criterion 9's “zero user lines”
is now “one declaration line”.</li>
</ul>

<h2>Left over</h2>
<ul>
<li>dora suites not run here (bwrap cannot create user namespaces on this host, red at base too): the dora emit/gateway
monitor routing is untested end to end.</li>
<li>The C++ runtime still computes health/metrics rounds (NATIVE_STREAMS): moving them onto the hooks is an ABI change.</li>
<li>sim2real's A75 commit is on its local main only: that main carries peers' unpushed commits and diverges from origin.</li>
<li>robot_sdk check, robot_components: ws.toml and test.yml now pass; remaining lines come from the cell/dx lane
(layer-rule comms → robot_diagnostics, camera_finding declared but gone, diagnose_now undeclared).</li>
<li>robot_drivers has no GitHub remote, so robot_components' CI cannot install its dev group yet.</li>
</ul>
</body></html>
"""


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(build(), encoding="utf-8")
    print(OUT)
