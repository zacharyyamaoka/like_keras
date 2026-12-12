"""The live component graph: the pendulum TWIN running inline, a planner swinging it every few seconds, and the data
recorder drawing the boxes and ports in Rerun, each port lighting up with its count and rate as messages fire.

    bash /home/bam/like_keras/examples/pendulum/live_graph.sh                 # then open the printed web address
    bash /home/bam/like_keras/examples/pendulum/live_graph.sh --live foxglove # then open the printed Foxglove link

`--live` picks the live backend(s) behind the one data recorder: `DataRecorder(Rerun(web_port=...))`,
`DataRecorder(Foxglove(port=...))`, or both. Foxglove is lazy: a port no Foxglove client subscribes to is never
converted or sent (Zach, 2026-12-11), so leaving it up costs about nothing while nobody watches.

`--rerun-views` / `--foxglove-layouts` hand the backends per-component views drawn by another package, named as
`module:callable` (A84), e.g. robot_component_viz's Overview / State / Config / Logs / Dx tabs:

    bash /home/bam/like_keras/examples/pendulum/live_graph.sh --live both \
        --rerun-views robot_component_viz.rerun:recorder_views --foxglove-layouts robot_component_viz.foxglove:recorder_layouts

WHY by name: like_keras never imports a view package (the dependency points the other way); the example resolves the
name only when asked, so it needs that package on the path only then. `--client-publish` lets a Foxglove client write
the exposed `command` (A86; off by default).

No hardware: the bus is `bind="twin"` (a damped pendulum behind a moteus-like PD). Nothing here imports rerun: the
recorder's Rerun backend does, behind the deployment's recorder slot (the data recorder rule, .claude/feedback.md).
The core's state and command stay exposed, so `examples.pendulum.viewer` can attach to it from another process too.
"""

from __future__ import annotations

import argparse
import dataclasses
import importlib
import json
import math
import signal

from robot_msgs.control import ServoState
from robot_msgs.trajectory import JointTrajectory

import like_keras as lk
from examples.pendulum import plans
from examples.pendulum.core import controller
from like_keras.data_recorder import DataRecorder, Foxglove, Mcap, Rerun

NAME = "pendulum_live"


class Swinger(lk.Component):
    """Every `every_s` seconds, a new plan from where the pendulum is: a swing, then a sine, in turn."""

    state = lk.In(ServoState)
    trajectory = lk.Out(JointTrajectory)

    @dataclasses.dataclass(frozen=True)
    class Params:
        every_s: float = 6.0
        deg: float = 25.0

    def activate(self):
        self._next, self._plans = 1.0, 0

    def forward(self, state):
        if state is None or self.now() < self._next:
            return None
        start, stamp, p = float(state.position[0]), self.now() + 0.1, self.params
        # WHY 2 s legs and a 0.4 Hz sine: both peak under the guard's 1 rad/s overspeed line (core.py)
        if self._plans % 2 == 0:
            plan = plans.swing(state.name[0], start, [math.radians(p.deg), -math.radians(p.deg), 0.0], 2.0, stamp)
        else:
            plan = plans.sine(state.name[0], start, math.radians(p.deg * 0.8), 0.4, 5.0, stamp)
        self._plans += 1
        self._next = stamp + float(plan.t[-1]) + 1.0
        self.log.info("plan %d: %s from %.1f deg, %.1f s", self._plans, "swing" if self._plans % 2 else "sine",
                      math.degrees(start), plan.t[-1])
        return plan


def system(every_s: float = 6.0) -> lk.System:
    s = lk.System(NAME)
    arm = s.add(controller("twin", 11), "pendulum")
    planner = s.add(Swinger(every_s=every_s), "planner", state=arm.state)
    s.wire(arm, trajectory=planner.trajectory)
    s.expose(arm.state, arm.command)
    return s


def deployment_for(s: lk.System, recorder: DataRecorder) -> lk.Deployment:
    deployment = lk.Deployment(s, recorder=recorder)
    deployment.place(s.pendulum, process="core", hz=100)
    deployment.place(s.planner, process="core", hz=20)  # its own thread: bus.state crosses threads to reach it
    return deployment


def named(spec: str):
    """`module:attribute` -> that attribute (None for an empty spec)."""
    if not spec:
        return None
    module, _, attribute = spec.partition(":")
    return getattr(importlib.import_module(module), attribute)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--web-port", type=int, default=9096)
    parser.add_argument("--grpc-port", type=int, default=9886)
    parser.add_argument("--every-s", type=float, default=6.0, help="seconds between the planner's plans")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0: until Ctrl-C)")
    parser.add_argument("--save", default="", help="also write the Rerun stream to this .rrd")
    parser.add_argument("--mcap", default="", help="also record every port to this .mcap (the same messages)")
    parser.add_argument("--live", choices=("rerun", "foxglove", "both"), default="rerun", help="the live backend(s)")
    parser.add_argument("--foxglove-port", type=int, default=8765, help="Foxglove WebSocket port (0: a free one)")
    parser.add_argument("--rerun-views", default="", help="module:callable drawing per-component Rerun views (A84)")
    parser.add_argument("--foxglove-layouts", default="", help="module:callable drawing per-component Foxglove layouts")
    parser.add_argument("--layouts-dir", default="", help="write the Foxglove layouts here (Layouts > Import from file)")
    parser.add_argument("--client-publish", action="store_true", help="Foxglove clients may write the exposed command")
    arguments = parser.parse_args(argv)
    backends = []
    rerun = foxglove = None
    if arguments.live in ("rerun", "both"):
        rerun = Rerun(web_port=arguments.web_port, grpc_port=arguments.grpc_port, save=arguments.save or None,
                      application_id="lk_pendulum_live", recording_id="pendulum-live-graph",
                      views=named(arguments.rerun_views))
        backends.append(rerun)
    if arguments.live in ("foxglove", "both"):
        foxglove = Foxglove(port=arguments.foxglove_port or None, client_publish=arguments.client_publish,
                            layouts=named(arguments.foxglove_layouts), layouts_dir=arguments.layouts_dir or None)
        backends.append(foxglove)
    backends += [Mcap(arguments.mcap)] if arguments.mcap else []
    s = system(arguments.every_s)
    deployment = deployment_for(s, DataRecorder(*backends))
    deployment.start()
    print(json.dumps({"ready": True, "web": rerun and rerun.url, "foxglove": foxglove and foxglove.url,
                      "foxglove_app": foxglove and foxglove.app_url, "attach": deployment.describe().get("attach"),
                      "rrd": arguments.save or None, "mcap": arguments.mcap or None,
                      "foxglove_layouts": foxglove and sorted(foxglove.layouts)}), flush=True)
    try:
        if arguments.seconds > 0:
            signal.sigtimedwait({signal.SIGTERM, signal.SIGINT}, arguments.seconds)
        else:
            signal.sigwait({signal.SIGTERM, signal.SIGINT})
    finally:
        deployment.stop()
    return 0


if __name__ == "__main__":
    signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM, signal.SIGINT})
    from examples.pendulum import live_graph  # noqa: PLW0406  WHY: components must name a module, never __main__

    raise SystemExit(live_graph.main())
