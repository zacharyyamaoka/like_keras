"""The Rerun backend's body: a running system drawn live. Imported only by `like_keras.data_recorder.Rerun.open`, so
`import like_keras` never loads rerun (the `rerun` extra; the lean-core gate, CONTRACT §2.1).

Entity paths are robot_bt rerun_view's (the offline BT + recording view), so the two compose in one viewer:

- `system/graph` - components and the ports between them as a GraphView: each port is a node on its writer -> reader
  edge that lights up while messages flow, labelled `<port> · <count> · <rate>/s`; a component is coloured by its
  last health record (slate ok, amber warn, red error).
- `system/rate/<port>` - messages/s; `system/messages` - the low-rate messages' text; `system/log` - every log record.
- `values/<field>/<column>/<port>` - each message's numbers (robot_msgs.viz.rerun's `/<field>/<column>/<name>`, under
  `values/`): `position_deg/j/bus.state` beside `position_deg/j/guard.safe` overlays measured and commanded.

WHY stock views, not a custom panel (robot_bt rerun_view's reason): GraphView, TimeSeriesView and TextLogView already
draw this; a custom panel needs a custom Rust viewer build that every viewer must also run.
"""

from __future__ import annotations

import dataclasses
import math
import re

import rerun as rr
import rerun.blueprint as rrb

from like_keras.data_recorder import OUTSIDE, PortStats, SystemGraph

# WHY these (robot_bt rerun_view's palette, the calm-UI rule): grey idle, amber lit while messages flow, red only for
# a real error
COMPONENT, OUTSIDE_COLOUR = (90, 110, 140, 255), (130, 130, 130, 255)
HEALTH = {"ok": COMPONENT, "warn": (230, 160, 40, 255), "error": (219, 68, 55, 255)}
PORT_IDLE, PORT_ACTIVE, PORT_BLIND = (110, 110, 110, 255), (255, 190, 40, 255), (70, 70, 70, 255)
GAP, ROW = 260.0, 110.0  # layout spacing, GraphView units
TEXT_RATE = 5.0  # a port slower than this has each message's text in system/messages
ANGULAR = {"position": "deg", "velocity": "deg_s", "acceleration": "deg_s2", "positions": "deg",
           "velocities": "deg_s", "accelerations": "deg_s2"}
SKIP_FIELDS = {"header", "seq", "name", "truth"}
LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "CRITICAL"}


def _part(name: object) -> str:
    """One entity-path segment (robot_msgs.viz.rerun's rule): Rerun paths split on '/'."""
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", str(name)) or "_"


def layout(graph: SystemGraph) -> dict[str, tuple[float, float]]:
    """Components in a column in thread order (outside last), so their horizontal labels never cross; each port level
    with the middle of its writer and readers, to the right when it runs down the column, to the left when it runs
    back up (a loop's return), each in a column of its own."""
    positions = {f"c:{c}": (0.0, i * ROW) for i, c in enumerate(graph.components)}
    taken: dict[int, int] = {}
    for topic, readers in graph.ports.items():
        source = positions.get(f"c:{graph.writer.get(topic, '')}", (0.0, 0.0))
        targets = [positions[f"c:{r}"] for r in readers if f"c:{r}" in positions] or [(0.0, source[1] + ROW / 2)]
        y = (source[1] + sum(t[1] for t in targets) / len(targets)) / 2
        side = -1 if all(t[1] < source[1] for t in targets) else 1
        taken[side] = taken.get(side, 0) + 1  # WHY a column each: two ports at nearly one height print over each other
        positions[f"p:{topic}"] = (side * GAP * (0.3 + 0.9 * taken[side]), y)
    return positions


class LiveView:
    def __init__(self, graph: SystemGraph, *, web_port: int | None, grpc_port: int | None, save: str | None,
                 spawn: bool, memory: bool, application_id: str, recording_id: str | None, degrees: bool,
                 active_s: float) -> None:
        self.graph, self.degrees, self.active_s = graph, degrees, active_s
        self.stream = rr.RecordingStream(application_id, recording_id=recording_id)
        self.health: dict[str, str] = {}
        self.fields: list[str] = []
        self.url = None
        sinks = []
        if web_port is not None or grpc_port is not None:
            # WHY loopback: a robot's live feed is not public; forward the port to share it
            server = rr.GrpcServerSink(bind_ip="127.0.0.1", port=grpc_port or 9876)
            sinks.append(server)
            if web_port is not None:
                rr.serve_web_viewer(web_port=web_port, open_browser=False, connect_to=server.uri)
                self.url = f"http://127.0.0.1:{web_port}/?url={server.uri}"
        if save:
            sinks.append(rr.FileSink(save))
        if memory:
            self.memory = self.stream.memory_recording()
        if spawn:
            self.stream.spawn(connect=False)
            sinks.append(rr.GrpcSink())
        if sinks:
            self.stream.set_sinks(*sinks, default_blueprint=self.blueprint())
        elif not memory:
            self.stream.send_blueprint(self.blueprint())
        self.positions = layout(graph)
        edges = []
        for topic, readers in graph.ports.items():
            edges.append((f"c:{graph.writer.get(topic, OUTSIDE)}", f"p:{topic}"))
            edges += [(f"p:{topic}", f"c:{reader}") for reader in readers]
        self.stream.log("system/graph", rr.GraphEdges(edges, graph_type="directed"), static=True)
        for topic in graph.ports:
            self.stream.log(self._rate_path(topic), rr.SeriesLines(names=[graph.short(topic)]), static=True)
        self.stream.log("system/messages", rr.TextLog(f"recording {graph.system}: {len(graph.components)} boxes, "
                                                      f"{len(graph.ports)} ports", level="INFO"))
        self.frame(0.0, {})

    def _rate_path(self, topic: str) -> str:
        return "system/rate/" + _part(self.graph.short(topic))

    def _time(self, t: float) -> None:
        if t > 1e9:
            self.stream.set_time("time", timestamp=t)
        else:
            self.stream.set_time("sim_time", duration=t)

    def write(self, topic: str, value, t: float) -> None:
        self._time(t)
        kind = _record_kind(value)
        if kind == "health":
            where = getattr(value, "path", "") or topic.rpartition(".")[0]
            self.health[where] = (getattr(value, "level", "ok"), getattr(value, "code", ""))
            return
        if kind == "log":
            level = LEVELS.get(getattr(value, "level", 20), "INFO")
            text = f"{self.graph.short(getattr(value, 'path', '') or topic.rpartition('.')[0])}: {value.message}"
            self.stream.log("system/log", rr.TextLog(text, level=level))
            return
        if kind == "metrics":
            return
        self._values(topic, value)
        stats = self._stats.get(topic) if hasattr(self, "_stats") else None
        if stats is None or stats.rate < TEXT_RATE:
            self.stream.log("system/messages", rr.TextLog(f"{self.graph.short(topic)}: {_text(value)}", level="DEBUG"))

    def _values(self, topic: str, value) -> None:
        if not dataclasses.is_dataclass(value):
            return
        names = getattr(value, "name", None)
        names = [str(n) for n in names] if isinstance(names, (tuple, list)) else None
        port = _part(self.graph.short(topic))
        for spec in dataclasses.fields(value):
            if spec.name in SKIP_FIELDS:
                continue
            raw = getattr(value, spec.name)
            columns = _columns(raw, names)
            if not columns:
                continue
            field_name, scale = spec.name, 1.0
            if self.degrees and names and spec.name in ANGULAR:
                field_name, scale = f"{spec.name}_{ANGULAR[spec.name]}", 180.0 / math.pi
            if field_name not in self.fields:
                self.fields.append(field_name)
                # WHY this order: the motion first (angles, then effort), then whatever else a message carries
                self.fields.sort(key=lambda f: (not f.endswith(("_deg", "_deg_s", "_deg_s2")), f != "effort"))
                self.stream.send_blueprint(self.blueprint())
            for column, number in columns:
                self.stream.log(f"values/{_part(field_name)}/{_part(column)}/{port}", rr.Scalars(number * scale))

    def frame(self, t: float, stats: dict[str, PortStats]) -> None:
        self._stats = stats
        self._time(t)
        ids, positions, colours, labels, radii = [], [], [], [], []
        for component in self.graph.components:
            ids.append(f"c:{component}")
            positions.append(self.positions[f"c:{component}"])
            if component == OUTSIDE:
                colours.append(OUTSIDE_COLOUR)
                labels.append("outside (attach clients)")
            else:
                level, code = self.health.get(component, ("ok", ""))
                colours.append(HEALTH.get(level, COMPONENT))
                rate = self.graph.threads.get(component, "")
                labels.append(f"{self.graph.short(component)} · {rate}" + ("" if level in ("ok", "unknown") else f" · {level} {code}"))
            radii.append(26.0)
        for topic in self.graph.ports:
            seen = stats.get(topic)
            name = topic.rpartition(".")[2]
            ids.append(f"p:{topic}")
            positions.append(self.positions[f"p:{topic}"])
            if topic not in self.graph.observed:  # nothing of it reaches this recorder (an attach client's write)
                colours.append(PORT_BLIND)
                labels.append(f"{name} · not seen from here")
                radii.append(8.0)
                continue
            active = seen is not None and t - seen.last_t <= self.active_s
            colours.append(PORT_ACTIVE if active else PORT_IDLE)
            count = 0 if seen is None else seen.count
            rate = 0.0 if seen is None else seen.rate
            labels.append(f"{name} · {count:,} · {rate:g}/s")
            radii.append(15.0 if active else 9.0)
            if seen is not None:
                self.stream.log(self._rate_path(topic), rr.Scalars(rate))
        self.stream.log("system/graph", rr.GraphNodes(ids, positions=positions, colors=colours, labels=labels,
                                                      radii=radii, show_labels=True))

    def blueprint(self) -> rrb.Blueprint:
        still = dict(
            force_link=rrb.archetypes.ForceLink(enabled=False),
            force_many_body=rrb.archetypes.ForceManyBody(enabled=False),
            force_position=rrb.archetypes.ForcePosition(enabled=False),
            force_center=rrb.archetypes.ForceCenter(enabled=False),
            force_collision_radius=rrb.archetypes.ForceCollisionRadius(enabled=False),
        )  # WHY no forces: the layout is computed (a row of boxes); a force sim would shuffle it as counts change
        graph = rrb.GraphView(origin="/system/graph", name=f"{self.graph.system} (like_keras boxes, live)", **still)
        plots = [rrb.TimeSeriesView(origin=f"/values/{_part(f)}", name=f.replace("_deg_s", " (deg/s)")
                                    .replace("_deg_s2", " (deg/s²)").replace("_deg", " (deg)")) for f in self.fields[:3]]
        side = rrb.Vertical(
            rrb.TimeSeriesView(origin="/system/rate", name="Messages/s"),
            *plots,
            rrb.Tabs(rrb.TextLogView(origin="/system/messages", name="Messages"),
                     rrb.TextLogView(origin="/system/log", name="Log")),
        )
        return rrb.Blueprint(
            rrb.Horizontal(rrb.Vertical(graph, row_shares=[1]), side, column_shares=[3, 2]),
            rrb.TimePanel(state="collapsed"),
            rrb.SelectionPanel(state="hidden"),
            rrb.BlueprintPanel(state="hidden"),
            collapse_panels=False,
        )

    def close(self) -> None:
        self.stream.flush()


def _columns(raw, names: list[str] | None) -> list[tuple[str, float]]:
    """(column, number) of one field: a number is one column `value`; a flat array of numbers one per joint name (or
    index); anything else (text, nested messages, 2-D arrays) none."""
    if isinstance(raw, bool):
        return [("value", float(raw))]
    if isinstance(raw, (int, float)):
        return [("value", float(raw))]
    shape = getattr(raw, "shape", None)
    if shape is None and isinstance(raw, (tuple, list)) and raw and all(isinstance(x, (int, float)) for x in raw):
        shape = (len(raw),)
    if shape is None or len(shape) != 1 or shape[0] > 16:
        return []
    try:
        numbers = [float(x) for x in raw]
    except (TypeError, ValueError):
        return []
    labels = names if names and len(names) == len(numbers) else [str(i) for i in range(len(numbers))]
    return list(zip(labels, numbers, strict=True))


def _text(value) -> str:
    text = repr(value)
    return text if len(text) <= 400 else text[:397] + "..."


def _record_kind(value) -> str:
    """"health", "log" or "metrics" for a health, log or metrics record by its fields, else "". WHY by fields, never
    by port name (CONTRACT §15 A75): a domain names those ports as it likes (robotics: `diagnostics`)."""
    fields = {field.name for field in dataclasses.fields(value)} if dataclasses.is_dataclass(value) else set()
    if {"level", "code", "mode", "path"} <= fields:
        return "health"
    if {"level", "message", "path", "tick"} <= fields:
        return "log"
    if {"names", "values", "path"} <= fields:
        return "metrics"
    return ""
