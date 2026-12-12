"""The Rerun backend's body: a running system drawn live. Imported only by `like_keras.data_recorder.Rerun.open`, so
`import like_keras` never loads rerun (the `rerun` extra; the lean-core gate, CONTRACT §2.1).

Entity paths are robot_bt rerun_view's (the offline BT + recording view), so the two compose in one viewer:

- `system/graph` - components and the ports between them as a GraphView: each port is a node on its writer -> reader
  edge that lights up while messages flow, labelled `<port> · <count> · <rate>/s`; a component is coloured by its
  last health record (slate ok, amber warn, red error).
- `system/rate/<port>` - messages/s; `system/messages` - the low-rate messages' text; `system/log` - every log record.
- `values/<field>/<column>/<port>` - each message's numbers (robot_msgs.viz.rerun's `/<field>/<column>/<name>`, under
  `values/`): `position_deg/j/bus.state` beside `position_deg/j/guard.safe` overlays measured and commanded.
- `images/<port>` - an Image message (fields `data` + `encoding`, robot_msgs.sensor.Image's) as a picture, a depth
  encoding (16UC1 mm, 32FC1 m) as a DepthImage; one row per new frame (an attach proxy hands its latest again each step).
- `components/<component>/` - each component's own records (A83): `health` (level, code, message as text),
  `health_level` (0 ok, 1 warn, 2 error), `log`, `metrics/<name>`, and `messages` (its low-rate ports' text), so a
  per-component view shows that component only. `values/<field>/<x|y|z>/<port>` also holds the numbers of a message
  nested one deep (an IMU's Vector3, a Quaternion).
- `scene/<component>` - a CameraInfo (`width`, `height`, `k`) as a Pinhole, and that component's depth again under it at
  `scene/<component>/depth`, so a Spatial3DView draws it as a point cloud (Rerun back-projects a DepthImage itself).

Views injected from outside (A84, `Rerun(views=...)`) come first in every blueprint this backend sends, active, with
its own layout a tab beside them: one blueprint stream, so nothing it re-sends can take the viewer back from them.

Two layouts: "system" (the graph first, then rates and up to three value plots) and "device" (one device's standard
view, RobotDx's Open in Rerun: its pictures side by side, its point cloud, one plot per field of its state, then the
logs, messages, rates and graph in tabs).

WHY stock views, not a custom panel (robot_bt rerun_view's reason): GraphView, TimeSeriesView and TextLogView already
draw this; a custom panel needs a custom Rust viewer build that every viewer must also run.
"""

from __future__ import annotations

import dataclasses
import math
import re

import rerun as rr
import rerun.blueprint as rrb

from like_keras.data_recorder import OUTSIDE, PortStats, SystemGraph, record_kind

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
COLOUR_MODELS = {"rgb8": "RGB", "bgr8": "BGR", "rgba8": "RGBA", "bgra8": "BGRA", "mono8": "L", "8UC1": "L", "8UC3": "RGB",
                 "mono16": "L"}
DEPTH_METER = {"16UC1": 1000.0, "32FC1": 1.0}  # ROS's depth conventions (robot_msgs.sensor.Image): mm, m
JPEG_QUALITY = 85  # WHY compress colour: a 1080p camera at 30/s is ~190 MB/s raw in the viewer's memory; JPEG ~2 MB/s
# WHY at most 10 pictures a second per port, depth as uint16 mm (measured 2026-12-11 on the real D405 through RobotDx's Open in
# Rerun): 848x480 float32 depth at 30/s wrote 429 MB in a minute and the gRPC server blocked the recorder's drain ("Sender has been
# blocked for over 5 seconds") while a viewer caught up. A live view needs to see the device, not keep every frame: the MCAP
# backend is the one that keeps everything.
IMAGE_HZ = 10.0
LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "CRITICAL"}
HEALTH_LEVEL = {"ok": 0.0, "unknown": 0.5, "warn": 1.0, "error": 2.0}
HEALTH_TEXT = {"ok": "INFO", "unknown": "INFO", "warn": "WARN", "error": "ERROR"}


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
                 active_s: float, **view: str | None) -> None:
        self.graph, self.degrees, self.active_s = graph, degrees, active_s
        self.views, self._parts, self._statics_sent, self._views_stale = view.get("views"), [], {}, False
        self._spoken: set[str] = set()  # topics that have had a first message (the views are redrawn then)
        self._statics: dict = {}
        # WHY **view: `layout` is this module's own function (the graph's positions), so the option is read by name
        self.layout, self.focus = view.get("layout") or "system", view.get("focus")
        self.image_period = 1.0 / float(view.get("image_hz") or IMAGE_HZ)
        self._image_at: dict[str, float] = {}
        self.images: list[str] = []  # entity names under images/, in arrival order
        self.state_fields: list[str] = []  # fields seen on a state port (the device layout's plots)
        self.clouds: set[str] = set()  # components whose depth is drawn under a Pinhole
        self._last_frame: dict[str, tuple] = {}
        self._pinholes: dict[str, tuple[int, int]] = {}  # component -> (height, width) its Pinhole was logged for
        self.stream = rr.RecordingStream(application_id, recording_id=recording_id)
        self._draw_views()  # before the first blueprint: it already holds them
        self.health: dict[str, str] = {}
        self.fields: list[str] = []
        self.url = self.grpc_url = None
        sinks = []
        if web_port is not None or grpc_port is not None:
            # WHY loopback: a robot's live feed is not public; forward the port to share it
            # WHY not newest_first: a viewer that connects late would replay the blueprints newest first, and the OLDEST
            # (sent before the first picture or field arrived) would end up active (seen 2026-12-11 on the real fdcanusb)
            server = rr.GrpcServerSink(bind_ip="127.0.0.1", port=grpc_port or 9876)
            sinks.append(server)
            self.grpc_url = server.uri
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
            self.stream.set_sinks(*sinks, default_blueprint=self._sent(self.blueprint()))
        elif not memory:
            self.stream.send_blueprint(self._sent(self.blueprint()))
        self._log_statics()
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

    def in_focus(self, topic: str) -> bool:
        """Every topic without a focus; with one, the topics of that part (`bus.can14.current_state`, or an attach
        proxy's flattened `can14__current_state`)."""
        if not self.focus:
            return True
        return any(seg == self.focus or seg.startswith(self.focus + "__") for seg in topic.split("."))

    def write(self, topic: str, value, t: float) -> None:
        if not self.in_focus(topic):
            return
        self._time(t)
        kind = _record_kind(value)
        if kind == "image":
            self._image(topic, value, t)
            return
        if kind == "camera_info":
            self._camera_info(topic, value)
            return
        if self.views is not None and topic not in self._spoken:
            self._spoken.add(topic)
            self._views_stale = True  # redrawn at the next frame, once (WHY not here: many ports speak at once)
        if kind == "health":
            where = getattr(value, "path", "") or topic.rpartition(".")[0]
            level, code = getattr(value, "level", "ok"), getattr(value, "code", "")
            self.health[where] = (level, code)
            own = self._own(where)
            message = getattr(value, "message", "")
            self.stream.log(f"{own}/health", rr.TextLog(f"{level} {code}" + (f": {message}" if message else ""),
                                                        level=HEALTH_TEXT.get(level, "INFO")))
            self.stream.log(f"{own}/health_level", rr.Scalars(HEALTH_LEVEL.get(level, 0.5)))
            return
        if kind == "log":
            level = LEVELS.get(getattr(value, "level", 20), "INFO")
            where = getattr(value, "path", "") or topic.rpartition(".")[0]
            self.stream.log("system/log", rr.TextLog(f"{self.graph.short(where)}: {value.message}", level=level))
            self.stream.log(f"{self._own(where)}/log", rr.TextLog(value.message, level=level))
            return
        if kind == "metrics":
            own = self._own(getattr(value, "path", "") or topic.rpartition(".")[0])
            for name, number in zip(value.names, value.values, strict=False):
                self.stream.log(f"{own}/metrics/{_part(name)}", rr.Scalars(float(number)))
            return
        self._values(topic, value)
        stats = self._stats.get(topic) if hasattr(self, "_stats") else None
        if stats is None or stats.rate < TEXT_RATE:
            text = _text(value)
            self.stream.log("system/messages", rr.TextLog(f"{self.graph.short(topic)}: {text}", level="DEBUG"))
            self.stream.log(f"{self._own(topic.rpartition('.')[0])}/messages",
                            rr.TextLog(f"{topic.rpartition('.')[2]}: {text}", level="DEBUG"))

    def _own(self, component: str) -> str:
        """A component's own entity path (A83): `components/<path without the system's name>`."""
        return f"components/{_part(self.graph.short(component))}"

    def _image(self, topic: str, value, t: float) -> None:
        import numpy as np

        data = np.asarray(value.data)
        if data.size == 0:
            return  # an idle camera's read: nothing to draw
        header = getattr(value, "header", None)
        key = (getattr(header, "stamp", None), data.shape, getattr(header, "seq", None))
        if key[0] is not None and self._last_frame.get(topic) == key:
            return  # the same frame handed again
        # WHY the run's clock t, not the wall: under lockstep the run's seconds are logical and a test is deterministic
        if t - self._image_at.get(topic, -1e18) < self.image_period - 1e-9:
            return  # more often than a live view needs (IMAGE_HZ)
        self._image_at[topic] = t
        self._last_frame[topic] = key
        name = _part(self.graph.short(topic))
        if name not in self.images:
            self.images.append(name)
            self._resend()
        encoding = str(value.encoding)
        if encoding in DEPTH_METER:
            if data.dtype != np.uint16:  # metres as float32: millimetres as uint16, half the bytes, the same picture
                data, encoding = np.clip(np.nan_to_num(data) * 1000.0, 0, 65535).astype(np.uint16), "16UC1"
            depth = rr.DepthImage(data, meter=DEPTH_METER[encoding], colormap="turbo")
            self.stream.log(f"images/{name}", depth)
            component = topic.rpartition(".")[0]
            if self._pinholes.get(component) == data.shape[:2]:
                self.stream.log(f"scene/{self._component(component)}/depth", depth)
            return
        model = COLOUR_MODELS.get(encoding)
        if model is None:  # a float colour difference (32FC3): shown as it is
            self.stream.log(f"images/{name}", rr.Image(data))
            return
        if model == "BGR":
            data, model = data[..., ::-1], "RGB"
        elif model == "BGRA":
            data, model = data[..., [2, 1, 0, 3]], "RGBA"
        image = rr.Image(np.ascontiguousarray(data), color_model=model)
        if data.dtype == np.uint8 and model in ("RGB", "L"):
            image = image.compress(jpeg_quality=JPEG_QUALITY)
        self.stream.log(f"images/{name}", image)

    def _component(self, component: str) -> str:
        return _part(self.graph.short(component))

    def _camera_info(self, topic: str, value) -> None:
        import numpy as np

        component = topic.rpartition(".")[0]
        k = np.asarray(value.k, dtype=float).reshape(3, 3)
        height, width = int(value.height), int(value.width)
        if self._pinholes.get(component) == (height, width) and component in self.clouds:
            return
        self._pinholes[component] = (height, width)
        self.stream.log(f"scene/{self._component(component)}", rr.Pinhole(image_from_camera=k, resolution=[width, height]),
                        static=True)
        if component not in self.clouds:
            self.clouds.add(component)
            self._resend()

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
            columns = _columns(raw, names) or _nested(raw)
            if not columns:
                continue
            field_name, scale = spec.name, 1.0
            if self.degrees and names and spec.name in ANGULAR:
                field_name, scale = f"{spec.name}_{ANGULAR[spec.name]}", 180.0 / math.pi
            is_state = topic.rpartition(".")[2].endswith("state")
            if field_name not in self.fields or (is_state and field_name not in self.state_fields):
                if field_name not in self.fields:
                    self.fields.append(field_name)
                    # WHY this order: the motion first (angles, then effort), then whatever else a message carries
                    self.fields.sort(key=_field_order)
                if is_state and field_name not in self.state_fields:
                    self.state_fields.append(field_name)
                    self.state_fields.sort(key=_field_order)
                self._resend()
            for column, number in columns:
                self.stream.log(f"values/{_part(field_name)}/{_part(column)}/{port}", rr.Scalars(number * scale))

    def frame(self, t: float, stats: dict[str, PortStats]) -> None:
        self._stats = stats
        if self._views_stale:  # a port spoke for the first time: its sample may add plots to the views
            self._draw_views()
            self._log_statics()
            self._resend()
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
        own = self.device_blueprint() if self.layout == "device" else self.system_blueprint()
        if not self._parts:
            return own
        # WHY one blueprint holding both (A84; robot_component_viz's report: a component view sent beside this
        # backend lost to its re-sent blueprint, and a late viewer replaying blueprints kept an older one): every
        # blueprint sent carries the injected views, first and active, and this backend's own view as a tab beside them
        mine = own.root_container
        mine.name = f"{self.graph.system} (like_keras, live)"
        return rrb.Blueprint(rrb.Tabs(*self._parts, mine, active_tab=0), rrb.TimePanel(state="collapsed"),
                             rrb.SelectionPanel(state="hidden"), rrb.BlueprintPanel(state="hidden"),
                             collapse_panels=False)

    def _sent(self, blueprint: rrb.Blueprint) -> rrb.Blueprint:
        self._last_sent = _shape(blueprint.root_container)
        return blueprint

    def _resend(self) -> None:
        """Send the blueprint again only when it changed. WHY (seen 2026-12-11 on the pendulum): each send makes it
        active, so the viewer jumps back to its first tab; a click on a component's Logs tab was undone by the
        views redrawn, identical, when a late port first spoke."""
        blueprint = self.blueprint()
        if _shape(blueprint.root_container) != getattr(self, "_last_sent", None):
            self.stream.send_blueprint(self._sent(blueprint))

    def tabs(self) -> list[str]:
        """The names of the injected views' top containers, in the order the viewer shows them (A87)."""
        return [str(getattr(part, "name", None) or "") for part in self._parts]

    def _draw_views(self) -> None:
        """Call the injected views (A84): their parts go into `blueprint()`; their statics are logged once each."""
        if self.views is None:
            return
        drawn = self.views(self.graph)
        parts, statics = drawn if isinstance(drawn, tuple) else (drawn, {})
        parts = parts if isinstance(parts, (list, tuple)) else [parts]
        self._parts = [part.root_container if isinstance(part, rrb.Blueprint) else part for part in parts]
        self._statics = dict(statics or {})
        self._views_stale = False

    def _log_statics(self) -> None:
        """The views' own entities (their notes), each logged once, again only when it changed."""
        for path, archetype in self._statics.items():
            key = repr(archetype)
            if self._statics_sent.get(path) != key:
                self.stream.log(path, archetype, static=True)
                self._statics_sent[path] = key

    def _graph_view(self) -> rrb.GraphView:
        still = dict(
            force_link=rrb.archetypes.ForceLink(enabled=False),
            force_many_body=rrb.archetypes.ForceManyBody(enabled=False),
            force_position=rrb.archetypes.ForcePosition(enabled=False),
            force_center=rrb.archetypes.ForceCenter(enabled=False),
            force_collision_radius=rrb.archetypes.ForceCollisionRadius(enabled=False),
        )
        return rrb.GraphView(origin="/system/graph", name=f"{self.graph.system} (like_keras boxes, live)", **still)

    def device_blueprint(self) -> rrb.Blueprint:
        """One device's standard view: pictures, point cloud, one plot per field of its state (every field when it
        has neither a state port nor pictures), then the logs, messages, rates and the graph in tabs. WHY every field and not three: a
        board's six (position, velocity, effort, temperature, voltage, fault) are what a person opens it to see."""
        rows, shares = [], []
        pictures = [rrb.Spatial2DView(origin=f"/images/{name}", name=_label(name)) for name in self.images]
        if self.clouds:
            pictures.append(rrb.Spatial3DView(origin="/scene", name="Point cloud"))
        if pictures:
            rows.append(rrb.Horizontal(*pictures))
            shares.append(3)
        # WHY no config plots beside pictures: a camera's state IS its pictures; its settings (exposure, gain) as plots
        # are noise in its standard view, while a device with neither a state port nor pictures shows what it has
        fields = self.state_fields or ([] if self.images else self.fields)
        if fields:
            rows.append(rrb.Grid(*[rrb.TimeSeriesView(origin=f"/values/{_part(f)}", name=_plot_name(f)) for f in fields]))
            shares.append(3 if not pictures else 2)
        rows.append(rrb.Tabs(rrb.TextLogView(origin="/system/log", name="Log"),
                             rrb.TextLogView(origin="/system/messages", name="Messages"),
                             rrb.TimeSeriesView(origin="/system/rate", name="Messages/s"),
                             self._graph_view()))
        shares.append(1)
        return rrb.Blueprint(
            rrb.Vertical(*rows, row_shares=shares),
            rrb.TimePanel(state="collapsed"),
            rrb.SelectionPanel(state="hidden"),
            rrb.BlueprintPanel(state="hidden"),
            collapse_panels=False,
        )

    def system_blueprint(self) -> rrb.Blueprint:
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


def _field_order(name: str) -> tuple[bool, bool]:
    return (not name.endswith(("_deg", "_deg_s", "_deg_s2")), name != "effort")


def _plot_name(field: str) -> str:
    return field.replace("_deg_s2", " (deg/s²)").replace("_deg_s", " (deg/s)").replace("_deg", " (deg)")


def _label(entity: str) -> str:
    """`owner.part.current_state` -> `current_state`, the port a picture comes from."""
    return entity.rpartition(".")[2] or entity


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


def _shape(item) -> tuple:
    """A blueprint part's structure (kind, name, origin, active tab, contents, depth first): equal shapes draw alike."""
    children = getattr(item, "contents", None)
    nested = tuple(_shape(child) for child in children) if children and not hasattr(item, "origin") else str(children)
    return (type(item).__name__, str(getattr(item, "name", "")), str(getattr(item, "origin", "")),
            str(getattr(item, "active_tab", "")), str(getattr(item, "grid_columns", "")), nested)


def _nested(raw) -> list[tuple[str, float]]:
    """(sub-field, number) of a message nested one deep whose fields are all numbers (Vector3, Quaternion), else none."""
    if not dataclasses.is_dataclass(raw) or isinstance(raw, type):
        return []
    found = []
    for spec in dataclasses.fields(raw):
        number = getattr(raw, spec.name)
        if isinstance(number, bool) or not isinstance(number, (int, float)):
            return []
        found.append((spec.name, float(number)))
    return found


def _text(value) -> str:
    text = repr(value)
    return text if len(text) <= 400 else text[:397] + "..."


_record_kind = record_kind  # WHY kept: moved to data_recorder (the Foxglove backend reads it too, A85)
