"""The data recorder: ONE sink component, wired from outside, with swappable backends behind it (the ROS bag design).

    from like_keras.data_recorder import DataRecorder, Foxglove, Mcap, Rerun

    deployment = lk.Deployment(cell, recorder=DataRecorder(Mcap("run.mcap"), Rerun(web_port=9096)))
    deployment.place(cell.arm, hz=100)
    deployment.start()                    # every Out of every box (log and health too) reaches both backends

Inline or attached, the same lines: a viewer process wraps `lk.attach(address)` in a System of its own and gives
ITS deployment the recorder; the graph drawn is then the running deployment's (fetched read-only from the attach
socket, the write lease never taken), and its exposed Outs are the ports that light up.

WHY one sink (Zach, 2026-12-04: "you should never call rr.log though directly we should always we using our own
datarecorder component basically... We don't want to depend on specfici tehcnologoy in our main code"): components,
systems and scripts emit on ports (`self.log`, health, metrics, their Outs) and never import a storage or viewer
technology. This module imports none either: MCAP is like_keras's own writer (like_keras.record), and Rerun is
imported only inside `like_keras.rerun_view`, when a `Rerun` backend opens (the `rerun` extra), and foxglove only inside
`like_keras.foxglove_view`, when a `Foxglove` backend opens (the `foxglove` extra).

A backend is any object with four calls, all made from the recorder's own drain thread (never from a box's step):

    open(graph: SystemGraph) -> None                     # the system's shape, before the first message
    write(topic: str, value, t: float) -> None           # every message, in arrival order (t: the run's clock, s)
    frame(t: float, stats: dict[str, PortStats]) -> None # `hz` times a second: counts, rates, the latest value
    close() -> None
    watched(topic: str) -> bool                          # optional: is anyone consuming this topic right now?

WHY `watched` (Zach, 2026-12-11: "if no one's consuming the data recorder stuff, then it should kind of be lazy and not
be doing computation"): a live backend that knows nobody reads a topic says so, and the recorder then skips its
conversion and send for that topic; PortStats (count, rate, latest) are still updated, so `lk top`-style counts stay
true. A backend without `watched` gets every message: Mcap (recording to disk is deliberate) and Rerun (see there).
"""

from __future__ import annotations

import collections
import dataclasses
import os
import threading
import time
from typing import Any

from like_keras.component import Component

OUTSIDE = "outside"  # the node for whatever writes an exposed In or reads an exposed Out: attach clients, scripts
ATTACH_IMPL = "like_keras:attach"


@dataclasses.dataclass
class PortStats:
    """What the recorder has seen on one port: how many messages, when the last one was sent, the rate over the last
    second (messages/s on the run's clock) and the latest value."""

    count: int = 0
    last_t: float = -1.0
    rate: float = 0.0
    latest: Any = None
    window: collections.deque = dataclasses.field(default_factory=collections.deque, repr=False)


@dataclasses.dataclass
class SystemGraph:
    """The shape a viewer draws, read from a datasheet (`deployment.describe()`): no technology in it.

    `ports` maps each port that carries messages (`<writer path>.<port>`, or `outside.<name>` for an exposed In) to
    the components that read it (`outside` for an exposed Out); `writer` names who writes it. `aliases` maps a topic
    the recorder receives to the port it stands for (an attach proxy's Out -> the running deployment's port)."""

    system: str
    components: list[str]
    threads: dict[str, str]  # component -> "100 Hz" / "on message", what its thread runs at
    ports: dict[str, list[str]]
    writer: dict[str, str]
    kinds: dict[str, type] = dataclasses.field(default_factory=dict)  # topic -> message type, as channels open
    aliases: dict[str, str] = dataclasses.field(default_factory=dict)
    observed: set[str] = dataclasses.field(default_factory=set)  # ports a message can reach the recorder on

    def short(self, name: str) -> str:
        """A path without the system's own name: `pendulum.bus.state` for `pendulum.pendulum.bus.state`."""
        return name.removeprefix(self.system + ".")

    @classmethod
    def from_sheet(cls, sheet: dict, fetch=None) -> SystemGraph:
        """The graph of a datasheet; an attach proxy in it is replaced by the deployment it reaches (`fetch(address)`
        returns that deployment's datasheet; default: ask its attach socket, read-only)."""
        graph = cls._of(sheet)
        for proxy, row in list(sheet.get("components", {}).items()):
            if row.get("impl") != ATTACH_IMPL:
                continue
            address = row.get("params", {}).get("address")
            try:
                remote = (fetch or _describe)(address)
            except (OSError, ValueError) as error:  # not up yet: draw the proxy as a box of its own
                graph.threads[proxy] = f"{graph.threads.get(proxy, '')} ({address}: {error})".strip()
                continue
            graph._splice(proxy, cls._of(remote), remote)
        return graph

    @classmethod
    def _of(cls, sheet: dict) -> SystemGraph:
        rows = sheet.get("components", {})
        order = [leaf for group in sheet.get("groups", []) for leaf in group.get("order", [])]
        components = [leaf for leaf in order if leaf in rows] + [leaf for leaf in rows if leaf not in order]
        threads = {}
        for group in sheet.get("groups", []):
            rate = f"{group['hz']:g} Hz" if group.get("hz") else "on message"
            for leaf in group.get("order", []):
                threads[leaf] = rate
        ports: dict[str, list[str]] = {}
        writer: dict[str, str] = {}
        for edge in sheet.get("edges", []):
            source, _, port = edge["src"].rpartition(".")
            if rows.get(source, {}).get("ports", {}).get(port, {}).get("monitor"):  # a monitor stream, not data flow
                continue
            reader = edge["dst"].rpartition(".")[0]
            readers = ports.setdefault(edge["src"], [])
            writer[edge["src"]] = source
            if reader not in readers:
                readers.append(reader)
        for leaf, row in rows.items():  # an Out nobody reads still carries messages (and is recorded)
            for name, spec in row.get("ports", {}).items():
                if spec.get("dir") == "out" and not spec.get("monitor"):
                    ports.setdefault(f"{leaf}.{name}", [])
                    writer.setdefault(f"{leaf}.{name}", leaf)
        for name, ref in sheet.get("exposed", {}).items():
            ref = ref.split(", ")[0]
            leaf, _, port = ref.rpartition(".")
            spec = rows.get(leaf, {}).get("ports", {}).get(port, {})
            if spec.get("dir") == "in":
                topic = f"{OUTSIDE}.{name}"
                ports.setdefault(topic, []).append(leaf)
                writer[topic] = OUTSIDE
            elif OUTSIDE not in ports.setdefault(ref, []):
                ports[ref].append(OUTSIDE)
                writer.setdefault(ref, leaf)
        if any(OUTSIDE in (readers + [writer[topic]]) for topic, readers in ports.items()):
            components.append(OUTSIDE)
            threads[OUTSIDE] = "attach"
        return cls(sheet.get("system", ""), components, threads, ports, writer)

    def _splice(self, proxy: str, remote: SystemGraph, sheet: dict) -> None:
        """Put the running deployment's boxes where its proxy was; the proxy's Outs alias the ports they mirror."""
        at = self.components.index(proxy)
        self.components[at : at + 1] = [c for c in remote.components if c not in self.components]
        self.threads.update(remote.threads)
        self.threads.pop(proxy, None)
        for topic in [t for t, w in self.writer.items() if w == proxy]:  # what the proxy writes: the remote's port
            name = topic.rpartition(".")[2]
            ref = sheet.get("exposed", {}).get(name, "").split(", ")[0]
            readers = self.ports.pop(topic)
            del self.writer[topic]
            if ref:
                self.aliases[topic] = ref
                remote.ports.setdefault(ref, [])
                remote.ports[ref] += [r for r in readers if r not in remote.ports[ref]]
        for readers in self.ports.values():  # what the proxy reads (an exposed In we write): the remote box that reads it
            if proxy in readers:
                readers[readers.index(proxy)] = OUTSIDE
        self.ports.update(remote.ports)
        self.writer.update(remote.writer)
        if OUTSIDE in remote.components and OUTSIDE not in self.components:
            self.components.append(OUTSIDE)
        self.system = remote.system if len(self.components) > 1 else self.system


def _describe(address: str) -> dict:
    """A running deployment's datasheet, read from its attach socket: HELLO, DESCRIBE, close (no SUB, no lease)."""
    from like_keras.attach import request  # WHY by name: `like_keras.attach` the attribute is the lk.attach function

    _, sheet, connection = request(address)
    connection.close()
    return sheet


class DataRecorder(Component):
    """The one sink: every Out of every box reaches each backend, in order, off the boxes' threads.

    Put it in a deployment's `recorder` slot; the deployment subscribes it to the run (no wiring, no place()), like a
    bag recorder started beside the robot. `hz` is how often the backends get a `frame` (counts, rates)."""

    _lk_sink = True  # the deployment subscribes it; it is never planned, placed or stepped

    @dataclasses.dataclass(frozen=True)
    class Params:
        backends: tuple = ()
        hz: float = 10.0

    def __init__(self, *backends: Any, hz: float = 10.0) -> None:
        super().__init__(backends=tuple(backends), hz=hz)
        self.graph: SystemGraph | None = None
        self.stats: dict[str, PortStats] = {}
        self._pending: collections.deque = collections.deque()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()

    def forward(self) -> None:  # never stepped (the deployment keeps it off every thread); here for the slot's kind
        return None

    # ---- called by the deployment and its backend (the Recorder protocol of like_keras.record: channel, flush, close)

    def _lk_open(self, sheet: dict) -> None:
        """Before the run's first message: the graph from the datasheet, each backend opened, the drain started."""
        self.close()
        self.graph, self.stats, self._pending = SystemGraph.from_sheet(sheet), {}, collections.deque()
        for backend in self.params.backends:
            backend.open(self.graph)
        self._stop.clear()
        self._thread = threading.Thread(target=self._drain_loop, name="lk-data-recorder", daemon=True)
        self._thread.start()

    def channel(self, topic: str, kind: type):
        """The sink a port's sends go to: a deque append, so a box's step never waits on a backend."""
        if self.graph is None:
            raise RuntimeError("DataRecorder: channel() before open; put it in a Deployment's recorder slot")
        topic = self.graph.aliases.get(topic, topic)
        self.graph.kinds[topic] = kind
        self.graph.observed.add(topic)
        pending = self._pending

        def sink(value: Any, sent: float) -> None:  # any group thread; never blocks
            pending.append((topic, value, sent))

        return sink

    def flush(self) -> None:
        self._drain()

    def close(self) -> None:
        thread, self._thread = self._thread, None
        if thread is None:
            return
        self._stop.set()
        thread.join(timeout=5)
        self._drain()
        for backend in self.params.backends:
            backend.close()

    # ---- the drain

    def _drain_loop(self) -> None:
        period = 1.0 / self.params.hz
        while not self._stop.wait(period):
            self._drain()

    def _drain(self) -> None:
        with self._lock:  # WHY: the run's 1 Hz flush and this thread may both drain
            pending, wrote = self._pending, False
            watchers = [(backend, getattr(backend, "watched", None)) for backend in self.params.backends]
            while pending:
                topic, value, sent = pending.popleft()
                stats = self.stats.setdefault(topic, PortStats())
                stats.count, stats.last_t, stats.latest = stats.count + 1, sent, value
                stats.window.append(sent)
                for backend, watched in watchers:
                    if watched is None or watched(topic):
                        backend.write(topic, value, sent)
                wrote = True
            if self.graph is None or not (wrote or self.stats):
                return
            # WHY rates up to the newest send, not to the wall clock: a send reaches the drain up to 1/hz later, so a
            # window ending at the wall clock undercounts (79/s for 100 Hz). WHY the frame at wall time in real time:
            # a port that went quiet must fade even when nothing else arrives; under lockstep the clock is logical.
            newest = max((s.last_t for s in self.stats.values()), default=0.0)
            now = time.time() if newest > 1e9 else newest
            for stats in self.stats.values():
                while stats.window and stats.window[0] <= newest - 1.0:
                    stats.window.popleft()
                stats.rate = float(len(stats.window))
            for backend in self.params.backends:
                backend.frame(now, self.stats)

    def _lk_params(self) -> dict[str, Any]:
        return {"backends": [type(backend).__name__ for backend in self.params.backends], "hz": self.params.hz}


class Mcap:
    """MCAP, like_keras's own writer (like_keras.record, CONTRACT §8): one channel per port, LKF messages."""

    def __init__(self, path: str | os.PathLike) -> None:
        self.path = os.fspath(path)
        self._recorder = None
        self._sinks: dict[str, Any] = {}

    def open(self, graph: SystemGraph) -> None:
        from like_keras.record import Recorder

        self._recorder, self._sinks, self._graph = Recorder(self.path), {}, graph

    def write(self, topic: str, value: Any, t: float) -> None:
        sink = self._sinks.get(topic)
        if sink is None:
            sink = self._sinks[topic] = self._recorder.channel(topic, self._graph.kinds.get(topic, type(value)))
        sink(value, t)

    def frame(self, t: float, stats: dict[str, PortStats]) -> None:
        self._recorder.flush()

    def close(self) -> None:
        if self._recorder is not None:
            self._recorder.close()


class Rerun:
    """Rerun, live (always watched: no `watched`, see below): the system graph (`system/graph`, each port a node that lights up while messages flow, labelled
    with its count and rate), `system/rate/<port>`, `system/messages` (the low-rate messages' text), `system/log`,
    and each message's numbers as time series under `values/<field>/<column>/<port>`. The entity paths are robot_bt's
    rerun_view's, so its offline BT view and this live one compose.

    `web_port`: serve the web viewer there (open http://127.0.0.1:<web_port>); `grpc_port`: the stream's gRPC server
    (another viewer connects with `rerun --connect rerun+http://127.0.0.1:<grpc_port>/proxy`); `save`: also write an
    .rrd; `spawn`: start the native viewer; `memory`: keep the stream in memory (tests). `degrees`: angles (fields
    `position`/`velocity`/`acceleration` of a message with joint names) shown in degrees. Needs the `rerun` extra.

    WHY no `watched` (2026-12-11, rerun-sdk 0.45): the SDK exposes no count of connected viewers, and its gRPC server
    buffers the stream so a viewer that connects later sees the history (`serve_grpc`: "late connecting viewers will
    get all the data"); `save` and `memory` want every message too. Skipping while nobody is connected would leave
    holes a late viewer then shows. For a lazy live view, use `Foxglove`.

    An Image message (fields `data` + `encoding`) is a picture at `images/<port>` (a depth encoding a DepthImage), and
    with a CameraInfo (`width`, `height`, `k`) its depth is also a point cloud under `scene/<component>`. `layout`:
    "system" (the graph first, the default) or "device" (one device's standard view: its pictures, its cloud, one plot
    per field of its state, the logs and the graph in tabs). `focus`: keep only the ports of the part of that name (a
    CAN bus deployment's `can14`), for one board's view of a whole bus. `image_hz`: at most this many pictures a second per
    port (a live view; the MCAP backend keeps every frame)."""

    def __init__(self, *, web_port: int | None = None, grpc_port: int | None = None, save: str | None = None,
                 spawn: bool = False, memory: bool = False, application_id: str = "like_keras",
                 recording_id: str | None = None, degrees: bool = True, active_s: float = 1.0,
                 layout: str = "system", focus: str | None = None, image_hz: float = 10.0) -> None:
        if layout not in ("system", "device"):
            raise ValueError(f"Rerun(layout={layout!r}): 'system' or 'device'")
        self.options = dict(web_port=web_port, grpc_port=grpc_port, save=save, spawn=spawn, memory=memory,
                            application_id=application_id, recording_id=recording_id, degrees=degrees,
                            active_s=active_s, layout=layout, focus=focus, image_hz=image_hz)
        self.view = None

    def open(self, graph: SystemGraph) -> None:
        from like_keras import rerun_view  # WHY here: rerun is imported only when a Rerun backend opens

        if self.view is not None:
            self.view.close()
        self.view = rerun_view.LiveView(graph, **self.options)

    def write(self, topic: str, value: Any, t: float) -> None:
        self.view.write(topic, value, t)

    def frame(self, t: float, stats: dict[str, PortStats]) -> None:
        self.view.frame(t, stats)

    def close(self) -> None:
        if self.view is not None:
            self.view.close()

    @property
    def url(self) -> str | None:
        """The web viewer's address once open (None without `web_port`)."""
        return None if self.view is None else self.view.url


class Foxglove:
    """Foxglove, live: a WebSocket server (foxglove-sdk) with one JSON channel per port, the message as its
    `codec.to_json` object (the schema name is the port's type, `control/ServoState`). Open `url` in the Foxglove app
    (Open connection -> Foxglove WebSocket), or click `app_url`.

    Lazy: `watched(topic)` is true only while a client subscribes to that port's channel, so a port nobody reads is
    never converted to JSON or sent (Zach, 2026-12-11: "if no one's consuming the data recorder stuff, then it should
    kind of be lazy and not be doing computation"). Every port is still advertised, so a client can pick any.

    `port=None`: a free one (read `port` / `url` once open); a port that is taken raises OSError naming it.
    `host`: 127.0.0.1 by default (WHY loopback: a robot's live feed is not public; forward the port to share it).
    Needs the `foxglove` extra."""

    def __init__(self, port: int | None = None, *, host: str = "127.0.0.1", name: str = "like_keras") -> None:
        self.options = {"port": port, "host": host, "name": name}
        self.server = None
        self._graph: SystemGraph | None = None

    def open(self, graph: SystemGraph | None) -> None:
        from like_keras import foxglove_view  # WHY here: foxglove is imported only when a Foxglove backend opens

        if self.server is not None:
            self.server.close()
        self.server, self._graph = foxglove_view.Server(**self.options), graph
        self._advertise()

    def _advertise(self) -> None:
        if self._graph is not None:
            for topic, kind in list(self._graph.kinds.items()):
                if topic not in self.server.channels:
                    self.server.advertise(topic, kind)

    def watched(self, topic: str) -> bool:
        if topic not in self.server.channels:  # a port's first message: advertise it, so a client can subscribe
            self.server.advertise(topic, self._graph.kinds.get(topic) if self._graph else None)
        return self.server.watched(topic)

    def _encode(self, topic: str, value: Any) -> bytes:
        from like_keras.foxglove_view import encode

        return encode(value)

    def write(self, topic: str, value: Any, t: float) -> None:
        if topic not in self.server.channels:  # written without `watched` (a caller of its own): advertise first
            self.watched(topic)
        self.server.send(topic, self._encode(topic, value), t)

    def frame(self, t: float, stats: dict[str, PortStats]) -> None:
        self._advertise()  # ports whose channel opened since: advertised before their first message

    def close(self) -> None:
        if self.server is not None:
            self.server.close()

    @property
    def port(self) -> int | None:
        return None if self.server is None else self.server.port

    @property
    def url(self) -> str | None:
        """ws://127.0.0.1:<port> once open."""
        return None if self.server is None else self.server.url

    @property
    def app_url(self) -> str | None:
        """The app.foxglove.dev link that opens `url` once open."""
        return None if self.server is None else self.server.app_url
