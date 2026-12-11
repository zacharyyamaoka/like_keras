"""The plan as a dora 1.2.0 dataflow (CONTRACT §9.2): build/like_keras/<system>/{dataflow.yml, plan.json}.

Emission rules: nodes only, never operators; `path`, `args` and `env` at node level, never `custom:`;
`restart_policy: always` on every node; `queue_size` = the input's queue (1 for latest); ids are the dotted component
path and port; `deploy: {machine: <host>}` only when host= is set (dora 0.5 spelt it `_unstable_deploy`); `lk_hello` wired to every peer; a gateway node when the System exposes ports or records.

One node per process (its id is the process name) and the gateway. An output `<leaf path>.<port>` goes once to
each node that reads it; a node fans it out to its own readers. plan.json says, per node, what it builds, reads and
sends: the hosts never re-derive the graph. A native process also gets `<process>.host`, the same facts as plain
lines, so lk-dora-host needs no JSON parser.
"""

from __future__ import annotations

import json
import os
import pathlib
import sys
import time

from like_keras.component import NATIVE_STREAMS, message_type, path

GATEWAY = "lk_gateway"
HELLO = "lk_hello"
# WHY so deep under lockstep: a frame dora drops is a step the receiver never sees, and a sender with no inputs runs
# to `until` before its readers start. In real time a latest input keeps 1: the newest wins (CONTRACT §5.4).
LOCKSTEP_QUEUE = 1_000_000
RECORD_QUEUE = 1000  # the gateway's recorded inputs: a recording loses nothing
FACILITY_QUEUE = 64  # one record per component of a native box arrives per round


def directory_of(system: str) -> pathlib.Path:
    return pathlib.Path(os.getcwd()) / "build" / "like_keras" / system


def write(plan, until: float | None) -> tuple[pathlib.Path, dict]:
    """Write the dataflow, plan.json and the native processes' .host files; returns (directory, plan document)."""
    system = plan.datasheet["system"]
    if not plan.realtime and any(group.language == "native" and not group.hz for group in plan.groups):
        raise ValueError("dora lockstep steps a native group on its hz ticks: give the native group hz=...")
    natives = [group.process for group in plan.groups if group.language == "native"]
    for group in plan.groups:  # CONTRACT §15 A69: not built under dora 0.5 (lk-dora-host has no JSON-text wire)
        for leaf in group.leaves if group.language == "native" else ():
            jsons = [name for name, spec in type(leaf)._lk_description["ports"].items() if spec.get("json")]
            if jsons:
                raise ValueError(f"{path(leaf)}: JSON-text ports ({', '.join(jsons)}) run on inproc only; dora's native "
                                 "host carries no JSON-text wire yet (CONTRACT §15 A69): use transport='inproc'")
    if len(natives) != len(set(natives)):
        raise ValueError("under dora a process runs one native .so (lk-dora-host): give each its own process=")
    directory = directory_of(system)
    import shutil
    import uuid

    for folder in ("markers", "logs"):  # this run's markers and node logs only
        shutil.rmtree(directory / folder, ignore_errors=True)
        (directory / folder).mkdir(parents=True)
    from like_keras.backends import dora

    here = dora.local_machine()  # this machine's daemon, when it has a name: un-hosted nodes and the gateway go there
    document = relabel(plan_document(plan, until, directory, here), {})
    document["markers"] = str(directory / "markers" / uuid.uuid4().hex[:12])
    os.mkdir(document["markers"])
    if GATEWAY in {group.process for group in plan.groups}:
        raise ValueError(f"process {GATEWAY!r} is the dora backend's gateway node: name the process something else")
    plan_path = directory / "plan.json"
    plan_path.write_text(json.dumps(document, indent=1, default=str))
    for name, node in document["nodes"].items():
        if node["role"] == "native":
            host = native_host()
            if not os.access(host, os.X_OK):  # WHY here: dora only says "failed to prepare node <id>" (CI, 2026-11-23)
                raise FileNotFoundError(f"lk-dora-host is not built ({host}): run cpp/hosts/build_dora_cxx.sh")
            (directory / f"{name}.host").write_text(host_lines(document, name))
    nodes = list(entries(document, plan_path).values())
    # WHY JSON: it is YAML 1.2, so dora reads it, and json writes it exactly (no YAML library in like_keras)
    (directory / "dataflow.yml").write_text(json.dumps({"nodes": nodes}, indent=1) + "\n")
    return directory, document


def entries(document: dict, plan_path: pathlib.Path) -> dict[str, dict]:
    """Each node's dora YAML entry, by node id: the dataflow's nodes, and what a live change adds or replaces."""
    found = {}
    for name, node in document["nodes"].items():
        # WHY every out port declared (CONTRACT §15 A56): dora fixes a node's outputs when it spawns, so a reader added
        # live can read any port of a running process only if it was declared then. Only the ones read are sent.
        entry = {"id": node.get("id", name), "restart_policy": "always",
                 "outputs": [HELLO, *node.get("declared", node["outputs"])]}
        if node["role"] == "native":
            entry["path"], entry["args"] = native_host(), f"{plan_path} {name}"
        else:  # WHY /usr/bin/env: dora resolves `path` through symlinks, and the venv's python is one (no venv then)
            module = "gateway" if node["role"] == "gateway" else "host"
            entry["path"] = "/usr/bin/env"
            entry["args"] = f"{sys.executable} -m like_keras.backends.dora.{module} {plan_path}" + (
                "" if module == "gateway" else f" {name}"
            )
            entry["env"] = {"PYTHONPATH": os.pathsep.join(python_path())}
            if node.get("host"):  # WHY (A70): on another computer `~` is the launcher's, so mirrored files resolve
                entry["env"]["HOME"] = os.path.expanduser("~")
        if node.get("host") or document.get("here"):
            entry["deploy"] = {"machine": node.get("host") or document["here"]}
        # WHY backpressure under lockstep (dora 1.x): a frame dora drops is a step the receiver never sees, and a
        # sender with no inputs runs to `until` before its readers start. dora 1.x's direct Zenoh path drops at the
        # receiver's shared ingress channel before the input's queue applies (docs/yaml-spec.md, queue_policy), so
        # only `backpressure` (the daemon path, the sender held when the reader is full) delivers every frame.
        lossless = {} if document["realtime"] else {"queue_policy": "backpressure"}
        entry["inputs"] = {
            **{f"{HELLO}.{peer}": {"source": f"{peer}/{HELLO}", "queue_size": 16} for peer in node["peers"]},
            **{
                name: {"source": spec["source"],
                       "queue_size": spec["queue"] if document["realtime"] else LOCKSTEP_QUEUE, **lossless}
                for name, spec in node["inputs"].items()
            },
        }
        found[name] = entry
    return found


def relabel(document: dict, ids: dict[str, str]) -> dict:
    """Give each process of a fresh plan document its dora node id (`ids`, by process; else the process name) and
    key each input by what it reads: `<output>` from a node named as its process, else `<output>/<node id>`.
    WHY (backends/dora/live.py): a process replaced live runs as a new dora node beside the old one until the switch
    (make before break), and its readers read both for that moment, so an input's id names the node it comes from.
    `peers` become node ids too (lk_hello is wired by node id)."""
    def id_of(process: str) -> str:
        return ids.get(process, process)

    for name, node in document["nodes"].items():
        node["id"] = id_of(name)
        node["peers"] = sorted(id_of(peer) for peer in node["peers"])
        inputs = {}
        for spec in node["inputs"].values():
            writer, output = spec["source"].split("/", 1)
            key = output if id_of(writer) == writer else f"{output}/{id_of(writer)}"
            inputs[key] = {**spec, "source": f"{id_of(writer)}/{output}"}
        node["inputs"] = inputs
    return document


def plan_document(plan, until: float | None, directory: pathlib.Path, here: str | None = None) -> dict:
    from like_keras import codec
    from like_keras.backends import dora

    sheet, system = plan.datasheet, plan.datasheet["system"]
    process_of = {path(leaf): group.process for group in plan.groups for leaf in group.leaves}
    nodes: dict[str, dict] = {}
    for group in plan.groups:
        node = nodes.setdefault(
            group.process,
            # WHY None for `here`: host= naming this machine's own daemon is this machine (markers, the stop order)
            {
                "role": group.language,
                "host": None if group.host == here else group.host,
                "groups": [],
                "inputs": {},
                "outputs": {},
                "peers": set(),
            },
        )
        node["groups"].append(
            {"hz": group.hz, "cpus": group.cpus, "fifo": group.fifo, "order": [path(leaf) for leaf in group.order]}
        )
    gateway = bool(plan.graph.exposed_out or plan.graph.exposed_in or plan.recordings)
    if gateway:
        nodes[GATEWAY] = {"role": "gateway", "host": None, "groups": [], "inputs": {}, "outputs": {}, "peers": set()}

    def port_type(leaf: str, port: str) -> str:
        return sheet["components"][leaf]["ports"][port]["type"]

    def connect(leaf: str, port: str, reader: str, deliver=None, queue: int = 1) -> str:
        """Route leaf.port to node `reader` (once), delivering to (leaf, port) there; returns the output id."""
        output, writer = f"{leaf}.{port}", process_of[leaf]
        nodes[writer]["outputs"].setdefault(output, port_type(leaf, port))
        spec = nodes[reader]["inputs"].setdefault(
            output,
            {
                "source": f"{writer}/{output}",
                "type": port_type(leaf, port),
                "deliver": [],
                "queue": 1,
                # a native box names its inner components; the reader prefixes the box's own path (abi.h)
                "prefix": leaf if port in NATIVE_STREAMS and sheet["components"][leaf]["language"] == "native" else "",
            },
        )
        if sheet["components"][leaf]["ports"][port].get("monitor"):  # the gateway hands it to lk top (A75)
            spec["monitor"] = True
        spec["queue"] = max(spec["queue"], queue)
        if deliver is not None:
            spec["deliver"].append(deliver)
        nodes[writer]["peers"].add(reader)
        nodes[reader]["peers"].add(writer)
        return output

    edges = []
    for edge in plan.graph.edges:
        source, target = path(edge.src), path(edge.dst)
        edges.append([source, edge.src_port, target, edge.dst_port])
        if process_of[source] != process_of[target]:
            queue = type(edge.dst)._lk_ports[edge.dst_port].queue or 1
            connect(source, edge.src_port, process_of[target], [target, edge.dst_port], queue)
    exposed = {}
    for name, ref in plan.graph.exposed_out.items():
        exposed[name] = {
            "dir": "out",
            "source": connect(path(ref.owner), ref.name, GATEWAY),
            "type": port_type(path(ref.owner), ref.name),
        }
    for name, refs in plan.graph.exposed_in.items():
        output = f"{system}.{name}"
        nodes[GATEWAY]["outputs"][output] = port_type(path(refs[0].owner), refs[0].name)
        exposed[name] = {"dir": "in", "source": output, "type": nodes[GATEWAY]["outputs"][output]}
        for ref in refs:
            reader, leaf = process_of[path(ref.owner)], path(ref.owner)
            spec = nodes[reader]["inputs"].setdefault(
                output,
                {
                    "source": f"{GATEWAY}/{output}",
                    "type": exposed[name]["type"],
                    "deliver": [],
                    "queue": 1,
                    "prefix": "",
                },
            )
            spec["deliver"].append([leaf, ref.name])
            spec["queue"] = max(spec["queue"], type(ref.owner)._lk_ports[ref.name].queue or 1)
            nodes[reader]["peers"].add(GATEWAY)
            nodes[GATEWAY]["peers"].add(reader)
    if gateway:  # lk top reads every component's monitor streams (CONTRACT §9.3; Out(monitor=True) since §15 A75)
        for leaf, component in sheet["components"].items():
            for port, spec in component["ports"].items():
                if spec.get("monitor"):
                    connect(leaf, port, GATEWAY, queue=FACILITY_QUEUE)
    recordings = []
    for file, channels in plan.recordings:
        rows = [
            {
                "input": connect(path(leaf), port, GATEWAY, queue=RECORD_QUEUE),
                "topic": topic,
                "type": port_type(path(leaf), port),
            }
            for leaf, port, topic in channels
        ]
        os.makedirs(os.path.dirname(os.path.abspath(file)), exist_ok=True)  # the gateway writes it, elsewhere
        recordings.append({"file": os.path.abspath(file), "channels": rows})
    for node in nodes.values():
        node["peers"] = sorted(node["peers"])
        ours = [leaf for group in node["groups"] for leaf in group["order"]]
        node["declared"] = sorted({*node["outputs"], *(f"{leaf}.{port}" for leaf in ours
                                                      for port, spec in sheet["components"][leaf]["ports"].items()
                                                      if spec["dir"] == "out")})
    types = {kind for node in nodes.values() for kind in node["outputs"].values()}
    types |= {spec["type"] for node in nodes.values() for spec in node["inputs"].values()}
    components = {}
    for leaf, entry in sheet["components"].items():
        impl = entry["impl"] if entry["language"] == "python" else os.path.abspath(entry["impl"])
        components[leaf] = {
            "impl": impl,
            "language": entry["language"],
            "params": entry["params"],
            "process": process_of[leaf],
        }
    return {
        "system": system,
        "directory": str(directory),
        "here": here,
        "realtime": plan.realtime,
        "until": until,
        "versions": {"like_keras": sheet["like_keras"], "abi": sheet["abi"], "dora": dora.VERSION},
        "started": time.time(),
        "nodes": nodes,
        "components": components,
        "edges": edges,
        "exposed": exposed,
        "recordings": recordings,
        "schemas": {kind: schema_line(message_type(kind), codec) for kind in sorted(types)},
        "types": {kind: declared_in(kind) for kind in sorted(types)},
        "datasheet": sheet,
    }


def declared_in(kind: str) -> str:
    """`module:qualname` of the class behind a registry name: what a node imports before it looks the name up.
    WHY (CONTRACT §15 A61): a catalogue registered at import (`flow = register(Catalogue(...))` beside its types)
    exists in a process only once that module is imported there; a node asks for its port types first."""
    cls = message_type(kind)
    if cls.__module__ == "__main__":
        raise ValueError(f"{kind} is declared in __main__ ({cls.__qualname__}), which names nothing in another "
                         "process. Fix: move the message types into a module and import them from there")
    return f"{cls.__module__}:{cls.__qualname__}"


def schema_line(cls, codec) -> str:
    """A type's Arrow tree as `name:format:nullable:children;` depth first (lk-dora-host builds ArrowSchemas)."""
    parts = []

    def walk(node) -> None:
        parts.append(f"{node.name}:{node.format}:{int(node.nullable)}:{len(node.children)};")
        for child in node.children:
            walk(child)

    walk(codec.Node("", "+s", children=codec.schema(cls), message=cls))
    return "".join(parts)


def host_lines(document: dict, process: str) -> str:
    """The facts lk-dora-host needs, one per line: `key value...` (plan.json stays the source of truth)."""
    node = document["nodes"][process]
    (group,) = node["groups"]
    (leaf,) = group["order"]
    component, sheet = document["components"][leaf], document["datasheet"]["components"][leaf]
    ins = [name for name, port in sheet["ports"].items() if port["dir"] == "in"]
    outs = [name for name, port in sheet["ports"].items() if port["dir"] == "out" and name not in NATIVE_STREAMS]
    lines = [
        f"so {component['impl']}",
        f"path {leaf}",
        (
            f"place {group['hz'] or 0} {group['fifo'] or 0} {0 if document['realtime'] else 1} "
            f"{','.join(map(str, group['cpus'] or [])) or '-'}"
        ),
        f"until {document['until'] if document['until'] is not None else '-'}",
        f"versions {document['versions']['like_keras']} {document['versions']['dora']}",
        f"markers {document['markers']}",
        f"log {document['directory']}/logs/{process}.log",
        f"params {json.dumps(component['params'])}",
    ]
    lines += [f"peer {peer}" for peer in node["peers"]]
    for output, kind in node["outputs"].items():
        port = output[len(leaf) + 1 :]
        index = (outs + list(NATIVE_STREAMS)).index(port)
        lines.append(f"out {index} {output} {sheet['ports'][port]['hash']} {document['schemas'][kind]}")
    for name, spec in node["inputs"].items():
        for target, port in spec["deliver"]:
            if len(spec["deliver"]) > 1:
                raise ValueError(f"{name} feeds {len(spec['deliver'])} inputs of the native box {leaf}: wire one")
            port_sheet = sheet["ports"][port]
            lines.append(
                f"in {ins.index(port)} {name} {spec['source'].split('/')[0]} {port_sheet['hash']} "
                f"{port_sheet['queue'] or 0} {document['schemas'][spec['type']]}"
            )
    return "\n".join(lines) + "\n"


def native_host() -> str:
    """lk-dora-host: on PATH, else where cpp/hosts/build_dora_cxx.sh builds it."""
    import shutil

    found = shutil.which("lk-dora-host")
    return found or str(pathlib.Path(__file__).resolve().parents[4] / "build" / "hosts" / "lk-dora-host")


def python_path() -> list[str]:
    """The launcher's import path minus the interpreter's own: a node rebuilds components from the same modules."""
    own = {os.path.realpath(prefix) for prefix in (sys.prefix, sys.base_prefix)}
    entries = [os.path.abspath(entry or os.getcwd()) for entry in sys.path]
    return list(
        dict.fromkeys(
            entry
            for entry in entries
            if os.path.isdir(entry) and not any(os.path.realpath(entry).startswith(prefix) for prefix in own)
        )
    )


def stop_order(document: dict) -> list[list[str]]:
    """The waves a real-time stop signals before `dora stop`: every local node, native or Python, whose outputs
    another component's node reads, upstream first; in a cycle its native nodes first (A30), then the rest. Nodes
    only the gateway reads (readers, sinks) and the gateway itself are left to dora's Stop."""
    nodes = document["nodes"]
    process_of = {node.get("id", name): name for name, node in nodes.items()}  # dora node id -> process
    local = {name for name, node in nodes.items() if node["role"] != "gateway" and not node["host"]}
    feeds: dict[str, set[str]] = {name: set() for name in nodes}  # node -> the local nodes it reads
    for reader, node in nodes.items():
        sources = {process_of.get(spec["source"].split("/")[0]) for spec in node["inputs"].values()}
        feeds[reader] |= sources & local - {reader}
    left = {name for name in local if any(name in feeds[reader] for reader in nodes if reader != GATEWAY)}
    waves = []
    while left:
        wave = (
            {name for name in left if not feeds[name] & left}
            or {name for name in left if nodes[name]["role"] == "native"}
            or set(left)
        )
        waves.append(sorted(wave))
        left -= wave
    return waves


def stop_in_order(document: dict, timeout_s: float) -> None:
    """Real time, before `dora stop`: SIGTERM each wave of stop_order (its pid in markers/started.<node>) and wait
    until it has deactivated its components and sent its last records (markers/drained.<node>), then the next wave.
    WHY (CONTRACT §15 A28, A30, A37): `dora stop` stops every node at once, so the gateway and the readers were gone
    before a node's final drain reached them: no hand-back line in the recording, health left `operational`. What
    a wave sent before `dora stop` reaches every node dora stops after it, in order. A signalled node then waits for
    dora's Stop, so it is never restarted."""
    import signal

    markers, deadline = pathlib.Path(document["markers"]), time.monotonic() + timeout_s
    plan = str(pathlib.Path(document["directory"]) / "plan.json")
    for wave in stop_order(document):
        signalled = []
        for name in wave:
            try:
                pid = int((markers / f"started.{name}").read_text())
                argv = pathlib.Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
                if argv[-3:-1] == [plan.encode(), name.encode()]:  # a pid is reused once its process is gone
                    os.kill(pid, signal.SIGTERM)
                    signalled.append(name)
            except (OSError, ValueError, IndexError):  # it never started, or it has exited: `dora stop` covers it
                continue
        # WHY only those signalled: a node that never started (one holding a refusal, A34) waits for `dora stop`
        left = max(0.0, deadline - time.monotonic())
        wait_markers(document["markers"], "drained|exit", signalled, left, quiet=True, failures_raise=False)


def refusal(markers: pathlib.Path, node: str) -> str:
    """What a node said when it refused (its failed marker, else its activate's refused marker), or ''."""
    for kind in ("failed", "refused"):
        if (markers / f"{kind}.{node}").exists():
            return (markers / f"{kind}.{node}").read_text() or f"{node}: refused"
    return ""


def wait_markers(
    markers: str, kind: str, nodes: list[str], timeout_s: float, quiet: bool = False, failures_raise: bool = True
) -> None:
    """Wait for markers/<kind>.<node> of every node (`kind` may be "started|refused"); raise naming the missing
    ones (unless quiet), or a node's refusal: marked failed, or refused in activate (final, CONTRACT §15 A34)."""
    kinds, deadline, markers = kind.split("|"), time.monotonic() + timeout_s, pathlib.Path(markers)
    directory = markers.parents[1]
    while True:
        missing = [node for node in nodes if not any((markers / f"{one}.{node}").exists() for one in kinds)]
        failures = [text for node in nodes if (text := refusal(markers, node))]
        if failures and failures_raise:
            raise RuntimeError("a dora node refused:\n" + "\n".join(failures))
        if not missing or time.monotonic() > deadline:
            break
        time.sleep(0.05)
    if missing and not quiet:
        said = "".join(f"\n--- {node}\n{node_output(directory, node)}" for node in missing)
        raise TimeoutError(
            f"dora nodes {missing} did not reach {kind} within {timeout_s:.0f} s. Their output is under {directory} "
            f"(logs/<node>.log, out/<dataflow>/log_<node>.txt):{said}"
        )


def node_output(directory: pathlib.Path, node: str, lines: int = 12) -> str:
    """The last lines a node wrote: its own log (host.log_to), else what dora captured of it, else why there is none."""
    captured = sorted(directory.glob(f"out/*/log_{node}.txt"), key=lambda file: file.stat().st_mtime)
    for file in (directory / "logs" / f"{node}.log", *reversed(captured)):
        try:
            tail = file.read_text(errors="replace").splitlines()[-lines:]
        except OSError:
            continue
        if tail:
            return "\n".join(f"    {line}" for line in tail)
    return "    (it wrote nothing: the process never ran, or it died before its first line)"


def write_slice(plan, computer: str | None, until: float | None = None) -> pathlib.Path:
    """One computer's processes as a dataflow of their own (CONTRACT §15 A70, `Deployment.slice`): the nodes placed on
    `computer` (None: the un-placed ones, this computer's), their inputs from each other, and no `deploy:` key, so
    `dora run dataflow.yml` (no coordinator) or any coordinator with one daemon starts it alone. An input whose writer
    is on another computer is left out (a latest input then reads None, a queue input never fills); the gateway is
    left out too. WHY (prior art, 2026-12-04: filter, don't fork): one description, a per-computer slice derived from
    it, so any one computer can launch alone. Returns the slice's dataflow.yml."""
    import uuid

    system = plan.datasheet["system"]
    directory = directory_of(system) / f"slice-{computer or 'here'}"
    for folder in ("markers", "logs"):
        (directory / folder).mkdir(parents=True, exist_ok=True)
    document = relabel(plan_document(plan, until, directory, None), {})
    kept = {name: node for name, node in document["nodes"].items()
            if node["role"] != "gateway" and node.get("host") == computer}
    if not kept:
        placed = sorted({node.get("host") or "this computer" for node in document["nodes"].values()
                         if node["role"] != "gateway"})
        raise ValueError(f"{system}: nothing is placed on computer {computer!r}; its processes are on "
                         f"{', '.join(placed)}. Fix: slice one of those")
    for node in kept.values():
        node["host"] = None
        node["peers"] = sorted(set(node["peers"]) & set(kept))
        node["inputs"] = {key: spec for key, spec in node["inputs"].items() if spec["source"].split("/")[0] in kept}
    document["nodes"], document["here"] = kept, None
    document["markers"] = str(directory / "markers" / uuid.uuid4().hex[:12])
    os.makedirs(document["markers"], exist_ok=True)
    plan_path = directory / "plan.json"
    plan_path.write_text(json.dumps(document, indent=1, default=str))
    for name, node in kept.items():
        if node["role"] == "native":
            (directory / f"{name}.host").write_text(host_lines(document, name))
    (directory / "dataflow.yml").write_text(json.dumps({"nodes": list(entries(document, plan_path).values())},
                                                       indent=1) + "\n")
    return directory / "dataflow.yml"
