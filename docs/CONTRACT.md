# like_keras — build contract (v0, frozen 2026-11-15)

Zach, 2026-11-15: *"That is wiring within a component. that is ros pub/sub client/service architecture. we are moving more to robmosys black box ports and wiring from outside. So now its about the planning actually just deifning what its outputs are ... like keras kinda gives us that fleixbility to do the nice stable API we want and then underneath can churn more."*

This file is the seam the build lanes share. Change it only as a barrier (alone, before dependent lanes run). The pick and its reasons are in [design/2026-11-15/judging.md](design/2026-11-15/judging.md): base **P1 (thin facade)** with grafts G1–G14 from the runners-up. The ruler it is measured with is [design/2026-11-15/criteria.md](design/2026-11-15/criteria.md); §11 below is its build-loop form.

**What v0 is, in five lines.**
1. Components are black boxes: typed `In`/`Out` ports carrying `robot_msgs` types, a `forward`, params. They never name a peer, a transport, a thread or a host.
2. A `System` wires components from outside, in the subscribe direction (`s.add(planner, state=arm.state)`). A System is itself a component.
3. A `Deployment` places components on threads, processes and hosts. Inside a thread, edges are plain calls in a derived order. Across a thread, they are lock-free slots. Across a process, they are the backend's transport.
4. Backends v0: `inproc` (one process, many threads) and `dora` (dora-rs 0.5.0, nodes only), behind one conformance suite.
5. C++ components are written in C++ against one header; one `.so` runs as a dora node, as a GIL-free thread inside a Python process, or on a twin bus.

## 1. Layout and ownership

| Path | Owner | What |
|---|---|---|
| `docs/CONTRACT.md` (this file), `docs/design/` | contract (frozen) | the API, the semantics, the ruler's targets |
| `kpi/` (everything: `tasks/arm_cell/`, `conformance/`, `contract/`, `consumer/`, `golden/`, `miswire/`, `validgraphs/`, `polyglot/`, `facilities/`, `twin/`, `attach/`, `blackbox/`, `churn/`, scripts) | lane **ruler**; committed before any build lane starts; read-only to builders | the frozen ruler (§11) and the reference consumer (§10) |
| `/home/bam/robot_msgs`: `std/log_record.py`, `std/diagnostic_record.py`, `std/metrics.py`, public `robot_msgs.adopt` | lane **robot_msgs** (a barrier in another repo; lands alone, before M1) | the three facility message types and the zero-copy constructor (§2.3) |
| `src/like_keras/{__init__,component,system,deployment,codec,record}.py` | lane **core** | the Python API (§4), the semantics (§5), the codec (§7), recording (§8) |
| `src/like_keras/backends/inproc.py` | lane **core** | threads, slots, logical clock, `ctypes` native host (§9.1) |
| `cpp/include/like_keras/msgs/*.hpp` | lane **core** generates (`python -m like_keras.codec --cpp`); committed; CI checks the hash | C++ message views (§7.4). CMake never runs Python. |
| `cpp/include/like_keras/{lk.hpp,abi.h}`, `cpp/src/{rt,abi}.cpp`, `cmake/like_keras.cmake` | lane **cpp** | the C++ API (§6), the RT thread, the C ABI |
| `src/like_keras/backends/dora/{__init__,emit,host,gateway}.py`, `cpp/hosts/dora_host.cpp`, `cpp/hosts/build_dora_cxx.sh` | lane **dora** | the dora backend (§9.2) |
| `src/like_keras/{attach,cli}.py` | lane **dora** | attach protocol, `lk ls`, `lk top` (§9.3) |
| `docs/friction/NNN.md` | the **controllers** lane (the consumer) | friction found while porting; the ruler lane turns each into a new frozen test, never a change to a score |

The consumer's code lives outside this repo and outside `bam_rack_twin`: `~/bam_ws/src/core/mdp/agent/actuators/moteus_controller_node/` (the C++ chain and its Python peer `ArmControllerPy`). `arm_hold`, `pick_loop_v1` and `fivebar_run` are never edited (gate *fallback untouched*).

Commands (every lane, from any cwd; the rack is powered all day, so builds and benches run under `nice -n 19 ionice -c3`, never on core 22):

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q kpi/<suite>
cmake -S /home/bam/like_keras -B /home/bam/like_keras/build -DCMAKE_BUILD_TYPE=Release
nice -n 19 cmake --build /home/bam/like_keras/build -j 8
```

## 2. Dependencies

### 2.1 Runtime (the lean-core gate)

- **Python ≥ 3.11.** The core imports only the standard library at import time. `robot_msgs` (path dependency `/home/bam/robot_msgs`, which brings numpy) is the one runtime dependency (since A61 an extra, `like_keras[robot]`: the first message catalogue, not a dependency; numpy alone is `like_keras[wire]`), imported lazily when a plan is built. After `import like_keras`, `sys.modules` holds no `robot_msgs`, `numpy`, `dora`, `pyarrow` or `yaml`; import takes ≤ 20 ms.
- **C++20**, g++ 13, CMake 3.28. `lk.hpp` and `librt` use the standard library only: no Arrow library (the Arrow C Data Interface is two plain C structs, declared in `abi.h`), no TOML or JSON library (params arrive as JSON and `LK_PARAMS` parses the subset it needs).

### 2.2 Extras and build-only

| Extra / tool | Pin | Used by | Never used by |
|---|---|---|---|
| `like_keras[dora]` | `dora-rs==1.2.0`, `dora-rs-cli==1.2.0`, `pyarrow` (as resolved in `uv.lock`) | `backends/dora/` only | core, components, `inproc` |
| dora CLI | `dora-cli 1.2.0` on `PATH` (coordinator on one WebSocket port, 6013) | `backends/dora/` (`dora start/stop/status/list`; live changes: `dora node add/remove/connect`, `dora param set`), the skew check | everything else |
| dora cxx node API | git tag `v1.2.0`, crate path `apis/c++/node`, built once by `cpp/hosts/build_dora_cxx.sh` into `~/.cache/like_keras/dora-cxx-1.2.0/` (~0.7 GB, shared by all lanes; 3 min at `JOBS=4`) | `cpp/hosts/dora_host.cpp` only | component `.so` files (they never link dora) |
| `like_keras[test]` | pytest, pyperf | `kpi/` | runtime |
| gtest 1.14, Google Benchmark 1.8.3 | system packages (installed) | `kpi/alloc_probe`, `kpi/bench_chain` | runtime |

`like_keras.backends.dora.VERSION = "1.2.0"` is the one place the dora version is written (moved from 0.5.0 on 2026-12-04 for dora 1.x's dynamic topology: live graph changes across processes, `backends/dora/live.py`; a 1.x node cannot talk to a 0.5 daemon, so the always-on 0.5 dora on the workstation runs no like_keras dataflow until it is upgraded too). User code never names it; `describe()` and `lk ls` print it.

### 2.3 Cross-repo barrier: what `robot_msgs` gains (lands before M1)

like_keras defines no message types. It needs three facility types and one constructor, added to `robot_msgs` by its own lane with golden tests there:

```python
# robot_msgs/std/log_record.py
@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class LogRecord(Msg):
    header: Header        # stamp = wall time of the record, epoch s
    path: str             # component path, e.g. "pick_cell.arm.jtc"
    tick: int             # the component's step count when it logged
    level: int            # stdlib logging level: 10 debug, 20 info, 30 warning, 40 error
    message: str

# robot_msgs/std/diagnostic_record.py — the field names of io-diagnostics' DiagnosticStatus v0 (contract/record.py), flat subset
@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class DiagnosticRecord(Msg):
    header: Header        # stamp = source time of the evaluation
    path: str
    level: str = "unknown"            # unknown | ok | warn | error. UNKNOWN is the zero value; STALE is never sent (§8)
    code: str = ""                    # PascalCase machine reason, required when level != "ok"
    message: str = ""
    mode: str = "initialization"      # initialization | operational | offline  (the lifecycle, §5.7)
    expected_period_s: float = 1.0
    uptime_s: float = 0.0
    stale_inputs: tuple[str, ...] = ()

# robot_msgs/std/metrics.py
@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class Metrics(Msg):
    header: Header
    path: str
    names: tuple[str, ...]
    values: Array         # float64, one per name
```

`robot_msgs.adopt(array: np.ndarray) -> np.ndarray` becomes public (today `_core.adopt`, "Internal use only"): it marks a read-only array as library-owned so `frozen_array` keeps it without a copy. like_keras calls it only on numpy views over received buffers whose schema hash matched (§7.3). Without it every Python receive copies.

## 3. The public surface (criterion 4)

| Scope | Names | Count |
|---|---|---|
| Top level (`like_keras.__all__`) | `Component`, `In`, `Out`, `System`, `Deployment`, `native`, `attach`, `replay` | 8 |
| Component | `forward`, `Params`, `params`, `activate`, `deactivate`, `now`, `log`, `metric`; implicit output ports `health`, `metrics` (`log` is both the logger and its port) | 10 |
| System | `add`, `wire`, `expose` | 3 |
| Deployment | `place`, `record`, `start`, `stop`, `describe` | 5 |
| Backends | `like_keras.backends.inproc`, `like_keras.backends.dora` | 2 |
| C++ only (no same-named Python symbol) | `get`, `take`, `write`, `LK_PARAMS`, `LK_EXPORT` | 5 |
| **Total** | | **33** |

The target is ≤ 30 total; v0 starts at 33 on purpose (§14, D4) and the ratchet may only lower it. Widest signature: `Deployment.place` with 6 parameters. No `**kwargs` option bags (the `**inputs` of `add`/`wire` are port names, checked against the component's declared inputs), no string enums.

Not public: the backend protocol, the C ABI (`abi.h`, for hosts), the attach wire format, the CLI.

## 4. Python API

```python
import like_keras as lk
```

### 4.1 Component, In, Out

```python
class Component:
    class Params: ...                      # default: an empty frozen dataclass. Override with @dataclass(frozen=True) class Params
    # A54: `class Config` is the new name of Params (self.config); an optional `@dataclass class State` is self.state
    params: Params                         # set by __init__
    log: logging.Logger                    # named after the component path; every record also goes to the `log` port
    # self.log.event(code, text, level=..., **args): a coded event (code + args + text) on the same port, carried in
    # the LogRecord's header.meta (robot_msgs: record.code / record.args), so the layout and schema hash are unchanged
    # implicit ports on every component, never declared: log (LogRecord), health (DiagnosticRecord), metrics (Metrics)

    def __init__(self, **params) -> None   # final: self.params = type(self).Params(**params). Subclasses never override it.
    def forward(self, **inputs) -> Any     # required on leaves. Argument names must equal the In names (checked at class creation).
    def activate(self) -> None             # optional. Create state, open devices. Raise to refuse (the process exits non-zero, §5.7).
    def deactivate(self) -> None           # optional. Release devices. Must not raise.
    def now(self) -> float                 # this step's scheduled time, seconds (epoch in real time; logical under lockstep)
    def metric(self, name: str, value: float) -> None   # a custom metric, published on `metrics` at 1 Hz
    def __call__(self, **inputs) -> Any    # eager: runs forward on plain values, now() = 0.0, no backend, no thread

class In(Generic[T]):
    def __init__(self, type: type[T], *, queue: int | None = None, stale: float | None = None, lagged: bool = False) -> None

class Out(Generic[T]):
    def __init__(self, type: type[T]) -> None
```

- Ports are class attributes: `state = lk.In(ServoState, stale=0.1)`. On an instance, `planner.state` is a port reference used only for wiring. In and Out names share one namespace per component; a clash is refused at class creation, as is any name that collides with a Component member.
- `In` options (the semantics are §5):
  - `queue=None` is **latest**: forward sees the newest value, sampled, never waited on. `queue=n` (n ≥ 1) is a **queue** of n, drop-oldest, drops counted; queue inputs trigger the component (§5.2).
  - `stale=s`: a latest value that arrived more than `s` seconds ago (on the receiver's clock) is delivered as `None` and the input is listed in `health.stale_inputs` with level `warn`, code `InputStale`.
  - `lagged=True`: the input reads what its writer produced in the previous step of the same group. A lagged input is a fact about the box (the moteus bus sends this tick's command in the next exchange), and it is what makes a same-thread cycle legal.
- `forward` returns: one `Out` → the bare value; several → a tuple in declaration order. `None` (or a `None` element) means not sent.
- A component placed outside the launching process is rebuilt there as `module:qualname(**params)`, so params must round-trip through JSON (`dataclasses.asdict` and back). Closures and lambdas cannot cross a process; `describe()` refuses them.

### 4.2 System

```python
class System(Component):
    def __init__(self, name: str) -> None
    def add(self, component: C, name: str | None = None, **inputs: PortRef) -> C
    def wire(self, component: Component, **inputs: PortRef) -> None
    def expose(self, *ports: PortRef, **renamed: PortRef) -> None
```

- **Wiring is subscribe-direction kwargs** (Zach's settled form, vault Apple Note *A start*: "only define the inputs for components ... like subscribe not publish"). `s.add(PickPlanner(), target=targets.target, state=arm.state)` adds the child and binds its inputs. `s.wire(arm, trajectory=planner.trajectory)` binds inputs of a child added earlier; it exists for cycles and forward references. Fan-out is several children naming the same output.
- Each input has exactly one writer (an `Out` of a sibling, or an input this System exposes). Fan-in onto one input is refused; a merge is an explicit component.
- `name` defaults to the class name in snake_case; a duplicate needs an explicit name. Children and exposed ports are attributes of the System (`cell.arm`, `cell.state`); a clash is refused.
- `expose(arm.state, command=guard.safe)` makes boundary ports: an exposed `Out` is readable from outside; an exposed `In` is writable from outside (a parent System, a Deployment wire, an attach client). The exposed ports are the System's ports when it is added to a parent ([closure under composition](design/2026-11-15/map-vault.md)). Only exposed ports appear in `describe()`'s datasheet and on the attach socket.
- A System has no `forward`. Its children run in the order the build derives (§5.3).

### 4.3 Checks before run (criterion 12)

`Deployment.describe()` and `Deployment.start()` run every check and raise one `ValueError` listing all failures. Each failure names `system.child.port`, what was expected, the fix, and the `file:line` of the `add`/`wire`/`expose`/`place` call that caused it (captured with `inspect` at call time). The checks:

1. Unknown port name; an `In` bound twice; an input left unbound (unless exposed); an `Out`→`In` type mismatch; a schema-hash mismatch against a native `.so`'s `lk_describe()`.
2. A same-group cycle with no lagged input; `lagged=True` on an edge that crosses a group (already delayed); a cycle in a rate-less group.
3. Placement: when any `place()` call exists, every leaf placed exactly once; a group mixing Python and native components; a native component and a Python component in one process under `dora`; a source (no inputs) in a group without `hz`; a component in a rate-less group that can never step (§5.2); a process name outside `[a-zA-Z0-9_.-]+` or equal to `dora`; two `place()` calls on one named `thread=` that disagree on process, computer, hz, cpus, fifo or language (A64).
4. Realtime: `fifo` outside 1–99; `cpus` containing a reserved core (`RESERVED_CPUS = {22}`, where the shared dora daemon has stalled for up to 4 s); `cpus` beyond the machine.
5. Backend capability: a policy, `host=` (`computer=`, A64), or rate the backend cannot honour (a backend declares its capabilities as data and refuses; it never degrades silently); a non-`robot_msgs` type on an edge that crosses a process or a language (any Python object may travel an in-process Python edge).
6. Attach: an input the deployment's top-level System exposes that is also wired inside the deployment (attach clients would make it two writers). Inputs exposed by a nested System are its boundary, wired by its parent, and are not affected.

`kpi/miswire` holds ~20 frozen mis-wirings that must each be caught; `kpi/validgraphs` must all pass (any false positive scores criterion 12 at 0).

### 4.4 Deployment

```python
class Deployment:
    def __init__(self, system: System, backend: ModuleType = like_keras.backends.inproc, realtime: bool = True, *,
                 transport: str | None = None, one_process: bool | None = None) -> None
    def place(self, *components: Component, process: str = "main", computer: str | None = None,
              thread: str | None = None, hz: float | None = None, cpus: Sequence[int] | None = None,
              fifo: int | None = None, host: str | None = None) -> Deployment
    def record(self, path: str | os.PathLike, *ports: PortRef) -> Deployment
    def start(self, until: float | None = None) -> Deployment
    def stop(self) -> None
    def describe(self) -> dict[str, Any]
```

- `place(...)` says where components run, their **address** (A64): a `computer` (None: this one), a `process` and a `thread`. Each call is one thread running its components in the derived order (§5.1); calls naming the same `thread=` are ONE thread, their components in call order, and must agree on `process`, `computer`, `hz`, `cpus`, `fifo` and language (otherwise §4.3 refuses, naming the thread). An unnamed call is a thread of its own, named after its first component (`camera`; `camera-<n>`, n the call's index, when that name is taken). Each distinct `process` is one OS process; `computer` names a dora machine id (refused under `one_process`). With no `place()` call at all, every leaf runs in one thread `main` in process `main`. A System passed to `place` places all its leaves; a `native` component is one leaf.
- What carries messages between processes is the **transport** (A64): `Deployment(cell, transport="dora")`. `one_process=True` is the test switch: every process runs as a thread of this one, every thread stays its own thread with the same slot semantics (the `inproc` backend). So moving a component between processes is one edit of `process=` or of the transport, never both. With neither word, `backend=` decides as before (`inproc` unless given). `transport=` and `one_process=` together, a transport like_keras does not know (the refusal names the known ones), or a `backend=` that says otherwise is a `ValueError`; `one_process=False` runs each process as its own on the one transport like_keras knows (`dora` today; once there are several it is refused, naming them).
- **The words** (A64; Zach, 2026-12-02: one dimension, one word): address = `computer` / `process` / `thread`; `transport` carries messages between processes; a `HardwareInterface`'s world (real, MuJoCo, analytical) is a third dimension and keeps its own `backend=` in robot_msgs and sim2real. **Old words, still accepted** (open lanes and the frozen `kpi/` use them): `host=` for `computer=` (both given and different: `ValueError` at the call); `backend=dora` for `transport="dora"`; `backend=inproc` for `one_process=True`; "group" for a thread; and in `describe()`, `backend`, `host` and `crosses` beside their new words.
- `fifo` and `cpus` apply to native groups (the C++ RT thread). On a Python group they are not applied, and `describe()` lists them under `ignored` (a GIL-holding thread at SCHED_FIFO inverts priorities). This keeps the Python↔C++ swap one line.
- `record(path, *ports)`: no ports means every edge that crosses a group plus every exposed port. Writes MCAP (§8).
- `start()`: with `realtime=True`, launches and returns at once (non-blocking); `until=t` runs t seconds and stops (blocking). With `realtime=False` (lockstep, §5.5), `until` is required and the call returns when logical time reaches it, at full speed, with no sleeps.
- `stop()`: deactivates (reverse order), joins threads, stops processes (`dora stop` under `dora`), closes the recorder. Idempotent.
- A Deployment **is a System** (A58): its ports are the declared outside ports of A57 (`dep.user_request`, `dep.user_response`, `dep.diagnostics`, `dep.logs`, `dep.episodes`, `dep.updates`). Each is the deployed System's exposed port of that name; `diagnostics` and `logs` default to the System's own `health` and `log` (A21); one nothing inside backs is still a port, with nothing behind it. Components outside the robot are the Deployment's children and are wired to these ports with `dep.live`, before start or while it runs: `live.add(company, into=dep, hz=20)`, `live.connect(company.software, dep.updates)`, `live.add(inbox, user_response=dep.user_response)`. Since A60 the robot is the Deployment's child, in its `robot` slot (`Deployment(robot=Robot(hw=..., mind=...), scene=..., recorder=...)`, `dep.robot.hw.j1`); a Deployment at the top names nothing in paths, so the old form `Deployment(system)` keeps its paths, datasheet and hash, and a Deployment nested in a System or a fleet is named like any child. The scenario is not a port: `dep.reset(scenario)` (A55).
- `describe()`: runs §4.3, then returns the plan, the device datasheet (§8), as JSON-serialisable data:

```json
{"like_keras": "0.1.0", "abi": 1, "hash": "sha256 of this document without the hash",
 "backend": {"name": "dora", "version": "0.5.0", "capabilities": ["latest", "queue", "lagged", "host", "lockstep"]},
 "system": "pick_cell",
 "components": {"pick_cell.planner": {"impl": "bam_pick.planner:PickPlanner", "language": "python", "params": {"lead_s": 0.05},
                "ports": {"state": {"dir": "in", "type": "control/ServoState", "hash": "c41d9e07a2f3b815", "queue": null, "stale": 0.1, "lagged": false}}}},
 "transport": {"name": "dora", "version": "0.5.0", "capabilities": ["latest", "queue", "lagged", "host", "lockstep", "processes"]},
 "one_process": false,
 "edges": [{"src": "pick_cell.arm.state", "dst": "pick_cell.planner.state", "crosses": "process", "across": "across processes", "transport": "dora", "at": "cell.py:14"}],
 "groups": [{"process": "arm-controller", "host": null, "computer": null, "thread": "arm", "language": "native", "hz": 100, "cpus": [20], "fifo": 80, "order": ["pick_cell.arm"]}],
 "exposed": {"state": "pick_cell.arm.state"},
 "attach": {"socket": "unix:/run/user/1000/like_keras/pick_cell.sock"},
 "ignored": []}
```

- `describe()` reads the address back in plain words (A64): each group's `computer` and `thread`; at the top, `transport` (the same as `backend`) and `one_process` (true when every process runs as a thread of this one: a backend without the `processes` capability, i.e. `inproc`); on each edge, `across`: `same thread`, `across threads`, `across languages` (Python and native in one process), `across processes` or `across computers`, the outermost boundary between its two ends' addresses as written (so under `one_process` a wire between two processes still reads `across processes`; two computers count only between two processes, since one process runs on one computer). `crosses` (`none` / `group` / `process` / `language`), `host` and `backend` keep their values.

### 4.5 `native`, `attach`, `replay`

```python
def native(path: str | os.PathLike, config: str | os.PathLike | Mapping[str, Any] | None = None) -> Component
def attach(address: str, lease_s: float = 0.25) -> Component
def replay(path: str | os.PathLike) -> Component
```

- `native`: reads the `.so`'s `lk_describe()` (no construction, no I/O) and returns a component whose ports are the exposed ports of the C++ System. `config` is a TOML path (stdlib `tomllib`) or a mapping; it is passed as JSON to `lk_create` at start. A wrong ABI version or a schema hash that differs from the Python side is refused with both values.
- `attach`: a component whose ports mirror a running deployment's exposed ports (an exposed `In` becomes an `In` you wire into, an exposed `Out` an `Out` you subscribe from). `address` is explicit (`unix:<path>` in v0), never discovered. Writing takes the deployment's write lease (§9.3); a refused write is logged at error level on the proxy's `log` port, and its `health` goes `error` with code `LeaseHeld` naming the holder.
- `replay`: a source whose `Out`s are the recorded channels: the exposed name when the channel was an exposed port, else `<child>__<port>`. Under lockstep it emits each message at its recorded publish time.

### 4.6 The reference consumer, in this API

The full frozen version is `kpi/tasks/arm_cell/`. File 1, the planner, declares its outputs and nothing else:

```python
import dataclasses
import like_keras as lk
from robot_msgs.control import ServoState
from robot_msgs.trajectory import JointTrajectory
from bam_pick.plan import PickTarget, plan_pick

class PickPlanner(lk.Component):
    target = lk.In(PickTarget, queue=8)        # forward runs once per target
    state = lk.In(ServoState, stale=0.1)       # latest; None if older than 0.1 s
    trajectory = lk.Out(JointTrajectory)

    @dataclasses.dataclass(frozen=True)
    class Params:
        lead_s: float = 0.05

    def forward(self, target, state):
        if state is None:
            self.log.warning("no fresh arm state; target skipped")
            return None
        plan = plan_pick(target, start=state.joint_state())          # seconds of numpy
        return plan.starting_at(self.now() + self.params.lead_s)     # absolute start; returning is sending
```

File 3, wiring and placement, owned by the system builder:

```python
import signal
import like_keras as lk
from like_keras.backends import dora
from bam_pick.planner import PickPlanner
from bam_pick.targets import TargetFile

CONFIG = "records/bam-fb-arm/arm_controller.toml"
arm = lk.native("build/libarm_controller.so", config=CONFIG)
# arm = ArmControllerPy(config=CONFIG)                  # all-Python fallback: this one line

def pick_cell(arm: lk.Component) -> lk.System:
    s = lk.System("pick_cell")
    targets = s.add(TargetFile(path="targets.jsonl"))
    s.add(arm, "arm")
    planner = s.add(PickPlanner(), target=targets.target, state=arm.state)
    s.wire(arm, trajectory=planner.trajectory)
    s.expose(arm.state, arm.command)
    return s

cell = pick_cell(arm)
dep = lk.Deployment(cell, backend=dora)                  # same_box: delete ", backend=dora"
dep.place(cell.arm, process="arm-controller", hz=100, cpus=[20], fifo=80)
dep.place(cell.targets, hz=2)
dep.place(cell.planner)                                  # rate-less: steps once per target
dep.start()
try:
    signal.pause()
finally:
    dep.stop()
```

File 2, the C++ controller, is §6.2.

## 5. Execution semantics (normative; `kpi/conformance` runs every rule on every backend)

### 5.1 Groups, threads, languages

- A group is one thread (since A64 it has a name, `place(thread=...)`, and "thread" is its word). Components in a group run as plain calls in the derived order; an edge inside a group is a variable (Python) or a pointer (C++), with no copy and no message.
- A group holds one language. A native group is the C++ RT thread of one `.so` (its whole `lk::System`). Python never runs on a native group's thread, and the native thread never calls Python or takes the GIL.
- An edge between groups is a slot: latest → a triple buffer (one atomic exchange, no lock, no wait on either side); queue → a bounded SPSC ring per edge. Retired messages go back on a graveyard ring and are released on a non-RT thread.

### 5.2 When a component steps

- **Group with `hz`**: every tick, in derived order, a component steps if it has no queue inputs, or if every one of its queue inputs holds a message (one is popped from each: *gather*). Sources (no inputs) live only here.
- **Group without `hz`** (rate-less): a step starts when a message arrives on a queue input of the group. In derived order, a component steps if every queue input holds a message, or, having no queue inputs, if a same-group upstream stepped earlier in this step. A component that can never step is refused (§4.3).
- `latest` never triggers. An overrun skips the missed ticks (counted in `metrics.overruns`) and never catches up with a burst.
- Pacing is absolute (`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` in C++; a deadline loop in Python), from the group's start.

### 5.3 Order

The build topologically sorts each group over its same-group edges, ignoring lagged inputs. A same-group cycle without a lagged input is an error; nobody writes an order by hand. For the controller chain, `bus.command` being lagged derives `bus → jtc → guard`.

### 5.4 Delivery across groups and processes

| Policy | Producer side | Consumer side | Drops |
|---|---|---|---|
| latest | overwrites the slot; never blocks | reads the newest at the start of its step; `stale=` turns old into `None` | not counted (superseded) |
| queue(n) | appends; never blocks | pops per §5.2 | drop-oldest beyond n, `metrics.drops.<port>` |
| lagged | same group only | previous step's value | — |

- A value written at time t on an edge between groups is visible to the receiver at its first step strictly after t.
- Producers never block on a consumer, a transport or a daemon. Every process sends through a per-process TX thread with bounded queues (latest outputs keep only the newest unsent value); no group thread ever calls into a transport.
- A **retracted** input (§9.3, a write lease that lapsed) reads as `None` / `nullptr` until its next value; a retracted queue is emptied.

### 5.5 Lockstep (`realtime=False`; the equivalence gate runs here)

- One logical clock; time starts at 0.0 and every hz group ticks at its period on it. Ticks at equal times run in `place()` order.
- The visibility rule of §5.4 holds exactly: a value sent at logical time t is seen at the receiver's first step strictly after t, never earlier and never later. Every backend implements it:
  - `inproc`: one thread steps every group in time order.
  - `dora`: each boundary output sends exactly one frame per sender step, a value or an empty marker, tagged with the sender's step time; a process starts its step at t only once it holds, on every boundary input, the frame of the upstream's last step before t (a conservative, deadlock-free schedule because every crossing edge is delayed). Per-input FIFO delivery is asserted by `kpi/conformance`.
- Ten seeded runs give identical output-stream hashes (criterion 10); `arm_cell` on the twin runs at ≥ 10× real time.

### 5.6 Clocks

- `now()` (Python, C++) is the step's **scheduled** time in seconds: epoch time in real time (the monotonic deadline mapped to `CLOCK_REALTIME` by an offset sampled at start), logical time under lockstep. Trajectories carry their absolute start in `header.stamp` (epoch s, the `robot_msgs` convention), so a late delivery never shifts a plan.
- Ticks are logged as int64 counts; `LogRecord.tick`.

### 5.7 Lifecycle and errors

- States: `initialization` (constructed) → `operational` (after `activate`) → `offline` (after `deactivate` or an error). Published as `health.mode`.
- `start()` activates each group's components in derived order before its first step; `stop()` deactivates in reverse. A restarted process comes back through `activate` (for the bus: `take_over`, never a bare stop).
- `activate` raising: the group never starts, the process exits non-zero having sent no data frame (T7). An exception in `forward`: that component's group deactivates, `health` goes `error` with code `Exception` and the message, and the process keeps serving `health`, `metrics` and attach so `lk top` can see why.
- Lifecycle commands from outside go through the Deployment and the attach socket (`activate`, `deactivate`); there is no lifecycle data port in v0.

## 6. C++ API

### 6.1 `like_keras/lk.hpp`

```cpp
namespace lk {
inline constexpr int kMaxJoints = 16;

struct InOpts { int queue = 0; double stale = 0.0; bool lagged = false; };   // same meaning as Python In(...)

class Component {
 public:
  virtual ~Component() = default;
  virtual void activate() {}      // non-RT thread; may block and open devices; throw to refuse
  virtual void forward() = 0;     // RT thread: no allocation, no lock, no blocking call except device I/O this component owns
  virtual void deactivate() {}    // non-RT thread; must not throw
  double now() const;             // this step's scheduled time, seconds (§5.6)
  void metric(const char* name, double value);   // name: a string literal; ≤ 32 per component; no allocation
  struct Log {                    // fmt: a string literal; two numbers; copied into a lock-free ring, formatted off the RT thread
    void info(const char* fmt, double a = 0, double b = 0);
    void warning(const char* fmt, double a = 0, double b = 0);
    void error(const char* fmt, double a = 0, double b = 0);
  } log;
};

template <class T> class In {
 public:
  In(Component* owner, const char* name, InOpts opts = {});
  const T* get() const;   // the current value: latest → newest (nullptr if none, stale or retracted); queue → this step's message
  const T* take();        // only what arrived since the last take(), else nullptr (latest: the newest if new; queue: pops one)
};

template <class T> class Out {
 public:
  Out(Component* owner, const char* name);
  T& write();             // this step's preallocated value; calling write() marks it sent this step
};

class System : public Component {
 public:
  explicit System(std::string_view name);
  template <class T, class... Args> T& add(std::string_view name, Args&&... args);   // allocation happens here, never later
  template <class T> void wire(In<T>& dst, Out<T>& src);    // dst ← src (subscribe direction); a swapped or mistyped wire is a compile error
  template <class... Ports> void expose(Ports&... ports);   // boundary name = port name
  template <class Port> void expose(std::string_view as, Port& port);
  void forward() final;   // the children, in the derived order (§5.3)
};
}  // namespace lk

#define LK_PARAMS(Type, ...)   // reflects an aggregate's fields: JSON → Type; an unknown or mistyped key throws naming it (at lk_create, never on the RT thread)
#define LK_EXPORT(factory)     // factory: lk::System factory(const Params&) with LK_PARAMS(Params, ...); emits the C ABI of §6.3
```

Rules a component author follows, checked by `kpi/alloc_probe` and `kpi/blackbox`:
- A component header includes only `like_keras/lk.hpp`, `like_keras/msgs/*.hpp` and its own headers. It never includes dora, never reads the environment, never names a peer.
- All allocation happens in the constructor or `activate`. `forward` touches only preallocated storage.
- A C++ component is ≤ 2 files and its non-body lines are the ports, `LK_PARAMS` and one `lk_component(...)` CMake line (criterion 8 part 5: ≤ 10).

### 6.2 The reference controller (file 2)

```cpp
#include <like_keras/lk.hpp>
#include <like_keras/msgs/control.hpp>      // generated, committed: rm::ServoState, rm::ServoCommand (fixed capacity)
#include <like_keras/msgs/trajectory.hpp>   // rm::JointTrajectory (read-only view)
#include "moteus_bus.hpp"                   // mjbots lib/cpp over fdcanusb; the twin bus by params
#include "jtc_core.hpp"
#include "guard.hpp"

struct MoteusBus : lk::Component {
  struct Params { std::string adapter = "0607623A"; bool twin = false; double watchdog_s = 0.25; };
  lk::In<rm::ServoCommand> command{this, "command", {.lagged = true}};   // goes out in the next exchange
  lk::Out<rm::ServoState>  state{this, "state"};
  explicit MoteusBus(const Params& p) : p_(p) {}
  void activate() override { bus_.open_exclusive(p_); bus_.take_over(); }   // R1, R2: BUS_LOCK, then a hold in the same tick
  void forward() override { bus_.exchange(command.get(), state.write()); } // one query+command frame, ~3.5 ms
  void deactivate() override { bus_.stop_feeding(); }                      // boards fall into their timeout mode
  Params p_; MoteusBusCore bus_;
};
LK_PARAMS(MoteusBus::Params, adapter, twin, watchdog_s)

struct Jtc : lk::Component {
  lk::In<rm::JointTrajectory> trajectory{this, "trajectory"};   // latest
  lk::In<rm::ServoState>      state{this, "state"};
  lk::Out<rm::ServoCommand>   command{this, "command"};
  void activate() override { core_.reserve(lk::kMaxJoints, 4096); }
  void forward() override {
    if (auto* t = trajectory.take()) core_.replace(*t, *state.get());   // switches at t->header.stamp
    if (!trajectory.get()) core_.hold_here(*state.get());               // retracted (lease lapsed): hold where it is (R5)
    core_.sample(now(), *state.get(), command.write());                 // past the end: hold the last sample, qd = 0
  }
  JtcCore core_;
};

struct ArmConfig { MoteusBus::Params bus; Guard::Params guard; };
LK_PARAMS(ArmConfig, bus, guard)

lk::System arm_controller(const ArmConfig& c) {
  lk::System s{"arm_controller"};
  auto& bus   = s.add<MoteusBus>("bus", c.bus);
  auto& jtc   = s.add<Jtc>("jtc");
  auto& guard = s.add<Guard>("guard", c.guard);   // fault, runaway → hold; overspeed logged only; PD + FF only
  s.wire(jtc.state, bus.state);
  s.wire(guard.state, bus.state);
  s.wire(guard.proposed, jtc.command);
  s.wire(bus.command, guard.safe);                 // a legal cycle: bus.command is lagged
  s.expose(jtc.trajectory, bus.state);
  s.expose("command", guard.safe);
  return s;                                        // derived order: bus → jtc → guard
}
LK_EXPORT(arm_controller)
```

### 6.3 The C ABI (`like_keras/abi.h`, `LK_ABI_VERSION 1`; for hosts, not for component authors)

```c
struct ArrowArray;                         /* Arrow C Data Interface, declared in abi.h */
typedef struct lk_box lk_box;
typedef struct { double hz; const int* cpus; int ncpus; int fifo; int lock_memory; int stepped; } lk_place;

uint32_t    lk_abi_version(void);
const char* lk_describe(void);                                               /* static JSON: system, exposed ports (name, dir, type, schema hash, opts), params schema, like_keras version */
lk_box*     lk_create(const char* params_json, char* err, size_t err_len);   /* construct; no I/O; NULL + err on failure */
int         lk_start(lk_box*, const lk_place*, char* err, size_t err_len);   /* activate (may block), then spawn the RT thread unless stepped */
int         lk_step(lk_box*, double now);                                    /* stepped (lockstep) only: one step on the caller's thread */
int         lk_push(lk_box*, uint32_t in_port, struct ArrowArray* msg);      /* never blocks; takes ownership; msg->release runs later on a non-RT thread */
int         lk_take(lk_box*, uint32_t out_port, struct ArrowArray* out);     /* never blocks; 1 = a new value moved into *out (caller releases), 0 = none */
int         lk_wait(lk_box*, int timeout_ms);                                /* I/O threads only: block until an exposed Out has news, or timeout */
void        lk_stop(lk_box*);                                                /* stop the RT thread, deactivate in reverse order */
void        lk_destroy(lk_box*);
```

- `lk_push`, `lk_take` and `lk_step` also release retired inputs on the calling thread before they return. In-process (`inproc`), the Python side calls them through **`ctypes.PyDLL`**, holding the GIL: they never block, and `CDLL`'s release-and-re-take of the GIL could wait a full 5 ms switch interval behind a spinning planner. `lk_create`, `lk_start`, `lk_wait` and `lk_stop` go through `ctypes.CDLL` (GIL released).
- In-process pushes are zero-copy: the `ArrowArray` points at the frozen numpy buffers of the `robot_msgs` message and its `release` drops the reference, which happens on the Python thread at the next call.
- `lock_memory=1` (`mlockall`) is set only for a dedicated controller process (`lk-dora-host`). Inside a Python process (`inproc`), `lk_start` pre-faults the RT thread's stack and pools instead.
- The RT thread signals new exposed outputs with one non-blocking `eventfd` write per step that published; that wake is counted in every overhead number (§11).

### 6.4 The dora host (`lk-dora-host <plan.json> <process>`)

Built once against the dora **cxx** node API 0.5.0. It is the only C++ that links dora. Component `.so` files never do.

- **Allowed dora calls, and no others:** `init_dora_node`, `next_event`, `event_type`, `event_as_arrow_input`, `send_arrow_output`. **Never** the C node API (`dora_next_event` and `dora_send_output` alias one `&mut DoraContext` with no lock, and it reads only `UInt8` inputs), `allocate_data_sample`/`DataSampleHandle`/`send_data_sample*` (removed in dora 1.0), `init_dora_node_from_id`/`init_dora_node_flexible`/`node_id`/`dataflow_id` (removed in 1.0), or operators. This list goes into the source as a WHY comment.
- Threads:
  1. **main**: a 2 s watchdog around `init_dora_node()` (exit 4 naming the pinned version if it hangs); `dlopen` the process's one native `.so`; `lk_create`; send `lk_hello`; hold data until every peer's hello verifies (2 s, else exit 3 naming both sides' versions); `lk_start`.
  2. **RX** (main after start): `next_event` → hello inputs verified; data inputs → `event_as_arrow_input` → schema format compared once per port → `lk_push`. `Stop` / `AllInputsClosed` → `lk_stop`, exit 0.
  3. **TX**: `lk_wait` → for each exposed `Out`, `lk_take` → `send_arrow_output` (dora's own one copy into its sample, as raw dora) → release.
  4. **RT**: inside the box, from `lk_start`. It never touches dora, so a 4 s daemon stall shows only as input age (T4).
- `lk_hello` is a reserved output, wired by the generated dataflow to every peer node: `{"like_keras": "...", "abi": 1, "backend": "dora", "dora": "0.5.0", "ports": {"<port>": "<schema hash>"}}`.

## 7. Messages across processes and languages

### 7.1 The wire is the Arrow C Data layout of each `robot_msgs` type, owned by like_keras

Since A61 this reads "each message type of a registered catalogue": `robot_msgs` is the first catalogue, and a plain frozen dataclass declared on another one gets the same layout from the same table.

`like_keras/codec.py` derives the layout from the dataclass fields (never from dora, never from pyarrow):

| `robot_msgs` field | Arrow (C Data format string) |
|---|---|
| the message | a struct array of length 1, children in dataclass field order (`+s`) |
| `float` / `int` / `bool` / `str` | float64 `g` / int64 `l` / bool `b` / utf8 `u` |
| `tuple[str, ...]` | list of utf8 (`+l` → `u`) |
| `Array` (per-joint or `sample()` field) | list of float64 (`+l` → `g`) over the C-order flat buffer; the shape is `(len(names),)` or `(len(t), len(names))` as `robot_msgs` declares the field; int64 arrays where `robot_msgs` annotates them |
| nested `Msg` (`Header`, `JointLimits`) | nested struct |
| `Mapping[str, str]` (`Header.meta`) | map of utf8 → utf8 (`+m`) |
| `X | None` | the child with a validity bitmap |
| `ClassVar` | skipped |

A field type outside this table (tuples of messages, unions) is refused by `describe()` naming the field. That is why `JointCommandSequence` is out of v0 (§13).

- **Schema hash**: the first 8 bytes, little-endian, of SHA-256 over `"<registry name>|"` followed by `"<child name>:<format>:<nullable>;"` for every child, depth first. It travels **once per connection** (`lk_hello`, the attach `HELLO`, `lk_describe()`), never per message, so like_keras does not depend on dora's metadata format (which 1.0 changed).
- **Zero copies on the Python send path**: the struct is built with `pa.Array.from_buffers` over the frozen numpy buffers (dora backend), or as raw `ArrowArray` structs over the same buffers through `ctypes` (`inproc`, no pyarrow). dora's own copy into its sample is the only copy, as with raw dora.

### 7.2 The v0 codec types

`control/ServoState`, `control/ServoCommand`, `trajectory/JointTrajectory`, `sensor/JointState`, `std/Header` (nested), `std/LogRecord`, `std/DiagnosticRecord`, `std/Metrics`, plus whatever type the reference planner's `target` uses if it crosses a process. Golden bytes: `kpi/golden/<type>.lkf`, one fixed instance each (with a NaN payload `0x7ff8000000000001` and a non-ASCII joint name), written by the ruler lane's independent encoder `kpi/golden/make_golden.py` (numpy + `struct`, not `codec.py`). Python and C++ must reproduce them bit for bit, both ways (T10).

### 7.3 Python receive

numpy views over the received Arrow buffers (`to_numpy(zero_copy_only=True)` under dora; raw pointers under `inproc`), passed through `robot_msgs.adopt`, then the message is built without re-validation when the schema hash matched at connect. The views keep the transport buffer alive through their `base` chain.

### 7.4 C++ message views (generated, committed)

`python -m like_keras.codec --cpp` writes `cpp/include/like_keras/msgs/<package>.hpp` (namespace `rm`), committed with a header comment carrying the generator hash; CI fails if regenerating changes a byte. CMake never runs Python, so the controller `.so` builds on a host with no Python.

- **Per-joint types** (`ServoState`, `ServoCommand`, `JointState`, and the facility types) are fixed-capacity values: `std::array<double, lk::kMaxJoints>` per array field plus a joint count; joint names are `std::string_view`s into storage the component owns (set in `activate`). Usable as `In` and `Out`. A boundary copy of one is < 1 KiB.
- **Sample-major types** (`JointTrajectory`) are read-only views: `std::span<const double>` per field, row-major `(N, J)`, over the received buffers; the buffers stay alive until the RT thread retires the message. `In` only in v0.
- **Every child the schema hash counts is a member** (A50): a nested message is its own generated struct (`std::optional<T>` when nullable, as `ServoState.truth`), and a `Mapping[str, X]` is an `rm::Map<X, rm::kMaxMeta>` (32 entries; more is refused on receive, never cut). Each view comes with a generated `rm::fields(view, visitor)`, the one list of its children the C ABI walks to decode, encode and pin. A child the generator has no C++ layout for fails `--cpp`, naming it; it is never left out while `kHash` counts it. A C++ encoder sends a nullable child the component did not set as null, so a C++ `ServoState` carries `truth = None` unless the box sets it (C++ components are real-side).

### 7.5 LKF: one message at rest or on a socket

Attach frames and recordings carry one message as **LKF**, the Arrow C Data buffers flattened:

```
0   u32  magic "LKF1"           4   u32  buffer count n
8   u64  schema hash            16  i64  array length (1; 0 = no value)
24  u64  buffer lengths[n]      ..  the buffers, each 8-byte aligned, depth first (validity, offsets, data; then children)
```

A decoder rebuilds an `ArrowArray` whose pointers point into the frame; no Arrow library is needed on either side.

## 8. Standard facilities (criterion 9; zero user lines, both languages)

| Facility | Author writes | Framework does | Shape |
|---|---|---|---|
| log | `self.log.info(...)` (stdlib) / `log.info("fmt", a, b)` (C++) | `log` port; C++ via a lock-free ring drained by the process's facilities thread | `robot_msgs.std.LogRecord` |
| metrics | optional `metric(name, value)` | 1 Hz: `steps`, `step_p50_s`, `step_p99_s`, `step_max_s`, `period_error_p99_s`, `overruns`, `input_age_s.<port>`, `drops.<port>`, `refused_writes.<port>`, plus custom names (a custom name equal to a standard one is refused) | `robot_msgs.std.Metrics` |
| health | nothing | 1 Hz: `mode` from the lifecycle; `level` = `error` (`Exception`), else `warn` (`InputStale`, `Overrun` in the last period, or a warning logged in the last period, its text as `message`), else `ok`; `expected_period_s` = 1.0. **STALE is never sent**: an observer (`lk top`, the attach gateway) derives it when no record arrived for max(3 × `expected_period_s`, 5 s), as in io-diagnostics' record v0 | `robot_msgs.std.DiagnosticRecord` |
| params | a nested frozen `Params` (Python) or an `LK_PARAMS` aggregate (C++) | JSON round trip; shown in `describe()`; static per activation in v0 (a change is deactivate → rebuild → activate) | JSON |
| lifecycle | optional `activate` / `deactivate` | driven by the Deployment and by attach `CONTROL` frames; restarted components come back through `activate` | `health.mode` |
| clock | `now()` | §5.6 | float s |
| recording | nothing | `Deployment.record(path, *ports)` writes **MCAP** (unchunked, no summary in v0): one channel per recorded port (`topic = <path>.<port>`, `message_encoding = "lkf"`, schema = the Arrow format string with `schema_encoding = "arrow-c-format"`), `log_time` = when recorded, `publish_time` = `header.stamp`. Replayed by `lk.replay` through the same ports | MCAP |
| introspection | nothing | `describe()` (§4.4) is the device datasheet; served on the attach socket; read by `lk ls` and `lk top` | JSON |

The C++ RT thread only writes counters and fixed-bin histograms (relaxed atomics); formatting, publishing and percentiles happen on the facilities thread. Facility code stays ≤ 30 % of first-party SLOC.

## 9. Backends v0

### 9.1 `inproc`

- One process: the launching one. Every group is a thread; native groups are the `.so`'s own RT thread started through `lk_start`. Python groups are `threading.Thread`s.
- Serves the attach socket itself (§9.3) when the System exposes ports.
- Logical clock (`realtime=False`): one thread steps every group in time order, natives through `lk_step`.

### 9.2 `dora` (dora-rs 0.5.0)

- `start()` writes `build/like_keras/<system>/{dataflow.yml,plan.json}`, checks `dora --version` against `VERSION` (2 s timeout; refuse naming both), then `dora start dataflow.yml --name <system> --detach`. The launching process runs no components; every process, `main` included, is a dora-spawned node, so a crashed one is restarted by dora. `stop()` runs `dora stop --name <system>`.
- **Dataflow emission rules** (`emit.py`): nodes only, never operators; `path`, `args` and `env` at node level, never `custom:` (rejected by 1.x); `restart_policy: always` on every node; `queue_size` = the input's queue (1 for latest; the receiver keeps its own latest slot either way); ids are the dotted component path and port, validated against `[a-zA-Z0-9_.-]`; `_unstable_deploy: {machine: <host>}` only when `host=` is set (the 0.5 spelling; the 1.x rename to `deploy` happens in this file only); `lk_hello` outputs wired to every peer; a `gateway` node (below) when the System exposes ports.
- **Python processes**: `python -m like_keras.backends.dora.host <plan.json> <process>` (the plan path is an argument, never an environment variable). It rebuilds its components from `module:qualname(**params)`, runs one thread per group, receives on its own RX thread with `node.next(timeout=0.1)` (dora 0.5.0 releases the GIL inside `next`, so groups keep running), and sends from its TX thread.
- **Native processes**: `lk-dora-host` (§6.4). A process holds either Python groups or one native `.so`, never both.
- **Gateway**: `python -m like_keras.backends.dora.gateway <plan.json>`, a node wired to every exposed port, serving the attach socket for the whole dataflow. This is the OBSBOT gateway pattern, and it sidesteps dora 0.5's unanswered late-joining dynamic nodes.
- **Lockstep** under dora: §5.5; the step tag rides in the frame's dora metadata (`lk_t`, int64 ns), in lockstep only. Real-time frames carry no like_keras metadata.
- **Skew**: CLI checked at `start()`; node-linked versions and per-port hashes checked by `lk_hello` within 2 s; a mismatch exits non-zero naming both versions and never hangs (T11).
- **What still leaks, on purpose**: supervision is dora's `restart_policy`; dora sends below 4 KiB over TCP and above it through shared memory (`describe()` reports the transport per edge, it does not hide it); every host must run dora 0.5.0.

### 9.3 Attach: the IP-camera idea, same host in v0

- **Address**: `unix:$XDG_RUNTIME_DIR/like_keras/<system>.sock`, printed by `describe()` and `lk ls`. A client always passes an explicit address; `lk ls` with no argument lists that directory as a convenience, never as the source of truth.
- **Frames**: `u32 length | u8 kind | payload`. Kinds: `HELLO` (JSON: versions, describe hash), `DESCRIBE` (the datasheet), `SUB` (port), `DATA` (u16 port + LKF), `WRITE` (u16 port + LKF), `LEASE` (heartbeat), `REFUSED` (JSON: reason, holder), `CONTROL` (`activate` | `deactivate`).
- **Readers**: a new subscriber gets the cached latest value of each subscribed `Out` at once. Each client has a bounded send queue (16 frames); a full queue disconnects that client. The deployment never waits on a client.
- **Writers, the write lease**: one attach client at a time may write to the deployment's exposed inputs. The lease is taken by the first `WRITE` or `LEASE` and renewed by every `WRITE` and by the proxy's heartbeat (every `lease_s / 3`). Any other client's write gets `REFUSED` naming the holder, counted in `metrics.refused_writes.<port>`. When the holder is silent for `lease_s` (crashed, killed, slow), the lease lapses and the gateway **retracts** every input the holder wrote (§5.4): the controller then holds where it is (R5). The next client may take the lease at once (T5, T8).
- **CLI**: `lk ls [ADDRESS]` lists exposed ports with type, schema hash, policy and the dora version within 1 s; `lk top ADDRESS` shows every component's health and metrics, live, deriving STALE.
- TCP and other hosts are v1; until then `ssh -L` forwards the socket.

## 10. The reference consumer and the acceptance tests

`kpi/tasks/arm_cell/` (frozen, written by the ruler lane in this contract's API): `planner.py` (§4.6), `targets.py`, `arm_controller.cpp` (§6.2), `arm_controller_py.py` (`ArmControllerPy`, the same exposed ports over a Python twin), `fake_bus.{hpp,py}` (a 3.5 ms exchange, the board watchdog at 0.25 s into timeout mode, `BUS_LOCK`), and `cell.py` with three deployments of the same files:

| Deployment | What | The one line that differs |
|---|---|---|
| `target` | the controller in its own process (`lk-dora-host`), the planner in `main`, dora between | `backend=dora` |
| `same_box` | the C++ chain on its own SCHED_FIFO thread inside the Python process | (default `inproc`) |
| `fallback` | all Python, one process | `arm = ArmControllerPy(...)` |

Every test runs on the fake bus, with the rack unpowered or on one fixed cloud VM; the 24-core load is `kpi/load.py --cpu 24`. Each test counts only if it passes in every placement it names.

| Test | Placements | Setup | Pass |
|---|---|---|---|
| **A1 trajectory hand-off over dora, non-blocking** | `target` | The planner returns a 7-joint × 1000-sample `JointTrajectory` every 0.5 s for 60 s while the node ticks at 100 Hz | `forward` returns to the planner's group with no transport call on its thread: from `forward` returning to the next step's start p99 ≤ 1 ms; the controller starts each plan at the first tick ≥ its `header.stamp` (error ≤ 1 tick); sent = received; the node's tick-start jitter is unchanged (T3 limits) |
| **A2 the same planner in one process** | `same_box` | A1's load, `inproc` | Same, with the push p99 ≤ 0.1 ms; the RT thread never takes the GIL (asserted by a GIL-held-by probe) |
| **A3 the same planner, all Python** | `fallback` | A1's load | Same outputs as A2 (T1) |
| T1 Swap | all three, lockstep | Recorded targets | The same command on every plan tick, to 1e-9 rad |
| T2 Send cost | `target`, `same_box` | 1000 sends of 7 × 1000 while the node ticks | p99 ≤ 0.1 ms in-process, ≤ 1 ms over dora |
| T3 Isolation (10 min) | `target`, `same_box` | The planner spins pure Python with `gc.collect()` every 50 ms, under `kpi/load.py --cpu 24`; 100 Hz | Tick-start jitter p99 ≤ 0.2 ms, max ≤ 1 ms |
| T4 Boundary stall | `target` | `kill -STOP` the dora daemon for 4 s mid-trajectory | The trajectory finishes on time, then holds; 0 missed ticks; `InputStale` visible on `lk top` during the stall (attach does not go through the daemon) |
| T5 Planner crash | `target`; and the always-on form with an attached planner | `kill -9` the planner, restart it | The arm holds; the restarted planner commands again within 1 s |
| T6 Node crash | `target` | `kill -9` the node | Fake boards in timeout mode within 0.25 s; on restart `take_over`, no mode 0, no bare stop |
| T7 Exclusivity | `target`, `same_box` | Start a second node | Refused in `activate` before the port opens; exits non-zero having sent 0 frames |
| T8 Claim | always-on form, two attached planners | Both write at once | Only the lease holder's trajectories run; the other gets `REFUSED` (its proxy's health `error`, code `LeaseHeld`); when the holder stops, the inputs retract and the arm holds |
| T9 Overhead | C++ chain | Google Benchmark vs hand-written calls, plus the malloc hook | ≤ 100 ns per edge (criterion target; R12's floor is 1 µs); 0 allocations per tick |
| T10 Codec | Python ↔ C++ | `kpi/golden/*.lkf` | Bit-exact both ways; a hash mismatch refused at connect |
| T11 Version skew | `target` | A node or CLI on another dora version | A refusal naming both versions within 2 s; never hangs |
| T12 Introspection | `target`, `same_box` | `lk top <address>` | Shows every R14 metric |

The **always-on form** (R2) is a Deployment of the controller alone (`dep.place(arm, process="arm-controller", hz=100, ...)`, exposing `trajectory`, `state`, `command`), started under a systemd user unit; planners reach it with `lk.attach`. T5's attached variant and T8 use it.

Out of v0's acceptance (stay with the controllers lane): real-arm runs, the 1 h soak, rung parity of the C++ JTC (T13).

## 11. The KPI scoreboard (the ruler the build loop ratchets on)

`kpi/score.py` runs every measurement, writes `kpi/scoreboard.json` (the 12-number vector, the gates, the total), and compares it with the committed `kpi/baseline.json`. Each criterion scores `s = clamp((zero − x) / (zero − target), 0, 1)` (mirrored when higher is better); the total is `Σ wᵢ sᵢ` when every gate is green, else 0. The vector is always published beside the total.

### Gates (any red = 0, the change does not land)

| Gate | Pass | Measured by |
|---|---|---|
| Equivalence | identical output streams in one process, across processes and with the C++ replacement, on recorded inputs, in lockstep; sent = received | `pytest -q kpi/contract` |
| Fallback untouched | `arm_hold`, `pick_loop_v1`, `fivebar_run` byte-for-byte as today; `bam_rack_twin` tests pass with like_keras absent | `uv run --directory /home/bam/bam_ws/src/dev/bam_rack_twin pytest -q` |
| Real-time hot path | 0 heap allocations per tick over 100k ticks of the C++ chain; no lock shared with a non-RT thread | `build/kpi/alloc_probe` (gtest, `operator new`/`malloc` counter) |
| Lean core | ≤ 1 runtime dependency (`robot_msgs`); `import like_keras` loads no `robot_msgs`, numpy, dora, pyarrow or yaml | `python3 kpi/deps.py` |

### Criteria

| # | KPI (w) | Definition | Measured by | v0 target | Counter-metric (must not regress) |
|---|---|---|---|---|---|
| 1 | Consumer fit (15) | share of T1–T8, T12 passing in every named placement | `pytest -q kpi/consumer` | 9/9 | A1–A3 pass; the fallback gate |
| 2 | Speed (13) | p99 added over raw dora 0.5.0 (64 B / 4 KiB / 1 MiB / 7×1000, open loop at 1 kHz, Python and C++ senders, ≥ 5 interleaved A/B pairs, pinned to cores 20–21); per-edge cost vs a direct call; copies per hop ≥ 4 KiB and idle CPU; cold import | `kpi/bench_overhead.py --pin 20,21`, `build/kpi/bench_chain`, `python -X importtime` | ≤ max(10 µs, 5 %); C++ ≤ 100 ns, Python ≤ 1 µs per edge; 0 extra copies, CPU ≤ raw + 5 %; ≤ 20 ms | sent = received; throughput, CPU and time to first message reported beside latency; the RT → TX wake and the PyDLL path included |
| 3 | Black box (11) | share of reference components and Systems that name no peer, transport, System or Deployment; 0 edges in component files; the step runs with dora and pyarrow blocked; no request/response; no env or registry reads outside backends | `uvx --from import-linter lint-imports`, `kpi/blackbox.py`, `pytest -q kpi/blackbox` | 100 % | workflow tokens (criterion 4) may not drop by moving wiring into components |
| 4 | Succinctness (11) | public names (Python ∪ C++-only); widest signature; tokens of `kpi/tasks/*/solution` vs raw dora and plain Python | `kpi/surface.py --api --tasks`, `uvx griffe dump` | ≤ 8 / ≤ 30 names (v0 starts at 8 / 33); ≤ 6 params; ≤ 0.4× raw dora, ≤ 1.2× plain Python | cold-agent pass@1 ≥ 80 % (Sonnet 5.5, README + `help()` only, n = 3; reported) |
| 5 | Swap cost (9) | lines changed across every file to swap process, language, backend, host | `kpi/swap_cost.py` | 0 component/System lines, ≤ 1 Deployment line per swap | every variant passes equivalence; `describe()` prints the full placement (no hidden env or YAML) |
| 6 | dora insulation (8) | files naming dora outside `backends/dora` and `cpp/hosts`; wire owned by like_keras; nodes only; skew refused ≤ 2 s; conformance green on both backends | `grep -rIl -i dora src include --exclude-dir=dora`, `pytest -q kpi/conformance kpi/churn` | 0 files; 5/5 | v1 rehearsal on a cloud VM: diff outside the backend = 0 (reported) |
| 7 | Compactness (8) | first-party SLOC after `ruff format` / `clang-format`, generated code counted | `kpi/surface.py --size` | core ≤ 650, each backend ≤ 300, attach + CLI ≤ 250, C++ runtime incl. `dora_host` ≤ 850, generated views ≤ 100, total ≤ 2,450 (the criterion's limits are 700 / 350 / 900 / 2,500) | workflow size (criterion 4) and the lean-core gate catch complexity pushed into users or dependencies |
| 8 | Python + C++ reach (7) | mixed chain in and across processes; C++ needs no Python or ROS at runtime or build; one `.so` in 3 placements; bit-exact codec; ≤ 2 files and ≤ 10 non-body lines per C++ component | `pytest -q kpi/polyglot`, `kpi/surface.py --cpp-boilerplate kpi/tasks/cpp_gain` | 5/5 | the generated-header hash check stays green |
| 9 | Facilities (6) | 7 facilities on an empty-step component, each language, each backend, 0 user lines | `pytest -q kpi/facilities` | 7/7; facility SLOC ≤ 30 % | the alloc gate (no facility work on the RT path) |
| 10 | Testability (5) | twin swap in ≤ 1 line; 10 seeded lockstep runs hash-identical; replay bit-exact; a component tested alone | `pytest -q kpi/twin` | 4/4 at ≥ 10× real time | no wall-clock sleep in any test (`kpi/blackbox` scans) |
| 11 | Network attach (4) | a process started 1 s later lists ports ≤ 1 s, receives `state` ≤ 1 s, writes under the lease, dies without hurting the node, via an explicit address | `pytest -q kpi/attach` | 4/4, same host | T3 jitter unchanged with 3 slow clients attached |
| 12 | Wiring checks (3) | the ~20 frozen mis-wirings rejected before any process starts, each naming `path.port`, the fix and `file:line` | `pytest -q kpi/miswire kpi/validgraphs` | 100 %, 0 false positives | any false positive scores 0 |

### Land rule

- All gates green and the total ≥ the committed baseline.
- No criterion falls by more than its noise band, unless the commit carries `KPI-tradeoff: <criterion> <old>→<new> because …` and the total rises by ≥ 2.
- Timing criteria run as ≥ 5 interleaved A/B pairs and ratchet on the conservative edge of a bootstrap 95 % CI. Results from different hosts are never compared.
- A builder diff that touches `kpi/` is rejected. Consumer friction (`docs/friction/NNN.md`) becomes new frozen tests through the ruler lane.

## 12. Milestones and lane order

| Step | Who | Lands | Exit (green on the scoreboard) |
|---|---|---|---|
| M0 (barrier, alone) | ruler; robot_msgs | `kpi/` complete and committed; `robot_msgs` facility types and public `adopt` | the scripts run and report the empty repo as 0; golden bytes generated by the independent encoder |
| M1 (barrier: the API) | core | Python core, `inproc`, codec, record/replay, lockstep, generated C++ views | gates lean core and equivalence (Python, inproc); criteria 3, 4, 10, 12; facilities (Python); A3 |
| M2 | cpp | `lk.hpp`, `abi.h`, RT thread, C ABI, `inproc` native via `PyDLL` | gate RT hot path; `bench_chain`; T1, T2, T3, T7, T9, T10 in `same_box`; A2 |
| M2′ | controllers lane | ports its chain (today on raw dora: `mcn/chain.hpp`, `handoff.hpp`) onto `lk.hpp` in `same_box`; files friction notes | its own twin tests green |
| M3 | dora | `emit.py`, Python host, `lk-dora-host`, gateway, attach, `lk ls`/`lk top`, skew | conformance on both backends; T1–T8, T11, T12 in `target`; `bench_overhead` A/B; A1 |
| M3′ | controllers lane | `target` on the real controller `.so` (fake bus first, then its own sim gates) | the consumer's acceptance on its fake bus |

The controller lane's current raw-dora node (C node API, a timer-driven single I/O thread, the `RMSG` byte frame in `mcn/wire.hpp`) is the consumer baseline for criterion 2's A/B. When it ports, `wire.hpp`'s frame gives way to §7 and its dora `main` to `lk-dora-host`. Its `handoff.hpp` (triple buffer, SPSC ring, retired-plan ring) is the shape of §5.1's slots and may be lifted into `lk.hpp` with credit.

## 13. Out of scope for v0

- **Network**: TCP/LAN attach, authentication, discovery of any kind; zenoh, iceoryx2 and ROS 2 backends; dora 1.x (rehearsed on a cloud VM, not shipped).
- **Messages**: `JointCommandSequence` and any type with tuples of messages or unions (v0.1); Rust components; message types defined by like_keras (never).
- **Runtime**: live parameter changes (a change is a rebuild); a lifecycle data port; a supervision API (dora's `restart_policy`, systemd outside it); hot-swapping a `.so` without a restart; Python in a SCHED_FIFO group; more than one native `.so` per process; a live two-host run (the swap is compiled and line-counted; the run is v0.1).
- **Tooling**: MCAP chunking, compression and indexing; a graph viewer (Clank's job); Windows.
- **Acceptance owned elsewhere**: real-arm runs, the 1 h soak, rung parity of the C++ JTC.

## 14. Decisions taken in this contract (each reversible)

| # | Decision | Why | Undo |
|---|---|---|---|
| D1 | Base P1, C++ authored in C++ (not P3's Python-declared, generated C++) | P3 puts Python on every C++ build host and inverts consumer spec (b) | Take `design/2026-11-15/proposal-P3-spec-compiler.md` as the base; §5 and §7 carry over |
| D2 | Attach is same-host only (unix socket) in v0 | No vault design for LAN attach yet; criterion 11 weighs 4 | Move ~5 weight to criterion 11 and add TCP to §9.3 |
| D3 | Python wiring is subscribe-direction kwargs only (`add(..., state=arm.state)`, `wire(c, **inputs)`) | Zach's settled form; every proposal had dropped it | Add `System.wire(out, *ins)` beside it |
| D4 | 33 public names, 3 over target, for `take()` (new-or-null without pointer identity), `replay` and `metric` | Each one serves a consumer test; the ratchet lowers the count | Drop any of the three and accept the lost test path |
| D5 | Arbitration is a write lease at the attach gateway, not a `Claim` message type | A claim message only works if every trajectory names its sender (stringly `header.meta`) | Add `robot_msgs.control.Claim` and an exposed `claim` input |
| D6 | dora's cxx API for C++, dora's own Python package for Python | The C API is unsound with two threads and reads only `UInt8`; one compiled edge under every Python process (P4) taxes the vanilla-Python goal | Route Python's dora I/O through `lk-dora-host` (P4's edge) |
| D7 | `fifo`/`cpus` ignored (and reported) on Python groups rather than refused | Keeps the Python↔C++ swap one line; nothing unsafe is applied | Refuse them in §4.3 and accept 2-line swaps |
| D8 | C++ message views live in like_keras, not `robot_msgs` | They are spans into like_keras's wire layout | Move the generator to `robot_msgs.cpp_gen` when a second C++ consumer appears |

## 15. Amendments (2026-11-15, dispatcher, after the M1 and M2 friction)

The frozen text above stays as written; where an amendment below contradicts it, the amendment wins. Each one answers a friction note in `docs/friction/` and is reversible.

| # | Amends | Decision | Why | Undo |
|---|---|---|---|---|
| A1 | §12 M1/M2 exits, criterion 3 | Criterion 3 is judged in full at **M2's exit**. At M1 it was the Python blocked-step rows, the static scan and import-linter. The ruler moves every module-level `from like_keras.backends import dora` in `kpi/` into the function that builds the dora deployment (`kpi/tasks/arm_cell/cell.py`, `kpi/tasks/arm_cell/swaps/*/*/deploy.py`), as `kpi/tasks/relay/solution/relay.py` already does. | The C++ rows need M2's `.so`. The `ArmControllerPy` row was red only because the ruler imported the module its own blocker refuses (contract-004 §1, ruler-002 §2). | Restore the module-level imports and score criterion 3 at M3 |
| A2 | §1 ownership, §12 M1 | Ratified: the capability-only stand-in `src/like_keras/backends/dora/__init__.py` that core landed at M1. Lane dora owns that file and replaces it whole at M3. | `kpi/validgraphs` calls functions that import the backend, so the module must import before M3 (contract-003 §1, contract-004 §3). | Delete the stub and move the two validgraph cases to M3 |
| A3 | §12 M1/M2 exits, criterion 9 | Facilities `introspection`'s `lk ls` step moves to **M3's exit**. M1 and M2 must pass the other six facilities on python-inproc and cpp-inproc. | `like_keras.cli` and the attach socket are lane dora's (contract-004 §2). | Put the step back in M1 |
| A4 | §7.4 | The bound reads "about 1.1 KiB at `kMaxJoints = 16`" (ServoState 1104 B, ServoCommand 1128 B). The layout is unchanged. | Sixteen `std::string_view` names and the optional arrays cost what they cost, and the ruler's C++ pins the member spelling. A 1.1 KiB copy at 100 Hz is nothing (contract-003 §4). | Ruler edits `jtc_core.hpp:106`, `fake_bus.hpp:155,181`; core emits `std::span<const std::string_view> name` (864 / 888 B) |
| A5 | §11 criterion 7 | The targets **stay** (total ≤ 2,500 scores 1, total 5,000 scores 0). M1 and M2 came in over them: core 1,190 SLOC, inproc about 670, the C++ runtime 1,500. A compaction milestone, **M4**, follows M3 (below). It may generate the per-type codec tables from `codec.py` into the committed views. It may also replace the `LK_PARAMS` JSON parser with a flat `key=value` string, provided `LK_PARAMS(Type, ...)` and the Python call site stay as §6.1 and §4.5 show them. | Compactness is one of Zach's three named KPIs; moving the target to fit the code would grade the build on its own output (contract-005 §1). | Raise the targets in §11 and drop M4 |
| A6 | §5, §6.3, §8, §9 | Ratified: the readings in contract-003 (the backend protocol; `attach`'s name; the process-name rule over every `like_keras.backends` module; lockstep visibility; recording topics; health codes incl. `WarningLogged`; adopt-on-receive) and contract-005 §2-5 (facilities as the extra out ports `log`, `health`, `metrics`; `lk_push(box, port, NULL)` retracts; `lk_describe()` builds from default `Params` with no activation and no I/O; the queue-ring, string-arena, FIFO-refused and `kMaxJoints` readings). | Each fills a gap the contract left without contradicting it. | Amend the specific reading |
| A7 | `kpi/` (the ruler) | The ruler lane makes one amendment commit ("kpi: M0.1"), and from then on that commit is the frozen ruler. It contains: ruler-001 (`score.py` runs `bench_overhead.py` through `kpi/run.py`'s private-namespace wrapper and passes `--pin 20,21` in the timing tier; a valid graph that does not pass counts as a false positive); ruler-002 §1 (the twin's ≥ 10× speed check gets its own test id, marked `timing`; the default tier keeps the ten-hash determinism check and asserts ≥ 10× on CPU time); §2 (= A1); §3 (`emitter`/`build` move out of the module that imports the pyarrow oracle); §4 (`surface.py` records class signatures as `<name>.__init__`); ruler-003 (`test_health` accepts `warn/Overrun` beside `ok` in the default tier; the `ok`-when-unloaded half moves to a `timing`-marked twin); ruler-004 §1 (T10 exposes the echo box's unwired inputs) and §2 (A2 lists native threads while the deployment runs). Every change adds or corrects; none weakens what a test asserts in the tier where it can be judged. | Each defect is a ruler bug a builder may not fix; all were reproduced by an independent verifier. | `git revert` the M0.1 commit |
| A8 | §12 exits, criterion 4 | Before M3, criterion 4 is judged as **measured and not regressed** (0.6866 at M1 and M2), not against its v0 target. | Its workflow part cannot rise before M3: relay's reference solution runs only on dora, and the ruler froze pipeline's solution tokens (M1 verifier, round 4). | Judge it against the target at every milestone |
| A9 | §6.3, §8 (contract-005 §2 as ratified in A6) | Ratified: each native box's metrics round starts with one box-level record, path `""` (the host names it the box's own path), carrying the whole step's standard names plus `drops.log` and `unreleased`. That path has metrics and never health, so `lk top` and every observer must not mark it STALE. | It is where counters that belong to no one component get published (M2 verifier, round 1). | Drop the record and attach the two counters to the first child |
| A10 | §5.5, §8 | Under lockstep, every facility record (health, metrics) is stamped at the facility tick, its publish time on the logical clock, in **both** languages: `inproc` re-stamps a native box's records, and `uptime_s` shifts by the same amount. A Python ↔ C++ swap then changes no facility stamp. Owner: lane core/cpp, landed with the consumer-friction fixes; `tests/test_native_facilities.py` follows. | Today C++ stamps the last step's time (0.98, 1.98 s) and Python the tick (1.0, 2.0 s), so a swap shifts the stamps by one period (M2 verifier, round 2). | Accept the one-period shift and document it |
| A11 | §1, §4.3, §8, §9.3 (contract-006 §1-3) | Lane core makes three changes so attach works: an `In` marked `optional` (every attach-proxy input) may stay unwired and gets no slot; `health.code` comes from the component's state (`LeaseHeld`), defaulting to `Exception`; and the backend protocol gains `run.subscribe(leaf, port, sink)` as the one seam that attach, `lk top` and the dora Python host subscribe through (replacing `run._box(leaf).sinks`), kept through M4. | T5 `attached`, T8 and three of criterion 11's four tests fail at `describe()` without them. | Revert the three changes; T5/T8 return to red |
| A12 | §5.5, §6.4, §9.2, §9.3 (contract-006 §4-13) | Ratified: §6.4's dora call list gains `event_as_arrow_input_with_info`, `new_metadata`, `Metadata::set_int`/`get_int` and the metadata overload of `send_arrow_output` (everything §6.4 bans stays banned). §5.5 under dora: frames carry `lk_t`, and the last frame of a step, or an empty one, carries the sender's promise `lk_h`. Also ratified: the acknowledged hello handshake, `<process>.host`, `start()` returning once every node has activated, the gateway writing recordings and ending lockstep runs, `hz` required for a native group under dora lockstep, the attach server's own records, and `dataflow.yml` written as JSON. | Each fills a gap or fixes an unbuildable line without changing a component's code. | Amend the specific reading |
| A13 | §6.4, T11 | The init watchdog stays 2 s: T11 needs a skewed daemon refused within 2 s, and before `init_dora_node()` returns a slow peer and a skewed daemon look the same. Exit 4 therefore means "a peer was slow or the daemon is skewed"; the timing tier reports how often a healthy start comes near 2 s. | Splitting the barrier from the skew check needs a probe dora 0.5.0 does not offer (contract-006 §6). | Bound the barrier at 10 s and accept a slower T11 |
| A14 | `kpi/` (the ruler) | A second ruler amendment, "kpi: M0.2", becomes the frozen ruler. It contains: ruler-005 (a `realtime=False` half of `test_health`, and of the facility fixture, for every inproc combination; strict `ok` under lockstep); ruler-006 §1 (`test_clients_cannot_hurt_the_node` compares against a no-client baseline taken just before it, e.g. ≥ 0.9 × the baseline's ticks and a max gap ≤ the baseline's + 20 ms) and §2 (T5's 1 s bound moves to the timing tier, and the default tier asserts the hold plus commands again within 5 s); the two default-tier real-time conformance bounds the M2 verifier saw flake (`test_now_is_scheduled_time`, `test_forward_exception_goes_error`): their absolute wall-clock halves move to the timing tier; and the reference cell's guard (`kpi/tasks/arm_cell/guard.hpp` and its Python twin) **recovers instead of latching**: after a runaway hold it accepts the next plan that starts within the start tolerance of the measured position, and it logs the event (Zach, 2026-11-13: robots recover, they don't stop). Every change adds or corrects; nothing weakens what a test asserts in the tier where it can be judged. | Each is a ruler defect a builder may not fix, measured by an independent verifier or a builder on this host. | `git revert` the M0.2 commit |
| A15 | `kpi/` (the ruler), ruler-006 §1 | The next ruler commit makes `test_clients_cannot_hurt_the_node` compare against the **worse of two no-client windows** (one before the bad clients, one after), keeping 0.9 × ticks and + 20 ms on the max gap. Until then a failure of that one test on this host is read as host noise, never as a lane failure. | M0.2's single-window baseline still failed 2 runs in 12, and two no-client windows back to back broke the gap rule 1 time in 8 (ruler lane, M0.2). | Keep the single window |
| A16 | §7.4 (consumer-001) | Sample-major C++ views (`rm::JointTrajectory`) carry `joint_names` (`std::array<std::string_view, lk::kMaxJoints>` + count) pointing into the received buffer, valid for the step. Lane core's generator. | A C++ controller must map a plan by name, not by column order; a reordered plan moved the wrong boards. | Drop the field; map by order |
| A17 | §5.1, §6.1, §6.3 (consumer-002) | `In<T, Converted>`: a C++ input may name a conversion type with a static `Converted from(const T&)`. like_keras calls it on the **pushing** thread inside `lk_push` (allocation allowed there), hands the RT thread a pointer, and retires it through the graveyard when the input moves on. No new public name. This is the raw node's PlanMailbox, lifted. | A latest view dies under a component still using it, so every plan was copied on the RT thread. Choosing the host-side conversion over a `keep()` pin keeps O(N·J) work and validation off the RT thread. | `In<T>::keep()` pins instead |
| A18 | §5.7, §6.4 (consumer-003) | SIGTERM and SIGHUP end a deployment the way SIGINT does: `Deployment.start()` installs handlers (when none is installed) that request `stop()`, `lk-dora-host` takes them on a `sigwait` thread that calls `lk_stop`, and the facility ports are drained once more after the last `deactivate`. | Every component's `deactivate` (the controller's hand-back) must run on the ways a process is usually ended. | Leave signal handling to the application |
| A19 | §5.1, §6.1, G12 (consumer-004) | The RT thread's scheduling ladder is the library's: SCHED_FIFO, else rtkit's SCHED_RR (requested from a host thread before the loop starts), else SCHED_OTHER, reported in the box's metrics; when rtkit grants, RLIMIT_RTTIME is set soft < hard and SIGXCPU demotes instead of killing (the raw node's sentinel, lifted with credit). `mlockall` stays limited to a dedicated controller process (G12). No hook for components. | The real arm's host has no rtprio limit and rtkit caps grants; the raw node needed six rounds to make this safe, so it belongs in one place. | An `on_rt_start()` hook; components bring their own ladder |
| A20 | §3, §4.1, §6.1 (consumer-005) | `period()`: a component reads its group's period in seconds (0.0 when rate-less), from `activate()` on, in both languages. One new public name (C++ and Python), accepted against criterion 4. | A controller must refuse at open time when one bus exchange cannot fit in its tick. | A field in the params `activate` sees |
| A21 | §4.2, §8 (consumer-006) | A Python `lk.System` has `log`, `health` and `metrics` ports that carry every inner component's records with their full paths, as a native box's do. | A Python ↔ C++ swap must not change how the chain's facilities are read. | Read facilities per child |
| A22 | §3, §6.1, §8 (consumer-007, A11) | `health(level, code)` in both languages, held until called again; it replaces A11's internal `state.code`, and health reports the worse of the component's level and the facility's own. `log.error` sets health `error` / `ErrorLogged` until an `ok` round with no error logged. The C++ `Log` takes `%s` arguments that are string literals (no allocation). One new public name. | A refused or braked chain read `warn` for one second, then `ok`. | Errors only through the log |
| A23 | §6.1, §7.2 (consumer-008) | A C++ `In` may be optional (`InOpts{.optional = true}`): unwired is legal and reads `nullptr`; `describe()` lists it; an attach client may write it (A11 in C++). A guard's verdict is a `robot_msgs` `DiagnosticRecord` (no new type): `header.stamp` = the judged state's stamp, level `error` means stop, the code names why. | The guard deadman and stop/brake requests must be portable; the vocabulary stays small (robot_msgs owns types). | Add `robot_msgs.control.GuardVerdict` |
| A24 | §6.1 (consumer-009) | `LK_PARAMS` reflects `std::vector<double>` and `std::vector<Nested>` of an `LK_PARAMS` aggregate (filled at `lk_create`, never on the RT thread), and `describe()` shows every row; an unknown key in a row is refused naming `rows[2].key`. | A per-joint table is the controller's config, and the datasheet must show it. | Keep the `.ini` path |
| A25 | §4.1 (consumer-010) | `lk.In(T, fresh=True)`: `forward` gets `None` for that input unless a value arrived since the last step. An option, not a new public name. | Python needs the new-since-last-step signal C++ `take()` has; guessing by identity differs under a swap. | Keep identity guessing |
| A26 | inproc, T2 (consumer-011) | The Python export of a message is cached per type (node layout, counts, formats) or built in C (`lk_export`), so a 7 × 1000 plan's push stays near `lk_push`'s cost; T2 reports export and `lk_push` apart. | A2's 0.1 ms push budget was spent in Python, not in the library's C side (0.17 ms vs 0.013 ms). | Leave the export as it is |
| A27 | `kpi/` (the ruler) | A third ruler amendment, "kpi: M0.3", becomes the frozen ruler before any A16-A26 code lands. It contains: A15's two-window attach baseline; ruler-007 §2 (T11's hang case checks "did not answer"); and one new frozen test per consumer note 001-011, as each note's "New ruler test" describes and as A16-A26 decide. Each new test must fail on today's code (or skip only where its feature does not exist yet, failing once the feature lands half-done) and is never weakened later. | Consumer friction becomes frozen tests through the ruler lane (§11 land rule), committed before the fixes they judge. | `git revert` the M0.3 commit |
| A28 | §6.3, §8, `cmake/like_keras.cmake` (consumer-012, consumer-013) | Library fixes, no surface change: every stop of a native box drains its log, health and metrics once more after the last `deactivate()` (not only on signals, cf. A18); and `lk_component` links each component library with a version script so it exports only the `lk_*` C ABI. | A component's last words were lost, and a component library exported every static library it linked plus like_keras's own `std::` symbols, so two components could interpose. | Leave both as they are |
| A29 | `kpi/` (the ruler), ruler-008 | The next ruler commit moves the A16 test's trajectory source to module level, so its `[dora]` case can be rebuilt in another process as §4.1 requires. Until then that one case is a ruler defect, never a lane failure. | §4.1 forbids rebuilding a class defined inside a function in another process; the library is right to refuse it (lane core, `tests/test_trajectory_names.py` passes both placements with a module-level source). | Keep the case and accept it red |
| A30 | §6.3, §9.2, §8 (contract-007) | Ratified: a host marks a queue input it wires by retracting it once before `lk_start`, so an exposed optional queue gates only when wired; a dora `stop()` signals native nodes first (SIGTERM to `lk-dora-host`, pid checked against its `started` marker), waits up to 10 s for their `drained` marker, then stops the rest; a native box's log port is drained after every step under lockstep and every 0.1 s in real time (health and metrics stay at 1 Hz). Lines logged in `deactivate()` reach recordings and attach, not reader components, in both languages alike. | These keep a Python ↔ C++ swap equal for readers and make the final drain reach live readers under dora (library verifier, round 1). | Amend the specific reading |
| A31 | §6.1, A17 (consumer-014) | A conversion may see its owner: `static Converted from(const T&, const Owner&)`, where `Owner` is the component class declaring the input; like_keras calls it only between `activate()` and `deactivate()` and the owner may only read what it set before `activate()` returned (params, config built there). The message-only form stays valid. | A conversion that needs the chain's config needed a process-wide global, so two chains could not share a process. | Message-only conversions |
| A32 | §4.1, A23 (consumer-015) | `lk.In(T, optional=True)`: unwired is legal, `forward` gets `None` for it, `describe()` lists it — A23's meaning in Python. An option, no new name. | The Python fallback had to set a private attribute to mirror the C++ verdict input. | Keep the private attribute |
| A33 | §6.3 (consumer-016) | `lk_describe()` prints a non-finite params default as `NaN`, `Infinity` or `-Infinity` (what Python's `json` and `strtod` read), and `lk.native()` reads them back. | A component's natural "NaN = off" default broke `lk.native()`. | Forbid non-finite defaults |
| A34 | §4.4, §5.7, §9.2 (consumer-017) | A refused `activate()` is final under dora too: the host writes its `refused` marker and exits with a code dora does not restart, and `Deployment.start()` raises naming the refusal and stops the dataflow, in real time and lockstep alike. | A refused controller was hot-restarted 30-100 times a second and `start()` reported success. | Keep restarts and report refusals only in health |
| A35 | §6.4, §9.2, A19 (consumer-018) | The dora boundary gets the raw node's treatment: `lk-dora-host` raises its RX/TX threads, the dora threads of its process and its private daemon to rtkit SCHED_RR below the RT thread's priority, through A19's ladder, with the raw node's proven rules lifted with credit (realtime only while needed, paused around a peer's disconnect, every grant demoted at stop, no grant outliving stop); it reports `io_sched_policy`, and it counts per exposed `Out` the steps that never went out and the worst gap between sends. Exit: on the same twin scenario, `target`'s states lost at the subscriber and hand-off p99 are within noise of the raw-dora node's (the consumer's `ab_compare.py`). | `target` lost 2-3 % of states (raw: 0-0.1 %) with a hand-off tail ~10x the raw node's, because only the RT thread was raised. | Accept the gap and document it |
| A36 | §9.3, T8, D5 (consumer-019) | The attach write lease is per exposed input, not per socket: a planner holding `trajectory` and a guard holding `verdict` lapse and retract independently. T8 is unchanged for two writers on one input. | A guard in its own process could not send verdicts while a planner held the lease. | One lease per socket |
| A37 | A28, A30 (ruler lane, M0.4) | Under a plain real-time dora `stop()`, a **Python** node's deactivate log line and offline health reach live readers and the recording as a native node's do: the stop order of A30 includes the Python hosts. | M0.4's probe: a Python box's line reached neither (3/3), a C++ box's reached both. | Accept the asymmetry |
| A38 | `kpi/` (the ruler) | Ruler M0.5 freezes one test per A31-A37 before the code lands (each fails on today's library), including the consumer's A/B as a frozen default-tier check for A35's accounting and policy report and a timing-tier check for its "within noise of raw dora" exit. | Consumer friction becomes frozen tests before the fixes they judge. | `git revert` the M0.5 commit |
| A39 | A34, A30, A37 (contract-008) | Ratified: under dora 0.5.0 (which restarts on any exit under `restart_policy: always`) a refused node marks its refusal and holds its process, sending nothing, until dora's Stop, then exits non-zero; `Deployment.start()` stops the dataflow at once. A real-time `stop()` signals, in waves, every node whose outputs another component's node reads, upstream first (in a cycle, native nodes first), waiting for each wave's `drained` marker; a signalled node waits up to 15 s for dora's Stop. A34 and A30 read accordingly. | Exit codes cannot stop dora 0.5's restarts; readers must outlive the node whose last words they need. | Use `restart_policy: on-failure` and exit 0 on refusal |
| A40 | `kpi/` (the ruler), ruler-009 | The next ruler commit makes `conformance::test_activate_raising_sends_nothing[dora]` expect `start()` to raise naming the refusal (as A34 decided), keeping its no-data-frame assertion. | The M0 case expected `start()` to return; A34 forbids that. | Keep the M0 case and accept it red |
| A41 | §4.4 `describe()`, §6.3 (consumer-020) | A native box's `describe()` lists every `LK_PARAMS` field with its default, overlaid by the config given, as a Python component's does (`lk.native` already reads the defaults from `lk_describe()`). | The datasheet must show the controller's whole configuration in both languages. | Show only the given config |
| A42 | §6.3, §8, A17/A31 (consumer-021) | A push the box refuses (a conversion that throws, a push outside the activate/deactivate window, more than `kMaxJoints`) is counted per input as `refused.<port>` in the component's metrics and logged on the box's log port (the first, then rate-limited), in both hosts. | A refused plan was counted nowhere, while a library comment claimed it was. | Keep stderr-only reporting |
| A43 | `kpi/` (the ruler) | Ruler M0.7 freezes one test each for A41 and A42 before the code lands. | As A27/A38. | `git revert` the M0.7 commit |
| A44 | A24, A41 (library verifier, round after A31-A42) | A given row of a params table is filled from the row type's **member defaults** (a value-initialized row), never from the default table's row at the same index; `describe()` lists each given row filled in the same way (so `lk_describe()` exposes each table's row defaults). The datasheet is then exactly what the box runs. | A partly given row ran the default row's values at its index while `describe()` showed the row as given (both backends). | Refuse a row that does not name every key |
| A45 | `kpi/` (the ruler) | Ruler M0.8 freezes a test for A44 (a partly given row: what the box runs equals what `describe()` shows, both backends) before the fix lands. | As A27. | `git revert` the M0.8 commit |
| A46 | §9.2, A35 (consumer-022) | Not decided in v0: under `target` a Python subscriber stalls 60-130 ms every 2.000 s (nothing lost; the box's worst send gap stays 12-23 ms), traced to the private dora daemon's main thread running ~50 ms at RR 5 each time. Root cause and fix move to the next track with M4 and the timing tier; until then an attached guard's deadman stays at 1.0 s, not the raw node's 0.25 s. | The cause is not yet known, and v0's exits do not depend on it (A35 is within noise at load 8-17 on both measures; the consumer's set at load 10-23 missed hand-off p99 by 0.4 ms). | Decide it now in another round |
| A47 | `kpi/` (the ruler) | Ruler v2, plumbing only: it measures what v1 measures, with v1's test ids by default. One backend switch, `--backend NAME` / `LK_BACKEND` (`kpi/support/backends.py`, idea I-002), from which every backend-parametrized test takes its backends, so a new backend runs the same tests with zero test edits; and `kpi/run.py`'s private runtime directory at `$XDG_RUNTIME_DIR/lk-XXXXXXXX` (else `/tmp`), with an assert that the longest attach socket fits in 107 bytes (I-009). | From a checkout with a long path every attach socket failed ("AF_UNIX path too long", 14 dora ids), and each test file named its backends itself. | `git revert` the ruler v2 commit |
| A48 | §3, §4.2, §4.4 (the API) | **The API is v0 plus two additive forms, the default pick of five proposals (P1 + P5, 2026-11-25), pending Zach's confirmation.** P1: inside `with lk.System(...)`, calling a component with ports wires it (children named after their variables); outside a block the same call runs it; plus `System.summary()`. P5: a role is a component with ports and no `forward`; `Deployment(..., bind=...)` picks what runs in its place, by role class or node path, each binding checked against the role's ports and shown in `describe()`. `add`/`wire`, §5 semantics, both backends and the C++ API are unchanged; 34 public names (v0: 33), 8 top-level. | His prior designs (`comp1(buzz=comp2.o.fizz)`, 2025-12-03; "first define then wire") and his Nov 25 note (wire it like a neural network; sim then real with one line). Proposals, scoring and prior work: like_keras_agent `proposals/api/`; prototype evidence: its `solutions/api-p1p5/` (ruler untouched, contract/conformance/blackbox/miswire/validgraphs identical to `main`). | `git revert` the A48 merge |
| A49 | §11 gate *fallback untouched*, `kpi/` (the ruler) | **Ruler v2.2 (idea I-012): the gate measures like_keras's effect on the robot's existing Python path, not bam_ws's test health.** It is judged at one pinned bam_ws commit (`06424132b`), with `kpi/fallback_manifest.json` re-recorded from a clean checkout of it: (1) `arm_hold`, `pick_loop_v1`, `fivebar_run` byte-for-byte as recorded, in that checkout and on every VM of the run; (2) bam_rack_twin requires no like_keras; (3) **differential suite**: bam_rack_twin's whole suite at the pin gives the same outcome for every junit testcase (passed / failure / error / skipped) without like_keras importable and with the scored commit's like_keras installed into the same venv (`--no-deps`; nothing else in the venv may differ). A test red in both arms is bam_ws's own. A test whose outcome differs is rerun 3 times each way, arms alternating in one venv (`kpi/fallback_confirm.py`), and counts as like_keras's unless an arm then shows the other arm's outcome: two runs of the pin without like_keras differed on 2 of 7,795 tests (both timing tests), so strict identity would be red on noise. A like_keras effect that shows only some of the time is reported, not separable from such noise. The arms run as two 8-shard cloud dispatches (`kpi/fallback_shard.py` per VM, payload from `kpi/fallback.py --payload`); `score.py --fallback-runs` passes their collected shards, and a missing, duplicated, timed-out or foreign shard (other commit, split, bytes, runner or like_keras) is red. Moving the pin is a ruler change (`fallback.py --record`). | At bam_ws `origin/main` the suite was red (7,174 passed, 78 failed, 1 error) from bam_ws's own drifted tests, absent `/archive` data and a package missing from bam_rack_twin's lock, and the three files had changed in 38 commits since M0: the gate could not pass whatever like_keras did, and it passed v0's file check only because its root was a local `main` 2,046 commits behind. | `git revert` the A49 commits (the M0 manifest and `fallback.py --suite` return) |
| A50 | §7.4, A4 | The generated C++ views lay out every wire child: nested messages (`GroundTruth`, `JointLimits`), `Mapping[str, str]` and `Mapping[str, float]` and a plan's channels as `rm::Map`, `ServoCommand.mode`; the visitor list moves from `cpp/src/abi.cpp` into the generated headers; the generator refuses a child it cannot lay out. A4's bound becomes ServoState 4792 B, ServoCommand 2424 B (each `Header` holds 32 meta entries, 1 KiB). | The views had dropped `ServoState.truth` (robot_msgs c72d664) while stamping its hash: a C++ ServoState reached Python one child short ("zip() argument 2 is shorter than argument 1"), and the arm box's bind was refused. | Revert the commit; the views go back to leaving maps and nested non-Header messages Python-side |
| A51 | §7.1, §13 (examples/bam_fb_arm) | **`JointCommandSequence` is a port type.** A field typed `Any`, or a union of messages, is a utf8 child (`u`) carrying robot_msgs' own JSON of its value (`to_dict`, read back by `from_dict` through its `"_type"` key): `JointCommandSequence.steps` is a list of such children, one per step, and the rest of the type keeps its Arrow layout. The schema hash is unchanged in form (the child is `u`). NaN and infinities are written as Python's `json` does, so a NaN payload is not kept inside a JSON child. Every path carries it: LKF (attach, recordings), the native export (`inproc._export`) and dora's Arrow (`host.to_arrow`). No C++ view is generated for it (not a §7.2 type): a native box would read the JSON text. | The arm's skills send JointCommandSequences; with no layout, a deployment refused every port of that type when it built its datasheet, and the example had to wrap it in a Python dataclass, which no process boundary would carry. | Revert the commit; the type is refused again and a plan needs a wrapper |
| A52 | §4.2 (a System called or updated with values), A21, A25 | **An eager step delivers what a placed run delivers.** One slot per input whatever its writers: a latest input holds the newest write, a queue input each message once in the order sent (drop-oldest past `n`), and a leaf with wired queue inputs steps once per message of each, as a rate-less group steps, never on a held one. A log record reaches the components wired to read its `log` port in the step that logs it (path, tick, level and message equal to a lockstep run's). `update()` still returns each exposed output's newest value, produced this step or earlier. health and metrics are still not published by an eager step (no clock: `now()` is 0.0). | The example's logger, fed by `batch_wire`, filled only when placed; and a fan-in read one writer. | Revert the commit; eager steps go back to latest-only reads and repeated outputs |
| A53 | §4.2, §4.3 check *twice* | **Several writers into one input on a plain call, `add()` or `wire()`: a list of ports**, `recorder(image=[overhead.image, front.image])`. It is `batch_wire`'s fan by input name, with its semantics (A52): each writer's messages, in send order. Binding an input a second time is still refused, and the refusal names the list form. A list holding anything but ports is refused naming it; inside a typed System's `__call__` a list may not hold the system's own input. | Two cameras into one recorder input needed one input per camera, while `batch_wire` already fanned in by output name. | Revert the commit; a list is refused as a value again |
| A54 | §4.1 (Params), §3 | **A component nests a `Config` and a `State`.** `Config` is the new name of `Params`: a frozen dataclass, `self.config` (the same object as `self.params`, kept so existing code runs; declaring both is refused). `Component(config=...)` takes a whole Config (what calibrate returns), refused beside field keywords; the generated signature still lists the fields only. `State` is an optional dataclass of what the component carries tick to tick: `self.state = State()` at construction (every field defaulted, else refused). With a State, everything else on `self` is a resource made in `activate()`: once the outermost activate returns, setting another public attribute is refused naming the fix (deactivate lifts it), and a port named `state` is refused (ports carry their meaning). `like_keras.system.snapshot(x)` deep-copies a component's State, or a System's `{leaf path: State}`; `restore(x, saved)` puts it back (into another copy of the System too), after activate if not yet active; an unknown path or a State of another type is refused. A System may not declare a State. `config` and `State` join the reserved member names. Python only: C++ `LK_PARAMS` is unchanged; state does not cross processes in v0. Not top-level names: the count of §3 is unchanged. | Zach, 2026-11-29: "Each Component should yes have a Config inside of it. and then also a Internal State ... so its super clear exactly what are the things we are carying voer"; the config-state round (like_keras_agent proposals/config-state, C1). | Revert the commit; Params alone again, state on self untyped |
| A55 | §4.4 (Deployment), §3 | **`Deployment(system, ..., *, scene=None)` and `dep.reset(scenario)`** (revised 2026-11-29: the scenario left the constructor). `scene` is the world the robot is put in, any value (a SceneDescription type comes later): kept as `dep.scene` and in the datasheet as `"scene"` (JSON, else its repr); nothing pushes it into components (the mind gets it as Config). A scenario (start state, item stream, events, scoring) is not part of the deployment: `dep.reset(scenario)`, Gym's `env.reset()`, puts the same deployment into it and returns the deployment (`dep.reset(PILE_OF_12).start(until=120)`); `reset(None)` clears it; `dep.scenario` reads it; it is never in the datasheet, so a reset changes no hash. It is sim-only: refused (`ValueError`, PROBLEMS `scenario_real`, at reset and again at describe/start; a refused reset leaves `dep.scenario` as it was) when any leaf is definitely real, i.e. has a `simulated` flag that is False on its class, its Config, or an object it holds (a robot_msgs HardwareInterface). Real time and the backend decide nothing (a sim runs in real time too). No backend consumes a scenario yet. Without a scene, the datasheet and its hash are unchanged. | Zach, 2026-11-29 (whole-stack design, like_keras_agent feedback 2026-11-29-whole-stack-deployment-closed): "Deployment = robot system + scene"; "deployment + Scenario in real life you don't control that though"; then (Daily Note Nov 29, "Feedback on Multi RObot systems"): "Scenario shouldn't be apart of deployment, its something that you change even as the deployment stays the same." | Revert the commits; Deployment takes no scene or scenario again (or `scenario=` in the constructor again: 98a9f1e) |
| A56 | §13 (*live parameter changes (a change is a rebuild)*, hot swap), §4.4, §3, A54 | **Live updates are in scope, in tiers: (T0) Config, (T1) State, (T2) a node implementation swapped behind the same ports, (T3) graph edits. A whole release stays out (balena's job).** `like_keras.system.get_config(x)` / `set_config(x, config)`: a component's whole frozen Config, or for a System `{leaf path: Config}`; a Config of another class, a dict, `None` or an unknown path is refused naming the fix. `get_state` / `set_state` are A54's `snapshot` / `restore` under their new names (the old names stay, the same functions). On a running deployment each lands at the next **step boundary** (every group between two steps: each group holds a lock for its step and a change takes them all), never mid-callback; asked from inside a step it lands right after that step. What activate() built from the old Config is not rebuilt (a change to what activate() opens is a T2 replace). `Deployment.live` (one public name, §3 grows by 1): `add(c, name, into=, hz=, place_with=, **inputs)`, `remove(c)`, `replace(old, new, renames=)`, `connect(out, in)`, `disconnect(in)`, alone or batched in `with dep.live as live:`. Each change is checked as start() checks a graph (§4.3), applied atomically at one boundary, and a refused change leaves the System as it was. **Make before break:** new components are activated while the old graph runs; at the boundary the replaced one's State is migrated and the edges switched (a replacement keeps the old slots: latest values and queued messages, and its readers: edges, attach, recordings); then the leaving ones are deactivated. A replace needs the same ports (a differing port is refused by name; new ports are remove + add). **Migration:** `Component.migrate(old_state, renames) -> State`, a classmethod of the NEW component (overridable): same State type -> a copy; another -> copied field by field by name, `renames={"old": "new"}`; a field nothing maps to keeps its default; `replace` returns a `Migration` naming what was copied, what kept its default and what was dropped (also logged as a warning on the new node). A bad rename is refused before anything changes. `migrate` joins the reserved member names. **Backends:** a backend that changes a running graph lists `live` in CAPABILITIES and implements `run.change(fn, plan, added, removed, replaced)` (additive: the dora 1.x lane implements the same seam). `inproc` does, around Python leaves only (a change touching a native box is refused). `dora` 0.5 refuses every live call on a running deployment with `LiveChangeUnsupported` ("dora 0.5 has no dynamic topology; dora 1.x lane pending"), changing nothing. Before start() and after stop() the same calls edit what the next start() runs. Out of scope still: a controller-manager lifecycle (a new node proven up before its wires switch, beyond activate()), live `hz`/placement edits of a running group, exposure changes, a graph change asked from inside a step (refused: make it from another thread). | Zach, Daily Note 2026-11-29: "Config itself is also data, so is State ... Get/set Config, Get/set State. Our components are fully functional so just doing those two things allows you to basically completely rebuild the internals of the node just via sending in data!"; "we want first class support for get/set state"; "we can always pull out the existing state, and then pass it into the new node, potentially with a remapping if the variable names change, or a best-effort thing" (prior art: Erlang code_change); "Dora has their dynamic topology. We don't want to depend on Dora though. Let's have something in like_keras that allows us to do this, and in the backend what is going on is up to the backend implementation". Proof: `tests/test_live_update.py`, `examples/scenarios/live_update_tiers.py`. | Revert the commit: §13's line holds again (a change is a rebuild); `snapshot` / `restore` keep working |
| A57 | §4.4 (Deployment) | **A Deployment declares its outside ports: `Deployment.ports`**, a tuple of `like_keras.deployment.DeclaredPort(name, direction, link, carries, type)`, the same on every deployment: operator `user_request` (in, `interaction/UserRequest`) / `user_response` (out, `interaction/UserResponse`); uplink `diagnostics` (out, `std/DiagnosticRecord`), `logs` (out, `std/LogRecord`), `episodes` (out, no message type yet); downlink `updates` (in, no message type yet). Declared, NOT wired: no backend carries them, they are not in the datasheet (its hash is unchanged), a Deployment is still not a Component (superseded by A58: it is a System and these are its ports), and ad-hoc connections stay as they are (`dep.live.connect`, A56). Not a top-level name: the count of §3 is unchanged. | Zach, 2026-11-29: "a deployment actually is just as much a system as everything else. it also has ad hoc connections but we 100% need the ports as well" (the WHY at `class Deployment`). | Revert the commit; a Deployment declares no ports again |
| A58 | §4.4 (Deployment), §3, A57 | **A Deployment is a System; A57's declared ports are its ports.** `class Deployment(System)`, named `deployment`; `Deployment.ports` is unchanged and the six declared ports are also class ports (`user_request`, `updates`: optional In; the rest Out; no message type yet = `object`). Each is backed by the deployed System's exposed port of that name, `diagnostics` / `logs` by its own `health` / `log` (A21) unless it exposes those names; a backing port the wrong way round or of another message type is refused at construction (`TypeError`); an unbacked declared port is a port with nothing behind it. Components outside the robot are the Deployment's children (leaves in v0; a System outside is refused), wired with `dep.live` (`add(..., into=dep)`, implied when an input reads a declared port; `connect(out, dep.updates)`; `disconnect`, `remove`) or `dep.add` / `dep.wire(dep, updates=...)` before start; `start()` joins their leaves and edges to the deployed System's graph (an exposed input wired from outside is no longer an attach client's to write). The deployed System is not re-parented: with nothing outside, the plan, datasheet and hash are byte-for-byte A57's. The scenario stays out (`dep.reset(scenario)`, A55). The public surface of §3 is unchanged in name; a Deployment also inherits System's `add`/`wire`/`expose`. | Zach, Daily Note 2026-11-29: "a deployment actually is just as much a system as everything else. it also has ad hoc connections but we 100% need the ports as well"; "Scenario shouldn't be apart of deployment". Proof: `tests/test_deployment_is_system.py` (committed failing first). | Revert the commits; a Deployment declares its ports only (A57) |
| A59 | §4 (a module beside `hardware_interface`, not a top-level name: §3's count is unchanged), §4.2, §9.3, A36, A54 | **A robot part is a component, and the hardware interface is a System tree of parts** (`like_keras.part`). `part_class(contract)` generates one component class per robot_models `Contract` (`ServoPart`, `CameraRgbPart`, ...): its ports are the contract's surfaces, `read` (Out), `command` (In, actuators only; latest and optional: the newest command is applied every step, as a bus stream), `settings` (Out, published at the first step and after a configure or a utility) / `configure` (In, fresh, optional), `diagnostics` (Out; its `mode` is the part's `status()`), and the utilities as robot_msgs' request stream: `utility_request` (In `CommandRequest`: `verb` = the utility, `args=(1.0,)` = a dry run) -> `utility_response` (Out `UserResponse`: done | refused; the result's values in `header.meta`, read back by `utility_result`). The part is handed over (`part_component(part)`), never a param; every output is its own answer, untouched, and a raised call is logged once, never raised into the group. `hardware(rd, parts)` returns a `PartTree` (a System) shaped like the description: a component of a part type is a leaf (a servo named by its joint), one with parts under it a subtree; every descendant port is exposed `<child>__<port>` at every level, and inside an open block `hw.arm` / `hw.arm.j1` are views of the outermost tree's exposed ports, so `arm_out = hw.arm(...)` and `hw.arm.j1(command=...)` wire as a sibling's ports do. `place_parts` places each part in its own group at its rate. Remote is attach (§9.3, A36): `serve_hardware(hw)` puts every exposed port with a wire layout on the socket and names the rest (`off_the_socket`); `attach_hardware(address, rd)` rebuilds the same tree of `AttachedPart`s over attach's `_Link` and refuses another description (`hardware_interface.description_fingerprint`, `DescriptionMismatch`) before anything is written. robot_models is not a dependency: it is imported only to find a part's contract. | Zach, Daily Note 2026-11-29 (19:16): "agreed we need to be able to wire to each component... like arm_out = hw.arm(...) so we call it just like a normal component basically"; "particularly like if its remote and stuff right!"; "Ok maybe it should just be a component? as first class thing.. because we almost always want to be able to do like async comms..."; "The component then wraps the robot_model of it type thing I guess..."; "Remember the components are super light weight basically zero functional code in them." Proof: `tests/test_part_components.py` and `examples/hw_parts/test_hw_parts.py` (committed failing first, 36175ee); report `reports/part-components-2026-11-29.html`. | Revert the commits; parts are wrapped by hand again (`ServedHardwareInterface` stays) |
| A60 | §4.4 (Deployment), §4 (a module `like_keras.slot`, not a top-level name: §3's count is unchanged), A55, A58 (supersedes its "not re-parented") | **Typed slots: a semantic composite is a plain nested System.** `like_keras.slot.Slot(Kind, default=...)` (or `Slot[Kind]`, `Slot[A | B]`) declared on a System subclass names the kind it takes; the System is made with it filled as a keyword (`Cell("cell", arm=Arm())`, popped before Params), and a wrong kind or a missing required slot is refused there with a `TypeError` naming the slot and the kind. A component in a slot is a real child under the slot's name; any other value (a scene description) is kept as given. `Slot.many(*kinds)` takes named members (`Fleet("bam", members={"pilot": child})`, `fleet.members.add(dep, "site_b")`), each a child of its own name (`bam.pilot.site_a`); a kind may be named by a string (a class defined later, the owner itself). `like_keras.slot.Robot(System)` has the slots `hw` and `mind` (any Component each; wired and exposed by its builder). `Deployment` has the slots `robot` (a Robot), `scene` (any value, default None) and `recorder` (a Component, default None, an outside leaf): `Deployment(robot=..., scene=..., recorder=...)`, and the robot is its child, so `dep.robot.hw.j1` is attribute access down one tree. A58's six ports, their mapping onto the robot's exposed ports, `dep.live` and `dep.reset(scenario)` (sim-only) are unchanged. The old form `Deployment(system)` is kept: its System (or leaf) goes in the robot slot unchecked and keeps its own name; one already in another top-level Deployment is moved here (that one still runs it); one inside some other tree is held, not adopted. **Paths:** a Deployment at the top names nothing below it (`component.path`), so every existing top-level deployment keeps its paths, datasheet and hash byte for byte, and a slotted one reads `robot.hw.j1`; nested in a System (or a fleet) a Deployment is named like any child (`site.cell_a.robot.hw.j1`) and its leaves, ports and declared-port bindings plan as an ordinary subtree of whatever deploys the parent (its own `place`/`record` are not used there). Public names on Deployment grow by `robot` and `recorder` (`scene` was an attribute already). | Zach, 2026-11-30 (vault "The Outside View — Data Flow, the Company Black Box and the Top Level (2026-11-30)" §5, way 3 recommended): "yes a deployment should 100% be a like_keras system… Basically everything now in this stack is almost like a system… so you can continue to nest"; "Nested fleets are just like nested hardware interfaces... parent_fleet.child_fleet". Proof: `tests/test_slots.py` (committed failing first, 4dece23; setup-only fix 4b14fdd) and `tests/test_deployment_is_system.py` unchanged and green. | Revert the commits; the robot is held beside the Deployment again (A58) |
| A61 | §2.1 (dependencies), §7.1 (the wire), §8 (facility types), §4 (a module `like_keras.catalogue`, not a top-level name: §3's count is unchanged) | **Message catalogues: like_keras names no domain.** A port type is a class or a registry name of a *catalogue*, one package's message types (`control/ServoState`, `flow/Bale`). `like_keras.catalogue.Catalogue(name, version)` takes plain frozen dataclasses (`@flow.message("flow/Bale")` sets `type_name`; no base class, no dependency), or wraps a package that has its own base (`types`, `owns`/`base`, `to_dict`, `from_dict`, `adopt`, `int64_arrays`). A catalogue is found by `register(catalogue)`, by an installed package's entry point in the group `like_keras.catalogues` (a Catalogue, a spec dict of those fields so the package never imports like_keras, or a function returning either), or, for robot_msgs with no entry point, by the built-in adapter. Two catalogues claiming one registry name are refused naming both. `component.message_type` / `is_message`, the codec (nested messages, JSON children, `adopt`, the int64 table, the C++ views' source line), `record.replay`, the attach socket and `inproc` ask the catalogue; none of them imports `robot_msgs`. **Facility types** (`std/Header`, `std/LogRecord`, `std/DiagnosticRecord`, `std/Metrics`) come from whichever catalogue supplies the names (robot_msgs' classes whenever it is installed); with none, from like_keras's own copies in `like_keras._std`, whose field names, order and kinds are robot_msgs' (equal schema hashes, checked against robot_msgs). This amends §2.3's "like_keras defines no message types" for that one case. **Dependencies:** `dependencies = []`; extras `robot` (robot-msgs) and `wire` (numpy); the `dev` dependency group keeps robot-msgs in every `uv run`. The frozen lean-core gate allows at most robot_msgs, so it stays green. **The robot adapter** is `like_keras.part` and `like_keras.hardware_interface` (unchanged paths; they need `like_keras[robot]` and say so); no other module under `src/like_keras` imports a `robot_*` package. **Recording:** a message with no `header.stamp_ns` is published at its `header.stamp` or its own `stamp` (seconds) when it has one, else on arrival as before. Every robot type keeps its registry name, schema hash, datasheet and golden LKF bytes; the generated C++ views are the same text (the generator-hash line follows `codec.py`). Error texts that say "robot_msgs" are unchanged. `backends/dora` is not edited (it reaches the catalogue through `codec`). | Zach, 2026-11-30: "Like keras should be a separate systems modelling package. withs its own viewers. that way the blackbox viewers and stuff can literatly work for any domain!" Proof: `tests/test_catalogue.py` (committed failing first, c86bff7): `examples/material_flow/plant.py` (feeder, sorter, baler on `flow/Stream` and `flow/Bale`) is described, run under lockstep with log, health and metrics, crossed through the codec, recorded and replayed in a process where importing `robot_msgs` and `robot_models` raises; an AST walk pins the adapter boundary; the facility copies hash as robot_msgs'. | Revert the commits; `dependencies = ["robot-msgs>=0.3.0"]` again |
| A62 | §7.2 (golden bytes), §7.4 (the views), A50, A51 | **Re-pin to robot_msgs 0.18.0** (from 0.8.0; the editable path source moved under like_keras between 2026-11-27 and 12-01). Three wire children of pinned types were added and nothing here followed: `ServoCommand.mode` (`+l`→`u`, nullable; 11-27), `ServoState.truth` (a nullable `control/GroundTruth` struct whose `meta` is a `Mapping[str, float]`, map of utf8 → float64; 11-28) and `ServoCommand.d_axis_current` (`+l`→`g`, nullable; 11-28). (1) The C++ views `cpp/include/like_keras/msgs/*.hpp` are regenerated (`python -m like_keras.codec --cpp`; ServoCommand `kHash` bf24911c9e30cdda → f35b08c50162ebe7) and every native box rebuilt against them. (2) **A ruler change, authorised here:** the independent golden (`kpi/golden/lkf.py` SCHEMAS, a `map_f64` kind for `Mapping[str, float]` in `lkf.py` and `arrow_oracle.py`, `make_golden.py`'s instances, the `.lkf` files and `schema_hashes.json`) gains the three children and `control/GroundTruth` (nested only, as `JointLimits`), derived from the robot_msgs dataclasses and §7.1/A50, not from the codec. ServoState 1a2bee80ea55ba97 → 60fc9f7ea6529fb6, ServoCommand 21b4d0bdb87f3450 → f35b08c50162ebe7, GroundTruth 03f388ec9cbce9ab: the codec's hashes agree, and its bytes agree bit for bit (`kpi/golden`, 51 passed). The golden ServoState now carries a set `truth` and the golden ServoCommand a `mode` with a stop row's heat current, so the new children carry bytes, not only placeholders. No test body, weight or formula changed. (3) §7.1 gains two field shapes robot_msgs added on 11-28, each of which left every type holding one with "no v0 wire layout" (`tests/test_bam_fb_gaps.py` was red for it): a fixed-length tuple of one type (`Excitation.band: tuple[float, float]`) travels as the `+l` list a `tuple[float, ...]` does, its length staying the message's own rule; a union field of one message or several (`Condition.record: Record | tuple[Record, ...] | None`) is a JSON child (A51), a JSON list when there are several (`tests/test_codec_tuples.py`). Neither is a §7.2 type with a C++ view. **Proposed, not built:** robot_msgs' own test suite (or CI) runs like_keras's `python -m like_keras.codec --cpp --check` and `kpi/golden/make_golden.py --check` plus `test_schema_table_matches_robot_msgs` whenever a type like_keras pins changes, so a field added there fails where it is added. | robot_msgs 0.18.0 had turned main red: `--cpp --check` reported four stale views, every ruler test that decodes a recorded frame refused `unknown schema hash f35b08c50162ebe7`, and native boxes built from the 0.8 views were refused against the Python side's ServoCommand hash. | Revert the commit; the views and the golden go back to robot_msgs 0.8.0 (and stay red against an editable 0.18 robot_msgs) |
| A63 | §4.1 (`forward`; the wiring views `inputs` / `outputs`, `i` / `o`), §4.3 (two new checks), §5.2, §5.5, §3 (a module `like_keras.live_io`, not a top-level name: §3's count is unchanged) | **A step written as a recipe: `like_keras.live_io`.** `@live_io` on a component's `forward` (a plain function taking only `self`) makes the step a recipe read from the top, its ports live on any line: `self.o.<port>.publish(value)` sends on that line (the step ends there and the thread is handed over, so a listener can run; the next line runs at the component's next step); `publish(value, hand_over=False)` sets the value and keeps going (it leaves at the next pause); `self.i.<port>.read()` is what the input holds now, never waiting; `self.wait_for(self.i.<port>, timeout=s, where=test)` gives the thread back until a new value arrives and returns it, `None` once `s` has passed; `self.sleep(s)` gives it back for whole steps of `period()`, never fewer than asked; `self.print(...)` is one stdout line with the step's time and one `log` record. On a generator function `@live_io` is the back door: `self.o.<port>.value = x`, `self.i.<port>.value` and `yield`, nothing rewritten. `self.i` / `self.o` stay ports for wiring: on a live_io class they hold `LiveIn` / `LiveOut` (PortRef subclasses, one tuple per component), and every other component is unchanged. **It lives above `forward` and nowhere else:** a live_io class's `forward(**inputs)` notes what arrived, runs the recipe to its next pause and returns what it published, so no backend changed, delivery is still one frame per sender step (§5.5), and nothing is delivered mid-step. Its latest inputs are made `fresh` (A25), which is what lets it count arrivals. **The rules** (tests/test_live_io.py, written before the code): (1) a reply is never visible in the step that asked for it; one hand-over is enough inside a group and not across groups, so a recipe waits for the value, never for steps; (2) a recipe touches the world only through these calls: `time.sleep`, the wall clock, `print`, `open`, `input`, threads, processes, sockets and a `while True:` with no pause are refused (`TypeError`, the line and the fix) when the class is made, and for the functions the recipe hands `self` to when it is first needed (describe(), start(), the first step); (3) a recipe starts at the first step after `activate()` and runs once; a request that arrives mid-job does not interrupt it, the input keeps the newest, and the next `wait_for` returns it at once; (4) deactivation (stop(), a live remove or replace, a group stopping after an error) raises `live_io.Halted`, a BaseException, on the line the recipe is parked at, before the component's own `deactivate()`; a halted recipe cannot wait and what it publishes is not sent; nothing parked outlives a stopped deployment; (5) an exception surfaces in the step that resumed the recipe, as any forward's does (§5.7); (6) a live_io leaf in a rate-less group is refused by §4.3 (`live_io_rateless`: a pause ends at the next step, and such a group has none to count), and `In(queue=n)` on a live_io class is refused when the class is made (a queue input gates stepping, §5.2); (7) "new" is "arrived since the last `wait_for` on this port returned": arrivals are counted, values never compared, so a late reply is the next arrival unless `where=` names the one wanted (the reply carries the request's id), and a skipped value does not restart the timeout; (8) a second publish on one port in one step, and `publish(None)`, are refused; (9) the same behaviour in the eager call (no clock: every timed wait is one call long), on `inproc` and `dora`, in real time and in lockstep (tests/test_live_io_backends.py). **How a recipe is run is not in its source.** By default a build step (`like_keras._live_io_build`) writes the `yield` in at each line that pauses and at each call of a function that pauses, following `self` into the functions it is handed to: a generator underneath, with the author's file and line numbers. What it cannot follow (a pause inside a lambda, a nested function or a comprehension; `self`, an output port or a bound `self.sleep` kept under another name or handed to code it cannot read) runs on a thread that takes turns with the scheduler, only one of the two ever running. `@live_io(threaded=True)` forces the thread; `threaded=False` demands the build step and is refused by §4.3 where it cannot follow; `live_io.how(Ping)` says which, and why. **Measured** (examples/live_io/measure.py: Ping's own `metrics` port, one endless rally four ways, in the order state machine / own `yield` / built recipe / threaded recipe; 5 interleaved runs of 4 s per row; docs/live_io/measure-*-2026-12-02.json). *An idle machine* (a GitHub runner, 4 cores, load average 0.3; .github/workflows/measure-live-io.yml): step median at 1 kHz 0.7 / 2.1 / 2.7 / 22.6 µs (99th percentile 1 / 4 / 4 / 32 µs), at 100 Hz 2.3 / 7.9 / 9.5 / 51.8 µs; no tick missed by any of the four at either rate (0 of 20,000 and 0 of 2,000 each). *The same machine under load* (6 busy processes on its 4 cores): ticks missed at 1 kHz 331 / 377 / 383 / 2,055 of 20,000 (1.7 / 1.9 / 1.9 / 10.3 %), at 100 Hz 0 / 0 / 0 / 1 of 2,000; step 99th percentile at 1 kHz 1 / 4 / 6 / 1,113 µs. CPU per tick of the whole rally on the logical clock, idle: 4.8 / 6.2 / 6.8 / 23.5 µs. One pause alone, idle: 0.06 µs for a `yield` against 15.8 µs for a thread hand-over (worst of 50,000: 16 against 51 µs); under load the hand-over's 99.9th percentile is 2.9 ms. *The workstation* (bam-GPU, 24 cores, load average 28 to 31 from other work) gave the same order of costs (step median at 1 kHz 2.8 / 9.1 / 10.2 / 36.0 µs) and missed-tick counts that swung from 0 to 183 of 4,000 per run for the state machine alone, so there they rank the machine's load. So: a built recipe costs what a hand-written `yield` costs and misses what the state machine misses; a threaded recipe is for task rates (10 to 100 Hz), and a step that must hold 1 kHz is built (`threaded=False` checks it), a state machine, or C++. `kpi/` is untouched. | Zach, 2026-12-02: "you are just writing the recipe"; "The location in the recipe is where the work should be happening"; "we want to be as declarative as possible (we can always have the backdoor of writing the more high performance code ourselves, or generating it)"; on the name: "io is something short and concise and lets you know what it lets you do". Both ways of running a recipe ship because each is right where the other is not: the generator (his Dec 2025 "AST transform") costs a third of the thread per tick and has no slow tail; the thread (the 2026-12-02 spike) runs any Python. The readability goal, "particularly if AI is writing the code", is why the refusals of rule 2 name the line and the fix. | `git revert f137d03^..963f179` (five commits) and delete this row: it removes `like_keras.live_io`, `like_keras._live_io_build`, examples/live_io, the three test files, the hook in `Component.__init_subclass__`, `PortRef.__getattr__`, the `live_io_rateless` problem and the two edits in deployment.py. Nothing else imports them |
| A64 | §4.4 (Deployment: `place`, the constructor, the datasheet), §4.3 (one new check; the `host` refusal's text), §5.1 (a group is a named thread), §3 (no new name) | **An address and a transport, one word per dimension.** `place(..., computer=, thread=)`: `computer` is the new word for `host` (the same plan field; both given and different is a `ValueError` at the call); `thread` names the group, and every `place()` naming the same thread is ONE group, in call order, which must agree on process, computer, hz, cpus, fifo and language, else describe()/start() refuse with PROBLEMS `thread`, naming it; an unnamed call gets a made-up name (its first component's name, `-<call index>` added when taken). `Deployment(..., *, transport=None, one_process=None)`: `transport="dora"` selects `like_keras.backends.dora` (an unknown name, or `"inproc"`, is a `ValueError` naming the known transports); `one_process=True` selects `inproc` (every process a thread of this one); `one_process=False` selects the one transport like_keras knows (dora today; refused, naming them, once there are several); the two words together, or a `backend=` that says otherwise, is a `ValueError`. With neither, `backend=` decides exactly as before, `inproc` by default. `describe()` adds, keeping every key and value it had: per group `computer` (= `host`) and `thread`; at the top `transport` (= `backend`) and `one_process` (no `processes` capability); per edge `across`, the plain words for the outermost boundary its ends' addresses cross, as written: `same thread` / `across threads` / `across languages` / `across processes` / `across computers` (computer outranks process, which outranks language, which outranks thread; two computers count only between two processes). `crosses` keeps `none` / `group` / `process` / `language`. Under `one_process` (inproc), a group on another computer is refused by its capability check, whose text now names the computer and the known transports (`computer='win-a' (host= is its old word; ...) ... known: dora`); no source outside the dora backend names dora (criterion 6), so the transports are listed from the backends package. The datasheet's hash changes for every deployment (five new keys); nothing pins one. §3's name count is unchanged; the widest signature is now `Deployment.__init__` with 9 parameters (was 7; `place` 8, was 6). `kpi/`, `backends/dora/` and `cpp/hosts/` are untouched; the dora backend still reads `Group.host` (the new `Group.thread` is a last field with a default, as its host builds a Group positionally). Acceptance: tests/test_address_words.py, written before the code (3f04d11). | Zach, 2026-12-02, picking "A. Address" of three vocabulary proposals (vault: Placement Vocabulary — Three Proposals): "it just tells you basically where it runs"; "I prefer to just have like different dimensions for each thing and make them very clear ... we don't want to tangle things together"; "what carries message between processes? Okay, let's call that transport"; "dora does not tell me its different process that means nothing to me". A `HardwareInterface`'s `backend=` (real / MuJoCo / analytical) is the third dimension, "world", and is not renamed here. Additive because eight box lanes are open on `host=`, `backend=` and `crosses`, and the kpi miswire codes are frozen. | `git revert` the commit on box/address-words that added this row, and delete the row: place() loses `computer=` / `thread=`, Deployment loses `transport=` / `one_process=`, the datasheet its five new keys, PROBLEMS `thread`, and `host`'s old text comes back |
| A65 | §4.1 (`In`: three more options), §5.2 (a third rule for when a component steps), §4.3 (two new checks), §4.4 (`describe()`), §3 (a module `like_keras.synced`, not a top-level name: §3's count is unchanged) | **Synced inputs: a step that is a pure function of inputs that belong together in time.** *On the ports:* `joints = lk.In(JointState, at="frame", match="interpolate", within=0.020)`. The input named by `at=` leads: the function runs once per message on it, and each other input is given as it was at that message's stamp; `forward(self, frame, joints)` is unchanged. *On the function* (`from like_keras.synced import synced`): `@synced(on="frame", joints="interpolate", belt="latest", within=0.020)` above `forward` sets those same port options and nothing else (an input it does not name stays a plain latest input); above an `on_<input>` callback (`@synced(joints="interpolate") def on_frame(self, frame, joints)`) the callback's own input leads, its further parameters are the matched inputs (declared, or made from their annotations; they need no callback of their own), and each callback may say its own rule. *No lead:* `@synced(within=0.010)` above `forward` runs it on the first set, one message from each input, whose stamps are within `within` of each other (the ROS message_filters rule); a message that can be in no later set is skipped. **The rules** (`match=`), each against the lead's stamp, `within=` being how far in seconds a reading's stamp may be from it (None: no limit): `"latest"`, the default, the last reading at or before the stamp, never waiting; `"nearest"`, the closest reading, waiting for the first one at or after the stamp; `"interpolate"`, a reading for exactly the stamp between the readings either side, made by the type's own `interpolate(self, other, alpha)` (as robot_msgs' Pose and Transform have) and stamped with the lead's stamp; or a function `rule(lead, readings, within)` that returns the value, `None` (no match) or `like_keras.synced.WAIT` (for a match on an id such as a camera trigger's tag). **Decided:** (1) the stamp is `header.stamp`, or a `stamp` field on a message with no header; a type with neither is refused by §4.3 (`synced_no_stamp`), saying why; (2) a lead with no match is skipped and counted on the `metrics` port as `skipped.<input>` (`like_keras.synced.tally(component)` reads the counts), never silently; (3) what is remembered is bounded by `queue=n` per input (64 for a matched input, 8 for a lead, unless given); a reading no later lead can use is forgotten at once; a lead waits for a later reading only until more leads are waiting than its queue holds, then the oldest is skipped and counted; (4) `"interpolate"` on a type with no `interpolate` method is refused when the class is made, or by §4.3 (`synced_no_interpolate`) when the type is a registry name; (5) `at=` with `lagged`, `fresh` or `stale`, `match=` or `within=` without `at=`, an unknown rule, an `at=` that names no input or the input itself, two leads for one `forward`, and a queue input no rule names are refused when the port or the class is made; (6) a synced input on a `@live_io` step is refused when the class is made: a recipe waits for its inputs itself. **§5.2 gains a third rule:** a component with synced inputs steps when ANY of them holds a message, or when a lead it has already decided is waiting for a step, in a group with `hz` or without, and it reads each synced input whole. So no message is missed between two steps however slowly it steps. It lives in `inproc.Box` (`ready`, `step`, `Queue.take_all`), which the dora Python host runs too, so no file of the dora backend changed. A step still makes one call and sends one frame (§5.5): when two leads are decided at once the second is called in a step of its own (a rate-less group under lockstep steps again at the same logical time). A System called as plain Python (A52) reads a synced leaf's queues the same way. **`describe()`** gives each synced port a `"synced"` entry: `{"at", "match", "within"}`, `{"leads": [...]}` for a lead, or `{"together": [...], "within"}`; a component with no synced input has the datasheet and hash it had. **Which pairs:** they depend on the stamps alone, so they are the same on every run, at every step rate and on every backend (tests/test_synced.py; tests/test_synced_backends.py on inproc and dora, lockstep, rate-less and real time). **Measured** on a mock cell with a known truth (examples/synced/pairing_error.py: an arm at 100 Hz, a camera at 15 frames a second whose frames arrive 50 ms after the shutter, a tool at up to 0.5 m/s, 40 s on the logical clock, 599 frames): paired by arrival, a latest input is 17.01 mm off (worst 28.32) and one-from-each-queue 5.31 mm (worst 10.00); matched on the frame's stamp, `latest` is 1.06 mm (3.33), `nearest` 0.71 mm (1.67) and `interpolate` 0.005 mm (0.011). **Out of scope, and it matters more than the rule:** the stamp has to be when the thing happened. A camera that stamps its frames on arrival (the D435 in the pick loop today) makes every rule as wrong as a latest input. **Not done:** C++ (`lk::InOpts` has no `at` / `match` / `within`; the port spelling is the one C++ can share, the matching would be written again in the C++ runtime); an `interpolate` on robot_msgs' JointState (it has none, so `"interpolate"` is refused on it today); a tolerance per input in the decorator. `In.__init__` now takes 9 parameters; `kpi/` is untouched. | Zach, 2026-12-02: "I don't think it's either or, but we can just support a couple of different syntaxes. I like your first proposal, a lead input with the rule written on the port ... I do like number 2, where we do it using the sync thing decorator on the function. That could be helpful in case maybe you want to do like different things on different functions ... [number 4] It's just within. It's a different type of trigger ... we can just support different ways of matching things together". The names `synced`, `at`, `match`, `within` are the ones on the page he approved (vault: Synced Inputs, Five Proposals and a Simulation, 2026-12-02). WHY the stamp and not the arrival: his simulation's 14 mm against under 1 mm. | `git revert 1baef04^..ae61159` (eight commits, the CI job included) and delete this row: it removes `like_keras.synced`, examples/synced, the three test files, the `at` / `match` / `within` options of `In`, the `@synced` reading in `_read_callbacks`, `inproc.Box.sync` with `Queue.take_all`, the two problems and the datasheet key. A component with no synced input runs the code it ran before |
| A66 | §8 (recording), §4.4 (the `recorder` slot of A60), §3 (a module `like_keras.data_recorder`, not a top-level name: §3's count is unchanged) | **The data recorder: one sink, swappable backends.** `like_keras.data_recorder.DataRecorder(*backends, hz=10)` in a deployment's `recorder` slot is subscribed to the run (`run.subscribe`, the one seam of A11) for every message-typed Out of every leaf, its log, health and metrics included, same thread or not; it is never planned, placed or stepped, so `describe()` and its hash are unchanged. A backend has `open(graph)`, `write(topic, value, t)`, `frame(t, stats)`, `close()`, called from the recorder's own drain thread (`hz` frames a second), never from a step. Two backends: `Mcap(path)` (§8's writer) and `Rerun(web_port=..., grpc_port=..., save=...)` (live: `system/graph`, `system/rate/<port>`, `system/messages`, `system/log`, `values/<field>/<column>/<port>`; robot_bt rerun_view's entity paths); rerun is imported only in `like_keras/rerun_view.py` (the `rerun` extra). The graph is read from the datasheet; an attach proxy in it is replaced by the deployment it reaches (its DESCRIBE, read-only, no lease), so a viewer process is `Deployment(System(lk.attach(address)), recorder=DataRecorder(...))`. Refused under a transport that runs components in other processes (dora): attach from a viewer instead. `deployment.record(path)` is unchanged. | Zach, 2026-12-04: "you should never call rr.log though directly we should always we using our own datarecorder component basically... We don't want to depend on specfici tehcnologoy in our main code"; Daily Note Dec 4: "introspect the component diagram with messages firing". Proof: `tests/test_data_recorder.py`; report `reports/live-rerun-graph-2026-12-04.html`. | Revert the commits; the recorder slot holds an ordinary outside leaf again |
| A67 | A56 (`Deployment.live`), A66 (the data recorder), §9.1 (inproc) | **The update lifecycle's shadow and roll-back steps, on `Deployment.live`** (no new top-level name; §3's count is unchanged). **Warm rollback:** `live.replace(old, new, renames=, *, keep_warm_s=0.0)`: with `keep_warm_s > 0` a running `old` stays activated but unwired and unstepped ("warm") that many seconds after the switch, then is deactivated as a plain replace does at once (0.0, the default, is A56 unchanged). `live.rollback(new) -> Migration` puts the warm `old` back at ONE step boundary: `replace(new, old)` with the renames inverted, so State is migrated back from `new`, and `old` is never activated a second time; `new` is deactivated. `live.release(new)` deactivates the warm `old` now. A rollback is refused (ValueError, naming why and the fix: `live.replace(new, OldClass(...))`, a cold rollback) once `old` is no longer warm: its `keep_warm_s` ran out, `release()`, `new` was replaced or removed again (one warm predecessor per running slot), or it was never kept. `stop()` deactivates a warm component after the ones that ran. **Shadow:** `live.shadow(component, candidate, name=None) -> candidate` adds `candidate` (same ports, refused by name otherwise, as replace) as `<name>_shadow`, bound to the SAME writers as `component` and placed in its group (`place_with`), so both step on the same inputs at the same step time; nothing reads its outputs, so it never reaches the live readers (the actuators). The deployment's data recorder records it (`<path>.<port>` beside the live one's, same stamps: the per-step pairs); a `connect` may give its outputs to a comparator. `live.promote(candidate, renames=, *, keep_warm_s=0.0) -> Migration` is `remove(candidate)` + `replace(component, candidate, ...)` in one batch: one boundary, make-before-break with nothing left to make (the candidate already runs; its own input wires give way to the live one's slots, its recorder topic becomes the live one's), State migrated as replace does; with `keep_warm_s` the old one stays warm for `rollback`. `live.drop(candidate)` removes it. Promote or drop of anything but a running shadow is refused. **inproc seam (additive to A56's):** `run.change(..., keep=())`: a removed leaf in `keep` stays warm; a warm leaf in `added` is taken back without `activate()`; a replacement already in the run takes over (a promoted shadow); `run.release(leaf)` deactivates a warm leaf. `keep` is passed only when non-empty, so a backend implementing A56's seam alone runs as before. **Recorder fix:** a component added live (a shadow, a monitor) is subscribed to the deployment's data recorder, as A66's "every Out of every box" says; before, only the leaves present at start() were. | Zach, 2026-12-04, "One Way to Change a Running Robot" gaps 2 and 4: "Shadow: the new parts get live inputs; their outputs go to the data recorder only, compared against the old" (software_updates idea I-009); "Warm rollback: keep the replaced component activated but unwired for N minutes, so rolling back is one tick, not a reload". WHY `keep_warm_s` is opt-in: a warm component keeps what its activate() opened (a bus, a camera, a model on the GPU); the update recipe that watches the health gate passes its watch window. Prior art: Kubernetes keeps the old ReplicaSet for `rollout undo`; balena keeps the old release for `rollback-health`. Proof: `tests/test_live_shadow_rollback.py` (6 tests; mutation-checked: dropping `keep`, re-activating on rollback, or not recording a joining leaf each turns tests red). | Revert the commit: `replace` deactivates at once again; `shadow`/`promote`/`drop`/`rollback`/`release` go |
| A68 | §4.4 (Deployment), §4 (a module `like_keras.implementations`, not a top-level name: §3's count is unchanged), A48 (P5), A61, A64 | **The language line: `Deployment(system, ..., bind=None, *, ..., transport=None, one_process=None, language=None, strict=False)`.** (Written as A63 on box/language-switch; renumbered A66 when main took A63-A65, then A68 when main took A66-A67 on 2026-12-04.) Language is its own dimension, beside A64's address (`computer` / `process` / `thread`) and transport and the hardware interface's world: a node's language is chosen first, and its address says where the chosen thing runs; the two keyword-only words sit after A64's per-run choices, and the widest signature is now `Deployment.__init__` with 11 parameters (was 9). `language` asks each node for its Python reference or its C++ side: `"python"` | `"cpp"` | a mapping by node path below the top (`{"*": "cpp", "arm.io": "python"}`: a node's own key, else its nearest dotted ancestor's, never a string prefix, else `"*"`, else python) | any object with `choose(node_path, "module:qualname")` returning `asked`, `language`, `target`, `why` (robot_msgs' `Language`). A word other than `python` or `cpp` (also `"CPP"`, also inside a mapping) is refused when the Deployment is made (`ValueError`); a mapping key that names no node is a problem of describe()/start() (PROBLEMS `language_path`), as `bind["typo"]` is. Which C++ side a node has comes from installed packages: like_keras imports no robot package for it and loads the entry-point group `like_keras.implementations` (the pattern of A61's `like_keras.catalogues`), each entry a `find(python, language) -> dict | None` asked with the node's `module:qualname` (`_impl`); the dict is `{python, language, target, arguments, parity, why}`, `target` "" when the row exists but does not count, None when there is no row. The group is read for each Deployment; nothing is cached. robot_msgs registers `robot_msgs.language:find`, which reads the top-level `[[implementations]]` array of each package's own `robot-sdk.toml` (this supersedes the `[like_keras.implementations]` table sketched in P5: the plain array reads the same rows with no like_keras in the picture). Resolution runs after `bind` and `bind` wins per node and for everything under a bound box; a box's language is its leaves'. A leaf whose row counts runs the row's target in its place: a Component class built with the declared node's params (plus the row's `arguments`), a compiled block named by its absolute `.so` path built as `lk.native(path, config=<the declared node's params>)`, or a zero-argument function returning the component; the target goes through `bind`'s port check (name, direction, type, schema hash). Its describe() row carries, beside A64's address words, `role` (the declared reference), `bound_by: "language=cpp"`, `asked` and `why`, and `cell.node` reads what runs. A leaf asked for C++ that keeps its Python reference (no finder installed, no row, a row that does not count, params or ports that do not fit) keeps its impl and language and its row says `asked: "cpp"` and `why`: never silent. `strict=True` makes each such leaf one entry of the failure list describe() and start() raise (PROBLEMS `language_not_run`); the Deployment itself is made without raising. With `language=None` or `"python"` the datasheet, hash included, is the one before A66. **Not built:** several `.so` files on one RT thread (P5 4.6: per box only; a compiled block needs a group of its own, as any native node does); running parity tests at wiring time; an environment variable or a global default; switching language during a run; asking a box (a System) itself for a C++ side. **Re-pin to robot_msgs 0.19.0** (the release that carries `robot_msgs.language`; A62's method): no message type like_keras pins changed between 0.18.0 and 0.19.0, so the C++ views `cpp/include/like_keras/msgs/*.hpp` are regenerated (`python -m like_keras.codec --cpp`) and the only line that moves in each of the four is the version stamp; every `kHash`, the generator hash and the golden (`kpi/golden`, which carries no version) are unchanged, and no native box needs a rebuild. | Zach, 2026-11-25: "Switching between python and cpp should be a single line change in your robotics stack ... set languague accross and entire system or ... at the node level"; 2026-12-02: "With 1 click I want to be able to switch between running the code stack in cpp or python ... for the same inputs we get the same outputs, and its faster"; "eventually in a stable system most things in cpp and then the new things in python". Frozen contract: the judged synthesis of three designs (LANGUAGE_AXIS_SPEC §6). Proof: `tests/test_language_switch.py` (committed failing first, 446f4e3; 32 tests, inproc), including the polyglot chain sending the same numbers with `"python"` and `"cpp"` and the real `robot_msgs.language.find` on a throwaway package. | Revert the merge of main into box/language-switch and the three commits 446f4e3, 8d1fe2a, 5641a2c, and delete the row; Deployment takes no `language` or `strict` again. The re-pin alone: revert its commit (the views say 0.18.0 again) |
| A69 | §6.1 (`lk.hpp`), §6.3 (`lk_describe`), §7.2, §7.4, §9.1, §9.2, A51, A68 | **JSON-text native ports.** A C++ port may carry a type that has no fixed-size view (§7.4) as its JSON text: `lk::Json<Tag>` (`Tag::kType` the type's name as `type_name` writes it, a catalogue name or `python:module.Name`; `Tag::kHash` = `like_keras.codec.json_hash(type)`, the first 8 bytes little-endian of SHA-256 over `json|<type name>`; optional `Tag::kCapacity`, default 64 KiB) has one member, `std::string_view text`. `lk_describe()` marks the port `"json": true`. The value is `codec.to_json(value)`: a catalogue message as its own `to_dict` (A51), a plain dataclass field by field (tuples and arrays as lists), floats as Python's `json` writes them; `codec.from_json(type, text)` reads it back by the type's hints. An `In`'s text points into the received message for the step; an `Out`'s text is copied when the step publishes it into a buffer of `kCapacity` bytes (a longer one is dropped and counted, as any outlet that does not fit). The port check, `describe()` and A68's fit check compare a JSON-text port's hash with `json_hash` of the other side's type, any other port's with `schema_hash` (`codec.port_hash`). `inproc` converts at the native boundary (`NativeGroup`: the value goes in as `codec.JsonText` and comes out as the declared type), so every Python reader and writer sends and reads the real type; recordings and attach see the Python value. **Not built:** dora's native host (`lk-dora-host`) carries no JSON-text wire: a native box with one under dora is refused by name when the dataflow is written; a JSON-text port inside a box (C++ to C++) is a plain pointer edge as any other. Proof: `tests/test_native_json.py` (committed failing first). | Zach, 2026-12-04: "with one switch from python to cpp I should be able to switch the mini PC code to cpp". The five-bar Controller node's `jcs` (`JointCommandSequence`), `result` (`SequenceRun`) and `status` (`ControllerStatus`) have no §7.4 view, so its C++ side could not keep the node's outside and `Deployment(language="cpp")` could not swap it in one line (rung C of the language line). | Revert the A69 commits: `lk::Json` goes, `lk_describe` drops `json`, the inproc host passes every native value through its Arrow layout again |
| A70 | §4.4 (Deployment: `ship`, `slice`), §9.2 (dora start across computers), §9.3 (attach: `like_keras.attach.Proxy`, a module name; §3's count is unchanged) | **One `start()` launches every computer's part.** Under dora, a process placed with `computer="<name>"` is started on that computer's daemon by the same `deployment.start()` on the launching one: start() first refuses, naming the computer and the fix, a placed computer whose daemon has not joined the coordinator within 45 s or that `ssh <name>` cannot reach (its name is its ssh Host: ~/.ssh/config or the file `LK_SSH_CONFIG` names); then mirrors onto it, at the same absolute paths, with rsync over ssh, the launcher's interpreter environment (sys.prefix; the base interpreter too when it is a user-installed one under ~), every import path entry (caches, `.git`, `.venv`, `build/` left out) and the plan's directory, plus `deployment.ship(*paths)`, refused before anything is sent when an entry is /, ~ or holds ~, holds another checkout's venv, or the sync would send over LK_MIRROR_MAX_GB (default 4, from `rsync --dry-run --stats`); a remote node's markers and logs are pulled back every 0.25 s, so start() waits for its `started` loudly; a node marks it only after every peer's lk_hello arrived, so a computer pair with no data path fails start() naming the pair. `dora.up(machine_id=, interface=, listen=)` (interface stays "127.0.0.1" by default; 0.0.0.0 with lk-host's root ssh is for the bench LAN only, a site needs Tailscale/WireGuard and a non-root lk-host user) binds the coordinator beyond loopback and the daemon's zenoh listener on an address the others reach. `deployment.slice(computer)` writes that computer's processes as a dataflow of their own (no `deploy:` key, no input or peer from elsewhere) that `dora run` starts alone; nothing placed there is refused. `attach.Proxy`: an attach proxy with its ports declared in code, so a transport rebuilds it in a process on the computer whose running deployment it reaches (it waits up to 20 s for the socket, and refuses ports that deployment does not expose). The computer's side is an `lk-host` service (bam-cell-provisioning release/lk-host): a base python3.12, a dora 1.2.0 daemon rejoining the coordinator, sshd on 2222, and optionally an always-on core (LK_HOST_CORE) kept outside every launched dataflow. `emit` sets HOME to the launcher's for a node on another computer, and `local_machine()` skips a daemon in a nested pid namespace (a container on this machine is another computer). | Zach, 2026-12-04: "We potentially need much more.. like the entire system possibly or any sub parts of it. I think basically we just do like a .launch() or something and the things that are supposed to be on that host should then launch." Moving a part between computers is one `place(..., computer=)` line, never a repackage or a release. Prior art (vault: Multi-Host Launch, 2026-12-04): dora 1.2 places and wires but ships no files; a missing zenoh path passes no data and reports no error; the coordinator is a single point of failure (dora #4123), so the always-on core is never in a launched dataflow; filter, don't fork (per-computer slices). The verb stays `start()` (the closest existing one). | Revert the A70 commits on lane `launch-multi-computer`: a `computer=` placement then starts only where the launcher's own paths already exist, as before; `ship`, `slice` and `attach.Proxy` are gone. |

### M4 (added by A5)

The consumer's library work (A16-A26) lands before M4, on top of the M0.3 ruler (A27), and the controllers lane re-ports onto it before the `target` stage (M3′).

| Step | Who | Lands | Exit (green on the scoreboard) |
|---|---|---|---|
| M4 | compaction (lanes core and cpp, one at a time) | fewer first-party lines in core, `inproc` and the C++ runtime, behaviour unchanged | every gate green; criterion 7 rises; no other criterion falls by more than its noise band; the consumer's tests (`moteus_controller_node/lk/tests`) still pass |
