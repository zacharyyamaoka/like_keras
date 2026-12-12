# like_keras

The communication API for BAM robots: components with ports, systems that wire them from outside, and deployments that
place them in one process or across the network. One stable Python (and C++) API; the transport underneath
(dora-rs first) can change without the components changing.

Zach, 2026-11-15: *"Like keras used to be a very big project but now its just one thing, its like the Communication API ...
like keras kinda gives us that flexibility to do the nice stable API we want and then underneath can churn more."*

Status: the v0 contract is frozen in [`docs/CONTRACT.md`](docs/CONTRACT.md) (amendments in its §15). Two backends
run the same Systems: `inproc` (threads in one process) and `dora` (dora-rs 0.5.0, one OS process per `process=`).
[`examples/usecases`](examples/usecases) holds every consumer's wiring as a mock system, run on both backends by
`tests/test_usecases.py`.

History: the old like_keras (GUI, workbench, substrate) became Clank on 2026-09-19.

## A system in three steps

**1. Boxes** declare ports and nothing about their peers. A box that does not exist yet is a `Mock`: it sleeps
`work_s` per step and sends random messages, because like_keras is in charge of the communication between
components, never of the work inside one.

```python
import like_keras as lk
from examples.usecases.mock import Mock

class Detector(Mock):
    frame = lk.In(Frame, queue=2)             # one step per frame; a frame behind two newer ones is dropped
    detections = lk.Out(Detections)

class JointTrajectoryController(Mock):
    plan = lk.In(JointTrajectory)             # latest: sampled, never waited on
    joint_feedback = lk.In(ServoState, stale=0.1)     # None when older than 0.1 s
    command = lk.Out(ServoCommand)
```

**2. Wiring** reads like calling functions; the result of a call is the box's outputs, named `<box>_out`. A child
is named by the variable it is assigned to.

```python
def system() -> lk.System:
    with lk.System("pick_loop") as s:
        camera, detector = Camera(), Detector(work_s=0.040)
        supervisor, grasp, planner = Supervisor(), GetGrasp(), PlanGraspMotion(work_s=0.020)
        jtc, collision = JointTrajectoryController(), CollisionDetection()
        servo, motor = ServoLoop(), Motor()

        detector_out = detector(camera.o.frame)
        grasp_out = grasp(detector_out.detections, supervisor.o.mode)
        planner_out = planner(grasp_out.grasp, motor.o.joint_feedback)
        collision_out = collision(motor.o.joint_feedback)
        jtc_out = jtc(planner_out.plan, motor.o.joint_feedback, collision_out.verdict)
        servo_out = servo(jtc_out.command, motor.o.joint_feedback)
        motor(servo_out.torque)
    return s
```

**3. Placement** says where each part runs, its address (`computer=`, `process=`, `thread=`), and how fast. This is
where cascading controllers get their rates; a part with no `hz` steps once per message on its queue input. What
carries messages between processes is the transport.

```python
cell = system()
deployment = lk.Deployment(cell, transport="dora")   # one_process=True instead: the same loops as threads of one process
# lk.Deployment(cell, transport="dora", language="cpp")   # each node's C++ side where one counts (A68); {"*": "cpp", "planner": "python"} per node
deployment.place(cell.supervisor, process="supervisor", hz=1)
deployment.place(cell.camera, process="camera", hz=30)
deployment.place(cell.detector, process="perception")
deployment.place(cell.grasp, process="task", hz=10)
deployment.place(cell.planner, process="task")               # its own thread in the task process
deployment.place(cell.jtc, process="control", hz=100)
deployment.place(cell.collision, process="control", hz=200)
deployment.place(cell.servo, cell.motor, process="servo", hz=1000)
deployment.summary()                                 # the placement as text, before anything runs
deployment.start()
```

Two `place()` calls with the same `thread="control"` share one thread; an unnamed call is a thread of its own.
`computer="win-a"` puts a process on another machine. The old words still work: `backend=dora` (now
`transport="dora"`), `backend=inproc` (`one_process=True`) and `host=` (`computer=`). `deployment.describe()` reads each wire
back as `same thread`, `across threads`, `across languages`, `across processes` or `across computers` (CONTRACT §4.4).

`deployment.summary()` prints every loop's rate and every edge between threads:

```text
pick_loop on dora (real time): 9 boxes, 6 processes, 8 threads
  supervisor        1 Hz  supervisor
  camera           30 Hz  camera
  perception  on message  detector
  task             10 Hz  grasp
              on message  planner
  control         100 Hz  jtc
                  200 Hz  collision
  servo          1000 Hz  servo -> motor
  between threads (10 edges):
    camera.frame -> detector.frame                queue 2               camera -> perception  (30 Hz -> on message)
    motor.joint_feedback -> jtc.joint_feedback    latest, stale 0.1 s   servo -> control  (1000 Hz -> 100 Hz)
    jtc.command -> servo.command                  latest, stale 0.05 s  control -> servo  (100 Hz -> 1000 Hz)
    ...
```

The full file is [`examples/usecases/pick_loop.py`](examples/usecases/pick_loop.py). Run it:

```bash
python -m examples.usecases pick_loop
```

```bash
python -m examples.usecases pick_loop --backend dora
```

The run prints, per box, the rate asked and the rate measured on the box's own clock, and how many times each
wired input held a value. `python -m examples.usecases` lists the other use cases (behaviour-tree leaves, the
hardware interface as a tree of parts, a fleet, two arms, a non-robot material line, live software update, an
attached script, ...).

## Running on dora

- **Install:** `pip install like_keras[dora]` brings dora-rs 0.5.0 and its CLI; a deployment refuses any other dora
  version, naming both.
- **A coordinator and a daemon must be running.** On a machine that runs none, `dora up` starts them once, or wrap
  the run: `with dora.up(): deployment.start(until=10)`. With none answering, `start()` says so and names both fixes.
- **A daemon with a name is fine.** A daemon started with `--machine-id` (a distributed set-up) takes every process
  placed without `computer=`: no `computer=` means this machine. `computer=` (its old word `host=` still works) is
  for another machine's daemon.
- **`start()` returns only when every process is stepping.** A node that fails at start-up makes `start()` raise
  with the node's own last lines, and the dataflow is stopped; nothing is left restarting.
- **What a node needs to rebuild its part:** components and message types are imported by `module:qualname`, so
  they live in a module, not in `__main__`; params round-trip through JSON.
- **Rates:** a Python loop holds its rate up to about 500 Hz as a dora node on a busy workstation. A 1 kHz Python
  loop holds it as a thread (`inproc`) and drops to 85-95 % as a dora node under load: put a loop that fast in C++
  (`lk.native`, CONTRACT §6), which runs outside the GIL at a real-time priority.
- **Not on dora 0.5:** changing a running deployment (`deployment.live`), refused by name.

## Start, stop and attach (`lk run / start / stop / status`)

A deployment runs under a name; the CLI starts, stops and looks at it the way `ros2 run` / `ros2 node` do (CONTRACT §15
A79). v1 is deliberately simple: no hand-over, no auto-start, no queue. To take a name from whatever runs it, stop it
first.

| like_keras | ROS 2 | what it does |
|---|---|---|
| `lk run TARGET [--name NAME]` | `ros2 run pkg exe` | foreground: hold the name, build the Deployment, serve until Ctrl-C / SIGTERM |
| `lk start TARGET [--name NAME]` | `ros2 launch` (one node) | the same as a systemd user unit; returns once it answers; refuses a running name |
| `lk stop NAME` | kill the node | systemctl's stop for a unit it started, else SIGTERM to whoever holds the name (a script too) |
| `lk status [NAME] [--json]` / `lk list` | `ros2 node list` | running, not-running or held-by-other, with pid, address and who started it |
| `lk ls / echo / pub / call ADDRESS`, `lk attach PART --at ADDRESS` | `ros2 topic list / echo / pub`, `ros2 service call` | attach to what is running (A72, A74) |
| `lk lifecycle NAME get [PATH] / set PATH TRANSITION / manage MANAGER VERB` | `ros2 lifecycle get / set` | a running component's managed lifecycle (A88); last line `{name, path, manager, verb, state, states, why}`, exit 0 / 11 refused / 2 usage |

TARGET is `"module:callable"` (a builder of an unstarted Deployment), or anything a resolver registered on the entry
point group `like_keras.targets` understands: robot_drivers resolves a plugged device, so `lk start
usb:8086:0b5b:130523071221` runs the D405 with its deployed driver. Every verb's last stdout line is one JSON object
(`device, name, state, address, pid, unit, started_by, why`); exit 0 done, 3 already running, 11 refused, 2 usage.

The two happy paths:

1. **Dev:** plug a device in, `lk start <device>` (or RobotDx's Start button), look at it with `lk echo` or RobotDx,
   then `lk stop <device>`.
2. **A deployed script:** it runs its own deployment (`lk run`, or `like_keras.names.own` in-process); RobotDx just
   attaches. To take a device from a dev run, `lk stop` it first.

## Across computers

One description, each part placed on a computer, one `start()` on the workstation (CONTRACT §15 A70):

```python
deployment = lk.Deployment(cell, transport="dora")
deployment.place(cell.link, computer="cell-3lf70284", process="core-link", hz=100)   # beside the arm's core
deployment.place(cell.tree, computer="cell-3lf70284", process="planner", hz=50)     # "workstation": drop computer=
deployment.place(cell.states, process="viewer")                                     # this computer
deployment.ship(twin.bundle_root())     # data beside the code; the venv, import path and plan are sent anyway
deployment.start()                      # each computer starts what is placed on it
deployment.slice("cell-3lf70284")       # that computer's part alone, as a dataflow `dora run` starts
```

- **The other computer** runs an `lk-host`: python3.12, a dora 1.2.0 daemon named after it and pointed at this
  computer's coordinator, and sshd. Its name is an ssh Host (`~/.ssh/config`, or the file `LK_SSH_CONFIG` names);
  start() mirrors the launcher's venv, import path and plan there over rsync, so moving a part is one placement line.
- **The coordinator must be reachable:** `with dora.up(machine_id="workstation", interface="0.0.0.0", listen=<this
  computer's LAN address>):`. start() refuses a computer whose daemon has not joined, one ssh cannot reach, and a
  pair of computers whose data never meets, naming each. `interface` stays "127.0.0.1" by default: 0.0.0.0 with
  lk-host's root ssh is for the bench LAN only; a site needs Tailscale/WireGuard and a non-root lk-host user.
- **Keep the always-on core out of the launch:** the coordinator is a single point of failure, so the arm's core runs
  as the box's own service and a launched brain reaches it with `like_keras.attach.Proxy`.
  [`examples/cell_launch`](examples/cell_launch/cell.py) is the whole example.

## Tests

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test python kpi/run.py conformance
```

`kpi/` is the frozen ruler (CONTRACT §10-11); `kpi/run.py <suite>` runs it in a private network namespace with a dora
of its own, so it never touches a dora that is already running. `tests/` holds each lane's own tests, run the same
way one file at a time (each file's docstring has its line).

## Any domain

Zach, 2026-11-30: *"Like keras should be a separate systems modelling package ... that way the blackbox viewers and
stuff can literally work for any domain."* Components, ports, Systems, slots and deployments never named a domain; since
CONTRACT §15 A61 the message types do not either. They come from **catalogues** (`like_keras.catalogue`): robot_msgs is
the first (`pip install robot-msgs`: it announces itself through an entry point), and any package of frozen dataclasses
is another.

```python
import dataclasses
import like_keras as lk
from like_keras.catalogue import Catalogue, register

flow = register(Catalogue("flow_msgs", version="0.1"))

@flow.message("flow/Bale")
@dataclasses.dataclass(frozen=True)
class Bale:
    stamp: float
    material: str
    mass_kg: float
    number: int

class Baler(lk.Component):
    pet = lk.In(Stream, queue=8)
    bale = lk.Out(Bale)
    ...
```

`examples/material_flow/plant.py` is a material-recovery line (feeder, sorter, baler, ledger) built this way. It is
described, run under lockstep, reports on ports of its own (`notes`, `status`), recorded and replayed with no robot
package importable; `tests/test_catalogue.py` runs it with `import robot_msgs` made to raise.

```bash
python examples/material_flow/plant.py
```

An installed package announces its catalogue with an entry point, without importing like_keras:

```toml
[project.entry-points."like_keras.catalogues"]
robot_msgs = "robot_msgs._like_keras:catalogue"
```

No module of like_keras imports a robot package (CONTRACT §15 A75). The robot adapter, robot_models parts and a robot_msgs
HardwareInterface on ports, is `robot_components.hardware` and `robot_components.hardware_interface`.

**A Component declares only its own ports** (A75): like_keras gives it no `log`, `health` or `metrics`. What the
runtime sees (step times, stale inputs, a logged error, an exception) reaches it through hooks that name no port
(`runtime_report`, `log_record`, `forward_raised`), and it sends on ports it declares with `self.send(port, value)`;
`lk.Out(T, monitor=True)` marks a stream `lk top` should show. The robotics domain's standard ports, `diagnostics`
("dx"), `log` and `metrics` among them, are `robot_components.RobotComponent`'s.

**A managed lifecycle, opt-in** (A88; ROS 2 managed nodes, Nav2's lifecycle manager): a component that wants finer
steps than `activate` / `deactivate` defines any of `configure`, `cleanup`, `shutdown` and `on_error(error) -> bool`.
They are found by name, never defined on Component, so a component without them behaves exactly as before.
`start()` configures every component before it activates any; `stop()` finalizes them in reverse (`shutdown`, else
`cleanup`). At runtime `deployment.lifecycle.set(component, "deactivate")` pauses one component while every other group
steps on, `deployment.lifecycle.manager("vision", [...])` drives several in Nav2's order, and `lk lifecycle` does both
from a shell. Design: `docs/design/a88-component-lifecycle.md`.
