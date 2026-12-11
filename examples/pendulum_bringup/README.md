# Pendulum bring-up through a part component

Milestone 2 asks for "a calibrated, homed robot that is ready to go", and for sim to real to stay one switch. The bring-up
skills and controllers talk to robot_msgs' `HardwareInterface`. Milestone 1 talks to the CAN 11 board through a like_keras
part component (`part_component(MoteusServoPart(...))`). This example is the seam between the two: an adapter that lets a
part component serve a `HardwareInterface`, and the same bring-up run through it and through a plain twin.

```
robot_skills HomePendulumBottom ──► robot_msgs run_sequence ─┐
robot_controllers moves + holds ─────────────────────────────┤
                                                             ▼
                                              robot_msgs HardwareInterface
                                       ┌─────────────────┴───────────────────┐
                          plain twin (sim2real analytical)     PartComponentBackend (adapter.py)
                                                                  like_keras Deployment, one thread:
                                                                  PartHost ─command─► part_component ─read─► PartHost
                                                                                         │
                                                                     driver_moteus MoteusServoPart, firmware twin
                                                                     (the board's own position loop) on a rigid pendulum
```

## Run it

The script homes on both twins, runs the hold rung, and prints one JSON line (angles in degrees):

```bash
env -u VIRTUAL_ENV uv run --project /home/bam/like_keras/examples/pendulum_bringup --directory /home/bam/like_keras/examples python -m pendulum_bringup.bringup
```

The gate (device-free; about two minutes of wall time on a loaded host, most of it the two homing runs: in twin time,
159 s on the plain analytical twin and 76 s through the part component on the firmware twin):

```bash
env -u VIRTUAL_ENV uv run --project /home/bam/like_keras/examples/pendulum_bringup pytest -q -s /home/bam/like_keras/examples/pendulum_bringup/tests
```

## What the gate holds

`tests/test_bringup_gate.py`, committed before the code:

- **Homing**: the plain twin and the part component each find the hidden bottom within 0.05 deg, and their two zeros
  agree within 0.05 deg. The plants are different code (the analytical one smooths friction with tanh and integrates
  RK4; the firmware twin runs the board's loop on a rigid joint whose friction sticks), so each is also judged on its own
  truth.
- **The define moves the frame**: after homing through the part component, the encoder reads the true angle from the
  hidden bottom.
- **The hold rung**, after homing: three min-jerk moves (0 -> +30 -> -30 -> 0 deg) within 1.0 deg p95 and every hold within
  0.1 deg, judged on the encoder.
- **It can fail**: the same rung with the feed-forward zeroed is red (the +30 and -30 deg holds miss by 0.25 deg).
- **The loop**: one part command and one part read per cycle. With 5 % of replies dropped by a test shim the cycle count
  stays within 1 % of the clean run, every lost reply is counted, and none is waited on: the test times each write
  itself, and a lost-reply write may cost at most one period more than an answered one (none over 0.5 s, the whole run
  within 50 % of the clean run's wall time).
- **No device, no viewer**: the part is the firmware-twin backend, never `backend="real"`; nothing imports a viewer.

## How the adapter works

`PartComponentBackend(part, key="can#11")` builds a Deployment with two components on one thread at the part's rate: a
small host component, then the part component. Each `write()` is one step. The host sends the command, the part
component applies it and reads the part once, and the next step hands that read back. A failed read (a lost reply)
returns at once and is counted in `lost_replies`. `read()` then keeps the last state that did arrive. A `ServoCommand`
has no define and a servo part has no define verb, so the adapter keeps the define as an encoder shift, as a board and
sim2real's MuJoCo backend do.

## Files

| File | What it is |
|---|---|
| `adapter.py` | `PartComponentBackend`: a part component as a robot_msgs `HardwareBackend` |
| `twin.py` | the two twins on one `JointTable`; `EncoderDefines` (the plain twin's define) |
| `twin_values.py` | `PendulumTwinValues`: one set of numbers for both plants |
| `feedforward.py` | `PendulumFeedforward`: gravity / rigid-body feed-forward in the homed frame |
| `bringup.py` | `home()`, `track_and_hold()`, and the script |
| `homing_outcome.py`, `rung_outcome.py` | the two result records |
| `tests/` | the gate, its shims (`CountingServoPart`, `DroppingServoPart`) |

## Left

- The adapter is generic over any servo part. It lives here for now. Once the seam is decided it belongs in
  `robot_components.hardware` or robot_models' adapters.
- The hold needs 700 N.m/rad. moteus takes per-command gains only as scales of its configured gains, and driver_moteus
  clamps a scale to [0, 1]. CAN 11's as-found gain is 800 N.m/rev (127.3 N.m/rad; the old 63.7 was stale after the 11-30 re-flash), so a command can never ask for 700. The real joint limit-cycles above about 254.6 N.m/rad (509 oscillates at 10 deg/s, 700 limit-cycles); 254.6 is the kept quiet rung. This twin
  runs its board at 700 N.m/rad. On the rig, either the configured gain is raised or the driver lets a scale go above 1.
