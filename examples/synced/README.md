# Synced inputs: a step that is a pure function of inputs that belong together in time

A camera frame arrives 50 ms after its shutter fired. Paired with whatever joint reading the component holds when the
frame ARRIVES, a tool moving at 0.5 m/s is 17 mm from where the pairing says. Matched on the frame's stamp, it is
under 1 mm. Zach, 2026-12-02: "a lead input with the rule written on the port ... the sync thing decorator on the
function ... we can just support different ways of matching things together".

```python
import like_keras as lk


class GraspFromFrame(lk.Component):
    frame = lk.In(Image, queue=4)                                              # leads: one call per frame
    joints = lk.In(JointState, at="frame", match="interpolate", within=0.020)  # as they were at its stamp
    belt = lk.In(BeltState, at="frame", match="latest", within=0.050)
    grasp = lk.Out(Grasp)

    def forward(self, frame, joints, belt):
        return find_grasp(frame, joints, belt)
```

Run every example below, on the logical clock, in about a second:

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced
```

## Three ways to say it, one mechanism

| You write | It means |
|---|---|
| `joints = lk.In(JointState, at="frame", match="interpolate", within=0.020)` | The rule on the port. `frame` leads: the function runs once per message on it, and `joints` is given as it was at that message's stamp. `forward(self, frame, joints)` is unchanged. |
| `@synced(on="frame", joints="interpolate", belt="latest", within=0.020)` above `forward` | The same rule on the function (`from like_keras.synced import synced`). It sets the port options above and nothing else. An input it does not name stays a plain latest input. |
| `@synced(joints="interpolate", within=0.020)` above `on_frame(self, frame, joints)` | The same on an `on_<input>` callback: that callback's own input leads. Each callback may say its own rule, so one component can do different things on different functions. |
| `@synced(within=0.010)` above `forward(self, left, right)` | No lead. The function runs on the first set, one message from each input, whose stamps are within 10 ms of each other (the ROS message_filters rule). |

## The rules

Each is judged against the lead's stamp. `within=` is how far, in seconds, a reading's stamp may be from it.

| `match=` | What the function is given | Does it wait? |
|---|---|---|
| `"latest"` | The last reading at or before the stamp. | Never. |
| `"nearest"` | The reading closest to the stamp, before or after. | For the first reading at or after the stamp. |
| `"interpolate"` | A reading for exactly the stamp, between the readings either side. The type says how, with an `interpolate(self, other, alpha)` method, as robot_msgs' `Pose` and `Transform` have. | As `"nearest"`. |
| a function | `rule(lead, readings, within)` returns the value, `None` for no match, or `like_keras.synced.WAIT`. For a match on an id, such as a camera trigger's tag, with no clock involved. | When it returns `WAIT`. |

## What was decided

- **The stamp is `header.stamp`** (the robot_msgs convention), or a `stamp` field on a message that has no header. A
  type with neither is refused by `describe()` and `start()`, saying why.
- **The stamp has to be when the thing happened.** A camera that stamps its frames on arrival (as the D435 does in the
  pick loop today) makes every rule here as wrong as a plain latest input. Fixing that stamp, or matching on the
  trigger's tag, is worth more than any rule.
- **No match: the lead is skipped and counted, never silently.** The count goes out on the `metrics` port as
  `skipped.<input>`, and `like_keras.synced.tally(component)` reads it in a test.
- **What is remembered is bounded.** `queue=n` messages per input: 64 for a matched input and 8 for a lead unless you
  say. A reading no later lead can use is forgotten at once. A lead waits for a later reading only until more leads
  are waiting than its queue holds; then the oldest is skipped and counted.
- **Nothing is missed between two steps.** A component with synced inputs reads every message that arrived since its
  last step, however slowly it steps: example 1 steps at 10 Hz under a 100 Hz arm. It may sit in a group with `hz` or
  in a rate-less one.
- **One call per step,** so one frame per sender step as before. When two leads are decided at once, the second is
  called in a step of its own, straight after.
- **The same pairs everywhere.** Which reading a frame gets depends on the stamps alone: the same on every run, at
  every step rate, on `inproc` and on `dora`. `describe()` shows each input's rule.
- **`interpolate` needs a type that says how.** On a type with no `interpolate` method (an image, a mode, a count) it
  is refused when the class is made.
- **It does not mix with `@live_io`.** A recipe waits for its inputs itself; a synced step is called once per matched
  set. A class with both is refused when it is made, with the fix: match in one component, wire it into the recipe.

## 1. A frame, with the joints as they were when its shutter fired

The rule is written on the port. `frame` leads, so `forward` runs once per frame, and `joints` is given as it was at the frame's stamp: interpolated between the two readings either side of the shutter. The body is a pure function of values that belong together. The frame arrives 50 ms after its shutter; the joints it is given are still the ones from the shutter, to within a hundredth of a millimetre.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.frame_with_joints
```

```python
class GraspFromFrame(lk.Component):
    frame = lk.In(Frame, queue=4)  # leads: one call per frame
    joints = lk.In(JointReading, at="frame", match="interpolate", within=0.020)
    pairing = lk.Out(Pairing)

    def forward(self, frame, joints):
        return Pairing(frame=frame.number, frame_stamp=frame.stamp, joints_stamp=joints.stamp,
                       position_m=joints.position_m)
```

It prints:

```
describe() shows the rule on the port: joints {'at': 'frame', 'match': 'interpolate', 'within': 0.02}
frame   shutter at   joints given for   tool position given   the truth   off by
    1     0.0000 s           0.0000 s               0.00 mm     0.00 mm   0.00 mm
    2     0.0667 s           0.0667 s              33.23 mm    33.23 mm   0.00 mm
    3     0.1333 s           0.1333 s              65.88 mm    65.88 mm   0.00 mm
    4     0.2000 s           0.2000 s              97.35 mm    97.35 mm   0.00 mm
    5     0.2667 s           0.2667 s             127.10 mm   127.10 mm   0.01 mm
matched 5, skipped none, joint readings still remembered: 24
```

## 2. The same frame and joints, with a belt reading held as "latest"

The same rule written on the function. `@synced` sets exactly what the port options of example 1 set, so use whichever reads better: here the rule sits in one place, right above a body that is a pure function of matched values. Two inputs follow the frame, each by its own rule: the joints are interpolated to the shutter time, and the belt reading is the last one at or before it (never one from after the shutter).

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.frame_with_belt
```

```python
class GraspOnBelt(lk.Component):
    frame = lk.In(Frame)
    joints = lk.In(JointReading)
    belt = lk.In(BeltReading)
    grasp = lk.Out(Grasp)

    @synced(on="frame", joints="interpolate", belt="latest", within=0.020)
    def forward(self, frame, joints, belt):
        return Grasp(frame=frame.number, frame_stamp=frame.stamp, tool_m=joints.position_m, belt_stamp=belt.stamp,
                     belt_m=belt.travel_m)
```

It prints:

```
frame   shutter at   tool (interpolated)   belt reading from   belt travel
    1     0.0000 s             0.00 mm     0.0000 s ( 0.0 ms before)      0.0 mm
    2     0.0667 s            33.23 mm     0.0600 s ( 6.7 ms before)     18.0 mm
    3     0.1333 s            65.88 mm     0.1200 s (13.3 ms before)     36.0 mm
    4     0.2000 s            97.35 mm     0.2000 s ( 0.0 ms before)     60.0 mm
    5     0.2667 s           127.10 mm     0.2600 s ( 6.7 ms before)     78.0 mm
    6     0.3333 s           154.59 mm     0.3200 s (13.3 ms before)     96.0 mm
    7     0.4000 s           179.34 mm     0.4000 s ( 0.0 ms before)    120.0 mm
    8     0.4667 s           200.89 mm     0.4600 s ( 6.7 ms before)    138.0 mm
    9     0.5333 s           218.89 mm     0.5200 s (13.3 ms before)    156.0 mm
matched 9, skipped none
```

## 3. Two sensors with no lead, matched within a tolerance

`@synced(within=0.010)` with no `on=`. Neither input sets the moment; the function runs on the first pair of scans whose stamps are within 10 ms of each other (the ROS message_filters rule). The left sensor scans 20 times a second and the right one 25, so some scans have no partner: they are skipped, and counted.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.two_sensors
```

```python
class Width(lk.Component):
    left = lk.In(Scan)
    right = lk.In(Scan)
    pair = lk.Out(ScanPair)

    @synced(within=0.010)
    def forward(self, left, right):
        return ScanPair(left_stamp=left.stamp, right_stamp=right.stamp, left_m=left.range_m, right_m=right.range_m)
```

It prints:

```
left scan at   right scan at   apart
     0.000 s         0.000 s      0 ms
     0.050 s         0.040 s     10 ms
     0.150 s         0.160 s     10 ms
     0.200 s         0.200 s      0 ms
     0.250 s         0.240 s     10 ms
     0.350 s         0.360 s     10 ms
     0.400 s         0.400 s      0 ms
matched 7, skipped {'right': 4, 'left': 2}
```

## 4. The old ways and the new rules side by side, against a known truth

Five consumers of the same frames and joints for 40 s. The two ways like_keras had before pair by arrival, and are off by 17 mm and 5 mm for a tool moving at up to 0.5 m/s. The three synced rules pair by the frame's stamp: about 1 mm for "latest", under 1 mm for "nearest", and a hundredth of a millimetre for "interpolate". This is a mock cell with a known truth, not a measurement of the real one, and it only holds when the frame's stamp is its shutter time: a camera that stamps frames on arrival makes every rule as wrong as the first row.

```bash
env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras python -B -m examples.synced.pairing_error
```

It prints:

```
A mock arm at 100 Hz, a camera at 15 frames a second whose frames arrive 50 ms late, 40 s on the logical clock.
how a frame is paired with the joints    frames    typical      worst
before: a latest input                      599   17.01 mm   28.32 mm
before: one from each queue                 599    5.31 mm   10.00 mm
synced, match="latest"                      599    1.06 mm    3.33 mm
synced, match="nearest"                     599    0.71 mm    1.67 mm
synced, match="interpolate"                 599    0.00 mm    0.01 mm
```

## Not in this version

- **C++.** `lk::InOpts` has no `at`, `match` or `within` yet. The rule on the port is the spelling C++ can share; the
  matching itself would have to be written again in the C++ runtime, without allocating on the real-time thread.
- **`interpolate` for robot_msgs' `JointState`.** It has no `interpolate` method today (`Pose` and `Transform` do), so
  `match="interpolate"` on it is refused until it gains one. `"latest"` and `"nearest"` work on it now.
- **A different tolerance per input in the decorator.** `@synced(..., within=)` is one tolerance for the inputs it
  names; write `within=` on a port for one of its own.
- **Stamps that go backwards.** Messages are kept in stamp order whatever order they arrive in, but a lead older than
  one already handled finds its readings forgotten, and is skipped.
