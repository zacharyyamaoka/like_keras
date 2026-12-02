"""The words of README.md around the examples. `python -m examples.synced --write-readme` puts each example's
component and its real printed output between HEAD and TAIL, so no output in the README is typed by hand."""

HEAD = '''# Synced inputs: a step that is a pure function of inputs that belong together in time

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

'''

TAIL = '''
## Not in this version

- **C++.** `lk::InOpts` has no `at`, `match` or `within` yet. The rule on the port is the spelling C++ can share; the
  matching itself would have to be written again in the C++ runtime, without allocating on the real-time thread.
- **`interpolate` for robot_msgs' `JointState`.** It has no `interpolate` method today (`Pose` and `Transform` do), so
  `match="interpolate"` on it is refused until it gains one. `"latest"` and `"nearest"` work on it now.
- **A different tolerance per input in the decorator.** `@synced(..., within=)` is one tolerance for the inputs it
  names; write `within=` on a port for one of its own.
- **Stamps that go backwards.** Messages are kept in stamp order whatever order they arrive in, but a lead older than
  one already handled finds its readings forgotten, and is skipped.
'''
