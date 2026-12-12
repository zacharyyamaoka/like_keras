# A88 — Component lifecycle (managed components), opt-in

Status: **accepted 2026-12-12** (Zach picked proposals 1 + 3 of
`reports/component-lifecycle-proposals-2026-12-12.html`; the dispatcher took the implementation calls below).
Prior art: ROS 2 managed nodes (`rclcpp_lifecycle`), Nav2 `lifecycle_manager`, Unity's message methods (hooks found
by name, an absent hook costs nothing).

Zach, 2026-12-12: *"the component doesn't need to do that. So we can still do the standard start/stop run etc. BUT if
this is like a lower level of granularity you can do"*; *"I like the 1 optional hooks that feels like what unity does.
we keep our fundamental classes pure"*; *"so yes I agree with 1 and 3"*.

## 1. Hooks: found by name, never defined on Component

| Hook | Transition (ROS name) | Called when |
|---|---|---|
| `configure(self)` | unconfigured → inactive | open what the component needs (a port, a model) without starting it |
| `activate(self)` | inactive → active | **already on Component**, unchanged; forward is called from now on |
| `deactivate(self)` | active → inactive | **already on Component**, unchanged; must not raise |
| `cleanup(self)` | inactive → unconfigured | release what `configure` opened; must not raise |
| `shutdown(self)` | any → finalized | final release; must not raise. Absent: `cleanup` runs in its place (when the component was configured) |
| `on_error(self, error) -> bool` | error_processing → unconfigured (True) / finalized (False or raised) | forward or a hook raised |

- WHY by name, not `def configure(self): pass` on Component (decided 2026-12-12): Component stays pure (Zach's
  words), CONTRACT §3's surface count is unchanged (the `reconfigure` precedent, A80), and the runtime knows exactly
  which hooks a class implements. Override detection would have worked too; the surface ratchet decided it.
- `configure`, `cleanup`, `shutdown`, `on_error` join `MEMBERS` (a port of that name is refused, as `reconfigure`).
- **Typo guard, at class definition** (`__init_subclass__`): ROS spellings `on_configure`, `on_activate`,
  `on_deactivate`, `on_cleanup`, `on_shutdown` raise `TypeError` naming the like_keras name (they would otherwise be
  read as an `on_<input>` callback or silently never called). A public method whose name is a near miss
  (`difflib` ratio ≥ 0.85) of `configure`/`cleanup`/`shutdown`/`on_error` and is not itself a known member emits a
  `UserWarning` naming the hook (a warning, not an error: `configured` may be deliberate).
- `cls._lk_hooks`: frozenset of the lifecycle hooks the class implements (activate/deactivate counted only when
  overridden).
- **Legacy rule (C1, the hard requirement):** a component without `configure`/`cleanup` behaves exactly as today.
  Its configure and cleanup are no-ops, so `activate()` still does everything and `deactivate()` still releases
  everything. Forward-only and activate/deactivate-only components see byte-identical event order, datasheets and
  hashes.

## 2. States

`ComponentState.lifecycle`: `unconfigured`, `inactive`, `active`, `finalized`, and the transitional
`error_processing`. It is a new field, **never mixed into** `mode`.

- `RuntimeReport` gains `lifecycle: str` (default `"active"` so existing constructions keep working).
- `mode` keeps today's values for every path that exists today (`initialization` before start, `operational` while
  active, `offline` after stop or an error). New: an **inactive** component reports mode `maintenance` (DroneCAN's
  "not doing its job on purpose"; the same word robot_msgs std.MODES and robot_components use).
- **like_keras's `mode` is a default a domain may override.** robot_components' RobotComponent replaces it with its type
  machine's box (PEP 0007) and projects the lifecycle through machine rows (`unconfigured` → `initialization`,
  `inactive` → `maintenance`, `finalized`/`error_processing` → `offline`). like_keras tests assert `mode` only on plain
  Components. On the wire the lifecycle is `robot_msgs` 0.40.0 `std/ComponentStatus.lifecycle` (its `LIFECYCLES` are
  byte-identical to the states here); like_keras keeps its own literals because the lean core imports no robot_msgs
  (agreed with the component state machine session, 2026-12-12; supersedes the earlier header.meta plan).
- `runtime_report` keeps being called (about once a second) while a component is inactive, with
  `report.lifecycle == "inactive"`, so a domain component can publish its status for it.

## 3. Deployment start / stop (Nav2 order)

- `start()`: **configure every component** (derived order, across groups), **then activate every component** (as
  today, group by group). A `configure` raising: the ones configured so far get `cleanup` in reverse, nothing is
  activated, start raises as an `activate` raising does today (CONTRACT §5.7).
- `stop()`: deactivate every active component in reverse (as today), then **finalize** every configured one in
  reverse (`shutdown`, else `cleanup`). Must not raise; a hook that raises is logged, shutdown continues.

## 4. Transitions at runtime: `deployment.lifecycle`

```python
deployment.lifecycle.state(robot.hw.j1)                 # "active"
deployment.lifecycle.set(robot.hw.j1, "deactivate")     # -> "inactive"; only j1's group waits
deployment.lifecycle.set(robot.hw.j1, "activate")       # -> "active"; configure is NOT re-run
deployment.lifecycle.states()                           # {path: state} for every leaf
```

- Transitions: `configure`, `activate`, `deactivate`, `cleanup`, `shutdown`. Allowed edges are ROS's: configure
  (unconfigured), activate (inactive), deactivate (active), cleanup (inactive), shutdown (unconfigured, inactive,
  active: deactivate first when active). Anything else raises `like_keras.LifecycleRefused` (a `ValueError`) naming
  the current state and the transitions allowed from it.
- A hook that raises during `set` (ROS: FAILURE): the component stays in its start state (an `activate` that raised
  is not deactivated), the error is chained on the `LifecycleRefused`.
- Runs through the backend's per-group seam (`run.restart(leaf, fn)`'s lock scope, A80): every other group keeps
  stepping. An inactive box is **not stepped**: forward is not called, nothing is sent; its inputs keep their latest
  value (queues keep filling as today). Under lockstep a transition lands at the next step boundary.
- Legacy components go through the same verbs (configure/cleanup are no-ops for them).
- Before `start()` or after `stop()`: refused, naming why. dora: refused naming the gap (as A56's `set_config`).
  `native` (C ABI v1): only activate/deactivate exist; the legacy rule applies.

## 5. Errors: `on_error`

- forward raises (today: the component's group deactivates, health error, offline for good). **Without `on_error`:
  exactly today**, and lifecycle becomes `finalized`.
- **With `on_error`:** after today's deactivation the component enters `error_processing`; `on_error(error)` runs.
  True → `cleanup` → `unconfigured` (the manager, the CLI or code can configure + activate it again; never an
  automatic restart). False, or `on_error` raises → finalize → `finalized`. The group-mates that were deactivated with
  it are reactivated (they did nothing wrong) unless the deployment is stopping.

## 6. Managers (Nav2 `lifecycle_manager`)

```python
vision = deployment.lifecycle.manager("vision", [cell.overhead_cam, cell.depth_filter, cell.detector], bond=False)
vision.startup()   # configure each in list order, then activate each in list order
vision.pause()     # deactivate in reverse
vision.resume()    # activate in order
vision.reset()     # deactivate (if active) then cleanup, reverse
vision.shutdown()  # shutdown, reverse
vision.states()    # {path: state}
```

- A member failing in `startup`/`resume`: the members this call brought up go back down (reverse) and the call raises.
- `bond=True`: when a member leaves `active` through an error, the manager pauses the rest (Nav2's bond, read from the
  runtime's own lifecycle state; no heartbeat traffic). Logged on the deployment's logger.
- Managers are registered on the deployment by name (`deployment.lifecycle.managers()`), so the CLI can reach them.

## 7. CLI over the attach socket (mirrors `ros2 lifecycle`)

```
lk lifecycle NAME get [COMPONENT_PATH] [--json]
lk lifecycle NAME set COMPONENT_PATH TRANSITION
lk lifecycle NAME manage MANAGER startup|pause|resume|reset|shutdown
```

Last stdout line is one JSON object (as every `lk` verb, A79). Exit 0 done, 11 refused, 2 usage.

## 8. Datasheet

`describe()["components"][path]["lifecycle_hooks"] = [sorted hooks]` **only** for a component implementing
`configure`, `cleanup`, `shutdown` or `on_error`, so every other component's sheet and hash are unchanged (the A80
rule). Live lifecycle states are not in the hash.

## 9. Not in this amendment

dora cross-process transitions; C ABI v2 hooks; lifecycle ports (proposal 4, later as an adapter on these verbs);
robot_components projecting inactive → its own status machine (a follow-up in that repo); auto-start lists.

## 10. Details the ruler chose (2026-12-12, frozen by `tests/test_a88_lifecycle.py`)

Where §1-§9 left a detail open, the acceptance tests pin the obvious reading:

- `deployment.lifecycle.set(component, transition)` returns the new state (`"inactive"`, ...). `state(component)` and
  `states()` are keyed and read by component path as in `describe()["components"]` (`"rig.target"`). An unknown
  transition word is a `LifecycleRefused` naming the five transitions. `component._lk.lifecycle` reads
  `"unconfigured"` before start and `"finalized"` after stop; a stopped deployment starts again from `unconfigured`
  (today's restartability holds).
- `stop()` finalizes a component that is inactive without deactivating it again, and never finalizes twice (a
  component already `finalized` at runtime gets no hook at stop).
- A `configure` raising in `start()` propagates the hook's own exception (as an `activate` raising does today); a
  hook raising inside `set` or a manager verb raises `LifecycleRefused` with the hook's error as `__cause__`.
- dora: `LifecycleRefused` whose message names dora (and the cross-process gap, §9).
- Managers: `deployment.lifecycle.managers()` is `{name: manager}`; a manager may be made before `start()` (a builder
  registers it so `lk lifecycle ... manage` reaches it). `reset()` is Nav2's: every member deactivated (reverse), then
  every member cleaned up (reverse). `shutdown()`: deactivations in reverse and finalizations in reverse (whether they
  interleave per member is not pinned). A failing `startup()`/`resume()` raises `LifecycleRefused` and leaves no
  member it brought up `active`.
- `lk lifecycle`: the last stdout line is one JSON object with exactly the keys
  `{"name", "path", "manager", "verb", "state", "states", "why"}` (null when not applicable): `get` without a path
  fills `states` with every leaf; `get PATH` / `set PATH T` fill `path` and `state` (on a refusal `state` is the
  unchanged current state); `manage M V` fills `manager`, `verb` and `states` (the manager's members); `why` is null
  unless refused. TRANSITION and the manager verbs are argparse choices (anything else: usage, exit 2). A name nobody
  runs, an unknown path or manager, an illegal transition: exit 11 with `why`.
