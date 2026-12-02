"""Synced inputs: a step that is a pure function of inputs that belong together in time (CONTRACT §15 A64).

    class GraspFromFrame(lk.Component):
        frame = lk.In(Image, queue=4)                                              # one call per frame
        joints = lk.In(JointState, at="frame", match="interpolate", within=0.020)  # as they were at its stamp
        belt = lk.In(BeltState, at="frame", match="latest", within=0.050)
        grasp = lk.Out(Grasp)

        def forward(self, frame, joints, belt):
            return find_grasp(frame, joints, belt)

The input named by `at=` leads: the function runs once per message on it, and each other input is given as it was at
that message's stamp. The same rule can be written on the function, and that is all the decorator does:

    from like_keras.synced import synced

    @synced(on="frame", joints="interpolate", belt="latest", within=0.020)
    def forward(self, frame, joints, belt): ...

    @synced(joints="interpolate", within=0.020)       # on an on_<input> callback: that input leads
    def on_frame(self, frame: Image, joints: JointState) -> Found: ...

    @synced(within=0.010)                             # no lead: the first set of one message from each input whose
    def forward(self, left, right): ...               # stamps are within 10 ms of each other (ROS message_filters)

The rules (`match=`), each judged against the lead's stamp, with `within=` how far in seconds a reading's stamp may
be from it:

    "latest"       the last reading at or before the stamp. Never waits.
    "nearest"      the reading closest to the stamp. Waits for the first reading at or after it.
    "interpolate"  a reading for exactly the stamp, between the readings either side. Waits like "nearest".
                   The type says how: `interpolate(self, other, alpha)`, as robot_msgs' Pose and Transform have.
    a function     `rule(lead, readings, within)` returning the value, None (no match) or WAIT. For a match on an id,
                   such as a camera trigger's tag.

WHY the stamp and not the arrival (Zach's note of 2026-12-02, "Synced Inputs"): paired by arrival, a frame gets the
joints from when it ARRIVED, 50 ms after the shutter; for a tool at 0.5 m/s that is 17 mm. The stamp is `header.stamp`
(the robot_msgs convention), or a `stamp` field on a message that has no header. It has to be when the thing happened:
a camera that stamps its frames on arrival makes every rule here as wrong as the old ones.

A lead with no match is skipped and counted on the `metrics` port as `skipped.<input>`, never silently. What is
remembered is bounded: `queue=n` messages per input (64 for a matched input, 8 for a lead, unless you say), and a
reading no later lead can use is forgotten at once. A lead waits for a later reading only until more than its queue
are waiting; then the oldest is skipped and counted.

WHY a module and not a top-level name: the public surface of CONTRACT §3 does not grow (as like_keras.live_io).
"""

from __future__ import annotations

import bisect
import copy
import dataclasses
import functools
import inspect
from typing import Any

from like_keras.component import MATCH_RULES, _Port, message_type, path, type_name

LEADS = 8  # lead messages that may wait for a match, unless queue= says otherwise
REMEMBERED = 64  # readings kept per matched input, unless queue= says otherwise


class _Sentinel:
    def __init__(self, name: str) -> None:
        self.name = name

    def __repr__(self) -> str:
        return self.name


WAIT = _Sentinel("WAIT")  # what a rule returns when a reading that has not arrived yet may still decide the match
_NO_MATCH = _Sentinel("NO_MATCH")


def synced(function: Any = None, *, on: str | None = None, within: float | None = None, **rules: Any) -> Any:
    """Say on the function which inputs belong together (the module docstring has the forms). `on` names the input
    that leads; each other keyword names an input and its rule; `within` is the tolerance in seconds. It sets the
    same options `lk.In(at=, match=, within=)` sets, so use whichever reads better."""
    if function is not None and not (on or rules or within is not None):
        raise TypeError("@synced needs its rule: @synced(on=\"frame\", joints=\"interpolate\", within=0.020), or "
                        "@synced(within=0.010) for inputs that must all be within a tolerance of each other")
    if on is None and not rules and within is None:
        raise TypeError("@synced() says no rule. Fix: @synced(on=\"frame\", joints=\"interpolate\", within=0.020), "
                        "or @synced(within=0.010) for inputs that must all be within a tolerance of each other")
    if within is not None and not within >= 0:
        raise ValueError(f"@synced(within={within!r}): within is a time in seconds, >= 0")
    for name, rule in rules.items():
        _check_rule(rule, f"@synced({name}={rule!r})")

    def mark(target: Any) -> Any:
        if not inspect.isfunction(target):
            raise TypeError(f"@synced marks a function (forward, or an on_<input> callback), not {target!r}")
        target._lk_synced = (on, within, dict(rules))
        return target

    return mark(function) if function is not None else mark


def tally(component: Any) -> dict[str, Any]:
    """What a synced component has done so far: how many calls it made (`matched`), what it skipped by input, how
    many leads are waiting for a later reading, how much each input remembers, and whether a decided lead is waiting
    for the next step (`ready`)."""
    plan = getattr(type(component), "_lk_sync", None)
    if plan is None:
        raise TypeError(f"{type(component).__qualname__} has no synced input")
    state = component.__dict__.get("_lk_synced") or _State(plan)
    remembered: dict[str, int] = {}
    for buffers in state.buffers:
        for name, buffer in buffers.items():
            remembered[name] = remembered.get(name, 0) + len(buffer.stamps)
    waiting = sum(len(buffers[match.lead].stamps) for match, buffers in zip(plan.matches, state.buffers, strict=True)
                  if match.lead is not None)
    return {"matched": state.matched, "skipped": dict(state.skipped), "waiting": waiting, "remembered": remembered,
            "ready": plan.ready(component)}


# ---------------------------------------------------------------- stamps and the rules


def stamp_of(message: Any) -> float:
    """When the message happened: `header.stamp`, or `stamp` on a message with no header."""
    header = getattr(message, "header", None)
    try:
        return header.stamp if header is not None else message.stamp
    except AttributeError:
        raise TypeError(f"{type(message).__name__} carries no stamp (no header.stamp, no stamp field), and a synced "
                        "input is matched on when its message happened. Fix: give it a header or a stamp field") from None


def _restamped(message: Any, stamp: float) -> Any:
    """An interpolated reading is a reading for the lead's stamp, so it says so."""
    if not dataclasses.is_dataclass(message):
        return message
    header = getattr(message, "header", None)
    if header is not None and dataclasses.is_dataclass(header):
        return dataclasses.replace(message, header=dataclasses.replace(header, stamp=stamp))
    return dataclasses.replace(message, stamp=stamp) if hasattr(message, "stamp") else message


class _Buffer:
    """What one input remembers for one function: its messages in stamp order, never more than `bound`."""

    __slots__ = ("bound", "stamps", "values")

    def __init__(self, bound: int) -> None:
        self.stamps: list[float] = []
        self.values: list[Any] = []
        self.bound = bound

    def add(self, message: Any) -> bool:
        """Remember `message`; True when the oldest had to go to make room."""
        stamp = stamp_of(message)
        index = bisect.bisect_right(self.stamps, stamp)
        self.stamps.insert(index, stamp)
        self.values.insert(index, message)
        if len(self.stamps) > self.bound:
            del self.stamps[0], self.values[0]
            return True
        return False

    def forget_before(self, stamp: float) -> None:
        """Drop what no lead at or after `stamp` can use: everything before the last reading at or before it."""
        index = bisect.bisect_right(self.stamps, stamp) - 1
        if index > 0:
            del self.stamps[:index], self.values[:index]


def _latest(buffer: _Buffer, stamp: float, within: float | None) -> Any:
    index = bisect.bisect_right(buffer.stamps, stamp) - 1
    if index < 0 or within is not None and stamp - buffer.stamps[index] > within:
        return _NO_MATCH
    return buffer.values[index]


def _nearest(buffer: _Buffer, stamp: float, within: float | None) -> Any:
    stamps, index = buffer.stamps, bisect.bisect_left(buffer.stamps, stamp)
    if index == len(stamps):
        return WAIT  # the first reading at or after the stamp may be the closer one
    best = index if index == 0 or stamps[index] - stamp < stamp - stamps[index - 1] else index - 1
    return _NO_MATCH if within is not None and abs(stamps[best] - stamp) > within else buffer.values[best]


def _interpolate(buffer: _Buffer, stamp: float, within: float | None) -> Any:
    stamps, index = buffer.stamps, bisect.bisect_left(buffer.stamps, stamp)
    if index == len(stamps):
        return WAIT  # it needs the reading after the stamp too
    if stamps[index] == stamp:
        return buffer.values[index]
    if index == 0:
        return _NO_MATCH  # nothing before the stamp to interpolate from
    before, after = stamps[index - 1], stamps[index]
    if within is not None and (stamp - before > within or after - stamp > within):
        return _NO_MATCH
    between = buffer.values[index - 1].interpolate(buffer.values[index], (stamp - before) / (after - before))
    return _restamped(between, stamp)


RULES = dict(zip(MATCH_RULES, (_latest, _nearest, _interpolate), strict=True))


def _check_rule(rule: Any, where: str) -> None:
    if not (callable(rule) or rule in RULES):
        raise ValueError(f"{where}: the rules are {', '.join(RULES)}, or a function rule(lead, readings, within)")


# ---------------------------------------------------------------- one function's rule


@dataclasses.dataclass
class _Match:
    """One function and the inputs that belong together for it."""

    function: Any  # forward, or an on_<input> callback
    callback: str | None  # the callback's input; None for forward
    lead: str | None  # None: no lead, every input within `within` of the others
    rules: dict[str, tuple[Any, float | None]]  # with a lead: each matched input -> (its rule, its within)
    together: tuple[str, ...]  # with no lead: the inputs matched with each other
    within: float | None
    plain: tuple[str, ...]  # the function's other inputs: latest, as this step was given them
    bounds: dict[str, int]  # how many messages each synced input remembers

    def inputs(self) -> tuple[str, ...]:
        return self.together if self.lead is None else (self.lead, *self.rules)

    def decide(self, buffers: dict[str, _Buffer]) -> tuple[Any, dict[str, Any]]:
        """What to do with the oldest lead: (WAIT, {}), (_NO_MATCH, {}), or (the lead, the matched values)."""
        stamp, lead = buffers[self.lead].stamps[0], buffers[self.lead].values[0]
        values, waits = {}, False
        for name, (rule, within) in self.rules.items():
            buffer = buffers[name]
            found = RULES[rule](buffer, stamp, within) if rule in RULES else rule(lead, list(buffer.values), within)
            if found is None or found is _NO_MATCH:
                return _NO_MATCH, {}
            waits = waits or found is WAIT
            values[name] = found
        return (WAIT, {}) if waits else (lead, values)

    def next(self, buffers: dict[str, _Buffer], state: _State, component: Any) -> dict[str, Any] | None:
        """The next set of values to call the function with, or None when there is none yet. Leads with no match
        are skipped on the way, each one counted."""
        if self.lead is None:
            return self._together(buffers, state, component)
        leads = buffers[self.lead]
        while leads.stamps:
            lead, values = self.decide(buffers)
            if lead is WAIT:
                return None
            stamp = leads.stamps[0]
            del leads.stamps[0], leads.values[0]
            for name, (rule, _) in self.rules.items():
                if rule in RULES:  # a rule of your own may look anywhere: its input is bounded by its queue alone
                    buffers[name].forget_before(stamp)
            if lead is _NO_MATCH:
                state.skip(component, self.lead)
                continue
            return {self.lead: lead, **values}
        return None

    def _together(self, buffers: dict[str, _Buffer], state: _State, component: Any) -> dict[str, Any] | None:
        """The message_filters rule: the first set, one from each input, whose stamps are within `within` of each
        other. A head older than the newest head by more than that can be in no set, so it is skipped."""
        while all(buffers[name].stamps for name in self.together):
            horizon = max(buffers[name].stamps[0] for name in self.together) - self.within
            skipped = False
            for name in self.together:
                buffer = buffers[name]
                while buffer.stamps and buffer.stamps[0] < horizon:
                    del buffer.stamps[0], buffer.values[0]
                    state.skip(component, name)
                    skipped = True
            if not skipped:
                found = {name: buffers[name].values[0] for name in self.together}
                for name in self.together:
                    del buffers[name].stamps[0], buffers[name].values[0]
                return found
        return None

    def decided(self, buffers: dict[str, _Buffer]) -> bool:
        """True when a step now would call the function or skip a lead: nothing more has to arrive first."""
        if self.lead is None:
            return all(buffers[name].stamps for name in self.together)
        return bool(buffers[self.lead].stamps) and self.decide(buffers)[0] is not WAIT


class _State:
    """One component's memory: per function, what each of its synced inputs remembers; and the counts."""

    def __init__(self, plan: _Plan) -> None:
        self.buffers = [{name: _Buffer(match.bounds[name]) for name in match.inputs()} for match in plan.matches]
        self.matched = 0
        self.skipped: dict[str, int] = {}

    def skip(self, component: Any, name: str) -> None:
        count = self.skipped[name] = self.skipped.get(name, 0) + 1
        component._lk.custom[f"skipped.{name}"] = float(count)  # on the metrics port, with the standard ones
        if count == 1:
            component.log.info("skipped a %s with no match for its stamp; every one is counted on the metrics port "
                               "as skipped.%s", name, name)


# ---------------------------------------------------------------- one class's plan, and its step


class _Plan:
    """What a class with synced inputs knows: its functions' rules, and how a step runs them."""

    def __init__(self, cls: type, matches: list[_Match]) -> None:
        self.cls, self.matches = cls, matches
        self.synced = tuple(dict.fromkeys(name for match in matches for name in match.inputs()))
        self.users = {name: [index for index, match in enumerate(matches) if name in match.inputs()]
                      for name in self.synced}
        callbacks = cls._lk_callbacks
        self.plain_callbacks = tuple(name for name in callbacks if all(match.callback != name for match in matches))
        # WHY every tick: an input no rule names is a latest input, and its own callback must see it when it arrives
        self.every_tick = bool(self.plain_callbacks)

    def state(self, component: Any) -> _State:
        state = component.__dict__.get("_lk_synced")
        if state is None:
            state = component.__dict__["_lk_synced"] = _State(self)
        return state

    def ready(self, component: Any) -> bool:
        """A decided lead is waiting for a step. The backend steps the box again for it (inproc.Box.ready)."""
        state = component.__dict__.get("_lk_synced")
        return state is not None and any(
            match.decided(buffers) for match, buffers in zip(self.matches, state.buffers, strict=True))

    def step(self, component: Any, inputs: dict[str, Any]) -> Any:
        """One step: remember what arrived on every synced input, then call each function at most once, with its
        next matched set. WHY at most once: a step sends one frame (CONTRACT §5.5); a second decided lead makes the
        box ready, so it is stepped again."""
        state, cls = self.state(component), self.cls
        for name in self.synced:
            arrived = inputs.get(name)
            if arrived is None:
                continue
            for message in arrived if isinstance(arrived, list) else (arrived,):
                for index in self.users[name]:
                    match = self.matches[index]
                    if state.buffers[index][name].add(message) and name in (match.lead, *match.together):
                        state.skip(component, name)  # more leads waiting than its queue holds: the oldest gives up
        results = []
        for match, buffers in zip(self.matches, state.buffers, strict=True):
            found = match.next(buffers, state, component)
            if found is not None:
                state.matched += 1
                found.update((name, inputs.get(name)) for name in match.plain)
                results.append((match.callback, match.function(component, **found)))
        for name in self.plain_callbacks:
            if inputs.get(name) is not None:
                results.append((name, getattr(component, "on_" + name)(inputs[name])))
        if cls._lk_callbacks:
            from like_keras.component import _outputs_of_callbacks

            return _outputs_of_callbacks(component, results)
        return results[0][1] if results else None

    def sheet(self) -> dict[str, dict]:
        """What describe() shows on each synced port: its rule, or the inputs it leads."""
        shown: dict[str, list] = {}
        for match in self.matches:
            if match.lead is None:
                for name in match.together:
                    shown.setdefault(name, []).append({"together": list(match.together), "within": match.within})
                continue
            shown.setdefault(match.lead, []).append({"leads": list(match.rules)})
            for name, (rule, within) in match.rules.items():
                shown.setdefault(name, []).append(
                    {"at": match.lead, "match": rule if rule in RULES else getattr(rule, "__name__", repr(rule)),
                     "within": within})
        return {name: entries[0] if len(entries) == 1 else entries for name, entries in shown.items()}

    def check(self, leaf: Any) -> list[str]:
        """This leaf's failures for CONTRACT §4.3: a synced input whose type carries no stamp, or cannot be
        interpolated. WHY here and not when the class is made: a port's type may be a registry name, resolved when
        a plan is built."""
        from like_keras.system import problem

        failures, ports = [], self.cls._lk_ports
        interpolated = {name for match in self.matches for name, (rule, _) in match.rules.items() if rule == "interpolate"}
        for name in self.synced:
            try:
                kind = message_type(ports[name].type)
            except (KeyError, LookupError):
                continue  # an unknown type name is another check's failure
            fields = ({field.name for field in dataclasses.fields(kind)} if dataclasses.is_dataclass(kind)
                      else set(getattr(kind, "__annotations__", ())) | set(vars(kind)))
            where = {"port": f"{path(leaf)}.{name}", "type": type_name(ports[name].type), "at": leaf._lk.site}
            if not fields & {"header", "stamp"}:
                failures.append(problem("synced_no_stamp", **where))
            if name in interpolated and not callable(getattr(kind, "interpolate", None)):
                failures.append(problem("synced_no_interpolate", **where))
        return failures


def _stepping(function: Any) -> Any:
    def forward(self, **inputs: Any) -> Any:
        return type(self)._lk_sync.step(self, inputs)

    functools.update_wrapper(forward, function)
    forward._lk_synced_step = True
    return forward


def _activating(original: Any) -> Any:
    @functools.wraps(original)
    def activate(self, *args: Any, **kwargs: Any) -> Any:
        self.__dict__.pop("_lk_synced", None)  # an activation starts with nothing remembered
        return original(self, *args, **kwargs)

    activate._lk_synced_wrapped = True
    return activate


# ---------------------------------------------------------------- reading the rules when the class is made


def install(cls: type) -> None:
    """Called by Component.__init_subclass__ for a class with a synced input or a @synced function: read the rules,
    refuse what cannot work, make the synced inputs queues, and put the stepping forward in place."""
    owner = cls.__qualname__
    if getattr(cls.forward, "_lk_install", None) is not None:
        raise TypeError(f"{owner} has a synced input and a @live_io step. A recipe waits for its inputs itself "
                        "(self.wait_for); a synced step is called once per matched set. Fix: do the matching in a "
                        "component of its own and wire its output into the recipe")
    ports: dict[str, _Port] = {}
    for klass in reversed(cls.__mro__):
        ports.update({name: value for name, value in vars(klass).items() if isinstance(value, _Port)})
    ins = {name: port for name, port in ports.items() if not port.output}

    def own(name: str) -> _Port:
        """This class's own copy of an input: a rule never changes a parent class's port."""
        if name not in vars(cls):
            setattr(cls, name, copy.copy(ins[name]))
            ins[name] = ports[name] = vars(cls)[name]
        return ins[name]

    matches: list[_Match] = []
    followers_of = getattr(cls, "_lk_synced_callbacks", {})
    if cls._lk_callbacks:
        written = [name for name, port in ins.items() if port.at is not None]
        if written:
            raise TypeError(f"{owner}.{written[0]} says at={ins[written[0]].at!r} on the port, and {owner} has "
                            "on_<input> callbacks. Fix: with callbacks, say the rule on the callback: "
                            f"@synced({written[0]}=\"latest\") above on_{ins[written[0]].at}")
        for name in cls._lk_callbacks:
            method = getattr(cls, "on_" + name)
            if getattr(method, "_lk_synced", None) is None:
                continue
            on, within, rules = method._lk_synced[0], method._lk_synced[1], dict(method._lk_synced[2])
            if on not in (None, name):
                raise TypeError(f"{owner}.on_{name} is @synced(on={on!r}): a callback's own input leads. Fix: drop "
                                f"on=, or put the rule on on_{on}")
            matches.append(_from_function(cls, method, name, name, followers_of.get(name, ()), within, rules, ins, own))
    else:
        function = inspect.unwrap(cls.forward)
        names = tuple(inspect.signature(function).parameters)[1:]
        marked = getattr(function, "_lk_synced", None)
        on, within, rules = (marked[0], marked[1], dict(marked[2])) if marked is not None else (None, None, {})
        written = {name: port for name, port in ins.items() if port.at is not None}
        leads = sorted({port.at for port in written.values()} | ({on} if on else set()))
        if len(leads) > 1:
            raise TypeError(f"{owner}: at= names {len(leads)} leads ({', '.join(leads)}), and one forward has one. "
                            "Fix: an on_<input> callback per lead, each with its own @synced(...)")
        for name, port in written.items():
            if name in rules and (rules[name], within) != (port.match, port.within):
                raise TypeError(f"{owner}.{name}: the port says match={port.match!r}, within={port.within!r} and "
                                f"@synced says {rules[name]!r}, within={within!r}. Fix: say it once")
            rules.setdefault(name, port.match)
        per_port = {name: port.within for name, port in written.items()}
        lead = leads[0] if leads else None
        if lead is None and rules:
            raise TypeError(f"{owner}.forward: @synced names rules ({', '.join(rules)}) and no lead. Fix: on=\"<the "
                            "input that sets the moment>\"")
        others = tuple(name for name in names if name != lead and name not in rules)
        matches.append(_from_function(cls, function, None, lead, others, within, rules, ins, own, per_port))
    used = {name for match in matches for name in match.inputs()}
    stray = [name for name, port in ins.items() if port.queue is not None and name not in used]
    if stray:
        raise TypeError(f"{owner}.{stray[0]} is In(queue={ins[stray[0]].queue}) and no rule names it. On a synced "
                        "component every queue is read whole by a rule. Fix: name it in the rule (match=\"latest\" "
                        "gives the last one at the lead's stamp), or make it a plain latest input")
    cls.forward = _stepping(inspect.unwrap(cls.forward))
    if not getattr(cls.activate, "_lk_synced_wrapped", False):
        cls.activate = _activating(cls.activate)
    cls._lk_sync = _Plan(cls, matches)


def _from_function(cls: type, function: Any, callback: str | None, lead: str | None, others: tuple[str, ...],
                   within: float | None, rules: dict[str, Any], ins: dict[str, _Port], own: Any,
                   per_port: dict[str, float | None] | None = None) -> _Match:
    """One function's rule, checked against the class's inputs, with each synced input made a queue."""
    owner, where = cls.__qualname__, f"{cls.__qualname__}.{function.__name__}"
    unknown = [name for name in (*rules, *([lead] if lead else [])) if name not in ins]
    if unknown:
        shown = "at=" if callback is None and not hasattr(function, "_lk_synced") else "@synced"
        raise TypeError(f"{where}: {shown} names {unknown[0]!r}, which is not an input of {owner} (its inputs: "
                        f"{', '.join(ins) or 'none'}; an at= names the input that leads). Fix: name one of them")
    if lead is not None and lead in rules:
        raise TypeError(f"{owner}.{lead} says at={lead!r}: an input cannot be matched at its own stamp. Fix: at= "
                        "names the OTHER input, the one that sets the moment")
    bounds: dict[str, int] = {}
    if lead is None:
        if within is None:
            raise TypeError(f"{where}: with no lead, every input must be within a tolerance of the others, and none "
                            "is given. Fix: @synced(within=0.010)")
        together = tuple(name for name in others if name in ins)
        if len(together) < 2:
            raise TypeError(f"{where}: @synced(within=...) matches inputs with each other, and it has "
                            f"{len(together)}. Fix: name a lead, @synced(on=...)")
        for name in together:
            port = own(name)
            port.queue, port.fresh = port.queue or LEADS, False
            bounds[name] = port.queue
        return _Match(function, callback, None, {}, together, within, (), bounds)
    port = own(lead)
    port.queue, port.fresh = port.queue or LEADS, False
    bounds[lead] = port.queue
    found: dict[str, tuple[Any, float | None]] = {}
    for name, rule in rules.items():
        _check_rule(rule, f"{where}: {name}={rule!r}")
        port, kind = own(name), ins[name].type
        if port.lagged or port.stale is not None:
            raise TypeError(f"{owner}.{name} is lagged or has stale=, and @synced matches it at {lead}'s stamp. "
                            "Fix: within= is its age limit; drop lagged / stale")
        tolerance = per_port[name] if per_port and name in per_port else within
        if rule == "interpolate" and isinstance(kind, type) and not callable(getattr(kind, "interpolate", None)):
            raise TypeError(
                f"{owner}.{name} is matched with match=\"interpolate\", and {kind.__name__} does not say how: it has "
                "no interpolate(self, other, alpha) method (there is nothing between two images, modes or counts). "
                f"Fix: give {kind.__name__} one, or match it with \"latest\" or \"nearest\"")
        port.at, port.match, port.within = lead, rule, tolerance
        port.queue, port.fresh = port.queue or REMEMBERED, False
        bounds[name] = port.queue
        found[name] = (rule, tolerance)
    plain = tuple(name for name in others if name in ins and name not in rules)
    return _Match(function, callback, lead, found, (), within, plain, bounds)
