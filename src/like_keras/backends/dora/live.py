"""Live changes to a running dora dataflow (CONTRACT §15 A56), on dora 1.x's own dynamic topology.

`Run.change(fn, plan, added, removed, replaced)` moves a running dataflow to `plan` by whole processes (dora nodes):

- a process that is new: `dora node add` (its inputs declared in its YAML), then its outputs wired to the running
  readers with `dora node connect`;
- a process whose components all left: `dora node remove`, after its readers were switched (make before break);
- a process whose only component is replaced: a new dora node `<process>.r<generation>` added beside the old one,
  its components activated while the old one steps (make); then the old node hands over its final State between
  two of its steps and steps no more, Live's own `fn` migrates that State here, and the new node restores it and
  takes its first step (switch); then the old node is removed (break). Not `dora node replace`: dora stops the old
  incarnation as soon as the new one is spawned, so its switch waits for a whole Python start (1.55 s measured).
- a running process whose wires change: its host re-reads plan.json when told (`dora param set <node> lk_live`)
  and applies the change between two of its steps, then acknowledges.

Every other process keeps running untouched: same pid, same step count.

What dora 1.2.0 cannot do, refused here before anything changes (LiveChangeUnsupported, naming the fix):
- wire an output of a process that ran from the start to another such process that did not read it at start
  (`dora node connect` refuses an output that may publish directly over Zenoh, dora #4063; only outputs of a node
  added live start on the daemon path). A reader added live may read any output: it declares it in its YAML.
- change a running process's own components (add one beside others, remove one of several, replace one of several,
  rewire two components inside it), its hz/cpus/fifo, or a native process (Live refuses natives itself).
- lockstep deployments, and Config / State of a component in another process (`set_config`, `set_state`,
  `get_state` on a running dora deployment): its State lives in that process.

A change is applied process by process, not at one boundary of every process at once: dora has no cross-node
transaction. Each running host applies its part between two of its own steps; a step of another process may fall
between two hosts' switches. A step that fails rolls back what was done (added nodes removed, hosts and plan.json
put back) and raises; once a replace has switched, what follows is not undone (its error says so).
"""

from __future__ import annotations

import inspect
import json
import os
import pathlib
import pickle
import time

from like_keras.backends import LiveChangeUnsupported

ACK_S = 10.0  # how long a running host gets to apply its part of a change and say so
CONNECT_RETRY_S = 10.0  # `dora node connect` refuses a source that has not started yet: retried this long
HANDOFF_S = 30.0  # replace: how long the old incarnation's final State may take to appear


def refuse(why: str) -> None:
    raise LiveChangeUnsupported(f"dora {version()}: {why}")


def version() -> str:
    from like_keras.backends import dora

    return dora.VERSION


def leaves(node: dict) -> list[str]:
    return [leaf for group in node["groups"] for leaf in group["order"]]


def internal_edges(document: dict, process: str) -> set[tuple]:
    mine = set(leaves(document["nodes"][process]))
    return {tuple(edge) for edge in document["edges"] if edge[0] in mine and edge[2] in mine}


def diff(old: dict, new: dict, entries_old: dict, entries_new: dict, replaced: list[str], swapped: list[str]) -> dict:
    """What dora must do to move the running dataflow `old` to `new` (relabelled: a swapped process has its new node
    id), or LiveChangeUnsupported naming why not. `replaced`: the paths of the replaced components (a replacement
    takes its predecessor's path); `swapped`: their processes."""
    from like_keras.backends.dora.emit import GATEWAY

    olds, news = old["nodes"], new["nodes"]
    # WHY from the documents: a component Live took out has no parent any more, so its path is gone with it
    added = [leaf for leaf in new["components"] if leaf not in old["components"]]
    removed = [leaf for leaf in old["components"] if leaf not in new["components"]]
    changed = [leaf for leaf in new["components"] if leaf in old["components"] and leaf not in replaced
               and new["components"][leaf] != old["components"][leaf]]
    if changed:
        refuse(f"{', '.join(changed)}: a running component's class or parameters changed outside a replace")
    if (GATEWAY in olds) != (GATEWAY in news):
        refuse("this change adds or removes the gateway node (a first exposed port or recording, or the last): "
               "stop() and start() again")
    adds = [name for name in news if name not in olds]
    removes = [name for name in olds if name not in news]
    for name in adds:
        foreign = [leaf for leaf in leaves(news[name]) if leaf not in added]
        if foreign:
            refuse(f"process {name!r} is new, and {', '.join(foreign)} would move into it from a running process: a "
                   "running component keeps its process. Fix: add only new components to a new process")
    for name in removes:
        staying = [leaf for leaf in leaves(olds[name]) if leaf not in removed]
        if staying:
            refuse(f"process {name!r} would end while {', '.join(staying)} moves elsewhere: a running component "
                   "keeps its process")
    updates = []
    for name in (name for name in news if name in olds):
        before, after = olds[name], news[name]
        if name != GATEWAY:
            if leaves(before) != leaves(after):
                refuse(f"running process {name!r} would gain or lose a component ({', '.join(leaves(before))} -> "
                       f"{', '.join(leaves(after))}): on dora a running process changes whole. Fix: put a new "
                       "component in a process of its own (live.add(..., process=...)), or stop() and start() again")
            settings = [(group["hz"], group["cpus"], group["fifo"]) for group in before["groups"]]
            if settings != [(group["hz"], group["cpus"], group["fifo"]) for group in after["groups"]]:
                refuse(f"process {name!r}: a live change of a running group's hz, cpus or fifo is out of scope (A56)")
            if internal_edges(old, name) != internal_edges(new, name):
                refuse(f"process {name!r}: a wire between two components inside one running process cannot change "
                       "on dora (they step on that process's threads). Fix: stop() and start() again")
        if name in swapped:
            if len(leaves(after)) != 1:
                refuse(f"{leaves(after)[0]} shares process {name!r} with {len(leaves(after)) - 1} other component(s): "
                       "on dora a replace swaps the whole process. Fix: place it in a process of its own")
            continue
        if before["role"] == "native" and before != after:
            refuse(f"native process {name!r} would change: lk-dora-host takes no live change")
        if before != after:
            updates.append(name)
    fresh = {news[name]["id"] for name in [*adds, *swapped]}  # node ids that start in this change
    connects = []
    for name in (name for name in news if name in olds and name not in swapped):
        wired = {(spec["source"], input_id) for input_id, spec in entries_old[name]["inputs"].items()}
        for input_id, spec in entries_new[name]["inputs"].items():
            source = spec["source"]
            if (source, input_id) in wired:
                continue
            if source.split("/", 1)[0] not in fresh:
                refuse(f"{source} -> {name}/{input_id}: dora {version()} cannot wire an output of a process that ran "
                       f"from the start to a running process that did not read it then (`dora node connect` refuses "
                       f"an output that may publish directly over Zenoh, dora #4063). Fix: read it from a process "
                       "added live (its inputs are declared when it is added), or stop() and start() again")
            connects.append((source, f"{news[name]['id']}/{input_id}"))
    return {"add": adds, "remove": removes, "swap": list(swapped), "connect": connects, "update": updates}


def boundary_closures(fn) -> list:
    """The callbacks Live's `fn` runs at the boundary (Live._commit's `batch.boundary`), or None when unknown.
    WHY look inside: on dora a component's Config and State live in its own process, and fn runs here. A
    replace's `migrate` is run here on purpose (on the old incarnation's final State, fetched first); any other
    callback (a set_config / set_state batched with a graph change) would change only this process's copy, so it is
    refused rather than dropped silently."""
    try:
        batch = inspect.getclosurevars(fn).nonlocals.get("batch")
    except TypeError:
        return None
    return list(getattr(batch, "boundary", [])) if batch is not None else None


class Change:
    """One live change of `run` (a dora Run), applied step by step, undone on the way back if a step fails before
    the switch.

    A replaced process P runs, from this change on, as a new dora node `P.r<generation>` beside the old one: make
    (the new node added, its wires connected, its readers reading both nodes, its components activated), switch
    (the old node hands over its final State between two of its steps and steps no more; Live's migrate runs here
    on that State; the new node restores it and takes its first step), break (the old node removed, the readers'
    old inputs dropped). WHY not `dora node replace`: dora stops the old incarnation as soon as the new one is
    spawned, so the switch waited for the new process's whole start (1.55 s measured on the workstation)."""

    def __init__(self, run, fn, plan, added, removed, replaced) -> None:
        from like_keras.backends import dora
        from like_keras.backends.dora import emit
        from like_keras.component import path

        self.run, self.fn, self.plan = run, fn, plan
        old = run.document
        self.directory, self.markers = pathlib.Path(old["directory"]), pathlib.Path(old["markers"])
        self.generation = generation = old.get("generation", 0) + 1
        self.replaced = {path(new_leaf): (old_leaf, new_leaf) for old_leaf, new_leaf in replaced}
        process_of = {leaf: name for name, node in old["nodes"].items() for leaf in leaves(node)}
        swapped = sorted({process_of[leaf] for leaf in self.replaced if leaf in process_of})
        ids = {name: node.get("id", name) for name, node in old["nodes"].items()}
        ids.update({name: f"{name}.r{generation}" for name in swapped})
        new = emit.relabel(emit.plan_document(plan, old["until"], self.directory, dora.local_machine()), ids)
        new["markers"], new["generation"] = old["markers"], generation
        self.plan_path = self.directory / "plan.json"
        self.steps = diff(old, new, emit.entries(old, self.plan_path), emit.entries(new, self.plan_path),
                          list(self.replaced), swapped)
        closures = boundary_closures(fn)
        if closures is None or len(closures) != len(self.replaced):
            refuse("a Config or State change on a running dora deployment (set_config, set_state, restore): that "
                   "component's State lives in its own process. Fix: stop(), change it, start() again; or run on "
                   "inproc")
        self.old, self.final = old, new
        # the make phase's plan: a reader of a swapped process reads the old node and the new one until the switch
        self.union = json.loads(json.dumps(new, default=str))
        old_ids = {old["nodes"][name].get("id", name) for name in swapped}
        for name in swapped:
            self.union["nodes"][name]["handoff"] = generation
        for name, node in self.union["nodes"].items():
            if name in old["nodes"] and name not in swapped:
                before = old["nodes"][name]
                node["inputs"] = {**{key: spec for key, spec in before["inputs"].items()
                                     if spec["source"].split("/", 1)[0] in old_ids}, **node["inputs"]}
                node["peers"] = sorted({*node["peers"], *(peer for peer in before["peers"] if peer in old_ids)})
        self.entries = emit.entries(self.union, self.plan_path)
        self.done: list[tuple] = []  # (what, name): what to undo before the switch

    # ------------------------------------------------------------ dora, through its CLI

    def dora(self, *arguments: str, timeout: float = 60.0) -> str:
        from like_keras.backends import dora

        code, output = dora.call(*arguments, timeout=timeout, cwd=str(self.directory))
        if code != 0:
            raise RuntimeError(f"`dora {' '.join(arguments)}` refused:\n{output[-2000:]}")
        return output

    def node_file(self, name: str) -> pathlib.Path:
        folder = self.directory / "live"
        folder.mkdir(exist_ok=True)
        file = folder / f"{name}.{self.generation}.yml"
        file.write_text(json.dumps(self.entries[name], indent=1) + "\n")  # JSON is YAML 1.2
        return file

    def write_plan(self, document: dict) -> None:
        """plan.json, swapped in whole: a host dora restarts mid-change reads one plan or the other, never half."""
        temporary = self.plan_path.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(document, indent=1, default=str))
        os.replace(temporary, self.plan_path)

    def tell(self, node_id: str, asked: dict) -> None:
        """Ask the running host `node_id` to apply `asked` (a plan.json generation, or a handoff) between two of its
        steps: a dora parameter (`dora param set`), which reaches the node as an event on its own event stream."""
        self.dora("param", "set", "-d", self.run.uuid, node_id, "lk_live", json.dumps(asked))

    def update(self, document: dict, names: list[str]) -> None:
        for name in names:
            self.tell(self.old["nodes"][name].get("id", name), {"generation": document["generation"]})
        self.wait_ack(names, document["generation"])

    def wait_ack(self, names: list[str], generation: int) -> None:
        deadline = time.monotonic() + ACK_S
        while True:
            said = [file.read_text() for name in names
                    if (file := self.markers / f"liverefused.{name}.{generation}").exists()]
            if said:
                raise RuntimeError("a running host refused its part of the live change:\n" + "\n".join(said))
            missing = [name for name in names if not (self.markers / f"live.{name}.{generation}").exists()]
            if not missing:
                return
            if time.monotonic() > deadline:
                raise TimeoutError(f"hosts {missing} did not apply live change {generation} within {ACK_S:.0f} s")
            time.sleep(0.002)

    def wait_file(self, file: pathlib.Path, name: str, what: str, timeout_s: float) -> None:
        from like_keras.backends.dora import emit

        deadline = time.monotonic() + timeout_s
        while not file.exists():
            failed = emit.refusal(self.markers, name)
            if failed or time.monotonic() > deadline:
                raise RuntimeError(f"{what}: {failed or f'nothing in {timeout_s:.0f} s ({file.name})'}")
            time.sleep(0.002)

    def connect(self, source: str, target: str) -> None:
        deadline = time.monotonic() + CONNECT_RETRY_S
        while True:
            try:
                self.dora("node", "connect", "-d", self.run.uuid, source, target)
                return
            except RuntimeError as error:
                if "is not running on this daemon" not in str(error) or time.monotonic() > deadline:
                    raise
                time.sleep(0.05)

    # ------------------------------------------------------------ the change

    def apply(self):
        from like_keras.backends.dora import START_S, emit

        steps, union, final, generation = self.steps, self.union, self.final, self.generation
        starting = [*steps["add"], *steps["swap"]]
        try:  # make: new nodes up and wired while the old graph runs
            self.write_plan(union)
            self.done.append(("plan", None))
            for name in starting:
                for kind in ("started", "refused", "failed", "exit", "drained"):  # this process's earlier node's
                    (self.markers / f"{kind}.{name}").unlink(missing_ok=True)
                self.dora("node", "add", "-d", self.run.uuid, "--from-yaml", str(self.node_file(name)))
                self.done.append(("add", union["nodes"][name]["id"]))
            for source, target in steps["connect"]:
                self.connect(source, target)
            if steps["update"]:
                self.done.append(("update", steps["update"]))
                self.update(union, steps["update"])
            emit.wait_markers(str(self.markers), "started|refused", steps["add"], START_S, failures_raise=True)
            for name in steps["swap"]:
                self.wait_file(self.markers / f"made.{name}.{generation}", name, f"replace: {name}'s new node",
                               START_S)
        except BaseException:
            self.undo()
            raise
        for name in steps["swap"]:  # switch: the old node's last step, its State, the new node's first step
            self.tell(self.old["nodes"][name].get("id", name), {"generation": generation, "handoff": True})
        for name in steps["swap"]:
            state_file = self.markers / f"state.{name}.{generation}"
            self.wait_file(state_file, name, f"replace: {name}'s final State", HANDOFF_S)
            states = pickle.loads(state_file.read_bytes())
            for leaf in leaves(self.old["nodes"][name]):
                if leaf in self.replaced and leaf in states:
                    self.replaced[leaf][0].__dict__["state"] = states[leaf]  # Live's migrate reads old.state
        result = self.fn()  # Live's boundary: each replacement's State migrated, its report filled in
        for name in steps["swap"]:
            restore = {leaf: self.replaced[leaf][1].__dict__.get("state")
                       for leaf in leaves(final["nodes"][name]) if leaf in self.replaced}
            target = self.markers / f"restore.{name}.{generation}"
            target.with_suffix(".tmp").write_bytes(pickle.dumps(restore))
            os.replace(target.with_suffix(".tmp"), target)
        emit.wait_markers(str(self.markers), "started|refused", steps["swap"], START_S, failures_raise=True)
        gone = [self.old["nodes"][name].get("id", name) for name in [*steps["remove"], *steps["swap"]]]
        for node_id in gone:  # break: after the readers moved
            self.dora("node", "remove", "-d", self.run.uuid, node_id, "--grace", "10s", timeout=60)
        if steps["remove"]:
            emit.wait_markers(str(self.markers), "exit", steps["remove"], 15.0, quiet=True, failures_raise=False)
        if steps["swap"]:
            # the old node of a swapped process marks under the same process name as the new one: once it is gone,
            # its exit and drained markers go, so stop() waits for the new one's
            emit.wait_markers(str(self.markers), "exit", steps["swap"], 15.0, quiet=True, failures_raise=False)
            for name in steps["swap"]:
                for kind in ("exit", "drained"):
                    (self.markers / f"{kind}.{name}").unlink(missing_ok=True)
                final["nodes"][name].pop("handoff", None)
            final["generation"] = generation + 1
            self.write_plan(final)
            moved = [name for name in steps["update"] if union["nodes"][name] != final["nodes"][name]]
            self.update(final, moved)
        self.run.document, self.run.plan = final, self.plan
        return result

    def undo(self) -> None:
        """Before the switch, put back what this change did: plan.json first (as a newer generation, so a host that
        applied this one moves back), then the hosts, then the nodes it added. Best effort: what fails here is
        reported, never raised (the original failure is the one that propagates)."""
        back = {**self.old, "generation": self.generation + 2}
        undo = [("plan", None)] + [step for step in self.done if step[0] == "update"]
        undo += [step for step in reversed(self.done) if step[0] == "add"]
        for what, name in undo if self.done else []:
            try:
                if what == "plan":
                    self.write_plan(back)
                    self.run.document = back
                elif what == "update":
                    self.update(back, name)
                elif what == "add":
                    self.dora("node", "remove", "-d", self.run.uuid, name, "--grace", "5s", timeout=60)
            except Exception as error:  # noqa: BLE001
                print(f"like_keras dora live: undoing {what} {name or ''} failed: {error}", flush=True)


def change(run, fn, plan, added, removed, replaced, read: bool):
    """dora's Run.change (like_keras.backends): see this module's docstring."""
    if run.uuid is None:  # not running: nothing in dora to move (Live edits what the next start() runs)
        return fn()
    if plan is None or read:
        refuse("Config and State of a component in another process (set_config, set_state, get_state on a running "
               "dora deployment) are not live yet: that State lives in its own process. Fix: stop(), change it, "
               "start() again; or run on inproc")
    if not run.plan.realtime:
        refuse("a live change of a lockstep dataflow (its processes step on one logical clock fixed at start)")
    return Change(run, fn, plan, added, removed, replaced).apply()
