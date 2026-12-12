"""Managed components (CONTRACT §15 A88; design: docs/design/a88-component-lifecycle.md): `deployment.lifecycle`, its
managers, and the transition table every backend checks against.

    deployment.lifecycle.state(robot.hw.j1)                 # "active"
    deployment.lifecycle.set(robot.hw.j1, "deactivate")     # -> "inactive"; only j1's group waits
    deployment.lifecycle.set(robot.hw.j1, "activate")       # -> "active"; configure is NOT re-run
    deployment.lifecycle.states()                           # {path: state} for every leaf
    vision = deployment.lifecycle.manager("vision", [cell.overhead_cam, cell.detector], bond=False)
    vision.startup(); vision.pause(); vision.resume(); vision.reset(); vision.shutdown(); vision.states()

The hooks (`configure`, `cleanup`, `shutdown`, `on_error`) are found on a component by name, never defined on
Component; a component without them is driven through the same verbs, its configure and cleanup no-ops (the legacy
rule, C1). Prior art: ROS 2 managed nodes (rclcpp_lifecycle's transition table and FAILURE semantics), Nav2's
lifecycle_manager (startup / pause / resume / reset / shutdown, bond).

WHY opt-in (Zach, 2026-12-12): "the component doesn't need to do that. So we can still do the standard start/stop run
etc. BUT if this is like a lower level of granularity you can do"; "I like the 1 optional hooks that feels like what
unity does. we keep our fundamental classes pure".
"""

from __future__ import annotations

import logging
from typing import Any

from like_keras.component import Component, path

TRANSITIONS = ("configure", "activate", "deactivate", "cleanup", "shutdown")
# ROS 2's edges: shutdown leaves every primary state but finalized (an active one is deactivated first)
ALLOWED = {
    "unconfigured": ("configure", "shutdown"),
    "inactive": ("activate", "cleanup", "shutdown"),
    "active": ("deactivate", "shutdown"),
    "finalized": (),
    "error_processing": (),
}
TARGET = {"configure": "inactive", "activate": "active", "deactivate": "inactive", "cleanup": "unconfigured",
          "shutdown": "finalized"}


class LifecycleRefused(ValueError):
    """A lifecycle transition that cannot be made: an illegal edge (the message names the current state and the
    transitions allowed from it), a deployment that is not running, a backend without the seam, or a hook that raised
    (then chained as `__cause__`, and the component stays in the state it was in)."""


def check(name: str, current: str, transition: str) -> None:
    """Raise LifecycleRefused unless `transition` is a word and an edge out of `current`."""
    if transition not in TRANSITIONS:
        raise LifecycleRefused(f"{name}: {transition!r} is not a lifecycle transition; the five are "
                               f"{', '.join(TRANSITIONS)}")
    allowed = ALLOWED.get(current, ())
    if transition in allowed:
        return
    if not allowed:
        raise LifecycleRefused(f"{name}: {transition} refused: it is {current}, and no transition leaves {current}. "
                               "Fix: a new component in its place (deployment.live.replace)")
    raise LifecycleRefused(f"{name}: {transition} refused: it is {current}; from {current} the transitions are "
                           f"{', '.join(allowed)}")


class Lifecycle:
    """`deployment.lifecycle`: drive the managed lifecycle of a running deployment's components, one at a time or
    through named managers. WHY on the Deployment, beside `live`: a transition runs through the backend's per-group seam
    (A80's `run.restart` lock scope), so every other group keeps stepping while one component's hook runs."""

    def __init__(self, deployment: Any) -> None:
        self._deployment = deployment
        self._managers: dict[str, Manager] = {}
        self.log = logging.getLogger("like_keras.lifecycle")

    # ------------------------------------------------------------ one component

    def state(self, component: Component | str) -> str:
        """Its lifecycle state: unconfigured, inactive, active, finalized or error_processing."""
        return self._leaf(component)._lk.lifecycle

    def states(self) -> dict[str, str]:
        """`{path: state}` for every leaf, keyed as `describe()["components"]` is."""
        return {path(leaf): leaf._lk.lifecycle for leaf in self._leaves()}

    def set(self, component: Component | str, transition: str) -> str:
        """Make one transition (configure, activate, deactivate, cleanup, shutdown) and return the new state. Only the
        component's own group waits for it. Asked from inside a step, it lands at that step's boundary and the state it
        will reach is returned. Refused (LifecycleRefused): an illegal edge, a hook raising (chained; the state stays),
        before start() or after stop(), a backend without the seam."""
        if transition not in TRANSITIONS:
            check(str(component if isinstance(component, str) else path(component)), "", transition)
        leaf = self._leaf(component)
        deployment = self._deployment
        run = deployment._live_run()
        if run is None:
            raise LifecycleRefused(
                f"{path(leaf)}: {transition} refused: {path(deployment._system)} is not running (before start() or "
                "after stop()); a component's lifecycle is its running deployment's. Fix: deployment.start() first")
        seam = getattr(run, "transition", None)
        if seam is None:
            backend = deployment._backend
            raise LifecycleRefused(
                f"{path(leaf)}: {transition} refused: {backend.NAME} {backend.VERSION} has no per-component lifecycle "
                "seam: transitions of a component in another process are not in A88 yet (CONTRACT §15 A88, still "
                "open: dora cross-process transitions). Fix: run it on inproc")
        return seam(leaf, transition)

    # ------------------------------------------------------------ managers (Nav2's lifecycle_manager)

    def manager(self, name: str, members: list[Component], bond: bool = False) -> Manager:
        """A named group of components driven together (startup, pause, resume, reset, shutdown, states), registered
        on the deployment so `lk lifecycle NAME manage` reaches it; it may be made before start(). A manager of the
        same name replaces the earlier one. `bond=True`: when a member leaves active through an error, the rest are
        paused (read from the runtime's own lifecycle state; no heartbeat traffic)."""
        if not isinstance(name, str) or not name:
            raise TypeError(f"lifecycle.manager({name!r}, ...): name it with a non-empty str")
        leaves = [self._leaf(member) for member in members]
        made = self._managers[name] = Manager(self, name, leaves, bond)
        return made

    def managers(self) -> dict[str, Manager]:
        """`{name: manager}`: every manager made on this deployment."""
        return dict(self._managers)

    def _errored(self, component: Component) -> None:
        """The runtime: `component` left active through an error (forward raised). A bonded manager pauses the rest.
        Called on the group's thread inside its step, so each pause lands at that step's boundary."""
        for manager in list(self._managers.values()):
            if not manager.bond or not any(member is component for member in manager.members):
                continue
            self._log().warning("lifecycle manager %s: %s left active through an error; bond: pausing the rest",
                                manager.name, path(component))
            for member in reversed(manager.members):
                if member is not component and member._lk.lifecycle == "active":
                    try:
                        self.set(member, "deactivate")
                    except LifecycleRefused as refused:
                        self._log().error("lifecycle manager %s: bond could not pause %s: %s", manager.name,
                                          path(member), refused)

    # ------------------------------------------------------------ helpers

    def _log(self) -> logging.Logger:
        log = getattr(self._deployment, "log", None)
        return log if isinstance(log, logging.Logger) else self.log

    def _leaves(self) -> list[Component]:
        from like_keras.system import leaves_of

        return list(leaves_of(self._deployment._system))

    def _leaf(self, component: Component | str) -> Component:
        if isinstance(component, str):
            leaves = self._leaves()
            found = next((leaf for leaf in leaves if path(leaf) == component), None)
            if found is None:
                raise LifecycleRefused(f"{component!r}: no component of {path(self._deployment._system)} has that "
                                       f"path; its components: {', '.join(path(leaf) for leaf in leaves)}")
            return found
        from like_keras.system import System

        if not isinstance(component, Component) or isinstance(component, System):
            raise TypeError(f"lifecycle: {component!r} is not a component (a leaf; a System's lifecycle is its "
                            "components'). Fix: name one leaf, or a manager over several")
        return component


class Manager:
    """A Nav2 lifecycle manager over a list of components: brought up in list order, taken down in reverse."""

    def __init__(self, lifecycle: Lifecycle, name: str, members: list[Component], bond: bool) -> None:
        self.lifecycle, self.name, self.members, self.bond = lifecycle, name, members, bool(bond)

    def __repr__(self) -> str:
        return f"Manager({self.name!r}, {[path(member) for member in self.members]}, bond={self.bond})"

    def states(self) -> dict[str, str]:
        """`{path: state}` of its members, in list order."""
        return {path(member): member._lk.lifecycle for member in self.members}

    def startup(self) -> None:
        """Configure each (list order), then activate each. A member failing: what this call brought up goes back
        down (reverse) and LifecycleRefused is raised."""
        self._bring_up("startup", configure=True)

    def resume(self) -> None:
        """Activate each inactive member, in list order; a failure takes down what this call brought up."""
        self._bring_up("resume", configure=False)

    def pause(self) -> None:
        """Deactivate each active member, in reverse."""
        for member in reversed(self.members):
            if member._lk.lifecycle == "active":
                self._set(member, "deactivate", "pause")

    def reset(self) -> None:
        """Nav2's reset: every member deactivated (reverse), then every member cleaned up (reverse): unconfigured."""
        self.pause()
        for member in reversed(self.members):
            if member._lk.lifecycle == "inactive":
                self._set(member, "cleanup", "reset")

    def shutdown(self) -> None:
        """Every member deactivated (reverse), then finalized (reverse): shutdown, else cleanup. Final."""
        self.pause()
        for member in reversed(self.members):
            if member._lk.lifecycle != "finalized":
                self._set(member, "shutdown", "shutdown")

    def _set(self, member: Component, transition: str, verb: str) -> str:
        try:
            return self.lifecycle.set(member, transition)
        except LifecycleRefused as refused:
            raise LifecycleRefused(f"lifecycle manager {self.name}: {verb}: {refused}") from (refused.__cause__
                                                                                              or refused)

    def _bring_up(self, verb: str, configure: bool) -> None:
        done: list[tuple[Component, str]] = []
        try:
            if configure:
                for member in self.members:
                    if member._lk.lifecycle not in ("inactive", "active"):
                        self._set(member, "configure", verb)
                        done.append((member, "configure"))
            for member in self.members:
                if member._lk.lifecycle != "active":
                    self._set(member, "activate", verb)
                    done.append((member, "activate"))
        except LifecycleRefused:
            # WHY roll back (Nav2): a manager's members come up together or not at all, so nothing it brought up is
            # left active beside a member that refused
            for member, transition in reversed(done):
                undo = "deactivate" if transition == "activate" else "cleanup"
                try:
                    self.lifecycle.set(member, undo)
                except LifecycleRefused as refused:
                    self.lifecycle._log().error("lifecycle manager %s: %s: rolling back %s: %s", self.name, verb,
                                                path(member), refused)
            raise




# ---------------------------------------------------------------- the attach socket's side of `lk lifecycle`

MANAGER_VERBS = ("startup", "pause", "resume", "reset", "shutdown")
REPLY_KEYS = ("path", "manager", "verb", "state", "states", "why")


def answer(lifecycle: Lifecycle | None, request: dict) -> dict:
    """One `lk lifecycle` request, served on the deployment's attach socket (like_keras.attach): `{"verb": "get",
    "path": ...}`, `{"verb": "set", "path": ..., "transition": ...}`, `{"verb": "manage", "manager": ..., "action":
    ...}`. Returns the reply's fields (REPLY_KEYS, None when not applicable); `why` is set only when refused."""
    reply: dict[str, Any] = dict.fromkeys(REPLY_KEYS)
    verb, where = request.get("verb"), request.get("path")
    manager = None
    try:
        if lifecycle is None:
            raise LifecycleRefused("this deployment serves no lifecycle on its attach socket")
        if verb == "get":
            if where:
                reply["path"] = where
                reply["state"] = lifecycle.state(where)
            else:
                reply["states"] = lifecycle.states()
        elif verb == "set":
            reply["path"], reply["verb"] = where, request.get("transition")
            reply["state"] = lifecycle.set(str(where), str(request.get("transition")))
        elif verb == "manage":
            name, action = request.get("manager"), request.get("action")
            reply["manager"], reply["verb"] = name, action
            manager = lifecycle.managers().get(name)
            if manager is None:
                known = ", ".join(lifecycle.managers()) or "none"
                raise LifecycleRefused(f"no lifecycle manager {name!r}; this deployment's managers: {known}")
            if action not in MANAGER_VERBS:
                raise LifecycleRefused(f"{action!r} is not a manager verb; they are {', '.join(MANAGER_VERBS)}")
            getattr(manager, action)()
            reply["states"] = manager.states()
        else:
            raise LifecycleRefused(f"{verb!r}: the lifecycle verbs are get, set, manage")
    except (LifecycleRefused, TypeError) as refused:
        reply["why"] = str(refused)
        if verb == "set" and where:
            try:
                reply["state"] = lifecycle.state(str(where))  # unchanged: what it still is
            except (LifecycleRefused, TypeError, AttributeError):
                pass
        if manager is not None:
            reply["states"] = manager.states()
    return reply


__all__ = ["ALLOWED", "MANAGER_VERBS", "TARGET", "TRANSITIONS", "Lifecycle", "LifecycleRefused", "Manager", "answer",
           "check"]
