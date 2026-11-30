"""Backends (CONTRACT §9): `inproc` (one process, many threads) and the transport backends beside it.

A backend module declares what it can honour as data (NAME, VERSION, CAPABILITIES) and runs a checked plan
(`start(plan, until)` -> a run with `stop()`); the core refuses what it cannot do, it never degrades silently. A run
that steps components in this process also has `subscribe(leaf, port, sink)`: the one seam attach, `lk top` and a
transport backend's Python host read a leaf's outputs through (CONTRACT §15 A11; `inproc.Run.subscribe`).

A backend that can change a running graph lists "live" in CAPABILITIES, and its run has `change(fn, plan, added,
removed, replaced)`: make the added components, then at one step boundary (every group between two steps) call `fn`
and move the running graph to `plan`, then break the removed ones (CONTRACT §15 A56; `inproc.Run.change`). Without
it, `Deployment.live` refuses with LiveChangeUnsupported. WHY a capability and one method: additive, so a transport
backend with dynamic topology implements the same seam later, and the backend decides how. A backend may say why
it refuses in LIVE_REFUSAL, a string the refusal quotes.

WHY backends load on first use: a deployment file names its backend at the top (`from like_keras.backends import
<name>`), and the all-Python fallback one line away in the same file must run where that backend's transport is
not installed (the lean core: no runtime dependency; a message catalogue such as robot_msgs is an extra, CONTRACT §15 A61).
"""

from __future__ import annotations

import importlib.util
import os
import sys


def __getattr__(name: str):
    if name.startswith("_"):
        raise AttributeError(name)
    qualified = f"{__name__}.{name}"
    module = sys.modules.get(qualified)  # imported already: the same module object, never a second copy of its state
    if module is None:
        # WHY importlib.util.find_spec, not PathFinder: it walks sys.meta_path, so an import hook or blocker sees
        # the backend like any other import (kpi/blackbox blocks one; a blocker's ImportError propagates as is).
        spec = importlib.util.find_spec(qualified)
        if spec is None:
            raise AttributeError(f"like_keras has no backend {name!r}")
        spec.loader = importlib.util.LazyLoader(spec.loader)
        module = importlib.util.module_from_spec(spec)
        sys.modules[qualified] = module
        spec.loader.exec_module(module)  # lazy: the module body runs at its first attribute access
    globals()[name] = module
    return module


class LiveChangeUnsupported(RuntimeError):
    """A live change (CONTRACT §15 A56) asked of a running deployment whose backend cannot apply it."""


def address(system: str) -> str:
    """The attach socket of a running deployment (CONTRACT §9.3): explicit, printed by describe(), never discovered."""
    return f"unix:{os.environ.get('XDG_RUNTIME_DIR') or '/tmp'}/like_keras/{system}.sock"
