"""The build step of like_keras.live_io (CONTRACT §15 A63). It reads a recipe's source and does two things.

1. It refuses what a recipe may not touch (rule 2), naming the line and the fix: time.sleep, the wall clock, print,
   open, threads, processes, sockets, and a `while True:` that never gives the thread back. WHY: a recipe that
   touches the world only through its ports, self.sleep, self.wait_for and self.print runs the same in simulation
   and replay, and stays something a tool can turn into a generator or C++.

2. When it can see every line that pauses, it writes the `yield` in (Zach, Dec 2025: "AST transform"; 2026-12-02: a
   build step that writes the yield for you). `x.wait_for(...)`, `x.sleep(...)` and `x.publish(...)` become a
   `yield from` of the same call, and so does every call of a function that pauses, found by following the component
   into the functions it is handed to. The result is a generator function with the recipe's own file, line numbers,
   globals and closure, so a traceback and a breakpoint land where the author wrote the line.

What it cannot follow raises CannotFollow, and like_keras.live_io then runs the recipe on a turn-taking thread:
nothing is ever half-rewritten. It cannot follow a pause inside a lambda, a nested function or a comprehension (a
`yield` cannot be written there), nor the component, an output port or a bound `self.sleep` kept under another name
or handed to code it cannot read.
"""

from __future__ import annotations

import ast
import builtins
import copy
import dataclasses
import inspect
import linecache
import sys
import types
from typing import Any

PAUSES = ("wait_for", "sleep", "publish")  # the calls that give the thread back, on any receiver
PLAIN_CALLS = ("print", "now", "period", "metric", "health")  # self.<these>(...) never pause
_UNKNOWN = object()
_TREES: dict[str, tuple[list[str], dict[tuple[str, int], ast.AST]]] = {}

_SLEEP = "self.sleep(seconds): it gives the thread back, and it is the same number of steps in simulation"
_NOW = "self.now(): the step's time, which is the same in simulation and replay"
_PORT = ("a port: a file, a device or a process is read by a component of its own, and what it reads arrives on an "
         "input")
_THREAD = ("no thread of its own: a recipe gives the thread back with self.sleep and self.wait_for, and slow work "
           "belongs in a component placed in a group of its own")
REFUSED = {
    "time.sleep": _SLEEP, "time.time": _NOW, "time.time_ns": _NOW, "time.monotonic": _NOW,
    "time.monotonic_ns": _NOW, "time.perf_counter": _NOW, "time.perf_counter_ns": _NOW,
    "builtins.print": "self.print(...): it goes through the component's log with the step's time",
    "builtins.input": "a port: an operator's answer arrives on an input",
    "builtins.open": _PORT, "_io.open": _PORT, "io.open": _PORT, "os.system": _PORT, "signal.pause": _SLEEP,
}
REFUSED_PACKAGES = {
    "threading": _THREAD, "asyncio": _THREAD, "multiprocessing": _THREAD, "concurrent": _THREAD, "_thread": _THREAD,
    "subprocess": _PORT, "socket": _PORT, "select": _PORT, "selectors": _PORT, "serial": _PORT, "usb": _PORT,
    "can": _PORT, "smbus": _PORT,
}


class CannotFollow(Exception):
    """Why the build step cannot write the pauses in, as `file:line: reason`."""


@dataclasses.dataclass(frozen=True)
class Built:
    function: Any  # a generator function: the recipe with its pauses written in
    pauses: tuple[str, ...]  # file:line of each rewritten line
    helpers: tuple[str, ...]  # the functions followed because they pause


@dataclasses.dataclass(frozen=True)
class _Named:
    """A module that is imported inside the function and not loaded yet: known by name only."""

    name: str


# ---------------------------------------------------------------- reading a function without running it


def _file(function: Any) -> str:
    return function.__code__.co_filename.rsplit("/", 1)[-1]


def _at(function: Any, node: ast.AST) -> str:
    return f"{_file(function)}:{node.lineno}"


def _def_of(function: Any) -> ast.AST | None:
    """The function's own `def`, parsed from its file so every position is the author's; None without source."""
    code = function.__code__
    lines = linecache.getlines(code.co_filename, function.__globals__)
    if not lines:
        return None
    cached = _TREES.get(code.co_filename)
    if cached is None or cached[0] is not lines:
        try:
            tree = ast.parse("".join(lines), code.co_filename)
        except SyntaxError:
            return None
        index: dict[tuple[str, int], ast.AST] = {}
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                index[(node.name, min([node.lineno, *(mark.lineno for mark in node.decorator_list)]))] = node
        cached = _TREES[code.co_filename] = (lines, index)
    return cached[1].get((function.__name__, code.co_firstlineno))


def _chain(expression: ast.AST) -> tuple[str | None, list[str]]:
    """`self.o.ball_out` -> ("self", ["o", "ball_out"]); (None, []) for anything that is not a dotted name."""
    attrs: list[str] = []
    while isinstance(expression, ast.Attribute):
        attrs.append(expression.attr)
        expression = expression.value
    return (expression.id, attrs[::-1]) if isinstance(expression, ast.Name) else (None, [])


def _local_imports(definition: ast.AST) -> dict[str, Any]:
    """What `import x` and `from x import y` inside the function bind, without importing anything."""
    found: dict[str, Any] = {}
    for node in ast.walk(definition):
        if isinstance(node, ast.Import):
            for alias in node.names:
                name = alias.name if alias.asname else alias.name.split(".")[0]
                found[alias.asname or name] = sys.modules.get(name, _Named(name))
        elif isinstance(node, ast.ImportFrom) and node.module:
            for alias in node.names:
                module = sys.modules.get(node.module)
                found[alias.asname or alias.name] = (vars(module).get(alias.name, _UNKNOWN) if module is not None
                                                     else _Named(f"{node.module}.{alias.name}"))
    return found


def _resolve(expression: ast.AST, function: Any, imports: dict[str, Any]) -> Any:
    """What a name or a dotted name is bound to, looked up as the function would at run time; _UNKNOWN for a local
    variable or anything that cannot be known without running the code."""
    if isinstance(expression, ast.Name):
        name, code = expression.id, function.__code__
        if name in imports:
            return imports[name]
        if name in code.co_varnames or name in code.co_cellvars:
            return _UNKNOWN
        if name in code.co_freevars:
            try:
                return function.__closure__[code.co_freevars.index(name)].cell_contents
            except ValueError:  # an empty cell: defined later in the enclosing function
                return _UNKNOWN
        return function.__globals__.get(name, getattr(builtins, name, _UNKNOWN))
    if isinstance(expression, ast.Attribute):
        base = _resolve(expression.value, function, imports)
        if isinstance(base, types.ModuleType):
            return vars(base).get(expression.attr, _UNKNOWN)
        if isinstance(base, _Named):
            return _Named(f"{base.name}.{expression.attr}")
        if isinstance(base, type):
            return inspect.getattr_static(base, expression.attr, _UNKNOWN)
    return _UNKNOWN


def _dotted(target: Any) -> str | None:
    """`time.sleep` for the object time.sleep: the name a refusal is looked up by."""
    if target is _UNKNOWN:
        return None
    if isinstance(target, _Named):
        return target.name
    if isinstance(target, types.ModuleType):
        return target.__name__
    module = getattr(target, "__module__", None)
    name = getattr(target, "__qualname__", None) or getattr(target, "__name__", None)
    return f"{module}.{name}" if isinstance(module, str) and isinstance(name, str) else None


def _keeps_going(call: ast.Call) -> bool:
    """`publish(value, hand_over=False)`, written as a literal: it never pauses, so it is left as it is."""
    given = [keyword.value for keyword in call.keywords if keyword.arg == "hand_over"] + call.args[1:2]
    return bool(given) and isinstance(given[0], ast.Constant) and given[0].value is False


# ---------------------------------------------------------------- rule 2: what a recipe may not touch


def refuse_what_a_recipe_may_not_touch(function: Any) -> None:
    """Raise TypeError naming the first line of `function` that touches the world past its ports (module docstring).
    Called when the class is made for the recipe itself, and when a recipe is first needed for the functions the
    component is handed to (they may be defined below the class)."""
    definition = _def_of(function)
    if definition is None:
        return  # no source to read (typed at a prompt, built by exec): documented, not checked
    imports, name = _local_imports(definition), function.__qualname__
    for node in ast.walk(definition):
        if isinstance(node, ast.Call):
            dotted = _dotted(_resolve(node.func, function, imports))
            fix = dotted and (REFUSED.get(dotted) or REFUSED_PACKAGES.get(dotted.split(".")[0]))
            if fix:
                raise TypeError(
                    f"{_at(function, node)}: `{ast.unparse(node.func)}(...)` in {name}: a live_io step touches the "
                    "world only through its ports, self.sleep, self.wait_for and self.print, so that it runs the "
                    f"same in simulation and a tool can rewrite it. Fix: {fix}")
        elif isinstance(node, ast.While) and _spins(node, function, imports):
            raise TypeError(
                f"{_at(function, node)}: this `while True:` loop in {name} never gives the thread back, so nothing "
                "else in its group would ever step again. Fix: self.sleep(seconds) or self.wait_for(...) inside it")


def _spins(loop: ast.While, function: Any, imports: dict[str, Any]) -> bool:
    """A `while True:` with no way out and nothing in it that could pause. WHY this narrow: a call the build step
    cannot name might pause, so only loops made of calls that plainly do not are refused."""
    if not (isinstance(loop.test, ast.Constant) and loop.test.value):
        return False
    component = function.__code__.co_varnames[0] if function.__code__.co_argcount else None
    for node in ast.walk(loop):
        if isinstance(node, (ast.Break, ast.Return, ast.Raise, ast.Yield, ast.YieldFrom, ast.Await)):
            return False
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Attribute) and func.attr in PAUSES:
            if func.attr == "publish" and _keeps_going(node):
                continue
            return False
        root, attrs = _chain(func)
        if root is not None and root == component:
            if attrs and attrs[0] in ("i", "inputs", "log", *PLAIN_CALLS):
                continue
            return False
        target = _resolve(func, function, imports)
        if not (isinstance(target, (type, types.BuiltinFunctionType)) and _dotted(target) not in REFUSED):
            return False
    return True


# ---------------------------------------------------------------- writing the yield in


def build(step: Any, cls: type, trampolines: Any) -> Built:
    """The recipe `step` of component class `cls` as a generator function. Raises CannotFollow (run it on a thread
    instead) or TypeError (rule 2, in the recipe or a function it hands the component to)."""
    if not step.__code__.co_argcount:
        raise CannotFollow(f"{_file(step)}:{step.__code__.co_firstlineno}: {step.__qualname__} takes no self")
    builder = _Builder(cls, trampolines)
    component = step.__code__.co_varnames[0]
    found = builder.follow(step, frozenset({component}), component)
    if found.built is None:  # a recipe with no line that pauses: one step, start to end

        def recipe(component: Any):
            step(component)
            return
            yield

        return Built(recipe, (), ())
    return Built(found.built, tuple(builder.pauses), tuple(dict.fromkeys(builder.helpers)))


class _Read:
    """What the build step knows about one function it has read."""

    def __init__(self) -> None:
        self.pauses, self.built = True, None  # pauses=True while it is being read: a function that calls itself


class _Builder:
    def __init__(self, cls: type, trampolines: Any) -> None:
        self.cls, self.lk = cls, trampolines
        self.read: dict[Any, _Read] = {}
        self.pauses: list[str] = []
        self.helpers: list[str] = []

    def follow(self, function: Any, caps: frozenset[str], component: str | None) -> _Read:
        """Read `function`. `caps` are its parameters that hold the component, an output port or a bound pause;
        `component` is the one that is the component itself (None when it is only handed a port)."""
        code = function.__code__
        if code in self.read:
            return self.read[code]
        where, name = f"{_file(function)}:{code.co_firstlineno}", function.__qualname__
        definition = _def_of(function)
        if definition is None:
            raise CannotFollow(f"{where}: no source to read for {name}")
        if not isinstance(definition, ast.FunctionDef) or inspect.isgeneratorfunction(function):
            raise CannotFollow(f"{where}: {name} is a generator or an async function of its own")
        if "__class__" in code.co_freevars:
            raise CannotFollow(f"{where}: {name} uses super(), which only works where it was compiled")
        for node in ast.walk(definition):
            word = node.attr if isinstance(node, ast.Attribute) else node.id if isinstance(node, ast.Name) else ""
            if word.startswith("__") and not word.endswith("__"):
                raise CannotFollow(f"{_at(function, node)}: {name} uses the private name {word}, which only means "
                                   "the same inside its class")
        refuse_what_a_recipe_may_not_touch(function)
        found = self.read[code] = _Read()
        writer = _Writer(self, function, definition, caps, component)
        rewritten = writer.rewrite()
        found.pauses = writer.rewrote
        if found.pauses:
            found.built = self.lk.built[code] = _compile(function, rewritten, self.lk)
        return found


class _Writer(ast.NodeTransformer):
    """Rewrites one function: each line that pauses becomes a `yield from`; anything it cannot follow raises."""

    def __init__(self, builder: _Builder, function: Any, definition: ast.AST, caps: frozenset[str],
                 component: str | None) -> None:
        self.builder, self.function, self.caps, self.component = builder, function, caps, component
        self.imports = _local_imports(definition)
        self.definition = copy.deepcopy(definition)
        self.nested, self.rewrote = 0, False

    def rewrite(self) -> ast.AST:
        definition = self.definition
        definition.decorator_list, definition.returns = [], None
        arguments = definition.args
        for argument in (*arguments.posonlyargs, *arguments.args, *arguments.kwonlyargs, arguments.vararg,
                         arguments.kwarg):
            if argument is not None:
                argument.annotation = None
        # WHY the defaults are blanked: the built function gets the original's __defaults__, never these expressions
        arguments.defaults = [ast.Constant(None) for _ in arguments.defaults]
        arguments.kw_defaults = [None if default is None else ast.Constant(None) for default in arguments.kw_defaults]
        definition.body = [self.visit(statement) for statement in definition.body]
        return definition

    def _at(self, node: ast.AST) -> str:
        return _at(self.function, node)

    def _inside(self, node: ast.AST) -> ast.AST:
        self.nested += 1
        try:
            return self.generic_visit(node)
        finally:
            self.nested -= 1

    visit_Lambda = visit_FunctionDef = visit_AsyncFunctionDef = visit_ClassDef = _inside
    visit_ListComp = visit_SetComp = visit_DictComp = visit_GeneratorExp = _inside

    def _capability(self, expression: ast.AST) -> str | None:
        """What of the component `expression` hands on, if anything: the component itself, an output port, or a
        bound method that may pause. Plain data read through the component is None."""
        root, attrs = _chain(expression)
        if root is None or root not in self.caps:
            return None
        if not attrs:
            return "the component" if root == self.component else "an output port"
        if root != self.component:
            return None  # an attribute of a port (its name, its value): data
        first = attrs[0]
        if first in ("o", "outputs"):
            return None if len(attrs) >= 3 and attrs[2] == "value" else "an output port"
        if first in ("wait_for", "sleep"):
            return f"self.{first}"
        if first in ("i", "inputs", *PLAIN_CALLS) or len(attrs) > 1:
            return None
        if isinstance(inspect.getattr_static(self.builder.cls, first, None), types.FunctionType):
            return f"the bound method self.{first}"
        return None

    def visit_Name(self, node: ast.Name) -> ast.AST:
        if node.id in self.caps and isinstance(node.ctx, ast.Load):
            what = "the component" if node.id == self.component else "an output port"
            raise CannotFollow(f"{self._at(node)}: {what} (`{node.id}`) is kept or handed on where the build step "
                               "cannot follow it")
        return node

    def visit_Attribute(self, node: ast.Attribute) -> ast.AST:
        root, _ = _chain(node)
        if root is None or root not in self.caps:
            return self.generic_visit(node)
        what = self._capability(node)
        if what is not None:
            raise CannotFollow(f"{self._at(node)}: {what} (`{ast.unparse(node)}`) is kept or handed on where the "
                               "build step cannot follow it")
        return node  # data read through the component: nothing below it to rewrite

    def visit_Call(self, node: ast.Call) -> ast.AST:
        func = node.func
        if isinstance(func, ast.Attribute) and func.attr in PAUSES:
            root, _ = _chain(func.value)
            receiver = func.value if root in self.caps else self.visit(func.value)
            self._visit_arguments(node)
            if func.attr == "publish" and _keeps_going(node):
                func.value = receiver
                return node
            return self._pause(node, func.attr, [receiver, *node.args], node.keywords)
        root, attrs = _chain(func)
        if root is not None and root in self.caps and attrs:
            return self._call_on_the_component(node, root, attrs)
        handed = self._visit_arguments(node, handing=True)
        if not handed:
            node.func = self.visit(func)
            return node
        target = _resolve(func, self.function, self.imports)
        shown = f"`{ast.unparse(func)}` is handed {next(iter(handed.values()))}"
        if not isinstance(target, types.FunctionType):
            raise CannotFollow(f"{self._at(node)}: {shown}, and the build step cannot read it")
        if any(isinstance(argument, ast.Starred) for argument in node.args) or any(
                keyword.arg is None for keyword in node.keywords):
            raise CannotFollow(f"{self._at(node)}: {shown} beside *args or **kwargs, so its parameter is not known")
        code = target.__code__
        positional, named = code.co_varnames[:code.co_argcount], code.co_varnames[:code.co_argcount + code.co_kwonlyargcount]
        caps, component = set(), None
        for key, what in handed.items():
            if isinstance(key, int) and key >= len(positional) or isinstance(key, str) and key not in named:
                raise CannotFollow(f"{self._at(node)}: {shown} through *args or **kwargs of {target.__qualname__}")
            name = positional[key] if isinstance(key, int) else key
            caps.add(name)
            component = name if what == "the component" else component
        if not self.builder.follow(target, frozenset(caps), component).pauses:
            return node
        self.builder.helpers.append(target.__name__)
        return self._pause(node, "call", [node.func, *node.args], node.keywords)

    def _visit_arguments(self, node: ast.Call, handing: bool = False) -> dict[Any, str]:
        """Rewrite the call's arguments. With `handing`, an argument that is the component, an output port or a
        bound pause is left as it is and returned by position or keyword; otherwise it raises like any other use."""
        handed: dict[Any, str] = {}
        for index, argument in enumerate(node.args):
            what = self._capability(argument) if handing else None
            if what is None:
                node.args[index] = self.visit(argument)
            else:
                handed[index] = what
        for keyword in node.keywords:
            what = self._capability(keyword.value) if handing and keyword.arg else None
            if what is None:
                keyword.value = self.visit(keyword.value)
            else:
                handed[keyword.arg] = what
        return handed

    def _call_on_the_component(self, node: ast.Call, root: str, attrs: list[str]) -> ast.AST:
        """`self.print(...)`, `self.i.x.read()`, `self.camera.grab()`, or a method of the component's own class."""
        self._visit_arguments(node)
        first = attrs[0]
        if root != self.component or len(attrs) > 1 or first in PLAIN_CALLS:
            return node  # a call on a port, on something the component holds, or one that never pauses
        target = inspect.getattr_static(self.builder.cls, first, None)
        if target is None:
            return node  # a callable made in activate(): it is handed nothing of the component here
        if not isinstance(target, types.FunctionType) or not target.__code__.co_argcount:
            raise CannotFollow(f"{self._at(node)}: self.{first} is a {type(target).__name__}, not a plain method, so "
                               "the build step cannot read it")
        own = target.__code__.co_varnames[0]
        if not self.builder.follow(target, frozenset({own}), own).pauses:
            return node
        self.builder.helpers.append(first)
        return self._pause(node, "call", [node.func, *node.args], node.keywords)

    def _pause(self, node: ast.Call, trampoline: str, arguments: list, keywords: list) -> ast.AST:
        """`yield from __lk__.<trampoline>(...)` in place of the call: the step ends here and carries on here."""
        if self.nested:
            raise CannotFollow(f"{self._at(node)}: a pause inside a lambda, a nested function or a comprehension, "
                               "where a yield cannot be written")
        self.rewrote = True
        self.builder.pauses.append(self._at(node))
        func = ast.copy_location(ast.Attribute(ast.copy_location(ast.Name("__lk__", ast.Load()), node), trampoline,
                                               ast.Load()), node)
        call = ast.copy_location(ast.Call(func, arguments, keywords), node)
        return ast.copy_location(ast.YieldFrom(call), node)


def _compile(function: Any, definition: ast.AST, trampolines: Any) -> Any:
    """The rewritten `def` as a function with the original's globals, defaults and closure, plus one more closure
    cell, `__lk__`, for the trampolines. WHY a factory around it: that is what makes the names the original closed
    over free variables again, so the original's own cells can be handed to the new code object."""
    code = function.__code__
    names = [*code.co_freevars, "__lk__"]
    factory = ast.FunctionDef(
        name="__lk_factory__", body=[definition], decorator_list=[], type_params=[],
        args=ast.arguments(posonlyargs=[], args=[ast.arg(name) for name in names], kwonlyargs=[], kw_defaults=[],
                           defaults=[]))
    module = ast.fix_missing_locations(ast.Module(body=[factory], type_ignores=[]))
    compiled = compile(module, code.co_filename, "exec")
    outer = next(const for const in compiled.co_consts if isinstance(const, types.CodeType))
    inner = next(const for const in outer.co_consts
                 if isinstance(const, types.CodeType) and const.co_name == function.__name__)
    cells = dict(zip(code.co_freevars, function.__closure__ or (), strict=True))
    cells["__lk__"] = types.CellType(trampolines)
    built = types.FunctionType(inner, function.__globals__, function.__name__, function.__defaults__,
                               tuple(cells[name] for name in inner.co_freevars))
    built.__kwdefaults__, built.__qualname__ = function.__kwdefaults__, function.__qualname__
    return built
