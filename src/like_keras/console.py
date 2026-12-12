"""The part command line: one line typed at one robot part, parsed into the message its port takes (CONTRACT §15 A72,
proposed; report reports/part-cli-2026-12-10.html, proposal C).

    part = console.Part.from_params(sheet["components"][leaf]["params"])   # what the datasheet says about the part
    parsed = console.parse("pos 10deg --hold 3s", part)                   # or console.Refused(reason)
    command = console.message(parsed, stamp=now)                          # ServoCommand(position=[0.1745...])

Every front end shares it: `lk send <part> <line>`, the `lk attach <part>` session, and RobotDx's console, which
imports this module in its server, so a line copied from the console runs unchanged in a shell.

The grammar comes from the part's contract, never from a vendor:
- servo and conveyor (a `control/ServoCommand`): `pos <x> [vel=] [kp=] [kd=] [max=] [ff=]`, `vel <v> [max=]`,
  `effort <e>`, `stop`, `brake`; gripper: `grip <width> max=<force>`;
- `set <field> <value> ...` -> configure (the part's settings type), `run <utility> [--dry-run]` -> utility_request,
  `read` and `get` write nothing (the caller prints the part's read or settings);
- options anywhere after the verb: `--hold <s>` (a command only, capped at HOLD_MAX_S), `--wait`, `--timeout <s>`.

Units are required on every physical value and shown back the way people think (degrees, mm): `10deg`, `30deg/s`,
`0.5Nm`, `8ms`, `6dB`, `20mm/s`. SI goes on the wire. A bare number is refused with the fix, never guessed
(WHY, report "Decided for you": angles never take a bare number; a radian typed as a degree is a 57x error).

Vendor verbs are aliases: each names its source and expands to the generic line, which `Parsed.generic` carries and
the reply shows, so people and agents learn one syntax (`d pos 0.0278 0 nan` -> `pos 10.008deg vel=0deg/s`).

Pure: no socket, file or clock. `parse` needs no message package; `message` resolves the type through like_keras's
catalogue (CONTRACT §15 A61), so this module names no robot package.
"""

from __future__ import annotations

import dataclasses
import math
import re
import shlex
from collections.abc import Callable, Mapping, Sequence
from typing import Any

HOLD_MAX_S = 30.0  # WHY a cap (report, D's rule): a one-shot may outlive its sender only so long; a session for more
DEFAULT_TIMEOUT_S = 2.0
DRY_RUN = (1.0,)  # CommandRequest.args of a dry run (robot_components.hardware.WRITE_DRY_RUN)


class Refused(ValueError):
    """A line this part cannot take, with why and what to type instead. Exit code 2 in every front end."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


# ---------------------------------------------------------------------------------------------------- units

ANGLE = {"deg": math.pi / 180.0, "rad": 1.0, "rev": 2.0 * math.pi}
ANGULAR_VELOCITY = {"deg/s": math.pi / 180.0, "rad/s": 1.0, "rev/s": 2.0 * math.pi, "rpm": 2.0 * math.pi / 60.0}
LENGTH = {"m": 1.0, "mm": 1e-3}
LINEAR_VELOCITY = {"m/s": 1.0, "mm/s": 1e-3}
ACCELERATION = {"m/s2": 1.0, "m/s^2": 1.0, "mm/s2": 1e-3, "mm/s^2": 1e-3}
TORQUE = {"Nm": 1.0, "N.m": 1.0, "mNm": 1e-3}
FORCE = {"N": 1.0}
TIME = {"s": 1.0, "ms": 1e-3, "us": 1e-6}
FREQUENCY = {"Hz": 1.0}
GAIN = {"dB": 1.0}
STIFFNESS = {"Nm/rad": 1.0, "Nm/deg": 180.0 / math.pi, "N/m": 1.0, "N/mm": 1e3}
DAMPING = {"Nms/rad": 1.0, "Nm.s/rad": 1.0, "Ns/m": 1.0}

_NUMBER = re.compile(r"^([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?|[-+]?nan|[-+]?inf)(.*)$")


def quantity(token: str, units: Mapping[str, float], what: str = "") -> float:
    """`10deg` -> radians: the token's number times its unit's SI factor. A bare number or a unit of another kind is
    refused naming the units this value takes."""
    found = _NUMBER.match(token)
    if found is None:
        raise Refused(f"{what or 'value'} {token!r} is not a number with a unit (e.g. 1{next(iter(units))})")
    number, unit = float(found.group(1)), found.group(2)
    if not unit:
        said = " or ".join(f"{found.group(1)}{name}" for name in list(units)[:2])
        raise Refused(f"{found.group(1)} has no unit: say {said}")
    if unit not in units:
        raise Refused(f"{what + ' ' if what else ''}{token}: {unit!r} is not a unit here; say one of {', '.join(units)}")
    return number * units[unit]


def seconds(token: str, what: str) -> float:
    """A flag's time: a number with a time unit, or a bare number, in seconds by the flag's name (`--hold 5`)."""
    try:
        return float(token)
    except ValueError:
        return quantity(token, TIME, what)


def _fmt(value: float) -> str:
    return f"{value:.6g}"


# ---------------------------------------------------------------------------------------------------- the part


@dataclasses.dataclass(frozen=True)
class Part:
    """What a line needs to know about its part, all of it in the datasheet's params of the part's component
    (robot_components.hardware.PartParams): its name (a servo's joint), contract key, port types and utilities."""

    name: str
    contract: str
    command_type: str = ""
    settings_type: str = ""
    utilities: tuple[str, ...] = ()

    @classmethod
    def from_params(cls, params: Mapping[str, Any]) -> Part:
        return cls(name=str(params["part"]), contract=str(params["contract"]),
                   command_type=str(params.get("command_type") or ""),
                   settings_type=str(params.get("settings_type") or ""),
                   utilities=tuple(str(u[0]) if isinstance(u, (list, tuple)) else str(u)
                                   for u in params.get("utilities", ())))

    @property
    def kind(self) -> str:
        """The part type: `servo`, `conveyor`, `gripper`, `camera`, ... (the contract key's first word)."""
        return self.contract.split("/")[0]


@dataclasses.dataclass(frozen=True)
class Parsed:
    """One line, parsed: which port it writes (None: nothing, a read or get), the message's type and constructor
    fields in SI, what to show back (display units), and the options."""

    line: str  # as typed
    generic: str  # the same line in the generic grammar (an alias expanded)
    verb: str
    port: str | None  # "command" | "configure" | "utility_request" | None
    type_name: str | None
    fields: dict[str, Any]
    shown: dict[str, Any]
    hold_s: float | None = None
    wait: bool = False
    timeout_s: float = DEFAULT_TIMEOUT_S
    alias_of: str | None = None  # the vendor grammar the line was typed in, with its source


# Units per part type: the position, velocity and effort a ServoCommand carries mean rad / rad/s / N.m on a servo and
# m / m/s / N on a belt (robot_msgs ServoCommand: "rad or m").
_KINDS = {
    "servo": (ANGLE, ANGULAR_VELOCITY, TORQUE, "deg", 180.0 / math.pi),
    "conveyor": (LENGTH, LINEAR_VELOCITY, FORCE, "mm", 1e3),
}

# Config fields and their units, by the config type's class name (robot_msgs and robot_models config types).
# WHY both names (robot_msgs 0.37.0, 2026-12-11, Zach: "settings are just configuration"): robot_msgs renamed
# *Settings -> *Config, the old names alias the same class; robot_models' types keep the old names until swept.
SETTINGS = {
    "ServoConfig": {"max_effort": TORQUE, "max_velocity": ANGULAR_VELOCITY, "watchdog_timeout": TIME},
    "ConveyorConfig": {"max_speed": LINEAR_VELOCITY, "acceleration": ACCELERATION},
    "CameraConfig": {"exposure_time": TIME, "gain": GAIN, "frame_rate": FREQUENCY},
    "GripperConfig": {"max_effort": FORCE},
}
SETTINGS.update({name.replace("Config", "Settings"): units for name, units in list(SETTINGS.items())})
SHORT_NAMES = {"exposure": "exposure_time"}  # the name every camera tool uses for exposure_time

COMMAND_VERBS = {"servo": ("pos", "vel", "effort", "stop", "brake"), "conveyor": ("pos", "vel", "effort", "stop",
                                                                                  "brake"), "gripper": ("grip",)}
OTHER_VERBS = ("set", "run", "read", "get")


def _short(type_name: str) -> str:
    return re.split(r"[/.]", type_name)[-1]


def verbs(part: Part) -> tuple[str, ...]:
    commands = COMMAND_VERBS.get(part.kind, ()) if part.command_type else ()
    return (*commands, *OTHER_VERBS)


# ---------------------------------------------------------------------------------------------------- vendor aliases


def _tview(args: list[str], part: Part) -> list[str]:
    """moteus tview / moteus_tool --console: `d pos <pos> <vel> <max_torque>` in revolutions at the output (NaN position:
    velocity only; NaN torque: the board's limit), `d stop`, `d brake`."""
    if args[:1] in (["stop"], ["brake"]):
        return args[:1]
    if args[:1] != ["pos"] or len(args) < 2:
        raise Refused("tview alias: d pos <rev> [<rev/s> [<max N.m>]], d stop or d brake")
    try:
        numbers = [float(token) for token in args[1:4]]
    except ValueError as error:
        raise Refused(f"tview alias: d pos takes plain numbers (revolutions at the output): {error}") from None
    position, velocity, limit = (numbers + [0.0, math.nan])[:3]
    out = ["vel", f"{_fmt(velocity * 360.0)}deg/s"] if math.isnan(position) else [
        "pos", f"{_fmt(position * 360.0)}deg", f"vel={_fmt(velocity * 360.0)}deg/s"]
    if math.isfinite(limit):
        out.append(f"max={_fmt(limit)}Nm")
    return out


# kind -> {first word: (its source, the expansion)}. WHY a table naming the source: an alias is a convenience for
# someone who knows that vendor's tool; the reply shows the generic line so people learn one syntax.
ALIASES: dict[str, dict[str, tuple[str, Callable[[list[str], Part], list[str]]]]] = {
    "servo": {"d": ("tview / moteus_tool --console (revolutions at the output)", _tview)},
}


# ---------------------------------------------------------------------------------------------------- parse


def _split(line: str | Sequence[str]) -> list[str]:
    try:
        return shlex.split(line) if isinstance(line, str) else [str(token) for token in line]
    except ValueError as error:
        raise Refused(f"cannot split the line: {error}") from None


def parse(line: str | Sequence[str], part: Part) -> Parsed:
    """One line typed at `part` -> `Parsed`, or `Refused` with the reason and the fix."""
    tokens = _split(line)
    typed = line if isinstance(line, str) else " ".join(shlex.quote(token) for token in tokens)
    if not tokens:
        raise Refused(f"an empty line; {part.name} takes: {', '.join(verbs(part))}")
    alias_of = None
    alias = ALIASES.get(part.kind, {}).get(tokens[0])
    if alias is not None:
        alias_of, expand = alias
        options = [i for i, token in enumerate(tokens) if token.startswith("--")]
        cut = options[0] if options else len(tokens)
        tokens = expand(tokens[1:cut], part) + tokens[cut:]
    words, options = [], {"hold": None, "wait": False, "timeout": DEFAULT_TIMEOUT_S, "dry_run": False}
    index = 0
    while index < len(tokens):
        token = tokens[index]
        if token in ("--hold", "--timeout"):
            if index + 1 >= len(tokens):
                raise Refused(f"{token} needs a time, e.g. {token} 3s")
            options[token[2:]] = seconds(tokens[index + 1], token)
            index += 2
            continue
        if token in ("--wait", "--dry-run"):
            options[token[2:].replace("-", "_")] = True
        elif token.startswith("--"):
            raise Refused(f"unknown option {token}; options: --hold <s>, --wait, --timeout <s>, --dry-run")
        else:
            words.append(token)
        index += 1
    verb, args = words[0] if words else "", words[1:]
    if not verb:
        raise Refused(f"no verb; {part.name} takes: {', '.join(verbs(part))}")
    port, type_name, fields, shown = _verb(verb, args, part, options["dry_run"])
    hold = options["hold"]
    if hold is not None:
        if port != "command":
            raise Refused(f"--hold keeps a command after you leave; {verb!r} is not one (settings persist anyway)")
        if not hold > 0:
            raise Refused(f"--hold {hold:g} s: a hold is a time > 0 s")
        if hold > HOLD_MAX_S:
            raise Refused(f"--hold {hold:g} s is over this part's {HOLD_MAX_S:g} s cap; resend within "
                          f"{HOLD_MAX_S:g} s, or use a session (lk attach <part>)")
    if not options["timeout"] > 0:
        raise Refused("--timeout is a time > 0 s")
    generic = " ".join(tokens) if alias_of else " ".join(_split(typed))
    return Parsed(line=typed, generic=generic, verb=verb, port=port, type_name=type_name, fields=fields, shown=shown,
                  hold_s=hold, wait=bool(options["wait"]), timeout_s=float(options["timeout"]), alias_of=alias_of)


def _keywords(args: list[str], allowed: Mapping[str, Mapping[str, float]], verb: str) -> dict[str, float]:
    values = {}
    for arg in args:
        key, sep, token = arg.partition("=")
        if not sep or key not in allowed:
            raise Refused(f"{verb}: {arg!r} is not one of {', '.join(f'{k}=' for k in allowed) or 'nothing'}")
        values[key] = quantity(token, allowed[key], key)
    return values


def _verb(verb: str, args: list[str], part: Part, dry_run: bool) -> tuple[Any, ...]:
    if verb in ("read", "get"):
        if args:
            raise Refused(f"{verb} takes nothing")
        return None, None, {}, {}
    if verb == "set":
        return _set(args, part)
    if verb == "run":
        if len(args) != 1:
            raise Refused(f"run <utility> [--dry-run]; {part.name} offers: {', '.join(part.utilities) or 'none'}")
        if args[0] not in part.utilities:
            raise Refused(f"{part.name} offers no utility {args[0]!r}; it offers: {', '.join(part.utilities)}")
        fields = {"verb": args[0], "text": f"run {args[0]}", "source": "console", "args": DRY_RUN if dry_run else ()}
        return "utility_request", "interaction/CommandRequest", fields, {"utility": args[0], "dry_run": dry_run}
    if verb not in verbs(part):
        if not part.command_type and verb in {v for vs in COMMAND_VERBS.values() for v in vs}:
            raise Refused(f"{part.name} is a {part.kind}: it takes no command; it takes: {', '.join(verbs(part))}")
        raise Refused(f"{verb!r} is not a verb of {part.name} ({part.contract}); it takes: {', '.join(verbs(part))}")
    if part.kind == "gripper":
        return _grip(args, part)
    return _servo_command(verb, args, part)


def _servo_command(verb: str, args: list[str], part: Part) -> tuple[Any, ...]:
    position_units, velocity_units, effort_units, length_word, show_factor = _KINDS[part.kind]
    pos_unit, vel_unit = ("deg", "deg_s") if part.kind == "servo" else ("mm", "mm_s")
    scale = 180.0 / math.pi if part.kind == "servo" else 1e3

    def to_shown(si: float) -> float:
        return round(si * scale, 6) if math.isfinite(si) else si
    name = (part.name,)
    if verb in ("stop", "brake"):
        if args:
            raise Refused(f"{verb} takes nothing")
        return "command", part.command_type, {"name": name, "position": [math.nan], "mode": (verb,)}, {"mode": verb}
    if not args:
        what = {"pos": f"a position, e.g. pos 10{length_word}", "vel": f"a velocity, e.g. vel 30{length_word}/s",
                "effort": "an effort, e.g. effort 0.5" + ("Nm" if part.kind == "servo" else "N")}[verb]
        raise Refused(f"{verb} needs {what}")
    head, rest = args[0], args[1:]
    if verb == "pos":
        keywords = _keywords(rest, {"vel": velocity_units, "max": effort_units, "ff": effort_units, "kp": STIFFNESS,
                                    "kd": DAMPING}, verb)
        position = quantity(head, position_units, "position")
        velocity = keywords.get("vel", 0.0)
        fields = {"name": name, "position": [position], "velocity": [velocity]}
        shown = {f"position_{pos_unit}": to_shown(position), f"velocity_{vel_unit}": to_shown(velocity)}
    elif verb == "vel":
        keywords = _keywords(rest, {"max": effort_units}, verb)
        velocity = quantity(head, velocity_units, "velocity")
        fields = {"name": name, "position": [math.nan], "velocity": [velocity]}
        shown = {f"velocity_{vel_unit}": to_shown(velocity)}
    else:  # effort: feed-forward only, the board's PD off (kp = kd = 0), as moteus' torque mode
        keywords = _keywords(rest, {"max": effort_units}, verb)
        effort = quantity(head, effort_units, "effort")
        fields = {"name": name, "position": [math.nan], "velocity": [0.0], "feedforward_effort": [effort],
                  "stiffness": [0.0], "damping": [0.0]}
        shown = {"effort_nm" if part.kind == "servo" else "effort_n": effort}
    for key, field in (("max", "max_effort"), ("ff", "feedforward_effort"), ("kp", "stiffness"), ("kd", "damping")):
        if key in keywords:
            fields[field] = [keywords[key]]
            shown[field] = keywords[key]
    return "command", part.command_type, fields, shown


def _grip(args: list[str], part: Part) -> tuple[Any, ...]:
    if not args:
        raise Refused("grip needs a width and a force cap, e.g. grip 40mm max=20N")
    keywords = _keywords(args[1:], {"max": FORCE}, "grip")
    if "max" not in keywords:
        raise Refused("grip needs max=<force>, e.g. grip 40mm max=20N (a gripper command always caps its force)")
    width = quantity(args[0], LENGTH, "width")
    return ("command", part.command_type, {"width": width, "max_effort": keywords["max"]},
            {"width_mm": width * 1e3, "max_effort_n": keywords["max"]})


def _set(args: list[str], part: Part) -> tuple[Any, ...]:
    table = SETTINGS.get(_short(part.settings_type))
    if table is None:
        raise Refused(f"no settings grammar for {part.settings_type or 'this part'} yet")
    if not args or len(args) % 2:
        raise Refused(f"set <field> <value> ...; {part.name}'s fields: {', '.join(table)}")
    fields, shown = {}, {}
    for key, token in zip(args[::2], args[1::2], strict=True):
        field = SHORT_NAMES.get(key, key)
        if field not in table:
            raise Refused(f"{key!r} is not a setting of {part.name}; its fields: {', '.join(table)}")
        fields[field] = quantity(token, table[field], field)
        shown[field] = token
    return "configure", part.settings_type, fields, shown


# ---------------------------------------------------------------------------------------------------- message and replies


def message(parsed: Parsed, *, request_id: str = "", stamp: float = 0.0, lookup: Callable[[str], Any] | None = None) -> Any:
    """The message `parsed` writes, built by its type's own constructor (which checks it again). `lookup` turns a type
    name into its class (default: like_keras's catalogue)."""
    if parsed.port is None or parsed.type_name is None:
        raise ValueError(f"{parsed.verb!r} writes nothing")
    if lookup is None:
        from like_keras.component import message_type as lookup
    cls, header = lookup(parsed.type_name), lookup("std/Header")
    fields = dict(parsed.fields)
    if parsed.port == "utility_request":
        fields["request_id"] = request_id
    names = {field.name for field in dataclasses.fields(cls)} if dataclasses.is_dataclass(cls) else set()
    if "header" in names:
        fields["header"] = header(stamp=stamp)
    try:
        return cls(**fields)
    except (TypeError, ValueError) as error:  # the type's own check: a refusal like any other
        raise Refused(f"{_short(parsed.type_name)}: {error}") from None


def shown(value: Any, part: Part) -> dict[str, Any]:
    """A part's read or settings in display units (degrees on a servo, mm on a belt), for a reply."""
    if value is None:
        return {}
    out: dict[str, Any] = {}
    servo = part.kind == "servo"
    factor, unit = (180.0 / math.pi, "deg") if servo else (1e3, "mm") if part.kind == "conveyor" else (1.0, "")
    for field in dataclasses.fields(value) if dataclasses.is_dataclass(value) else ():
        raw = getattr(value, field.name)
        if field.name in ("header", "name", "seq", "truth") or raw is None:
            continue
        try:
            number = float(raw[0]) if hasattr(raw, "__len__") and not isinstance(raw, str) else raw
        except (TypeError, IndexError):
            continue
        if not isinstance(number, (int, float)) or isinstance(number, bool):
            continue
        if field.name in ("position", "velocity") and unit:
            out[f"{field.name}_{unit}" + ("_s" if field.name == "velocity" else "")] = round(number * factor, 4)
        elif field.name == "effort":
            out["effort_nm" if servo else "effort_n"] = round(number, 4)
        elif field.name == "max_velocity" and servo:
            out["max_velocity_deg_s"] = round(number * factor, 4)
        else:
            out[field.name] = number
    return out


def help_text(part: Part) -> str:
    """The verbs of `part`, one line, for a session's `help`."""
    aliases = ALIASES.get(part.kind, {})
    extra = f"; aliases: {', '.join(f'{word} ({source})' for word, (source, _) in aliases.items())}" if aliases else ""
    return (f"{part.name} ({part.contract}): {', '.join(verbs(part))}; options --hold <s> (cap {HOLD_MAX_S:g} s), "
            f"--wait, --timeout <s>{extra}")


__all__ = ["HOLD_MAX_S", "Part", "Parsed", "Refused", "help_text", "message", "parse", "quantity", "shown", "verbs"]
