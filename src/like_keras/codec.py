"""The wire (CONTRACT §7): the Arrow C Data layout of message types, the schema hash, LKF frames, C++ views.

like_keras owns this layout. It is derived from the dataclass fields of a message catalogue's types (robot_msgs is
the first; like_keras.catalogue, CONTRACT §15 A61), never from a transport or an Arrow
library, so a transport can change underneath without one byte of a recording changing.

    python -m like_keras.codec --cpp [--check]      writes cpp/include/like_keras/msgs/<domain>.hpp

Imported only when a plan is built or a message crosses a process: it brings numpy and the catalogues' packages (lean core).
"""

from __future__ import annotations

import dataclasses
import functools
import hashlib
import itertools
import json
import pathlib
import struct
import sys
import types
import typing
from collections.abc import Mapping

import numpy as np

from like_keras import catalogue

MAGIC = b"LKF1"
V0_TYPES = (
    "std/Header",
    "std/LogRecord",
    "std/DiagnosticRecord",
    "std/Metrics",
    "sensor/JointState",
    "control/ServoState",
    "control/ServoCommand",
    "trajectory/JointTrajectory",
)
NUMBER = {"g": "<f8", "l": "<i8"}


@dataclasses.dataclass(frozen=True)
class Node:
    """One Arrow child: its C Data format (g l b u +l +s +m), nullability and children; `message` on a struct."""

    name: str
    format: str
    nullable: bool = False
    children: tuple[Node, ...] = ()
    message: type | None = None
    sample: bool = False  # an (N, J) array of a trajectory, flattened C-order on the wire
    # WHY a JSON child (CONTRACT §15 A51): a field typed Any or a union of messages (JointCommandSequence.steps: a
    # step, a Command, a Delay or a Condition, each nesting unions and a trajectory) has no one Arrow layout; it goes
    # as the utf8 JSON its catalogue's own to_dict / from_dict round-trip writes (robot_msgs'), telling the kinds apart by "_type".
    json: bool = False
    # WHY a shaped array (CONTRACT §15 A76): a field its catalogue lists in `shaped_arrays` (robot_msgs Image.data)
    # keeps its own dtype and shape, which the annotation does not say. It travels as a struct of three children:
    # `dtype` (utf8, numpy's dtype string: "|u1", "<u2", "<f4"), `shape` (a list of int64) and `data` (Arrow binary
    # "z": the C-order bytes). Before, it went as a flat float64 list and came back a dtype and shape the type refuses.
    shaped: bool = False


SHAPED = (Node("dtype", "u"), Node("shape", "+l", children=(Node("item", "l"),)), Node("data", "z"))
"""The children of a shaped array (A76)."""


def _json_member(annotation) -> bool:
    """True for what a union field may hold and still travel as a JSON child (A51): a message, or a tuple of
    messages (A62: robot_msgs 0.9 Condition.record is one Record or several)."""
    if isinstance(annotation, type) and catalogue.is_message(annotation):
        return True
    args = typing.get_args(annotation)
    return (typing.get_origin(annotation) is tuple and len(args) == 2 and args[1] is Ellipsis
            and isinstance(args[0], type) and catalogue.is_message(args[0]))


PRIMITIVES = {bool: "b", int: "l", float: "g", str: "u", bytes: "z"}
"""A port of one of these types carries the bare value (CONTRACT §15 A78): one child `value` of this format. WHY
(2026-12-11): robot_components declares `status = Out(str)` on every robot component, and the first subscriber to it
killed the attach server (`schema(str)` -> `dataclasses.fields(str)`: TypeError)."""


def wire_type(value) -> type:
    """The type a value travels as: its class, or for a primitive (a numpy scalar too: np.float64 is a float) the
    primitive it is. bool before int: True is an int."""
    kind = type(value)
    if kind in PRIMITIVES:
        return kind
    for primitive in PRIMITIVES:
        if isinstance(value, primitive):
            return primitive
    return kind


def _type_label(cls: type) -> str:
    return getattr(cls, "type_name", None) or f"python:{cls.__module__}.{cls.__qualname__}"


@functools.cache
def schema(cls: type) -> tuple[Node, ...]:
    """The wire children of a message type, in dataclass field order; a primitive's one child `value` (A78)."""
    if cls in PRIMITIVES:
        return (Node("value", PRIMITIVES[cls]),)
    hints = typing.get_type_hints(cls)
    return tuple(
        _node(cls, field.name, hints[field.name], "sample" in field.metadata) for field in dataclasses.fields(cls)
    )


def _node(cls: type, name: str, annotation, sample: bool = False) -> Node:
    args = typing.get_args(annotation)
    nullable = type(None) in args and typing.get_origin(annotation) in (typing.Union, types.UnionType)
    if nullable:
        kept = [arg for arg in args if arg is not type(None)]
        annotation = kept[0] if len(kept) == 1 else typing.Union[tuple(kept)]  # noqa: UP007  (a union of messages)
        args = typing.get_args(annotation)
    origin = typing.get_origin(annotation)
    scalar = {float: "g", int: "l", bool: "b", str: "u"}.get(annotation)
    if scalar or origin is typing.Literal:
        return Node(name, scalar or "u", nullable)
    if annotation is np.ndarray and catalogue.shaped_array(cls, name):
        return Node(name, "+s", nullable, SHAPED, shaped=True)
    if annotation is np.ndarray:
        item = "l" if catalogue.int64_array(cls, name) else "g"  # the catalogue's table (ServoState.fault)
        return Node(name, "+l", nullable, (Node("item", item),), sample=sample)
    if origin is tuple and len(args) == 2 and args[1] is Ellipsis:
        return Node(name, "+l", nullable, (_node(cls, "item", args[0]),))
    if origin is tuple and args and Ellipsis not in args and len(set(args)) == 1:
        # WHY (CONTRACT §15 A62): a fixed-length tuple of one type (robot_msgs 0.9 Excitation.band: tuple[float,
        # float]) travels as the same list a tuple[float, ...] does; its length is the message's own rule, checked
        # where the message is built. Before, every type holding one had no wire layout at all.
        return Node(name, "+l", nullable, (_node(cls, "item", args[0]),))
    if origin is Mapping and args[0] is str:
        entries = Node("entries", "+s", False, (Node("key", "u"), _node(cls, "value", args[1])))
        return Node(name, "+m", nullable, (entries,))
    if isinstance(annotation, type) and catalogue.is_message(annotation):
        return Node(name, "+s", nullable, schema(annotation), message=annotation)
    if annotation is typing.Any or origin in (typing.Union, types.UnionType) and all(_json_member(arg) for arg in args):
        return Node(name, "u", nullable, json=True)
    raise TypeError(
        f"{cls.type_name}.{name}: {annotation} has no v0 wire layout (CONTRACT §7.1); "
        "send a type made of numbers, strings, arrays and nested messages"
    )


@functools.cache
def preimage(cls: type) -> str:
    """`<registry name>|` then `<child>:<format>:<nullable>;` for every child, depth first (CONTRACT §7.1)."""
    parts = [f"{_type_label(cls)}|"]

    def walk(nodes: tuple[Node, ...]) -> None:
        for node in nodes:
            parts.append(f"{node.name}:{node.format}:{int(node.nullable)};")
            walk(node.children)

    walk(schema(cls))
    return "".join(parts)


@functools.cache
def schema_hash(cls: type) -> int:
    """The first 8 bytes of SHA-256 over the preimage, little-endian; it travels once per connection."""
    return int.from_bytes(hashlib.sha256(preimage(cls).encode()).digest()[:8], "little")


# ---------------------------------------------------------------- encode


def buffers(value) -> list[bytes]:
    """The message's Arrow buffers, depth first: validity, offsets, data, then the children (CONTRACT §7.5)."""
    out: list[bytes] = []
    kind = wire_type(value)
    if kind in PRIMITIVES:  # A78: the bare value, as the one child of a struct
        value = types.SimpleNamespace(value=kind(value))
    _encode(Node("", "+s", children=schema(kind), message=kind), [value], out)
    return out


def lkf(value) -> bytes:
    """One message as an LKF frame: the Arrow C Data buffers flattened, 8-byte aligned."""
    parts = buffers(value)
    head = MAGIC + struct.pack(f"<IQq{len(parts)}Q", len(parts), schema_hash(wire_type(value)), 1, *map(len, parts))
    return head + b"".join(part + bytes(-len(part) % 8) for part in parts)


def _validity(values: list) -> bytes:
    if all(value is not None for value in values):
        return b""  # the C interface's null pointer: no null slot
    bits = bytearray((len(values) + 7) // 8)
    for index, value in enumerate(values):
        if value is not None:
            bits[index // 8] |= 1 << (index % 8)
    return bytes(bits)


def _offsets(counts) -> bytes:
    totals = list(itertools.accumulate(counts, initial=0))
    return struct.pack(f"<{len(totals)}i", *totals)


def _zero(node: Node):
    """What a non-nullable child holds under a null struct slot (the reading of docs/friction/contract-002.md)."""
    if node.format == "+s":
        return types.SimpleNamespace(
            **{child.name: None if child.nullable else _zero(child) for child in node.children}
        )
    return {"g": 0.0, "l": 0, "b": False, "u": "", "z": b"", "+l": (), "+m": {}}[node.format]


def _encode(node: Node, values: list, out: list[bytes]) -> None:
    out.append(_validity(values))
    kind = node.format
    if kind in NUMBER:  # struct packs a float's bits as they are: a NaN keeps its payload
        out.append(
            struct.pack(
                f"<{len(values)}{'d' if kind == 'g' else 'q'}", *(0 if value is None else value for value in values)
            )
        )
    elif kind == "b":
        out.append(np.packbits(np.array([bool(value) for value in values]), bitorder="little").tobytes())
    elif kind == "u":
        encoded = [b"" if value is None else text(node, value).encode() for value in values]
        out += [_offsets(map(len, encoded)), b"".join(encoded)]
    elif kind == "z":  # Arrow binary: offsets, then the bytes (a shaped array's data, A76)
        encoded = [_raw(value) for value in values]
        out += [_offsets(map(len, encoded)), b"".join(encoded)]
    elif kind == "+l":
        item = node.children[0]
        rows = [() if value is None else value for value in values]
        if item.format in NUMBER:  # WHY whole arrays, not elements: a 7 x 1000 plan is one buffer, NaN payloads kept
            arrays = [np.asarray(row, dtype=NUMBER[item.format]).ravel() for row in rows]
            out += [_offsets(map(len, arrays)), b"", b"".join(array.tobytes() for array in arrays)]
        else:
            out.append(_offsets(map(len, rows)))
            _encode(item, [element for row in rows for element in row], out)
    elif kind == "+s":
        if node.shaped:
            values = [None if value is None else _shaped(value) for value in values]
        for child in node.children:
            column = [
                getattr(value, child.name) if value is not None else None if child.nullable else _zero(child)
                for value in values
            ]
            _encode(child, column, out)
    elif kind == "+m":
        entries = [list(value.items()) if value is not None else [] for value in values]
        out += [_offsets(map(len, entries)), b""]  # the entries struct is never null
        key, item = node.children[0].children
        pairs = [pair for row in entries for pair in row]
        _encode(key, [name for name, _ in pairs], out)
        _encode(item, [element for _, element in pairs], out)


def _raw(value) -> bytes | memoryview:
    """A binary child's bytes: a bytes value (a primitive port, A78) as it is, an array's C-order bytes (A76)."""
    if value is None:
        return b""
    if isinstance(value, (bytes, bytearray, memoryview)):
        return value
    return memoryview(value).cast("B") if value.size else b""


def _shaped(value) -> types.SimpleNamespace:
    """A shaped array's three children (A76): its dtype string, its shape and its C-order bytes (no copy when it is
    already contiguous)."""
    array = np.ascontiguousarray(value)
    return types.SimpleNamespace(dtype=array.dtype.str, shape=array.shape, data=array)


def _unshaped(row, adopt):
    """The array a shaped row carries, a read-only view into the frame handed to the catalogue's `adopt`."""
    array = np.frombuffer(row.data, np.dtype(row.dtype)).reshape(tuple(int(size) for size in row.shape))
    return adopt(array) if adopt is not None else array


def text(node: Node, value) -> str:
    """A utf8 child's text: the value, or for a JSON child (A51) robot_msgs' JSON of it. NaN and infinities are
    written as Python's json writes them (NaN, Infinity), which it reads back bit for bit but the payload."""
    if not node.json:
        return value
    if isinstance(value, (tuple, list)) and all(catalogue.is_message(item) for item in value):
        # several messages in a union field (A62): a JSON list of them
        return json.dumps([catalogue.to_dict(item) for item in value], separators=(",", ":"))
    if catalogue.is_message(value):
        return json.dumps(catalogue.to_dict(value), separators=(",", ":"))
    raise TypeError(f"{node.name}: a {type(value).__name__} on a JSON child; it carries robot_msgs messages")


def untext(value: str):
    if not value:
        return None  # "": a null struct slot's zero (_zero)
    data = json.loads(value)
    return tuple(catalogue.from_dict(item) for item in data) if isinstance(data, list) else catalogue.from_dict(data)


# ---------------------------------------------------------------- decode


def decode(frame: bytes, cls: type):
    """The message an LKF frame carries (None for length 0). Arrays are read-only numpy views into `frame`, handed
    to the type's catalogue with its `adopt` (robot_msgs: no copy); a schema hash of another type is refused."""
    if frame[:4] != MAGIC:
        raise ValueError(f"not an LKF frame (magic {bytes(frame[:4])!r})")
    count, hash_value, length = struct.unpack_from("<IQq", frame, 4)
    if hash_value != schema_hash(cls):
        raise ValueError(
            f"schema hash {hash_value:016x} is not {_type_label(cls)}'s {schema_hash(cls):016x}: "
            "the sender's robot_msgs differs from this one"
        )
    if length == 0:
        return None
    view = memoryview(frame)
    sizes = struct.unpack_from(f"<{count}Q", frame, 24)
    parts, cursor = [], 24 + 8 * count
    for size in sizes:
        parts.append(view[cursor : cursor + size])
        cursor += size + (-size % 8)
    if cls in PRIMITIVES:  # A78: the struct's validity, then its one child, back as the same type
        parts = iter(parts)
        next(parts)
        value = _decode(schema(cls)[0], 1, parts)[0]
        return cls(value)
    return _decode(Node("", "+s", children=schema(cls), message=cls), 1, iter(parts))[0]


def _valid(bitmap, index: int) -> bool:
    return not len(bitmap) or bool(bitmap[index // 8] >> (index % 8) & 1)


def _decode(node: Node, length: int, parts, adopt=None) -> list:
    """`adopt`: how the enclosing message's catalogue takes a received array (set at each struct on the way down)."""
    validity = next(parts)
    kind = node.format
    if kind in NUMBER:
        column = np.frombuffer(next(parts), NUMBER[kind], length).tolist()
    elif kind == "b":
        column = np.unpackbits(np.frombuffer(next(parts), np.uint8), bitorder="little")[:length].astype(bool).tolist()
    elif kind == "u":
        offsets, data = np.frombuffer(next(parts), "<i4").tolist(), bytes(next(parts))
        column = [data[offsets[i] : offsets[i + 1]].decode() for i in range(length)]
        if node.json:
            column = [untext(value) if _valid(validity, i) else None for i, value in enumerate(column)]
    elif kind == "z":
        offsets, data = np.frombuffer(next(parts), "<i4").tolist(), next(parts)
        column = [data[offsets[i] : offsets[i + 1]] for i in range(length)]
    elif kind == "+l":
        offsets, item = np.frombuffer(next(parts), "<i4").tolist(), node.children[0]
        if item.format in NUMBER:
            next(parts)  # the items are never null
            data = np.frombuffer(next(parts), NUMBER[item.format], offsets[-1])
            data = adopt(data) if adopt is not None else data
            column = [data[offsets[i] : offsets[i + 1]] for i in range(length)]
        else:
            items = _decode(item, offsets[-1], parts, adopt)
            column = [tuple(items[offsets[i] : offsets[i + 1]]) for i in range(length)]
    elif kind == "+m":
        offsets = np.frombuffer(next(parts), "<i4").tolist()
        next(parts)
        key, item = node.children[0].children
        keys, items = _decode(key, offsets[-1], parts), _decode(item, offsets[-1], parts, adopt)
        column = [
            dict(zip(keys[offsets[i] : offsets[i + 1]], items[offsets[i] : offsets[i + 1]], strict=True))
            for i in range(length)
        ]
    elif node.shaped:
        fields = {child.name: _decode(child, length, parts) for child in node.children}
        column = [
            _unshaped(types.SimpleNamespace(**{name: values[i] for name, values in fields.items()}), adopt)
            if _valid(validity, i)
            else None
            for i in range(length)
        ]
    else:
        adopt = catalogue.adopter(node.message) if node.message is not None else adopt
        fields = {child.name: _decode(child, length, parts, adopt) for child in node.children}
        column = [
            _message(node.message, {name: values[i] for name, values in fields.items()}, node.children)
            if _valid(validity, i)
            else None
            for i in range(length)
        ]
    return [value if _valid(validity, i) else None for i, value in enumerate(column)]


def _message(cls: type, values: dict, children: list[Node]):
    """Build the message; a trajectory's sample arrays get back their (N, J) shape from N = len(t)."""
    samples = len(values["t"]) if "t" in values else 0
    for child in children:
        value = values[child.name]
        if child.sample and value is not None and samples:
            values[child.name] = value.reshape(samples, -1)
        elif child.format == "+m" and samples and value:  # trajectory channels: per-sample, first axis N
            values[child.name] = {
                name: array.reshape(samples, -1) if array.size != samples else array for name, array in value.items()
            }
    return cls(**values)


# ---------------------------------------------------------------- C++ views (CONTRACT §7.4)

CPP_TYPES = {"g": "double", "l": "std::int64_t", "b": "bool", "u": "std::string_view"}
MAP_CAPACITY = "kMaxMeta"  # entries of one Mapping[str, X] field (Header.meta, GroundTruth.meta, a plan's channels)


def _cpp_member(cls: type, node: Node, trajectory: bool, capacity: str) -> tuple[list[str], str]:
    """One wire child as (its declaration lines, its visitor call), or TypeError naming it.

    WHY refuse, never skip: the views carry kHash, the hash of every child, so a child left out of the view made a C++
    ServoState that claimed robot_msgs' layout while sending one child too few (ServoState.truth, robot_msgs c72d664;
    Python read it as "zip() argument 2 is shorter than argument 1")."""
    item = node.children[0].format if node.format == "+l" else ""
    count = "m.joints" if trajectory else "m.size"
    if node.format in CPP_TYPES and not (node.nullable and node.format == "u"):
        declaration, call = CPP_TYPES[node.format], f"v.{'text' if node.format == 'u' else 'scalar'}(m.{node.name})"
    elif node.format == "+l" and item == "u":
        declaration, call = f"std::array<std::string_view, {capacity}>", f"v.names(m.{node.name}, {count})"
    elif node.format == "+l" and trajectory and item == "g":
        declaration, call = "std::span<const double>", f"v.span(m.{node.name})"
    elif node.format == "+l" and not trajectory and item in NUMBER:
        declaration, call = f"std::array<{CPP_TYPES[item]}, {capacity}>", f"v.numbers(m.{node.name}, m.size)"
    elif node.format == "+s" and node.message is not None:
        declaration, call = node.message.type_name.split("/")[1], f"v.nest(m.{node.name})"
    elif node.format == "+m" and not node.nullable:
        value = node.children[0].children[1]
        if value.format in CPP_TYPES:
            kind = CPP_TYPES[value.format]
        elif trajectory and value.format == "+l" and value.children[0].format == "g":
            kind = "std::span<const double>"  # a plan's channels: (N, ...) row-major, read-only like its arrays
        else:
            kind = ""
        declaration, call = f"Map<{kind}, {MAP_CAPACITY}>", f"v.map(m.{node.name})"
        if not kind:
            declaration = ""
    else:
        declaration = ""
    if not declaration:
        raise TypeError(
            f"{cls.type_name}.{node.name} ({node.format}{', nullable' if node.nullable else ''}) has no C++ view "
            "layout (CONTRACT §7.4): add one to codec._cpp_member and the visitors in cpp/src/abi.cpp, never skip it"
        )
    lines = []
    if trajectory and call.startswith("v.names") and node.name == "joint_names":
        # WHY (CONTRACT §15 A16): a C++ controller maps a plan by name, as its Python peer does, never by column
        lines.append("  std::size_t joints = 0;  // how many names joint_names holds (one per column of the arrays)")
    elif trajectory and call.startswith("v.names"):
        raise TypeError(f"{cls.type_name}.{node.name}: a sample-major view has one name list, joint_names")
    lines.append(f"  {f'std::optional<{declaration}>' if node.nullable else declaration} {node.name}{{}};")
    return lines, call


def _cpp_struct(cls: type) -> list[str]:
    """The view of one type and its `fields` visitor: every wire child in dataclass (= schema hash) order."""
    nodes, name = schema(cls), cls.type_name.split("/")[1]
    trajectory = any(node.sample for node in nodes)
    capacity = "kMaxNames" if cls.type_name.startswith("std/") else "lk::kMaxJoints"
    lines = [
        "",
        f"struct {name} {{",
        f'  static constexpr std::string_view kType = "{cls.type_name}";',
        f"  static constexpr std::uint64_t kHash = 0x{schema_hash(cls):016x}ULL;",
    ]
    if trajectory:
        lines.append("  // read-only views over the received buffers, valid for the step; row-major (N, J); N = t.size()")
    elif any(node.format == "+l" for node in nodes):
        lines.append("  std::size_t size = 0;  // how many joints (names) the arrays below hold")
    calls = []
    for node in nodes:
        declaration, call = _cpp_member(cls, node, trajectory, capacity)
        lines += declaration
        calls.append(call)
    lines += ["};", "template <class V>", f"void fields({name}& m, V& v) {{  // its wire children, in hash order"]
    row = "  "
    for call in calls:
        if len(row) + len(call) + 2 > 118:
            lines.append(row.rstrip(", ") + ";")
            row = "  "
        row += call + ", "
    return lines + [row.rstrip(", ") + ";", "}"]


def _cpp_types() -> list[type]:
    """The v0 types and every message nested in one, each after the types it nests (a struct before its use)."""
    registry, ordered = catalogue.message_types(), []

    def add(cls: type) -> None:
        def nested(nodes: tuple[Node, ...]) -> None:
            for node in nodes:
                if node.message is not None:
                    add(node.message)
                else:
                    nested(node.children)

        nested(schema(cls))
        if cls not in ordered:
            ordered.append(cls)

    for name in V0_TYPES:
        add(registry[name])
    return ordered


def cpp_headers() -> dict[str, str]:
    """`<domain>.hpp` -> its text: namespace rm, one struct per v0 type, fixed capacity (CONTRACT §7.4)."""
    generator = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()[:16]
    domains: dict[str, list[str]] = {}
    for cls in _cpp_types():
        domains.setdefault(cls.type_name.split("/")[0], []).extend(_cpp_struct(cls))
    source = catalogue.owner(catalogue.lookup(V0_TYPES[0]))  # the catalogue the v0 types come from
    out = {}
    for domain, body in domains.items():
        constants = [
            "",
            "inline constexpr std::size_t kMaxNames = 64;  // facility records: names, metrics, inputs",
            f"inline constexpr std::size_t {MAP_CAPACITY} = 32;  // entries of one map field; more is refused, never cut",
            "",
            "template <class V, std::size_t C>",
            "struct Map {  // a Mapping[str, V]: its first `size` keys and values, in the order sent",
            "  std::size_t size = 0;",
            "  std::array<std::string_view, C> keys{};",
            "  std::array<V, C> values{};",
            "};",
        ] if domain == "std" else []
        text = "\n".join(constants + body)
        needed = {
            "array": "std::array",
            "cstddef": "std::size_t",
            "cstdint": "std::",
            "optional": "std::optional",
            "span": "std::span",
            "string_view": "std::string_view",
        }
        includes = [f"#include <{header}>" for header, token in needed.items() if token in text]
        includes += [
            f"#include <like_keras/{header}>"
            for header, tokens in (("lk.hpp", ("lk::",)), ("msgs/std.hpp", ("Header", "Map<")))
            if any(token in text for token in tokens) and domain != "std"
        ]
        out[f"{domain}.hpp"] = "\n".join(
            [
                f"// GENERATED by `python -m like_keras.codec --cpp` (generator {generator}); do not edit.",
                f"// The {domain}/ types of {source.name} {source.version} as fixed-capacity C++ views (CONTRACT §7.4).",
                "#pragma once",
                "",
                *includes,
                "",
                "namespace rm {",
                *constants,
                *body,
                "",
                "}  // namespace rm",
                "",
            ]
        )
    return out


def write_cpp(check: bool = False) -> int:
    """Write (or with check, compare) the committed views: CMake never runs Python, CI runs `--cpp --check`."""
    out = pathlib.Path(__file__).resolve().parents[2] / "cpp" / "include" / "like_keras" / "msgs"
    headers = cpp_headers()
    stale = [name for name, text in headers.items() if not (out / name).exists() or (out / name).read_text() != text]
    if check:
        print(f"stale: {' '.join(stale)}" if stale else "the C++ views are current")
        return 1 if stale else 0
    out.mkdir(parents=True, exist_ok=True)
    for name, text in headers.items():
        (out / name).write_text(text)
    print(f"wrote {', '.join(sorted(headers))} to {out}")
    return 0


if __name__ == "__main__":
    if "--cpp" not in sys.argv[1:]:
        sys.exit("usage: python -m like_keras.codec --cpp [--check]")
    sys.exit(write_cpp(check="--check" in sys.argv[1:]))


# ---------------------------------------------------------------- JSON-text ports (CONTRACT §15 A69)


@dataclasses.dataclass(frozen=True)
class JsonText:
    """What a JSON-text port's value is on the native boundary: one utf8 child, the value's JSON (`to_json`)."""

    text: str


def json_hash(kind) -> int:
    """A JSON-text port's schema hash: the first 8 bytes, little-endian, of SHA-256 over `json|<type name>`. WHY the
    name and not a layout: the text is the value's own JSON, whatever fields its type has; the name is what both
    sides must agree on (a C++ lk::Json<Tag> carries it as Tag::kHash)."""
    from like_keras.component import type_name

    return int.from_bytes(hashlib.sha256(f"json|{type_name(kind)}".encode()).digest()[:8], "little")


def port_hash(port) -> int:
    """The schema hash a port's type has here: a JSON-text port's `json_hash`, any other port's `schema_hash`."""
    from like_keras.component import message_type

    if getattr(port, "json", False):
        return json_hash(port.type)
    return schema_hash(message_type(port.type))


def to_json(value) -> str:
    """`value` as JSON text: a catalogue message as its own to_dict (A51), a plain dataclass field by field, tuples and
    numpy arrays as lists. NaN and infinities as Python's json writes them; every float round-trips bit for bit
    (repr), a NaN's payload excepted."""
    return json.dumps(_plain(value), separators=(",", ":"))


def _plain(value):
    import numpy as np

    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if catalogue.is_message(value):
        return catalogue.to_dict(value)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {field.name: _plain(getattr(value, field.name)) for field in dataclasses.fields(value)}
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Mapping):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_plain(item) for item in value]
    raise TypeError(f"a {type(value).__name__} has no JSON text (CONTRACT §15 A69)")


def from_json(kind, text: str):
    """The value `to_json` wrote, rebuilt as `kind` by its type hints."""
    return _typed(kind, json.loads(text))


def _typed(hint, data):
    import numpy as np

    if hint is typing.Any or data is None and hint is not str:
        return data
    origin, args = typing.get_origin(hint), typing.get_args(hint)
    if origin in (typing.Union, types.UnionType):
        kept = [arg for arg in args if arg is not type(None)]
        if data is None:
            return None
        for arg in kept:
            try:
                return _typed(arg, data)
            except (TypeError, ValueError, KeyError, AttributeError):
                continue
        raise ValueError(f"{data!r} fits none of {hint}")
    if origin is typing.Literal:
        return data
    if isinstance(hint, type) and catalogue.is_message(hint):
        return catalogue.from_dict(data)
    if isinstance(hint, type) and dataclasses.is_dataclass(hint):
        if not isinstance(data, Mapping):
            raise TypeError(f"{hint.__name__} from a {type(data).__name__}")
        hints = typing.get_type_hints(hint)
        return hint(**{field.name: _typed(hints[field.name], data[field.name])
                       for field in dataclasses.fields(hint) if field.init and field.name in data})
    if hint is np.ndarray:
        return np.asarray(data, dtype=float)
    if origin is tuple:
        if len(args) == 2 and args[1] is Ellipsis:
            return tuple(_typed(args[0], item) for item in data)
        if args:
            return tuple(_typed(arg, item) for arg, item in zip(args, data, strict=True))
        return tuple(data)
    if origin is list or hint is list:
        return [_typed(args[0], item) for item in data] if args else list(data)
    if origin in (dict, Mapping) or hint is dict or (isinstance(origin, type) and issubclass(origin, Mapping)):
        value = args[1] if len(args) == 2 else typing.Any
        return {key: _typed(value, item) for key, item in data.items()}
    if hint is float:
        return float(data)
    if hint in (int, str, bool):
        if not isinstance(data, hint):
            raise TypeError(f"{hint.__name__} from a {type(data).__name__}")
        return data
    return data
