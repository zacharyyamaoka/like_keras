"""The evidence the report prints: the station tree, its datasheet, the script in-process on two twins and attached to a
core in another process, and one real D435-twin frame. Writes one JSON document to stdout.

    bash /home/bam/like_keras/examples/hw_parts/run.sh demo > /tmp/hw_parts_demo.json
"""

from __future__ import annotations

import base64
import contextlib
import io
import json
import struct
import subprocess
import sys
import time
import uuid
import zlib

import numpy as np

from examples.hw_parts import station
from robot_components import hardware as lkp


def _png(rgb: np.ndarray) -> str:
    """A PNG data URI of an (H, W, 3) uint8 image, stdlib only."""
    height, width, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[row].tobytes() for row in range(height))

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))
    return "data:image/png;base64," + base64.b64encode(png).decode()


def _trace(seen: dict) -> list[list[float]]:
    """(s since the driver's first reading, deg from where it started), on the driver's step clock."""
    t0 = seen["times"][0]
    return [[round(t - t0, 4), round(float(np.degrees(float(s.position[0]) - seen["start"])), 4)]
            for t, s in zip(seen["times"], seen["states"], strict=True)]


def main() -> None:
    out: dict = {}
    import robot_models.interfaces as rm

    from like_keras.component import type_name

    out["classes"] = {key: {"class": lkp.part_class(c).__name__,
                            "ports": {name: ("out" if port.output else "in", type_name(port.type).replace("python:", ""))
                                      for name, port in lkp.part_class(c)._lk_ports.items()
                                      if name not in ("log", "health", "metrics")}}
                      for key, c in rm.CONTRACTS.items()}
    hw = station.hardware_tree("mujoco", name="station")
    with contextlib.redirect_stdout(io.StringIO()) as printed:
        hw.summary()
    out["summary"] = printed.getvalue().strip()
    out["exposed"] = list(hw._exposed)
    out["tree"] = {"pendulum.can11_hinge": repr(hw.pendulum.can11_hinge), "link_camera": repr(hw.link_camera)}
    core = lkp.serve_hardware(hw, name=f"station_{uuid.uuid4().hex[:6]}")
    sheet = core.describe()
    leaf = next(key for key in sheet["components"] if key.endswith("can11_hinge"))
    out["leaf_sheet"] = {"path": leaf, **{k: sheet["components"][leaf][k] for k in ("impl", "params", "ports")}}
    out["groups"] = [{"order": g["order"], "hz": g["hz"]} for g in sheet["groups"]]
    out["on_socket"] = list(sheet["exposed"])
    out["off_socket"] = lkp.off_the_socket(core)
    core.stop()
    frame = hw.link_camera.part.read()
    out["frame"] = {"png": _png(np.ascontiguousarray(frame.color.data[::4, ::4])), "shape": list(frame.color.data.shape),
                    "depth_m": [round(float(np.nanmin(frame.depth.data)), 3), round(float(np.nanmax(frame.depth.data)), 3)]}
    station.close(hw)

    runs = {}
    for backend in ("mujoco", "analytical"):
        tree = station.hardware_tree(backend, name=f"hw_{backend}")
        started = time.monotonic()
        seen = station.script(tree)
        runs[f"in-process, {backend}"] = {**station.check(seen, frames=True), "wall_s": round(time.monotonic() - started, 2),
                                          "trace": _trace(seen)}
        station.close(tree)

    name = f"core_{uuid.uuid4().hex[:6]}"
    proc = subprocess.Popen([sys.executable, "-m", "examples.hw_parts.serve_core", "--backend", "mujoco", "--name", name],
                            stdout=subprocess.PIPE, text=True)
    try:
        address = proc.stdout.readline().strip()
        out["core_lines"] = [address] + [proc.stdout.readline().strip() for _ in range(len(out["off_socket"]))]
        tree = lkp.attach_hardware(address, station.description())
        out["attached_tree"] = {"pendulum.can11_hinge": repr(tree.pendulum.can11_hinge), "link_camera": repr(tree.link_camera)}
        started = time.monotonic()
        seen = station.script(tree)
        runs["attached to a core process, mujoco"] = {**station.check(seen, frames=False),
                                                     "wall_s": round(time.monotonic() - started, 2), "trace": _trace(seen)}
        other = station.description()
        other = type(other)(**{**other.__dict__, "components": tuple(c for c in other.components if c.id != "link_camera")})
        try:
            lkp.attach_hardware(address, other)
        except Exception as error:  # noqa: BLE001  the refusal is the evidence
            out["mismatch"] = f"{type(error).__name__}: {error}"
    finally:
        proc.terminate()
        proc.wait(timeout=10)
    out["core_exit"] = proc.returncode
    out["runs"] = runs
    json.dump(out, sys.stdout)


if __name__ == "__main__":
    main()
