"""A shaped array (CONTRACT §15 A76): an array field whose dtype and shape are the message's own travels with both.

robot_msgs' Image keeps `data` in the dtype its encoding names (uint8 for rgb8, uint16 for 16UC1, float32 for 32FC1) and
in its (H, W[, C]) shape. As a plain array it went on the wire as a flat float64 list and came back as something Image
refuses ("Image.data has dtype float64, encoding rgb8 needs uint8"), so no camera port crossed a process: RobotDx's
component subscriber could not read a camera (robot_drivers' D4 rung, 2026-12-11). A catalogue now lists such fields
in `shaped_arrays`; each travels as {dtype, shape, data (Arrow binary)}.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras pytest -q tests/test_codec_shaped_arrays.py
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from robot_msgs.sensor import Image, RgbdFrame

from like_keras import catalogue, codec
from like_keras.catalogue import Catalogue, register


def round_trip(value):
    return codec.decode(codec.lkf(value), type(value))  # LKF: what attach and the recordings carry


ENCODINGS = {
    "rgb8": np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3),
    "bgra8": np.arange(2 * 3 * 4, dtype=np.uint8).reshape(2, 3, 4),
    "mono8": np.full((3, 2), 255, np.uint8),
    "16UC1": np.array([[0, 1], [65535, 1234]], np.uint16),
    "32FC1": np.array([[0.5, np.nan], [np.inf, -1.25]], np.float32),
}


@pytest.mark.parametrize("encoding", sorted(ENCODINGS))
def test_an_image_comes_back_in_its_own_dtype_and_shape(encoding):
    sent = Image(data=ENCODINGS[encoding], encoding=encoding)
    got = round_trip(sent)
    assert got.data.dtype == sent.data.dtype and got.data.shape == sent.data.shape
    assert np.array_equal(got.data, sent.data, equal_nan=encoding == "32FC1")
    assert got.encoding == encoding and got.header == sent.header


def test_an_image_nested_in_a_message_comes_back_too():
    color = Image(data=ENCODINGS["rgb8"], encoding="rgb8")
    depth = Image(data=np.arange(20, dtype=np.uint16).reshape(4, 5), encoding="16UC1")
    got = round_trip(RgbdFrame(color=color, depth=depth))
    assert got.color.data.dtype == np.uint8 and got.color.data.shape == (4, 5, 3)
    assert got.depth.data.dtype == np.uint16 and np.array_equal(got.depth.data, depth.data)


def test_the_received_image_is_read_only():
    got = round_trip(Image(data=ENCODINGS["mono8"], encoding="mono8"))
    assert not got.data.flags.writeable


def test_the_schema_names_the_three_children():
    assert "data:+s:0;dtype:u:0;shape:+l:0;item:l:0;data:z:0;" in codec.preimage(Image)


# ---------------------------------------------------------------- any catalogue, not only robot_msgs

shaped = register(Catalogue("test_shaped_arrays", shaped_arrays=[("test_shaped/Grid", "cells")]))


@shaped.message("test_shaped/Grid")
@dataclasses.dataclass(frozen=True, eq=False)
class Grid:
    label: str
    cells: np.ndarray
    spare: np.ndarray | None = None  # a plain array beside it still goes as float64


def test_a_plain_catalogue_declares_a_shaped_array():
    assert catalogue.shaped_array(Grid, "cells") and not catalogue.shaped_array(Grid, "spare")
    sent = Grid("g", np.arange(6, dtype=np.int16).reshape(2, 3), spare=np.array([1.0, 2.0]))
    got = round_trip(sent)
    assert got.cells.dtype == np.int16 and got.cells.shape == (2, 3) and np.array_equal(got.cells, sent.cells)
    assert got.spare.dtype == np.float64 and np.array_equal(got.spare, sent.spare)


def test_an_empty_and_a_non_contiguous_array_round_trip():
    empty = round_trip(Grid("empty", np.zeros((0, 4), np.uint8)))
    assert empty.cells.shape == (0, 4) and empty.cells.dtype == np.uint8
    strided = np.arange(24, dtype=np.uint8).reshape(4, 6)[:, ::2]
    got = round_trip(Grid("strided", strided))
    assert np.array_equal(got.cells, strided) and got.cells.shape == (4, 3)


def test_without_the_table_an_image_does_not_survive_the_wire(monkeypatch):
    """The ruler can say no: with robot_msgs' table emptied, the old flat float64 layout comes back and Image refuses it."""
    owner = catalogue.owner(Image)
    monkeypatch.setattr(owner, "shaped_arrays", frozenset())
    codec.schema.cache_clear(), codec.preimage.cache_clear(), codec.schema_hash.cache_clear()
    try:
        with pytest.raises(ValueError, match="dtype float64"):
            round_trip(Image(data=ENCODINGS["rgb8"], encoding="rgb8"))
    finally:
        monkeypatch.undo()
        codec.schema.cache_clear(), codec.preimage.cache_clear(), codec.schema_hash.cache_clear()


# ---------------------------------------------------------------- size 0 (a camera that has not sent a pixel yet)


@pytest.mark.parametrize("shape", [(0, 0, 3), (0, 5, 3), (4, 0, 3)], ids=["0x0", "0xN", "Nx0"])
def test_an_empty_8_bit_frame_round_trips(shape):
    sent = Image(data=np.zeros(shape, np.uint8), encoding="rgb8")
    got = round_trip(sent)
    assert got.data.dtype == np.uint8 and got.data.shape == shape and got.data.size == 0


@pytest.mark.parametrize("encoding, shape", [("mono8", (0, 0)), ("16UC1", (0, 7)), ("32FC1", (3, 0))])
def test_empty_single_channel_frames_round_trip(encoding, shape):
    sent = Image(data=np.zeros(shape, ENCODINGS[encoding].dtype), encoding=encoding)
    got = round_trip(sent)
    assert got.data.dtype == sent.data.dtype and got.data.shape == shape


def test_zero_length_data_and_an_empty_frame_beside_a_full_one():
    flat = round_trip(Grid("flat", np.zeros(0, np.uint8)))
    assert flat.cells.shape == (0,) and flat.cells.dtype == np.uint8
    color = Image(data=np.zeros((0, 0, 3), np.uint8), encoding="rgb8")
    depth = Image(data=np.arange(6, dtype=np.uint16).reshape(2, 3), encoding="16UC1")
    got = round_trip(RgbdFrame(color=color, depth=depth))
    assert got.color.data.shape == (0, 0, 3) and np.array_equal(got.depth.data, depth.data)
