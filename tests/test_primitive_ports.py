"""A port of a primitive type (str, int, float, bool, bytes) crosses attach as itself (CONTRACT §15 A78).

robot_components declares `status = Out(str)` on every robot component; the first subscriber to it killed the attach
server (`codec.lkf` -> `schema(str)` -> `dataclasses.fields(str)`: TypeError, attach.py's cached-value send), so every
like_keras attach to a RealSense or moteus owner died. A primitive now travels as a one-child struct (`value`) and comes
back as the same Python type; a message's layout, hash and golden bytes are untouched.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras pytest -q tests/test_primitive_ports.py
"""

from __future__ import annotations

import time
import uuid

import pytest
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

import like_keras as lk
from like_keras import codec, ports

VALUES = {"text": "ready: 3 boards", "count": -42, "ratio": 0.1 + 0.2, "flag": True, "blob": b"\x00\xffbytes"}


class Primitives(lk.Component):
    """One Out of each primitive, a message Out beside them, and an In(str) echoed back on `heard`."""

    say = lk.In(str)
    text = lk.Out(str)
    count = lk.Out(int)
    ratio = lk.Out(float)
    flag = lk.Out(bool)
    blob = lk.Out(bytes)
    joints = lk.Out(JointState)
    heard = lk.Out(str)

    def forward(self, say):
        joints = JointState(name=("j1",), position=[0.5], header=Header(stamp=time.time()))
        return (VALUES["text"], VALUES["count"], VALUES["ratio"], VALUES["flag"], VALUES["blob"], joints, say)


@pytest.fixture
def address():
    s = lk.System(f"primitives_{uuid.uuid4().hex[:8]}")
    box = s.add(Primitives(), "box")
    s.expose(box.say, box.text, box.count, box.ratio, box.flag, box.blob, box.joints, box.heard)
    deployment = lk.Deployment(s)
    deployment.place(s.box, hz=100)
    sheet = deployment.describe()
    deployment.start()
    try:
        yield sheet["attach"]["socket"]
    finally:
        deployment.stop()


def received(client, names, wait_s=5.0) -> dict:
    got, deadline = {}, time.monotonic() + wait_s
    while time.monotonic() < deadline and not set(names) <= set(got):
        client.pump(0.05, early=True)
        while client.news:
            _, name, value = client.news.popleft()
            got[name] = value
    return got


def exposed(client, port: str) -> str:
    return client.port(port, "out")


@pytest.mark.parametrize("port", sorted(VALUES))
def test_each_primitive_crosses_attach_as_itself(address, port):
    client = ports.PortClient(address, "primitive test", timeout_s=2.0)
    try:
        name = exposed(client, port)
        client.subscribe([name])
        value = received(client, [name])[name]
        assert type(value) is type(VALUES[port]) and value == VALUES[port]
    finally:
        client.close()


def test_one_subscriber_to_every_port_keeps_the_server_alive_and_the_message_unchanged(address):
    client = ports.PortClient(address, "primitive test", timeout_s=2.0)
    try:
        names = [exposed(client, port) for port in [*sorted(VALUES), "joints"]]
        client.subscribe(names)
        got = received(client, names)
        assert set(got) == set(names)
        assert isinstance(got[exposed(client, "joints")], JointState)
        again = received(client, names)  # the server goes on publishing after the first round
        assert set(again) == set(names)
    finally:
        client.close()


def test_a_str_written_from_outside_comes_back(address):
    client = ports.PortClient(address, "primitive test", timeout_s=2.0)
    try:
        heard = exposed(client, "heard")
        client.subscribe([heard])
        client.write(client.port("say", "in"), "hello over attach")
        deadline = time.monotonic() + 5.0
        value = None
        while time.monotonic() < deadline and value != "hello over attach":
            value = received(client, [heard], wait_s=0.5).get(heard, value)
        assert value == "hello over attach"
    finally:
        client.close()


@pytest.mark.parametrize("value", [*VALUES.values(), "", 0, 0.0, False, b"", float("inf")])
def test_the_codec_round_trips_a_primitive_frame(value):
    back = codec.decode(codec.lkf(value), type(value))
    assert type(back) is type(value) and back == value


def test_a_primitive_frame_is_refused_as_another_primitive():
    with pytest.raises(ValueError, match="schema hash"):
        codec.decode(codec.lkf(1), float)


def test_the_primitive_hashes_are_distinct_and_named():
    hashes = {kind: codec.schema_hash(kind) for kind in (str, int, float, bool, bytes)}
    assert len(set(hashes.values())) == 5
    assert codec.preimage(str) == "python:builtins.str|value:u:0;"
