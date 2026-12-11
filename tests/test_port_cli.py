"""`lk pub`, `lk echo`, `lk call` (CONTRACT §15 A74): typing at any exposed port of a running deployment, ros2-topic
style, over the stock attach frames, on a unix socket or the attach server's TCP listener. Inproc deployments only;
no device, no dora.

What these tests hold the build to (written before it):
- `lk pub [ADDRESS] PORT DATA` parses YAML/JSON-ish DATA into the port's type from DESCRIBE and writes it under the
  stock write lease: `--once` (default) is stepped on before the CLI leaves; `-r HZ` with `--times N` / `--for S`;
  one JSON object out; exit 0 ok, 2 refused, 3 no gateway, 4 lease held;
- `lk echo PORT` prints one JSON object per DATA: `-n N`, `--once`, `--field a.b`; a reader never takes a lease;
- `lk call PORT DATA` writes once and prints the reply: `X_request` pairs with `X_response`, matched by request_id
  when both types carry one, else the first value after the write; `--timeout` gives exit 3;
- `lk pub ... --echo PORT` streams a port back on the same connection while it publishes;
- `tcp:127.0.0.1:PORT` gives the same answers as `unix:`; a wildcard, public or un-allowlisted LAN bind is refused.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_port_cli.py
"""

from __future__ import annotations

import dataclasses
import importlib
import json
import math
import socket
import struct
import threading
import time
import uuid

import pytest
from robot_msgs.interaction import CommandRequest, UserResponse
from robot_msgs.sensor import JointState
from robot_msgs.std import Header

import like_keras as lk
from like_keras import cli, codec

lk_attach = importlib.import_module("like_keras.attach")  # the module (the package attribute is lk.attach)


class Board(lk.Component):
    """Every pattern the CLI reaches, in one 100 Hz component: `target` written by pub and mirrored on `seen` (and
    logged to a rows file); `utility_request` answered on `utility_response` by request_id (2 x args[0], or refused
    for the verb "fail"); `set_request` answered on `set_response` with no id (2 x position); `counter` counts."""

    target = lk.In(JointState)
    utility_request = lk.In(CommandRequest)
    set_request = lk.In(JointState)
    utility_response = lk.Out(UserResponse)
    set_response = lk.Out(JointState)
    counter = lk.Out(JointState)
    seen = lk.Out(JointState)

    @dataclasses.dataclass(frozen=True)
    class Params:
        path: str

    def activate(self):
        self._file, self._step, self._answered = open(self.params.path, "a", encoding="utf-8"), 0, set()  # noqa: SIM115

    def forward(self, target, utility_request, set_request):
        self._step += 1
        now = time.time()
        position = None if target is None else float(target.position[0])
        self._file.write(json.dumps({"wall": now, "target": position}) + "\n")
        self._file.flush()
        response = None
        if utility_request is not None and utility_request.request_id not in self._answered:
            self._answered.add(utility_request.request_id)
            refused = utility_request.verb == "fail"
            response = UserResponse(header=Header(stamp=now), request_id=utility_request.request_id,
                                    status="refused" if refused else "done",
                                    text="no such verb" if refused else f"{2 * utility_request.args[0]:g}")
        doubled = None
        if set_request is not None:
            doubled = JointState(name=set_request.name, position=[2 * float(p) for p in set_request.position],
                                 header=Header(stamp=now))
        counter = JointState(name=("n",), position=[float(self._step)], header=Header(stamp=now))
        return response, doubled, counter, target

    def deactivate(self):
        self._file.close()


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


@pytest.fixture
def board(tmp_path, monkeypatch):
    """A running Board, exposing every port, with its TCP listener on loopback: (unix address, tcp address, rows)."""
    port = free_port()
    monkeypatch.setenv("LK_ATTACH_TCP", f"127.0.0.1:{port}")
    s = lk.System(f"ports_{uuid.uuid4().hex[:8]}")
    box = s.add(Board(path=str(tmp_path / "rows.jsonl")), "box")
    s.expose(box.target, box.utility_request, box.set_request, box.utility_response, box.set_response, box.counter,
             box.seen)
    deployment = lk.Deployment(s)
    deployment.place(s.box, hz=100)
    sheet = deployment.describe()
    deployment.start()
    try:
        yield sheet["attach"]["socket"], sheet["attach"]["tcp"], tmp_path / "rows.jsonl"
    finally:
        deployment.stop()


def run(capsys, *arguments: str) -> tuple[int, list[dict]]:
    code = cli.main(list(arguments))
    out = capsys.readouterr().out
    return code, [json.loads(line) for line in out.splitlines() if line.strip()]


def rows(path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines()]


ADDRESSES = ["unix", "tcp"]


def pick(board, which: str) -> str:
    return board[0] if which == "unix" else board[1]


# ---------------------------------------------------------------------------------------------------- pub


@pytest.mark.parametrize("which", ADDRESSES)
def test_pub_once_is_stepped_on_then_retracted(capsys, board, which):
    address, _, path = board[0], board[1], board[2]
    address = pick(board, which)
    started = time.time()
    code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [1.25]}")
    assert code == 0, out
    (reply,) = out
    assert reply["ok"] and reply["port"] == "target" and reply["sent"] == 1 and reply["at"] == address
    assert reply["value"]["position"] == [1.25] and reply["value"]["name"] == ["j1"]
    time.sleep(0.1)
    seen = [row["target"] for row in rows(path) if row["wall"] >= started]
    assert 1.25 in seen, "the one write was never stepped on"
    assert seen[-1] is None, "pub --once without --hold must leave the input retracted (A72's safe stop)"


def test_pub_takes_json_and_the_exposed_name_and_lk_at(capsys, board, monkeypatch):
    monkeypatch.setenv("LK_AT", board[0])
    code, out = run(capsys, "pub", "target", '{"name": ["j1"], "position": [2.0]}')
    assert code == 0 and out[0]["value"]["position"] == [2.0], out


def test_pub_rate_writes_n_times_at_the_rate(capsys, board):
    address, _, path = board
    started = time.monotonic()
    code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [3.0]}", "-r", "20", "--times", "6")
    took = time.monotonic() - started
    assert code == 0 and out[-1]["sent"] == 6, out
    assert 0.2 <= took <= 1.5, f"6 writes at 20 Hz took {took:.2f} s"
    assert 3.0 in [row["target"] for row in rows(path)]


def test_pub_rate_for_seconds(capsys, board):
    address, _, _ = board
    code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [4.0]}", "--rate", "50", "--for", "0.3")
    assert code == 0 and 8 <= out[-1]["sent"] <= 20, out


def test_pub_hold_keeps_the_value_after_leaving(capsys, board):
    address, _, path = board
    code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [5.0]}", "--hold", "0.6")
    assert code == 0, out
    left = time.time()
    time.sleep(1.0)
    held = [row["target"] for row in rows(path) if left + 0.1 <= row["wall"] <= left + 0.4]
    after = [row["target"] for row in rows(path) if row["wall"] >= left + 0.9]
    assert held and all(value == 5.0 for value in held), held
    assert after and all(value is None for value in after), after


def test_pub_with_echo_streams_back_on_one_connection(capsys, board):
    address, _, _ = board
    code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [6.5]}", "-r", "20", "--for", "0.4",
                    "--echo", "box.seen")
    assert code == 0, out
    echoed = [line for line in out if line.get("port") == "seen"]
    assert echoed and any(line["value"]["position"] == [6.5] for line in echoed), out
    assert out[-1]["sent"] >= 5


def test_pub_to_a_request_port_fills_a_fresh_request_id(capsys, board):
    """Added after the frozen commit (a bug found by the latency bench): fire-and-forget at a request type."""
    first = run(capsys, "pub", board[0], "box.utility_request", "{verb: double, args: [1]}")
    second = run(capsys, "pub", board[0], "box.utility_request", "{verb: double, args: [1]}")
    assert first[0] == second[0] == 0, (first, second)
    ids = [first[1][0]["value"]["request_id"], second[1][0]["value"]["request_id"]]
    assert all(ids) and ids[0] != ids[1], ids


# ---------------------------------------------------------------------------------------------------- echo


@pytest.mark.parametrize("which", ADDRESSES)
def test_echo_n_prints_one_object_per_value(capsys, board, which):
    code, out = run(capsys, "echo", pick(board, which), "box.counter", "-n", "5")
    assert code == 0 and len(out) == 5, out
    counts = [line["value"]["position"][0] for line in out]
    assert counts == sorted(counts) and len(set(counts)) == 5, counts
    assert all(line["port"] == "counter" for line in out)


def test_echo_field_picks_one_field(capsys, board):
    code, out = run(capsys, "echo", board[0], "box.counter", "--field", "position", "--once")
    assert code == 0 and len(out) == 1 and isinstance(out[0]["position"], list), out
    code, out = run(capsys, "echo", board[0], "box.counter", "--field", "header.stamp", "--once")
    assert code == 0 and isinstance(out[0]["header.stamp"], float), out


def test_echo_takes_no_lease(capsys, board):
    """A reader never blocks a writer: pub succeeds while an echo streams."""
    address = board[0]
    results = {}
    reader = threading.Thread(target=lambda: results.setdefault("echo", cli.main(["echo", address, "box.counter",
                                                                                   "-n", "20"])))
    reader.start()
    time.sleep(0.05)
    results["pub"] = cli.main(["pub", address, "box.target", "{name: [j1], position: [1.0]}"])
    reader.join(5)
    capsys.readouterr()
    assert results == {"echo": 0, "pub": 0}


def test_echo_of_nothing_times_out_with_3(capsys, board):
    code, out = run(capsys, "echo", board[0], "box.set_response", "--once", "--timeout", "0.3")
    assert code == 3 and not out[0]["ok"], out


# ---------------------------------------------------------------------------------------------------- call


@pytest.mark.parametrize("which", ADDRESSES)
def test_call_pairs_request_with_response_by_request_id(capsys, board, which):
    code, out = run(capsys, "call", pick(board, which), "box.utility_request", "{verb: double, args: [21]}")
    assert code == 0, out
    (reply,) = out
    assert reply["reply_port"] == "utility_response" and reply["matched"] == "request_id"
    assert reply["reply"]["status"] == "done" and reply["reply"]["text"] == "42"
    assert reply["reply"]["request_id"] == reply["request_id"]


def test_call_twice_gets_each_its_own_answer(capsys, board):
    first = run(capsys, "call", board[0], "box.utility_request", "{verb: double, args: [1]}")[1][0]
    second = run(capsys, "call", board[0], "box.utility_request", "{verb: double, args: [2]}")[1][0]
    assert (first["reply"]["text"], second["reply"]["text"]) == ("2", "4")


def test_call_refused_reply_is_exit_2(capsys, board):
    code, out = run(capsys, "call", board[0], "box.utility_request", "{verb: fail}")
    assert code == 2 and out[0]["reply"]["status"] == "refused", out


def test_call_without_an_id_takes_the_first_value_after_the_write(capsys, board):
    code, out = run(capsys, "call", board[0], "box.set_request", "{name: [j1], position: [1.5]}")
    assert code == 0, out
    assert out[0]["reply_port"] == "set_response" and out[0]["matched"] == "first_after_write"
    assert out[0]["reply"]["position"] == [3.0]


def test_call_with_explicit_reply_port(capsys, board):
    code, out = run(capsys, "call", board[0], "box.target", "{name: [j1], position: [7.0]}", "--reply", "box.seen")
    assert code == 0 and out[0]["reply"]["position"] == [7.0], out


def test_call_timeout_is_exit_3(capsys, board):
    started = time.monotonic()
    code, out = run(capsys, "call", board[0], "box.target", "{name: [j1], position: [1]}", "--reply",
                    "box.set_response", "--timeout", "0.3")
    assert code == 3 and "no answer" in out[0]["refused"], out
    assert time.monotonic() - started < 2.0


def test_call_without_a_pair_names_the_fix(capsys, board):
    code, out = run(capsys, "call", board[0], "box.target", "{name: [j1], position: [1]}")
    assert code == 2 and "--reply" in out[0]["refused"], out


# ---------------------------------------------------------------------------------------------------- refusals


def test_refusals_are_exit_2_and_name_what_is_there(capsys, board):
    code, out = run(capsys, "pub", board[0], "box.nope", "{position: [1]}")
    assert code == 2 and "target" in out[0]["refused"], out
    code, out = run(capsys, "pub", board[0], "box.counter", "{name: [n], position: [1]}")
    assert code == 2 and "output" in out[0]["refused"], out
    code, out = run(capsys, "pub", board[0], "box.target", "{name: [j1], position: [1], bogus: 2}")
    assert code == 2 and "bogus" in out[0]["refused"], out
    code, out = run(capsys, "pub", board[0], "box.target", "{name: [j1], position: [1]")
    assert code == 2, out


def test_no_gateway_is_exit_3(capsys, tmp_path):
    code, out = run(capsys, "pub", f"unix:{tmp_path}/none.sock", "box.target", "{position: [1]}")
    assert code == 3 and "no gateway" in out[0]["refused"], out
    code, out = run(capsys, "echo", f"tcp:127.0.0.1:{free_port()}", "box.counter", "--once")
    assert code == 3, out


def test_lease_contention_is_exit_4_naming_the_holder(capsys, board):
    address = board[0]
    holder = socket.socket(socket.AF_UNIX)
    holder.connect(lk_attach.socket_path(address))
    _, sheet, _ = lk_attach.request(address)
    names = list(sheet["exposed"])
    holder.sendall(lk_attach.frame(lk_attach.HELLO, json.dumps({"client": "rival", "lease_s": 0.25}).encode()))
    value = JointState(name=("j1",), position=[9.0], header=Header(stamp=time.time()))
    holder.sendall(lk_attach.frame(lk_attach.WRITE, struct.pack("<H", names.index("target")) + codec.lkf(value)))
    stop = threading.Event()

    def beat():
        while not stop.wait(0.05):
            holder.sendall(lk_attach.frame(lk_attach.LEASE))

    beating = threading.Thread(target=beat, daemon=True)
    beating.start()
    try:
        time.sleep(0.1)
        code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [1]}")
        assert code == 4 and out[0]["holder"] == "rival", out
        code, out = run(capsys, "pub", board[1], "box.target", "{name: [j1], position: [1]}")
        assert code == 4 and out[0]["holder"] == "rival", out
    finally:
        stop.set()
        beating.join(1)
        holder.close()
    time.sleep(0.4)  # the rival's lease lapses
    code, out = run(capsys, "pub", address, "box.target", "{name: [j1], position: [1]}")
    assert code == 0, out


# ---------------------------------------------------------------------------------------------------- tcp


def test_tcp_and_unix_answer_the_same(capsys, board):
    unix, tcp, _ = board
    assert tcp.startswith("tcp:127.0.0.1:")
    answers = {}
    for address in (unix, tcp):
        call = run(capsys, "call", address, "box.utility_request", "{verb: double, args: [5]}")
        echo = run(capsys, "echo", address, "box.counter", "--field", "name", "--once")
        answers[address] = (call[0], call[1][0]["reply"]["text"], echo[0], echo[1][0]["name"])
    assert answers[unix] == answers[tcp] == (0, "10", 0, ["n"])


def test_ls_and_attach_proxy_reach_tcp(capsys, board):
    assert cli.main(["ls", board[1]]) == 0
    assert "utility_request" in capsys.readouterr().out
    proxy = lk.attach(board[1])
    assert "counter" in type(proxy)._lk_outs


@pytest.mark.parametrize("bind, allow, fault", [
    ("0.0.0.0:7000", "", "wildcard"),
    ("[::]:7000", "", "wildcard"),
    ("8.8.8.8:7000", "8.8.8.0/24", "public"),
    ("192.168.1.10:7000", "", "allowlist"),
    ("127.0.0.1", "", "port"),
])
def test_a_tcp_bind_that_is_not_explicit_and_private_is_refused(bind, allow, fault):
    with pytest.raises(ValueError, match=fault):
        lk_attach.tcp_listen(bind, allow)


def test_tcp_listen_defaults():
    assert lk_attach.tcp_listen("", "") is None
    assert lk_attach.tcp_listen("127.0.0.1:7001", "") == {"tcp": "tcp:127.0.0.1:7001"}
    assert lk_attach.tcp_listen("localhost:7001", "") == {"tcp": "tcp:127.0.0.1:7001"}
    assert lk_attach.tcp_listen("192.168.1.10:7001", "192.168.1.0/24") == {
        "tcp": "tcp:192.168.1.10:7001", "tcp_allow": ["192.168.1.0/24"]}


def test_a_peer_outside_the_allowlist_is_closed():
    assert lk_attach.allowed("127.0.0.1", ["192.168.1.0/24"])  # loopback always
    assert lk_attach.allowed("192.168.1.44", ["192.168.1.0/24"])
    assert not lk_attach.allowed("10.0.0.5", ["192.168.1.0/24"])


def test_address_parsing():
    assert lk_attach.parse_address("unix:/tmp/a.sock") == ("unix", "/tmp/a.sock")
    assert lk_attach.parse_address("tcp:127.0.0.1:7000") == ("tcp", ("127.0.0.1", 7000))
    assert lk_attach.parse_address("tcp:[::1]:7000") == ("tcp", ("::1", 7000))
    for bad in ("/tmp/a.sock", "tcp:host", "tcp:127.0.0.1:x", "udp:1.2.3.4:5"):
        with pytest.raises(ValueError):
            lk_attach.parse_address(bad)


# ---------------------------------------------------------------------------------------------------- the data line


def test_flow_yaml_and_json_parse_the_same():
    from like_keras import ports

    parsed = ports.data("{name: [j1, 'j 2'], position: [1, -2.5e-1, nan], ok: true, none: null}")
    assert math.isnan(parsed["position"].pop())
    assert parsed == {"name": ["j1", "j 2"], "position": [1, -0.25], "ok": True, "none": None}
    parsed = ports.data("position: [1, 2]")
    assert parsed == {"position": [1, 2]}
    assert ports.data('{"a": {"b": [1]}}') == {"a": {"b": [1]}}
    with pytest.raises(ValueError):
        ports.data("{a: [1}")
