"""CONTRACT §15 A87: a running deployment says where its data recorder streams, and `lk run / start --record` gives it one.

    env -u VIRTUAL_ENV uv run --frozen --extra rerun --extra foxglove --extra test --directory /home/bam/like_keras pytest -q tests/test_recorder_advertise.py

A passive reader (RobotDx, `lk ls`, a script) finds a deployment's live viewers in its datasheet, read over the attach
socket: `sheet["recorder"]["backends"]`, one entry per backend (`kind` rerun: `web`, `grpc`, `tabs`; foxglove: `ws`,
`app`, `layouts` {component: file}, `lazy`; mcap: `path`). The section exists only while the recorder runs and is not in
the datasheet's `hash` (a free port is chosen at start: the same deployment must hash the same either way).

`lk run TARGET --record rerun,foxglove` (and `lk start`, which runs it) puts a DataRecorder in the deployment's recorder
slot, each backend on a free loopback port; the views come from `--rerun-views` / `--foxglove-layouts` (module:callable)
or, when not given, from `$XDG_CONFIG_HOME/like_keras/record.toml` (config, not code: like_keras still imports no view
package). WHY (Zach, 2026-12-11): every like_keras component has a standard view, streamed by starting a DataRecorder on
its deployment, and RobotDx's "Open in Rerun / Open in Foxglove" lands on that component's view.
"""

from __future__ import annotations

import importlib
import json
import socket
import subprocess
import sys
import urllib.request

import pytest

from like_keras import lifecycle
from tests.test_lifecycle import SUPPORT, Running, env, lk  # noqa: F401  (env is a fixture)

attach = importlib.import_module("like_keras.attach")  # the module (lk.attach is the function); also starts the socket


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def views_module():
    sys.path.insert(0, str(SUPPORT))
    try:
        return importlib.import_module("lifecycle_views")
    finally:
        sys.path.remove(str(SUPPORT))


def fake_deployment():
    sys.path.insert(0, str(SUPPORT))
    try:
        return importlib.import_module("lifecycle_fake").deployment()
    finally:
        sys.path.remove(str(SUPPORT))


def served_sheet(address: str) -> dict:
    _, sheet, connection = attach.request(address)
    connection.close()
    return sheet


def by_kind(sheet: dict) -> dict:
    return {backend["kind"]: backend for backend in sheet["recorder"]["backends"]}


def answers_tcp(url: str) -> bool:
    host, _, port = url.split("//", 1)[1].split("/", 1)[0].rpartition(":")
    with socket.socket() as probe:
        probe.settimeout(2.0)
        return probe.connect_ex((host, int(port))) == 0


def test_a_running_recorder_is_in_the_datasheet_and_over_attach_but_not_in_its_hash(tmp_path):
    from like_keras.data_recorder import DataRecorder, Foxglove, Mcap, Rerun

    views = views_module()
    rerun = Rerun(web_port=free_port(), grpc_port=free_port(), views=views.views, application_id="lk_test_a87",
                  recording_id="a87")
    foxglove = Foxglove(layouts=views.layouts, layouts_dir=tmp_path / "layouts")
    deployment = fake_deployment()
    deployment.recorder = DataRecorder(rerun, foxglove, Mcap(tmp_path / "run.mcap"))
    before = deployment.describe()
    assert "recorder" not in before, "a recorder that is not running streams nowhere"
    deployment.start()
    try:
        sheet = deployment.describe()
        assert sheet["hash"] == before["hash"]
        found = by_kind(sheet)
        assert found["rerun"]["web"] == rerun.url and found["rerun"]["web"].startswith("http://127.0.0.1:")
        assert found["rerun"]["grpc"].startswith("rerun+http://127.0.0.1:") and found["rerun"]["grpc"] in rerun.url
        assert found["rerun"]["tabs"] == ["box (Echo)"]
        assert found["foxglove"]["ws"] == foxglove.url and found["foxglove"]["app"] == foxglove.app_url
        assert found["foxglove"]["layouts"] == {"box": str(tmp_path / "layouts" / "box.json")}
        assert found["foxglove"]["lazy"] is True
        assert found["mcap"] == {"kind": "mcap", "path": str(tmp_path / "run.mcap")}
        served = served_sheet(sheet["attach"]["socket"])
        assert served["recorder"] == sheet["recorder"] and served["hash"] == before["hash"]
    finally:
        deployment.stop()
    assert "recorder" not in deployment.describe()


def test_without_a_recorder_the_sheet_has_no_recorder_section():
    deployment = fake_deployment()
    deployment.start()
    try:
        assert "recorder" not in deployment.describe()
        assert "recorder" not in served_sheet(deployment.describe()["attach"]["socket"])
    finally:
        deployment.stop()


def test_lk_run_record_gives_the_deployment_a_recorder_its_sheet_advertises(env, tmp_path):
    env = {**env, "XDG_CONFIG_HOME": str(tmp_path / "config"), "XDG_STATE_HOME": str(tmp_path / "state")}
    running = Running(env, "fake:rec", "--record", "rerun,foxglove", "--rerun-views", "lifecycle_views:views",
                      "--foxglove-layouts", "lifecycle_views:layouts")
    try:
        row = running.ready()
        found = by_kind(served_sheet(row["address"]))
        assert set(found) == {"rerun", "foxglove"}
        with urllib.request.urlopen(found["rerun"]["web"].split("?", 1)[0], timeout=5) as page:
            assert page.status == 200, "the Rerun web viewer is served"
        assert found["rerun"]["tabs"] == ["box (Echo)"]
        assert answers_tcp(found["foxglove"]["ws"]), "the Foxglove WebSocket is listening"
        layout = found["foxglove"]["layouts"]["box"]
        assert layout.startswith(str(tmp_path / "state" / "like_keras" / "layouts")) and json.loads(open(layout).read())
        done = subprocess.run([sys.executable, "-m", "like_keras.cli", "ls", row["address"]], env=env, capture_output=True,
                              text=True, timeout=30)
        assert done.returncode == 0 and f"recorder  rerun {found['rerun']['web']}" in done.stdout, done.stdout
        assert f"foxglove {found['foxglove']['ws']}" in done.stdout, done.stdout
    finally:
        running.stop()  # WHY no exit code: `lk run` ends by the signal, as every lifecycle test's


def test_the_views_come_from_the_record_config_when_not_given(env, tmp_path):
    views = tmp_path / "views"
    views.mkdir()
    (views / "my_views.py").write_text((SUPPORT / "lifecycle_views.py").read_text())  # importable ONLY via the config
    config = tmp_path / "config" / "like_keras"
    config.mkdir(parents=True)
    (config / "record.toml").write_text(f'foxglove_layouts = "my_views:layouts"\npythonpath = ["{views}"]\n'
                                        f'layouts_dir = "{tmp_path / "mine"}"\n')
    env = {**env, "XDG_CONFIG_HOME": str(tmp_path / "config")}
    running = Running(env, "fake:rec-config", "--record", "foxglove")
    try:
        row = running.ready()
        found = by_kind(served_sheet(row["address"]))
        assert found["foxglove"]["layouts"] == {"box": str(tmp_path / "mine" / "box.json")}
    finally:
        running.stop()  # WHY no exit code: `lk run` ends by the signal, as every lifecycle test's


@pytest.mark.parametrize(("args", "why"), [
    (["--record", "bogus"], "rerun, foxglove"),
    (["--record", "foxglove", "--foxglove-layouts", "no_such_module:layouts"], "no_such_module:layouts"),
])
def test_record_refuses_what_it_cannot_do_naming_why(env, args, why):
    code, row, done = lk(env, "run", "fake:bad", *args)
    assert code == lifecycle.REFUSED and row["state"] == "refused" and why in row["why"], done.stdout + done.stderr


def test_lk_start_runs_the_unit_with_the_same_record_options(env, monkeypatch):
    calls = []

    def fake_run(argv, **_):
        calls.append(list(argv))
        return subprocess.CompletedProcess(argv, 1, "", "no systemd here")

    monkeypatch.setattr(lifecycle.subprocess, "run", fake_run)
    code, reply = lifecycle.start("fake:dev9", record="rerun,foxglove", rerun_views="m:v", foxglove_layouts="m:l")
    started = next(argv for argv in calls if argv[0] == "systemd-run")
    tail = started[started.index("--") + 1:]
    assert tail[-6:] == ["--record", "rerun,foxglove", "--rerun-views", "m:v", "--foxglove-layouts", "m:l"], tail
    assert code == lifecycle.REFUSED  # the fake systemd-run failed: refused, naming it
