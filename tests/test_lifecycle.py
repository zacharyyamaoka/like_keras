"""CONTRACT §15 A79: the lifecycle verbs `lk run / start / stop / status` (ros2 run / node, for like_keras deployments).
v1 is deliberately simple: no hand-over, no auto-start, no queue. `start` refuses a running name ("attach to it, or
stop it first"); `stop` ends whoever holds the name, a script too; a stopped name can be run again.

Every verb's LAST stdout line is one JSON object (a list for `status` with no name) with exactly the keys in KEYS;
exit 0 done, 3 already running, 11 refused, 2 usage. Real processes, real sockets; one test uses the real
`systemd-run --user` and cleans its unit up.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/like_keras --extra test pytest -q tests/test_lifecycle.py
"""

from __future__ import annotations

import json
import os
import pathlib
import shutil
import signal
import subprocess
import sys
import threading
import time

import pytest

from like_keras import lifecycle, names

SUPPORT = pathlib.Path(__file__).resolve().parent / "lifecycle_support"
KEYS = {"device", "name", "state", "address", "pid", "unit", "started_by", "why"}


@pytest.fixture
def env(tmp_path, monkeypatch):
    runtime = tmp_path / "rt"
    runtime.mkdir()
    values = {**os.environ, "XDG_RUNTIME_DIR": str(runtime), "LK_TARGETS": "lifecycle_fake:resolve",
              "PYTHONPATH": os.pathsep.join(filter(None, [str(SUPPORT), os.environ.get("PYTHONPATH")]))}
    values.pop("FAKE_HELD_BY", None)
    for key in ("XDG_RUNTIME_DIR", "LK_TARGETS"):
        monkeypatch.setenv(key, values[key])
    monkeypatch.syspath_prepend(str(SUPPORT))
    return values


def lk(env, *args, timeout_s=60):
    done = subprocess.run([sys.executable, "-m", "like_keras.cli", *args], env=env, capture_output=True, text=True,
                          timeout=timeout_s)
    last = done.stdout.strip().splitlines()[-1] if done.stdout.strip() else "null"
    return done.returncode, json.loads(last), done


class Running:
    """`lk run TARGET` in the foreground, as a script would: its lines read on a thread."""

    def __init__(self, env, *args):
        self.process = subprocess.Popen([sys.executable, "-m", "like_keras.cli", "run", *args], env=env,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=lambda: [self.lines.append(line.rstrip()) for line in self.process.stdout],
                         daemon=True).start()

    def ready(self, timeout_s=30.0) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for line in self.lines:
                if line.startswith("{") and json.loads(line).get("state") == "running":
                    return json.loads(line)
            if self.process.poll() is not None:
                break
            time.sleep(0.05)
        raise AssertionError(f"lk run never served: {self.lines} (exit {self.process.poll()})")

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        return self.process.wait(timeout=30)


def test_status_of_a_name_nobody_runs(env):
    code, row, _ = lk(env, "status", "fake:dev0", "--json")
    assert code == 0 and set(row) == KEYS
    assert row["state"] == "not-running" and row["name"] == "fake:dev0" and row["pid"] is None


def test_status_without_a_name_lists_known_targets_and_live_names(env):
    script = Running(env, "fake:dev7")
    try:
        script.ready()
        code, rows, _ = lk(env, "status", "--json")
        assert code == 0 and isinstance(rows, list)
        by_name = {row["name"]: row for row in rows}
        assert by_name["fake:dev0"]["state"] == "not-running", "the resolver's known targets are listed"
        assert by_name["fake:dev7"]["state"] == "running" and by_name["fake:dev7"]["pid"] == script.process.pid
        assert all(set(row) == KEYS for row in rows)
    finally:
        script.stop()


def test_a_script_run_is_seen_start_refuses_it_stop_ends_it_and_the_name_runs_again(env):
    script = Running(env, "fake:dev0")
    try:
        served = script.ready()
        assert served["pid"] == script.process.pid and served["address"] == names.address("fake:dev0")
        code, row, _ = lk(env, "status", "fake:dev0", "--json")
        assert (code, row["state"], row["pid"]) == (0, "running", script.process.pid)
        assert row["started_by"] and "lk run" in row["started_by"] and row["unit"] is None
        code, row, done = lk(env, "start", "fake:dev0")
        assert code == 3 and row["state"] == "already-running", done.stdout + done.stderr
        assert row["address"] == names.address("fake:dev0") and row["pid"] == script.process.pid
        assert "attach to it, or stop it first" in row["why"]
        code, row, done = lk(env, "stop", "fake:dev0")
        assert (code, row["state"]) == (0, "stopped"), done.stdout + done.stderr
        assert script.process.wait(timeout=20) is not None, "stop ended the script that held the name"
        assert lk(env, "status", "fake:dev0", "--json")[1]["state"] == "not-running"
    finally:
        script.stop()
    again = Running(env, "fake:dev0")
    try:
        assert again.ready()["pid"] == again.process.pid
    finally:
        again.stop()


def test_a_second_run_is_refused_with_the_running_code(env):
    first = Running(env, "fake:dev0")
    try:
        first.ready()
        code, row, _ = lk(env, "run", "fake:dev0")
        assert code == 3 and row["state"] == "already-running" and row["pid"] == first.process.pid
        assert f"already running at {names.address('fake:dev0')} (pid {first.process.pid})" in row["why"]
    finally:
        first.stop()


def test_stop_when_nothing_runs_is_done(env):
    code, row, _ = lk(env, "stop", "fake:dev0")
    assert (code, row["state"]) == (0, "not-running")


def test_a_stray_process_on_the_device_is_held_by_other_and_never_signalled(env):
    stray = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
    held = {**env, "FAKE_HELD_BY": str(stray.pid)}
    try:
        code, row, _ = lk(held, "status", "fake:dev0", "--json")
        assert (code, row["state"], row["pid"]) == (0, "held-by-other", stray.pid)
        assert "not a like_keras deployment" in row["why"]
        assert lk(held, "start", "fake:dev0")[0] == 11
        code, row, _ = lk(held, "stop", "fake:dev0")
        assert (code, row["state"]) == (11, "held-by-other")
        assert stray.poll() is None, "stop never signals a process that is not a like_keras deployment of the name"
    finally:
        stray.kill()
        stray.wait()


def test_a_refused_target_says_why(env):
    code, row, _ = lk(env, "start", "fake:broken")
    assert (code, row["state"]) == (11, "refused") and "claimed by no driver" in row["why"]
    code, row, _ = lk(env, "start", "no_such_module_xyz:deployment")
    assert code == 11 and "no_such_module_xyz" in row["why"]


def test_a_plain_module_callable_target_runs_under_its_name(env):
    script = Running(env, "lifecycle_fake:deployment", "--name", "echo_dev")
    try:
        assert script.ready()["name"] == "echo_dev"
        assert names.holder("echo_dev")["pid"] == script.process.pid
    finally:
        script.stop()


def test_usage_errors_exit_2(env):
    assert subprocess.run([sys.executable, "-m", "like_keras.cli", "start"], env=env, capture_output=True,
                          timeout=60).returncode == 2


def test_the_unit_name_is_systemd_escape():
    if shutil.which("systemd-escape") is None:
        pytest.skip("no systemd-escape")
    for name in ("usb:8086:0b5b:130523071221", "usb:3564:fef4@1-2", "fake:dev0", "echo_dev"):
        stock = subprocess.run(["systemd-escape", name], capture_output=True, text=True, check=True).stdout.strip()
        assert lifecycle.unit_of(name) == f"lk-{stock}.service"


def _user_systemd() -> bool:
    if shutil.which("systemd-run") is None:
        return False
    done = subprocess.run(["systemctl", "--user", "is-system-running"], capture_output=True, text=True)
    return done.stdout.strip() in ("running", "degraded")


@pytest.mark.skipif(not _user_systemd(), reason="no systemd user manager")
def test_start_runs_a_real_transient_user_unit_and_stop_removes_it(tmp_path):
    """The real `systemd-run --user`: the deployment outlives the caller, `stop` is systemctl's, the unit is collected.
    Uses the real $XDG_RUNTIME_DIR (the user manager's bus lives there) and a name unique to this run."""
    name = f"fake:it{os.getpid()}"
    values = {**os.environ, "LK_TARGETS": "lifecycle_fake:resolve",
              "PYTHONPATH": os.pathsep.join(filter(None, [str(SUPPORT), os.environ.get("PYTHONPATH")]))}
    values.pop("FAKE_HELD_BY", None)
    unit = lifecycle.unit_of(name)
    try:
        code, row, done = lk(values, "start", name)
        assert code == 0 and row["state"] == "started", done.stdout + done.stderr
        assert row["unit"] == unit and row["address"].endswith(f"/{name}.sock")
        shown = subprocess.run(["systemctl", "--user", "show", unit, "-p", "ActiveState,MainPID"],
                               capture_output=True, text=True).stdout
        assert "ActiveState=active" in shown and f"MainPID={row['pid']}" in shown
        code, again, _ = lk(values, "start", name)
        assert (code, again["state"], again["pid"]) == (3, "already-running", row["pid"])
        code, status, _ = lk(values, "status", name, "--json")
        assert (status["state"], status["unit"]) == ("running", unit)
        code, stopped, _ = lk(values, "stop", name)
        assert (code, stopped["state"]) == (0, "stopped")
        shown = subprocess.run(["systemctl", "--user", "show", unit, "-p", "LoadState,ActiveState"],
                               capture_output=True, text=True).stdout
        assert "ActiveState=active" not in shown
    finally:
        subprocess.run(["systemctl", "--user", "stop", unit], capture_output=True)
        subprocess.run(["systemctl", "--user", "reset-failed", unit], capture_output=True)
        for suffix in (".lock", ".sock"):
            pathlib.Path(names.directory(), name + suffix).unlink(missing_ok=True)
