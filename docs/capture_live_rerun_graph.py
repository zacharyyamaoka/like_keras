"""Evidence for the live Rerun graph: run examples/pendulum/live_graph.sh (the TWIN, no hardware), open its Rerun web
viewer in a headless Chromium, screenshot it while messages flow and record the screen; then stop both.

    uv run --no-project --with playwright python /home/bam/like_keras/docs/capture_live_rerun_graph.py --out /home/bam/like_keras/reports/media/live-rerun-graph

Writes <out>/{run.json, shot-*.png, viewer.webm, hero.mp4, hero.gif, live.mcap, live.rrd}. Every command runs behind the
device-free wrapper when it exists (no CAN bus, camera or serial port can open). The viewer is attached read-only.
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
NO_DEVICE = pathlib.Path("/home/bam/arm_motion_bench/scripts/no_device_run.py")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", required=True)
    parser.add_argument("--web-port", type=int, default=9196)
    parser.add_argument("--grpc-port", type=int, default=9986)
    parser.add_argument("--seconds", type=float, default=26.0)
    arguments = parser.parse_args(argv)
    out = pathlib.Path(arguments.out)
    out.mkdir(parents=True, exist_ok=True)
    command = ["bash", str(REPO / "examples/pendulum/live_graph.sh"), "--web-port", str(arguments.web_port),
               "--grpc-port", str(arguments.grpc_port), "--every-s", "4", "--save", str(out / "live.rrd"),
               "--mcap", str(out / "live.mcap")]
    if NO_DEVICE.exists():
        command = ["/usr/bin/python3", "-I", str(NO_DEVICE), "--", *command]
    system = subprocess.Popen(command, stdout=subprocess.PIPE, text=True, start_new_session=True)
    try:
        return _capture(arguments, out, command, system)
    finally:
        os.killpg(system.pid, signal.SIGTERM)  # its own process group, started above: ours alone
        system.wait(timeout=20)


def _capture(arguments, out: pathlib.Path, command: list[str], system: subprocess.Popen) -> int:
    ready = json.loads(system.stdout.readline())
    run = {"command": command, "pid": system.pid, "ready": ready, "shots": []}
    # the same recorder, attached: examples/pendulum/viewer.py on the live system's socket (read-only, no lease)
    viewer_command = [str(REPO / "examples/pendulum/.venv/bin/python"), "-m",
                      "examples.pendulum.viewer", "--address", ready["attach"]["socket"], "--web-port",
                      str(arguments.web_port + 1), "--grpc-port", str(arguments.grpc_port + 1)]
    if not pathlib.Path(viewer_command[0]).exists():
        viewer_command[0] = "/home/bam/like_keras/examples/pendulum/.venv/bin/python"
    if NO_DEVICE.exists():
        viewer_command = ["/usr/bin/python3", "-I", str(NO_DEVICE), "--", *viewer_command]
    viewer = subprocess.Popen(viewer_command, stdout=subprocess.PIPE, text=True, start_new_session=True,
                              env={**os.environ, "PYTHONPATH": f"{REPO}:{REPO / 'src'}"})
    run["viewer"] = {"command": viewer_command, "pid": viewer.pid}
    from playwright.sync_api import sync_playwright

    try:
        run["viewer"]["ready"] = json.loads(viewer.stdout.readline())
        with sync_playwright() as playwright:
            # WHY these flags: the web viewer draws with WebGL; a headless shell has no GPU, so SwiftShader renders
            shells = sorted(pathlib.Path.home().glob(".cache/ms-playwright/chromium_headless_shell-*/*/chrome-headless-shell"))
            # WHY the newest cached shell: the playwright uv fetches may expect a build this machine has not downloaded
            browser = playwright.chromium.launch(headless=True, executable_path=str(shells[-1]) if shells else None, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                                                                      "--ignore-gpu-blocklist"])
            context = browser.new_context(viewport={"width": 1600, "height": 900}, record_video_dir=str(out / "video"),
                                          record_video_size={"width": 1600, "height": 900})
            page = context.new_page()
            started = time.monotonic()
            page.goto(ready["web"])
            for at in (8.0, 13.0, 18.0, arguments.seconds - 1.0):
                time.sleep(max(0.0, at - (time.monotonic() - started)))
                name = f"shot-{int(at):02d}s.png"
                page.screenshot(path=str(out / name))
                run["shots"].append({"file": name, "t_s": round(time.monotonic() - started, 1)})
            time.sleep(max(0.0, arguments.seconds - (time.monotonic() - started)))
            video = page.video.path()
            context.close()
            browser.close()
            # WHY a browser of its own: a second tab beside the recorded one stayed empty (two software-rendered
            # viewers in one headless browser, 2026-12-04); alone it draws within seconds
            browser = playwright.chromium.launch(headless=True, executable_path=str(shells[-1]) if shells else None,
                                                 args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                                                       "--ignore-gpu-blocklist"])
            attached = browser.new_context(viewport={"width": 1600, "height": 900}).new_page()
            attached.goto(run["viewer"]["ready"]["web"])
            time.sleep(12.0)
            attached.screenshot(path=str(out / "attached.png"))
            run["shots"].append({"file": "attached.png", "what": "examples/pendulum/viewer.py, attached"})
            browser.close()
        webm = out / "viewer.webm"
        os.replace(video, webm)
        (out / "video").rmdir()
        run["video"] = webm.name
    finally:
        os.killpg(viewer.pid, signal.SIGTERM)  # its own process group, started above: ours alone
        run["viewer"]["exit"] = viewer.wait(timeout=20)
    # the hero: 16 s from the middle of the run (the viewer has loaded and a plan or two has fired), muted
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", "8", "-t", "16", "-i", str(out / "viewer.webm"),
                    "-an", "-vf", "scale=1280:-2", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "30",
                    "-movflags", "+faststart", str(out / "hero.mp4")], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(out / "hero.mp4"), "-vf",
                    "fps=6,scale=800:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse",
                    str(out / "hero.gif")], check=True)
    (out / "run.json").write_text(json.dumps(run, indent=1))
    print(json.dumps(run))
    return 0


if __name__ == "__main__":
    sys.exit(main())
