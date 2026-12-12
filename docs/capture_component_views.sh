#!/usr/bin/env bash
# capture_component_views.sh <out dir> [robot_component_viz src]
#
# End-to-end proof of CONTRACT §15 A83-A86 on the pendulum twin: live_graph --live both with robot_component_viz's
# callables (Rerun(views=...), Foxglove(layouts=...), client publish on), then
#  - Rerun: the web viewer in Chrome on a private Xvfb (WHY not --headless: Rerun's web viewer hangs there; WHY
#    SwiftShader: Xvfb has no GPU), a screenshot per component tab and per inner tab of the first one (xdotool clicks);
#  - Foxglove: a raw foxglove.sdk.v1 client (websocket-client) lists the channels: each log port is foxglove.Log;
#    the server announces clientPublish (the pendulum exposes no In, so nothing is writable there: tests/ prove the write).
# Everything started here is stopped by its pid at the end. Writes <out dir>/*.png and <out dir>/foxglove.json.
set -u
OUT=$1; RCV=${2:-/home/bam/robot_component_viz/src}
HERE=$(cd "$(dirname "$0")/.." && pwd)
DISPLAY_NO=${DISPLAY_NO:-:137}; WEB=${WEB:-19196}; GRPC=${GRPC:-19986}; FOX=${FOX:-18865}; WAIT=${WAIT:-35}
SCRATCH=$(mktemp -d /tmp/lkcv.XXXX)
mkdir -p "$OUT"
export XDG_RUNTIME_DIR=$SCRATCH  # WHY: a private attach socket dir (a short path: AF_UNIX caps it at 108 bytes)
PYTHONPATH=$RCV bash "$HERE/examples/pendulum/live_graph.sh" --live both --web-port "$WEB" --grpc-port "$GRPC" \
  --foxglove-port "$FOX" --every-s 3 --client-publish --layouts-dir "$OUT/foxglove-layouts" \
  --rerun-views robot_component_viz.rerun:recorder_views \
  --foxglove-layouts robot_component_viz.foxglove:recorder_layouts >"$SCRATCH/run.log" 2>&1 & LPID=$!
until grep -q '"ready"' "$SCRATCH/run.log" 2>/dev/null; do sleep 0.5; kill -0 $LPID 2>/dev/null || { cat "$SCRATCH/run.log"; exit 1; }; done
grep '"ready"' "$SCRATCH/run.log"
Xvfb "$DISPLAY_NO" -screen 0 1600x1000x24 -nolisten tcp >"$SCRATCH/xvfb.log" 2>&1 & XPID=$!
sleep 1
DISPLAY=$DISPLAY_NO google-chrome --user-data-dir="$SCRATCH/chrome" --no-first-run --no-default-browser-check \
  --disable-extensions --window-position=0,0 --window-size=1600,1000 --use-angle=swiftshader \
  --enable-unsafe-swiftshader --ignore-gpu-blocklist \
  --app="http://127.0.0.1:$WEB/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A$GRPC%2Fproxy" >"$SCRATCH/chrome.log" 2>&1 & CPID=$!
"$HERE/.venv/bin/python" - "$FOX" "$OUT/foxglove.json" <<'PY' &
import json, sys, time, websocket
port, out = sys.argv[1], sys.argv[2]
client = websocket.create_connection(f"ws://127.0.0.1:{port}", subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"], timeout=1)
hello, channels, deadline = {}, {}, time.time() + 15
while time.time() < deadline and not (hello and any(t.endswith(".log") for t in channels)):
    try:
        frame = client.recv()
    except websocket.WebSocketTimeoutException:
        continue
    if isinstance(frame, str):
        message = json.loads(frame)
        hello.update(message) if message.get("op") == "serverInfo" else None
        if message.get("op") == "advertise":
            channels.update({c["topic"]: c["schemaName"] for c in message["channels"]})
print(json.dumps({"capabilities": hello.get("capabilities"), "channels": channels}, indent=1), file=open(out, "w"))
client.close()
PY
FPID=$!
sleep "$WAIT"
wait $FPID
shot() { ffmpeg -loglevel error -y -f x11grab -video_size 1600x1000 -i "$DISPLAY_NO" -frames:v 1 "$OUT/$1.png"; echo "wrote $OUT/$1.png"; }
shot rerun-first
for xy in ${CLICKS:-}; do  # "name@x,y" pairs: click, wait, shoot
  name=${xy%@*}; pos=${xy#*@}
  DISPLAY=$DISPLAY_NO xdotool mousemove ${pos%,*} ${pos#*,} click 1; sleep "${CLICK_WAIT:-6}"; shot "rerun-$name"
done
kill $CPID $XPID 2>/dev/null; kill -INT $LPID 2>/dev/null; sleep 4; kill -9 $CPID $XPID $LPID 2>/dev/null
echo "stopped chrome $CPID, Xvfb $XPID, pendulum $LPID"
