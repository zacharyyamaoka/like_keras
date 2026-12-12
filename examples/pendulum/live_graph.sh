#!/usr/bin/env bash
# The live component graph on the pendulum TWIN (no hardware): boxes and ports in Rerun's web viewer, lighting up as
# messages fire. Prints {"ready": true, "web": "http://127.0.0.1:9096/?url=..."}; open that address. Ctrl-C stops it.
#
#   bash /home/bam/like_keras/examples/pendulum/live_graph.sh [--web-port 9096] [--every-s 6] [--mcap run.mcap] [--live rerun|foxglove|both] [--foxglove-port 8765]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
export PYTHONPATH=$REPO:$REPO/src${PYTHONPATH:+:$PYTHONPATH}  # WHY kept: a views package (--rerun-views) may be on it
# WHY the example's venv: rerun-sdk and foxglove-sdk are this example's dependency, never like_keras's (CONTRACT §2.1)
PYTHON=$HERE/.venv/bin/python
[[ -x $PYTHON ]] || PYTHON=/home/bam/like_keras/examples/pendulum/.venv/bin/python
exec "$PYTHON" -m examples.pendulum.live_graph "$@"
