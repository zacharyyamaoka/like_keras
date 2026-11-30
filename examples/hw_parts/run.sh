#!/usr/bin/env bash
# Run a module of this example under bam_rack_twin's venv (the MuJoCo twin of record, sim2real, mujoco 3.11) with the
# stock repos it wraps on the path: robot_models (the part contracts and adapters) and bam_ws intel_rgbd (the D435 twin).
# like_keras's own venv keeps its one dependency. Never opens a device (BAM_LANE_NO_DEVICES=1) or a window (no DISPLAY; MuJoCo renders through EGL, offscreen).
#   bash /home/bam/like_keras/examples/hw_parts/run.sh test
#   bash /home/bam/like_keras/examples/hw_parts/run.sh serve_core --backend mujoco --name station_core
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
RACK=${BAM_RACK_TWIN:-/home/bam/bam_ws/src/dev/bam_rack_twin}
SENSORS=${BAM_SENSORS:-/home/bam/bam_ws/src/core/mdp/agent/sensors}
PY="$RACK/.venv/bin/python"
export BAM_LANE_NO_DEVICES=1 MUJOCO_GL=${MUJOCO_GL:-egl}
export PYTHONPATH=$REPO:$REPO/src:/home/bam/robot_models/src:$SENSORS/intel_rgbd/src:$SENSORS/generic_rgbd_camera/src${PYTHONPATH:+:$PYTHONPATH}
cd "$REPO"
what=${1:-test}; shift || true
case "$what" in
  test) exec env -u VIRTUAL_ENV -u DISPLAY -u WAYLAND_DISPLAY "$PY" -m pytest -q -p no:cacheprovider "$HERE/test_hw_parts.py" "$@" ;;
  *) exec env -u VIRTUAL_ENV -u DISPLAY -u WAYLAND_DISPLAY "$PY" -m "examples.hw_parts.$what" "$@" ;;
esac
