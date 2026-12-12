#!/usr/bin/env bash
# Launch Daloft Companion on Raspberry Pi 3B / 3B+ (1 GB RAM) without modifying companion/ code
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
VENV_PY="${VENV_PY:-$HOME/daloft-pi3-venv/bin/python}"
[[ -x "$VENV_PY" ]] || VENV_PY="$(command -v python3)"

MODE="${1:-observe}"   # observe | gnss | gps_denied
STACK="${2:-px4}"      # px4 | ardupilot
PORT="${3:-8080}"
CAM="${4:-siyi}"       # siyi | imx219

case "${CAM}:${MODE}" in
  siyi:observe)      CFG="$SCRIPT_DIR/config.bench_observe.json";        CTRL="observe" ;;
  siyi:gnss)         CFG="$SCRIPT_DIR/config.mission_gnss.json";         CTRL="flight" ;;
  siyi:gps_denied)   CFG="$SCRIPT_DIR/config.mission_gps_denied.json";   CTRL="flight" ;;
  imx219:observe)    CFG="$SCRIPT_DIR/config.imx219_observe.json";       CTRL="observe" ;;
  imx219:gnss)       CFG="$SCRIPT_DIR/config.imx219_gnss.json";          CTRL="flight" ;;
  imx219:gps_denied) CFG="$SCRIPT_DIR/config.imx219_gps_denied.json";    CTRL="flight" ;;
  *)
    echo "Usage: $0 [observe|gnss|gps_denied] [px4|ardupilot] [port] [siyi|imx219]"
    exit 2
    ;;
esac

# Keep thread counts conservative on Pi 3 (4x Cortex-A53, 1 GB RAM) so MAVLink 20 Hz never starves
export MAVLINK20=1
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
export OPENCV_NUM_THREADS=2
export MALLOC_ARENA_MAX=2
export OPENCV_FFMPEG_CAPTURE_OPTIONS="rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0"

echo "[Daloft Pi 3] Launching stack=$STACK mode=$MODE control=$CTRL config=$CFG on :$PORT"
exec "$VENV_PY" -u "$REPO_ROOT/companion/server.py" \
  --stack "$STACK" \
  --source live \
  --control-mode "$CTRL" \
  --config "$CFG" \
  --bind 0.0.0.0 \
  --port "$PORT"
