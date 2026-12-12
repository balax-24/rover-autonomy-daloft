#!/usr/bin/env bash
# Pre-flight hardware verification for Raspberry Pi 5 (props OFF)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
VENV_PY="${VENV_PY:-$HOME/daloft-pi5-venv/bin/python}"
[[ -x "$VENV_PY" ]] || VENV_PY="$(command -v python3)"

MODE="${1:-observe}"   # observe | gnss | gps_denied
STACK="${2:-px4}"      # px4 | ardupilot
CAM="${3:-siyi}"       # siyi | imx219

case "${CAM}:${MODE}" in
  siyi:observe)      CFG="$SCRIPT_DIR/config.bench_observe.json" ;;
  siyi:gnss)         CFG="$SCRIPT_DIR/config.mission_gnss.json" ;;
  siyi:gps_denied)   CFG="$SCRIPT_DIR/config.mission_gps_denied.json" ;;
  imx219:observe)    CFG="$SCRIPT_DIR/config.imx219_observe.json" ;;
  imx219:gnss)       CFG="$SCRIPT_DIR/config.imx219_gnss.json" ;;
  imx219:gps_denied) CFG="$SCRIPT_DIR/config.imx219_gps_denied.json" ;;
  *) echo "Usage: $0 [observe|gnss|gps_denied] [px4|ardupilot] [siyi|imx219]"; exit 2 ;;
esac

echo "=== [Daloft Pi 5 Preflight] Mode=$MODE Stack=$STACK Camera=$CAM Config=$CFG ==="
echo "--- System / Power / Thermal ---"
uname -a
free -h | sed -n '1,2p'
if command -v vcgencmd >/dev/null 2>&1; then
  vcgencmd measure_temp
  vcgencmd get_throttled
fi

echo "--- Serial Ports ---"
ls -la /dev/ttyAMA* /dev/serial* /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "No serial ports detected"

if [[ "$CAM" == "imx219" ]]; then
  echo "--- Waveshare IMX219-83 Dual CSI Camera Check ---"
  if command -v rpicam-hello >/dev/null 2>&1; then
    rpicam-hello --list-cameras 2>&1 || true
  elif command -v libcamera-hello >/dev/null 2>&1; then
    libcamera-hello --list-cameras 2>&1 || true
  else
    echo "[INFO] rpicam-hello / libcamera-hello not installed on this host."
  fi
  "$VENV_PY" -c "import picamera2; print('[OK] picamera2 importable')" 2>/dev/null \
    || echo "[WARN] picamera2 not importable in $VENV_PY (run setup_pi5.sh on Raspberry Pi OS)"
else
  echo "--- SIYI A8 Mini Ping (192.168.144.25) ---"
  ping -c 1 -W 1 192.168.144.25 >/dev/null 2>&1 && echo "[OK] SIYI A8 Mini reachable" || echo "[WARN] SIYI 192.168.144.25 unreachable (check eth0 static IP 192.168.144.12/24)"
fi

echo "--- Companion Config Audit ---"
"$VENV_PY" "$REPO_ROOT/companion/bench_check.py" --config "$CFG" --stack "$STACK" --config-only

echo ""
echo "Next live hardware checks (PROPS OFF):"
echo "  $VENV_PY $REPO_ROOT/companion/bench_check.py --config $CFG --stack $STACK --probe-mavlink"
echo "  $VENV_PY $REPO_ROOT/companion/bench_check.py --config $CFG --stack $STACK --probe-gimbal --camera-sign-check"
