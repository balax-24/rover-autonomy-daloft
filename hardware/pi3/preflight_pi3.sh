#!/usr/bin/env bash
# Pre-flight hardware, power/thermal, UART, and live CPU FPS verification for Raspberry Pi 3
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
VENV_PY="${VENV_PY:-$HOME/daloft-pi3-venv/bin/python}"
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

echo "=== [Daloft Pi 3 Preflight] Mode=$MODE Stack=$STACK Camera=$CAM Config=$CFG ==="
echo "--- Board, RAM & Power/Thermal ---"
[[ -r /proc/device-tree/model ]] && tr -d '\0' < /proc/device-tree/model && echo ""
free -h | sed -n '1,3p'
if command -v vcgencmd >/dev/null 2>&1; then
  vcgencmd measure_temp
  THR="$(vcgencmd get_throttled)"
  echo "$THR"
  if [[ "$THR" != *"0x0"* ]]; then
    echo "[WARN] Non-zero throttle/undervoltage flags detected ($THR)! Check 5V 3A UBEC & cooling before flight."
  fi
fi

echo "--- Pi 3 UART Check (/dev/serial0 MUST map to ttyAMA0, NOT ttyS0) ---"
if [[ -e /dev/serial0 ]]; then
  TARGET="$(readlink -f /dev/serial0)"
  echo "/dev/serial0 -> $TARGET"
  if [[ "$TARGET" == *ttyS0* ]]; then
    echo "[WARN] /dev/serial0 points to unstable mini-UART (ttyS0)! Run setup_pi3.sh and reboot (dtoverlay=disable-bt)."
  fi
else
  echo "[INFO] /dev/serial0 not present on this host (or using USB /dev/ttyACM0)."
fi
ls -la /dev/ttyAMA* /dev/serial* /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true

if [[ "$CAM" == "imx219" ]]; then
  echo "--- Waveshare IMX219-83 CSI Camera Check ---"
  if command -v rpicam-hello >/dev/null 2>&1; then
    rpicam-hello --list-cameras 2>&1 || true
  elif command -v libcamera-hello >/dev/null 2>&1; then
    libcamera-hello --list-cameras 2>&1 || true
  else
    echo "[INFO] rpicam-hello / libcamera-hello not installed on this host."
  fi
  "$VENV_PY" -c "import picamera2; print('[OK] picamera2 importable')" 2>/dev/null \
    || echo "[WARN] picamera2 not importable in $VENV_PY (run setup_pi3.sh on Raspberry Pi OS)"
else
  echo "--- SIYI A8 Mini Ping (192.168.144.25) ---"
  ping -c 1 -W 1 192.168.144.25 >/dev/null 2>&1 && echo "[OK] SIYI A8 Mini reachable" || echo "[WARN] SIYI 192.168.144.25 unreachable (check eth0 static IP 192.168.144.12/24)"
fi

echo "--- Companion Config Audit ---"
"$VENV_PY" "$REPO_ROOT/companion/bench_check.py" --config "$CFG" --stack "$STACK" --config-only

echo "--- Local Vision FPS Benchmark (640x360 vs 1280x720) ---"
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OPENCV_NUM_THREADS=2 "$VENV_PY" - "$REPO_ROOT/companion" <<'PY'
import sys, time
sys.path.insert(0, sys.argv[1])
import cv2
import numpy as np
from pose_estimator import MarkerPoseEstimator

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
det_params = cv2.aruco.DetectorParameters()
det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
aruco_det = cv2.aruco.ArucoDetector(dictionary, det_params)
qr_det = cv2.QRCodeDetector()
est = MarkerPoseEstimator(tag_edge_m=0.50, qr_edge_m=0.60)
tag_raw = cv2.resize(cv2.aruco.generateImageMarker(dictionary, 0, 8), (120, 120), interpolation=cv2.INTER_NEAREST)

for (w, h) in ((640, 360), (1280, 720)):
    img = np.full((h, w, 3), 235, dtype=np.uint8)
    s = 96 if w == 640 else 160
    t_img = cv2.cvtColor(cv2.resize(tag_raw, (s, s), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    y0, x0 = (h - s) // 2, (w - s) // 2
    img[y0:y0+s, x0:x0+s] = t_img
    # Warmup
    est.detect_and_estimate(img, aruco_det, qr_det, 0, "DALOFT-ROVER-DECK", -45.0, allow_standalone_qr=True)
    n = 10
    t0 = time.monotonic()
    ok_cnt = 0
    for _ in range(n):
        r = est.detect_and_estimate(img, aruco_det, qr_det, 0, "DALOFT-ROVER-DECK", -45.0, allow_standalone_qr=True)
        if r["tag_ok"]:
            ok_cnt += 1
    dt = (time.monotonic() - t0) / n
    fps = 1.0 / max(1e-4, dt)
    rec = "GOOD" if fps >= 6.0 else "USE 640x360 SIDECAR (rtsp_downscale_pi3.sh)"
    print(f"  {w}x{h} [{est.detector_backend}]: {dt*1000:5.1f} ms/frame ({fps:4.1f} FPS), tag_ok={ok_cnt}/{n} -> {rec}")
PY

echo ""
echo "Next live hardware checks (PROPS OFF):"
echo "  $VENV_PY $REPO_ROOT/companion/bench_check.py --config $CFG --stack $STACK --probe-mavlink"
echo "  $VENV_PY $REPO_ROOT/companion/bench_check.py --config $CFG --stack $STACK --probe-gimbal --camera-sign-check"
