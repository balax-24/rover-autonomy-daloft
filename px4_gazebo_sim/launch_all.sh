#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
VENV_PY="${VENV_PY:-$HOME/daloft-venv/bin/python}"
MEDIAMTX_BIN="${MEDIAMTX_BIN:-$HOME/.local/bin/mediamtx}"

GUI_MODE="auto"
ROVER_MODE="circle"
ROVER_SPEED="0.5"
GPS_DENIED="false"
WIND_MPS="0.0"
GCS_PORT="8080"
AUTO_LAUNCH="false"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) GUI_MODE="gui"; shift ;;
    --headless) GUI_MODE="headless"; shift ;;
    --rover-mode) ROVER_MODE="$2"; shift 2 ;;
    --rover-speed) ROVER_SPEED="$2"; shift 2 ;;
    --gps-denied) GPS_DENIED="true"; shift ;;
    --wind) WIND_MPS="$2"; shift 2 ;;
    --port) GCS_PORT="$2"; shift 2 ;;
    --auto-launch) AUTO_LAUNCH="true"; shift ;;
    --no-auto-launch) AUTO_LAUNCH="false"; shift ;;
    *) echo "Unknown arg: $1"; exit 2 ;;
  esac
done

if [[ "$GUI_MODE" == "auto" ]]; then
  if [[ -n "${DISPLAY:-}" ]]; then
    GUI_MODE="gui"
  else
    GUI_MODE="headless"
  fi
fi

_kill_stale() {
  local pat="$1"
  local pids
  pids=$(ps -eo pid=,args= | awk -v pat="$pat" -v me="$$" -v par="$PPID" '
    $0 ~ pat && $1 != me && $1 != par && $0 !~ /bash -c/ { print $1 }
  ')
  if [[ -n "$pids" ]]; then
    kill -9 $pids 2>/dev/null || true
  fi
}

cleanup_all() {
  pkill -9 -x px4 2>/dev/null || true
  pkill -9 -x mediamtx 2>/dev/null || true
  _kill_stale "daloft_gz_bridge[.]py"
  _kill_stale "x11_wsl_bridge[.]py"
  _kill_stale "companion/server[.]py"
  _kill_stale "gz sim"
  rm -f /tmp/px4_lock-* /tmp/px4-sock-* 2>/dev/null || true
}

cleanup_all
sleep 0.5

RUN_DIR="/tmp/daloft_px4_run"
rm -rf "$RUN_DIR"
mkdir -p "$RUN_DIR"
# Ensure clean PX4 SITL parameter state when switching between GNSS and --gps-denied runs
rm -f "$PX4_DIR/build/px4_sitl_default/rootfs/parameters.bson" \
      "$PX4_DIR/build/px4_sitl_default/rootfs/parameters_backup.bson" 2>/dev/null || true

PIDS=()
GUI_PID=""
X11_PID=""
AUTO_PID=""
cleanup() {
  echo "[launch_all] Shutting down simulation processes..."
  for pid in "$AUTO_PID" "$GUI_PID" "$X11_PID" "${PIDS[@]:-}"; do
    if [[ -n "$pid" ]]; then
      kill "$pid" 2>/dev/null || true
    fi
  done
  sleep 0.5
  cleanup_all
}
trap cleanup EXIT INT TERM

# 1. Start MediaMTX RTSP server (from RUN_DIR so any generated certs stay in /tmp)
cat > "$RUN_DIR/mediamtx.yml" <<'EOF'
logLevel: warn
rtspAddress: :8554
rtspTransports: [tcp, udp]
paths:
  all:
EOF
(cd "$RUN_DIR" && exec "$MEDIAMTX_BIN" "$RUN_DIR/mediamtx.yml") > "$RUN_DIR/mediamtx.log" 2>&1 &
PIDS+=($!)

# 2. Start Gazebo Harmonic server with decoupled EGL headless rendering (immune to X11/WSLg resets)
export GZ_SIM_RESOURCE_PATH="$SCRIPT_DIR/models:$SCRIPT_DIR/worlds:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds"
echo "[launch_all] Starting Gazebo Harmonic server (EGL rendering) with daloft_rover_field.sdf..."
env -u DISPLAY -u WAYLAND_DISPLAY LP_NUM_THREADS=4 stdbuf -oL -eL \
  gz sim -s -r --headless-rendering -v 3 "$SCRIPT_DIR/worlds/daloft_rover_field.sdf" \
  > "$RUN_DIR/gazebo.log" 2>&1 &
PIDS+=($!)

# Wait up to 45s for Gazebo world controls before launching PX4
for _ in $(seq 1 90); do
  if grep -q "Serving world controls" "$RUN_DIR/gazebo.log" 2>/dev/null; then
    break
  fi
  sleep 0.5
done

# Optional 3D GUI window on Windows (prefers VcXsrv reverse-TCP bridge on :2 when available, else WSLg)
if [[ "$GUI_MODE" == "gui" ]]; then
  echo "[launch_all] Launching Gazebo 3D GUI client..."
  GUI_DISPLAY="${DISPLAY:-:0}"
  if [[ -f "$SCRIPT_DIR/x11_wsl_bridge.py" ]]; then
    "$VENV_PY" -u "$SCRIPT_DIR/x11_wsl_bridge.py" --display-port 6002 > "$RUN_DIR/x11_bridge.log" 2>&1 &
    X11_PID=$!
    sleep 1
    if timeout 3 env -u WAYLAND_DISPLAY DISPLAY=127.0.0.1:2 xset q >/dev/null 2>&1; then
      GUI_DISPLAY="127.0.0.1:2"
    fi
  fi
  nice -n 10 env -u WAYLAND_DISPLAY DISPLAY="$GUI_DISPLAY" QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 \
    gz sim -g > "$RUN_DIR/gazebo_gui.log" 2>&1 &
  GUI_PID=$!
fi

# 3. Start PX4 SITL standalone attaching to daloft_rover_field and spawning daloft_x500
if [[ "$GPS_DENIED" == "true" ]]; then
  cat > "$RUN_DIR/px4-rc.params" <<'EOF'
#!/bin/sh
param set EKF2_GPS_CTRL 0
param set EKF2_EV_CTRL 15
param set EKF2_HGT_REF 3
param set COM_ARM_WO_GPS 1
param set EKF2_EV_DELAY 0.0
EOF
else
  cat > "$RUN_DIR/px4-rc.params" <<'EOF'
#!/bin/sh
param set EKF2_GPS_CTRL 7
param set EKF2_EV_CTRL 0
param set EKF2_HGT_REF 1
param set COM_ARM_WO_GPS 0
EOF
fi
chmod +x "$RUN_DIR/px4-rc.params"

echo "[launch_all] Starting PX4 SITL (daloft_x500, gps_denied=$GPS_DENIED)..."
(
  cd "$RUN_DIR"
  export PATH="$RUN_DIR:$PATH"
  export PX4_GZ_STANDALONE=1
  export PX4_SYS_AUTOSTART=4001
  export PX4_SIM_MODEL=daloft_x500
  export PX4_GZ_WORLD=daloft_rover_field
  exec stdbuf -oL -eL "$PX4_DIR/build/px4_sitl_default/bin/px4" -d
) > "$RUN_DIR/px4.log" 2>&1 &
PIDS+=($!)

# Wait up to 45s for PX4 startup & MAVLink initialization
for _ in $(seq 1 90); do
  if grep -q "Startup script returned successfully" "$RUN_DIR/px4.log" 2>/dev/null; then
    break
  fi
  sleep 0.5
done

# 4. Start Daloft Gazebo <-> RTSP/SIYI/Rangefinder/Rover Bridge
BRIDGE_ARGS=(--rover-mode "$ROVER_MODE" --rover-speed "$ROVER_SPEED" --wind "$WIND_MPS")
if [[ "$GPS_DENIED" == "true" ]]; then
  BRIDGE_ARGS+=(--gps-denied)
fi
echo "[launch_all] Starting Daloft Gazebo Bridge (${BRIDGE_ARGS[*]})..."
"$VENV_PY" -u "$SCRIPT_DIR/daloft_gz_bridge.py" "${BRIDGE_ARGS[@]}" > "$RUN_DIR/bridge.log" 2>&1 &
PIDS+=($!)
sleep 3

# 5. Start Daloft Companion + GCS Web Server
CONFIG_FILE="$SCRIPT_DIR/config.px4_sitl.json"
if [[ "$GPS_DENIED" == "true" ]]; then
  CONFIG_FILE="$SCRIPT_DIR/config.px4_sitl_gps_denied.json"
fi
echo "[launch_all] Starting Daloft Companion GCS on http://127.0.0.1:$GCS_PORT (config=$(basename "$CONFIG_FILE"))..."
export MAVLINK20=1
export OMP_NUM_THREADS=2
export OPENCV_FFMPEG_CAPTURE_OPTIONS="rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0"
DALOFT_SIM=1 "$VENV_PY" -u "$REPO_ROOT/companion/server.py" \
  --stack px4 \
  --source live \
  --control-mode flight \
  --config "$CONFIG_FILE" \
  --bind 0.0.0.0 \
  --port "$GCS_PORT" > "$RUN_DIR/companion.log" 2>&1 &
PIDS+=($!)

echo "[launch_all] Full PX4 + Gazebo simulation running!"
echo "[launch_all] GCS URL: http://127.0.0.1:$GCS_PORT (pass: daloft_aero)"
echo "[launch_all] Logs:    $RUN_DIR/"

if [[ "$AUTO_LAUNCH" == "true" ]]; then
  echo "[launch_all] Auto-launch enabled: waiting for PX4 + VIO/GNSS preflight gates before takeoff..."
  "$VENV_PY" -u - "$GCS_PORT" "$GPS_DENIED" "$RUN_DIR/px4.log" <<'PY' &
import json, sys, time, urllib.request
from pathlib import Path

port = int(sys.argv[1])
req_vio = (sys.argv[2] == "true")
px4_log = Path(sys.argv[3])
req_gates = (
    "flight_controller", "fc_sensors", "ekf_gnss", "battery_reserve",
    "rc_link", "geofence_ok", "obstacle_ok", "camera",
)
deadline = time.monotonic() + 120.0
while time.monotonic() < deadline:
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=2.0) as r:
            st = json.loads(r.read())
        gates = st.get("gates", {})
        px4_txt = px4_log.read_text(errors="ignore") if px4_log.exists() else ""
        px4_ready = ("Ready for takeoff!" in px4_txt) and (not req_vio or ("New NED origin" in px4_txt))
        if px4_ready and all(gates.get(k) for k in req_gates) and st.get("gimbal", {}).get("connected"):
            time.sleep(1.5)
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/mission",
                data=b'{"action":"auto_launch"}',
                headers={"Content-Type": "application/json", "X-Daloft-Token": "daloft_aero"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3.0) as resp:
                print("[launch_all] Auto-launch triggered:", resp.read().decode(), flush=True)
            break
    except Exception:
        pass
    time.sleep(1.0)
PY
  AUTO_PID=$!
fi

# Monitor critical background jobs
wait -n "${PIDS[@]}"
