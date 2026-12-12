#!/usr/bin/env bash
# Optional zero-code-change 640x360 @ 10 FPS local RTSP downscaler for Raspberry Pi 3.
# Use ONLY if SIYI A8 Mini is locked at 1080p and Pi 3 vision drops below ~6 FPS.
# Run in a second terminal, then launch start_pi3.sh with:
#   DALOFT_RTSP_URL=rtsp://127.0.0.1:8554/pi3_cam bash hardware/pi3/start_pi3.sh gnss px4
set -euo pipefail

SRC_URL="${1:-rtsp://192.168.144.25:8554/main.264}"
OUT_URL="${2:-rtsp://127.0.0.1:8554/pi3_cam}"
WIDTH="${WIDTH:-640}"
HEIGHT="${HEIGHT:-360}"
FPS="${FPS:-10}"
MEDIAMTX_BIN="${MEDIAMTX_BIN:-$(command -v mediamtx || echo "$HOME/.local/bin/mediamtx")}"

if [[ ! -x "$MEDIAMTX_BIN" ]]; then
  echo "[ERROR] mediamtx binary not found. Install MediaMTX for arm64/armv7 to ~/.local/bin/mediamtx,"
  echo "        or switch SIYI A8 Mini resolution to 720p directly in the SIYI FPV app (no proxy needed)."
  exit 1
fi

TMP_DIR="/tmp/daloft_pi3_rtsp"
mkdir -p "$TMP_DIR"
cat > "$TMP_DIR/mediamtx.yml" <<'EOF'
logLevel: warn
rtspAddress: :8554
rtspTransports: [tcp]
paths:
  all:
EOF

"$MEDIAMTX_BIN" "$TMP_DIR/mediamtx.yml" > "$TMP_DIR/mediamtx.log" 2>&1 &
MTX_PID=$!
trap 'kill "$MTX_PID" 2>/dev/null || true' EXIT INT TERM
sleep 1

echo "[Daloft Pi 3 RTSP] Downscaling $SRC_URL -> $OUT_URL (${WIDTH}x${HEIGHT} @ ${FPS} FPS)"
exec ffmpeg -hide_banner -loglevel warning \
  -rtsp_transport tcp -fflags nobuffer -flags low_delay \
  -i "$SRC_URL" \
  -vf "fps=${FPS},scale=${WIDTH}:${HEIGHT}" \
  -an -c:v libx264 -preset ultrafast -tune zerolatency \
  -x264-params "sliced-threads=1:rc-lookahead=0:sync-lookahead=0" \
  -threads 2 -crf 24 -g "$FPS" -muxdelay 0 -muxpreload 0 \
  -f rtsp -rtsp_transport tcp "$OUT_URL"
