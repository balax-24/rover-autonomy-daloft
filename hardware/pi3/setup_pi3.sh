#!/usr/bin/env bash
# One-shot Raspberry Pi 3B / 3B+ (1 GB RAM) OS & Python setup for Daloft UAV Companion
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="${VENV_DIR:-$HOME/daloft-pi3-venv}"

echo "=== [Daloft Pi 3 Setup] Installing lightweight OS packages (apt python3-opencv avoids OOM build) ==="
sudo apt-get update
sudo apt-get install -y python3-venv python3-pip python3-opencv python3-numpy python3-picamera2 ffmpeg v4l-utils net-tools
sudo apt-get install -y rpicam-apps 2>/dev/null || sudo apt-get install -y libcamera-apps 2>/dev/null || true

echo "=== [Daloft Pi 3 Setup] Configuring stable PL011 UART (/dev/serial0 -> ttyAMA0, disabling BT) ==="
BOOT_CFG="/boot/firmware/config.txt"
CMDLINE="/boot/firmware/cmdline.txt"
if [[ ! -f "$BOOT_CFG" ]]; then
  BOOT_CFG="/boot/config.txt"
  CMDLINE="/boot/cmdline.txt"
fi

if ! grep -q "^enable_uart=1" "$BOOT_CFG" 2>/dev/null; then
  echo "enable_uart=1" | sudo tee -a "$BOOT_CFG" >/dev/null
fi
if ! grep -q "^dtoverlay=disable-bt" "$BOOT_CFG" 2>/dev/null; then
  echo "dtoverlay=disable-bt" | sudo tee -a "$BOOT_CFG" >/dev/null
fi
if ! grep -q "^dtoverlay=imx219" "$BOOT_CFG" 2>/dev/null; then
  echo "# Enable Waveshare IMX219-83 CSI camera (single lens on Pi 3 CAM port)" | sudo tee -a "$BOOT_CFG" >/dev/null
  echo "dtoverlay=imx219" | sudo tee -a "$BOOT_CFG" >/dev/null
fi
sudo systemctl disable hciuart.service 2>/dev/null || true
sudo systemctl disable bluetooth.service 2>/dev/null || true

if [[ -f "$CMDLINE" ]] && grep -q "console=serial0" "$CMDLINE"; then
  echo "[INFO] Removing serial login console from $CMDLINE (backup saved to ${CMDLINE}.bak)"
  sudo cp "$CMDLINE" "${CMDLINE}.bak"
  sudo sed -i 's/console=serial0,[0-9]\+ //g' "$CMDLINE"
fi
sudo usermod -aG dialout,video "$USER"

echo "=== [Daloft Pi 3 Setup] Creating system-site-packages venv ($VENV_DIR) ==="
python3 -m venv --system-site-packages "$VENV_DIR"
"$VENV_DIR/bin/pip" install --no-cache-dir -r "$SCRIPT_DIR/requirements.txt"

echo "=== [Daloft Pi 3 Setup] Trying prebuilt pupil-apriltags wheel (falls back cleanly to opencv-aruco if unavailable) ==="
"$VENV_DIR/bin/pip" install --no-cache-dir --only-binary=:all: pupil-apriltags 2>/dev/null \
  || echo "[INFO] No prebuilt pupil-apriltags wheel for this Pi 3 arch; companion will use built-in opencv-aruco automatically."

echo "=== [Daloft Pi 3 Setup] SIYI A8 Mini Static Ethernet (eth0 -> 192.168.144.12/24) ==="
if command -v nmcli >/dev/null 2>&1; then
  echo "Run the following if eth0 is wired directly to SIYI A8 Mini (192.168.144.25):"
  echo "  sudo nmcli con mod 'Wired connection 1' ipv4.method manual ipv4.addresses 192.168.144.12/24 ipv4.never-default yes"
  echo "  sudo nmcli con up 'Wired connection 1'"
fi

echo ""
echo "[OK] Pi 3 setup complete. REBOOT REQUIRED for dtoverlay=disable-bt UART switch:"
echo "  sudo reboot"
echo "After reboot, verify with:"
echo "  bash $SCRIPT_DIR/preflight_pi3.sh observe px4"
