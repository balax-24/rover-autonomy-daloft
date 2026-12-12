#!/usr/bin/env bash
# One-shot Raspberry Pi 5 (Bookworm 64-bit) setup for Daloft UAV Companion
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
VENV_DIR="${VENV_DIR:-$HOME/daloft-pi5-venv}"

echo "=== [Daloft Pi 5 Setup] Installing OS packages ==="
sudo apt-get update
sudo apt-get install -y python3-venv python3-pip python3-dev python3-picamera2 ffmpeg v4l-utils net-tools
sudo apt-get install -y rpicam-apps 2>/dev/null || sudo apt-get install -y libcamera-apps 2>/dev/null || true

echo "=== [Daloft Pi 5 Setup] Enabling GPIO UART (/dev/ttyAMA0) ==="
BOOT_CFG="/boot/firmware/config.txt"
[[ -f "$BOOT_CFG" ]] || BOOT_CFG="/boot/config.txt"
if ! grep -q "^dtparam=uart0=on" "$BOOT_CFG" 2>/dev/null; then
  echo "dtparam=uart0=on" | sudo tee -a "$BOOT_CFG" >/dev/null
fi
if ! grep -q "^enable_uart=1" "$BOOT_CFG" 2>/dev/null; then
  echo "enable_uart=1" | sudo tee -a "$BOOT_CFG" >/dev/null
fi
if ! grep -q "^dtoverlay=imx219" "$BOOT_CFG" 2>/dev/null; then
  echo "# Enable Waveshare IMX219-83 dual CSI cameras on Pi 5 (cam0 + cam1)" | sudo tee -a "$BOOT_CFG" >/dev/null
  echo "dtoverlay=imx219,cam0" | sudo tee -a "$BOOT_CFG" >/dev/null
  echo "dtoverlay=imx219,cam1" | sudo tee -a "$BOOT_CFG" >/dev/null
fi
sudo usermod -aG dialout,video "$USER"

echo "=== [Daloft Pi 5 Setup] Creating Python venv ($VENV_DIR, with system picamera2 access) ==="
python3 -m venv --system-site-packages "$VENV_DIR"
"$VENV_DIR/bin/pip" install --upgrade pip wheel
"$VENV_DIR/bin/pip" install -r "$SCRIPT_DIR/requirements.txt"

echo "=== [Daloft Pi 5 Setup] Optional SIYI A8 Mini Static Ethernet (eth0 -> 192.168.144.12/24) ==="
if command -v nmcli >/dev/null 2>&1; then
  echo "Run the following if eth0 is wired directly to SIYI A8 Mini (192.168.144.25):"
  echo "  sudo nmcli con mod 'Wired connection 1' ipv4.method manual ipv4.addresses 192.168.144.12/24 ipv4.never-default yes"
  echo "  sudo nmcli con up 'Wired connection 1'"
fi

echo ""
echo "[OK] Pi 5 setup complete. Reboot once if UART was newly enabled, then run:"
echo "  bash $SCRIPT_DIR/preflight_pi5.sh"
