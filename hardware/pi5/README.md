# Raspberry Pi 5 Hardware Deployment Profile

Full-performance profile for **Raspberry Pi 5 (4 GB / 8 GB RAM, Cortex-A76 @ 2.4 GHz)** running the unmodified `companion/` flight stack.

## Wiring & Interfaces
- **Flight Controller (PX4 TELEM2 / ArduPilot SERIAL2):** GPIO 14 (TX) / GPIO 15 (RX) / GND -> `/dev/ttyAMA0` @ `921600` baud (or USB-CDC `/dev/ttyACM0`).
- **SIYI A8 Mini Gimbal Camera:** Direct Ethernet cable on `eth0` with static IP `192.168.144.12/24` (`ipv4.never-default yes`) -> camera at `192.168.144.25` (RTSP `:8554/main.264`, UDP gimbal `:37260`).
- **Waveshare IMX219-83 Stereo Camera (CSI-2):** Connect via 15-pin-to-22-pin Raspberry Pi 5 CSI adapter cables to `CAM0` (and optionally `CAM1` for stereo depth/VIO). Uses `camera: "csi:0"`, `gimbal_type: "fixed"`, `default_gimbal_pitch_deg: -90.0`, `hfov_deg: 73.0`, `1280×720 @ 20 FPS`. Pass `imx219` as the last argument to `preflight_pi5.sh` / `start_pi5.sh`.
- **Power & Cooling:** Dedicated **5V 5A** UBEC + Raspberry Pi 5 Active Cooler.
- **GPS-Denied VIO (Optional):** Run local OpenVINS / ROS 2 (`companion/bridges/openvins_ros_bridge.py`) streaming to `127.0.0.1:14600`, and launch with `gps_denied` mode.

## Setup & Launch
```bash
# 1. One-time OS & venv setup
bash hardware/pi5/setup_pi5.sh

# 2. Props-OFF preflight check
bash hardware/pi5/preflight_pi5.sh observe px4

# 3. Props-OFF read-only observe session (GCS on http://<pi-ip>:8080)
bash hardware/pi5/start_pi5.sh observe px4 8080

# 4. Measure real printed markers & update tag_edge_mm / qr_edge_mm in config.mission_gnss.json
#    Run camera calibration once: ~/daloft-pi5-venv/bin/python companion/calibrate_camera.py
#    Only after props-off sign check + manual hover test, flip allow_auto_takeoff & allow_auto_landing to true.

# 5. Field mission (GNSS or GPS-denied VIO)
bash hardware/pi5/start_pi5.sh gnss px4 8080
bash hardware/pi5/start_pi5.sh gps_denied px4 8080
```
