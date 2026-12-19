# Raspberry Pi 3 (Model B / B+) Hardware Deployment Profile

Tailored hardware profile to run the unmodified `companion/` flight stack safely on **Raspberry Pi 3B / 3B+ (Quad Cortex-A53 @ 1.2–1.4 GHz, 1 GB RAM)** for real-world hardware testing.

---

## Critical Pi 3 Hardware Constraints (Read Before Powering On!)

1. **UART Bluetooth Conflict (`dtoverlay=disable-bt` REQUIRED):**
   - By default on Pi 3, `/dev/ttyAMA0` is used by Bluetooth and GPIO 14/15 runs on the unstable mini-UART (`/dev/ttyS0`), whose baud rate drifts with CPU throttling and corrupts MAVLink.
   - `setup_pi3.sh` adds `enable_uart=1` + `dtoverlay=disable-bt` so `/dev/serial0` maps cleanly to the hardware PL011 UART (`/dev/ttyAMA0`). **Always reboot after `setup_pi3.sh`** and verify `/dev/serial0 -> /dev/ttyAMA0` in `preflight_pi3.sh`.
   - *Quick fallback:* If wiring over USB-CDC instead of GPIO UART, set `"telemetry": "/dev/ttyACM0"` in the config JSON.
2. **Camera Stream Resolution (Do NOT feed 1080p directly to Pi 3):**
   - Full `1920×1080` software H.264 decode + AprilTag (`quad_decimate=1.0`) + QR decode drops Pi 3 to **~1.5–2.5 FPS** (triggering `camera_timeout`).
   - **Recommended:** Set the SIYI A8 Mini stream to **720p** in the SIYI FPV app, OR run `bash hardware/pi3/rtsp_downscale_pi3.sh` and launch `start_pi3.sh` with `DALOFT_RTSP_URL=rtsp://127.0.0.1:8554/pi3_cam` (`640×360 @ 10 FPS`, ~9x faster vision!).
   - Keep `search_zoom_factor: 1.0` and `yolo_model_path: ""` (NEVER install `ultralytics`/PyTorch on Pi 3 1 GB RAM).
3. **Power & Thermal (5V 3A Dedicated UBEC + Heatsink):**
   - Pi 3B+ soft-throttles at `60°C` and hard-throttles at `80°C`. Undervoltage (`vcgencmd get_throttled != 0x0`) can reset USB/Ethernet mid-flight.
   - Power Pi 3 from a dedicated **5V 3A UBEC** (NOT from the flight controller's telemetry port 5V pin!) and attach a heatsink/fan.
4. **GPS-Denied Mode on Pi 3:**
   - Pi 3 **cannot** run local OpenVINS / stereo visual SLAM in real time.
   - `config.mission_gps_denied.json` defaults to **`"nav_mode": "optical_flow_range"`** (wire a hardware Optical Flow + LiDAR module such as HereFlow/ArkFlow/Matek 3901-L0X to PX4/ArduPilot).
   - If you have a standalone VIO sensor (e.g., Intel RealSense **T265**) publishing odometry to UDP `127.0.0.1:14600`, change `"nav_mode"` to `"vio_external"`.

---

## Dual-Camera Support: SIYI A8 Mini AND Waveshare IMX219-83

This folder supports **both** cameras via the 4th argument (`siyi` or `imx219`):

- **Waveshare IMX219-83 on Raspberry Pi 3:**
  - **Physical hookup:** Pi 3 has **one** 15-pin CSI port (`CAM`). Plug **one** of the two IMX219-83 ribbon cables into Pi 3's `CAM` connector (blue backing facing Ethernet/USB side, silver contacts facing HDMI side). The second ribbon is left unplugged on Pi 3 (monocular mode).
  - **Mounting angle:** Mount the camera pointing **straight down (`-90°` nadir)** on the drone belly (`gimbal_type: "fixed"`, `default_gimbal_pitch_deg: -90.0`, `hfov_deg: 73.0`). If the ribbon forces a rotated board orientation, set `"camera_rotate_deg": 90`, `180`, or `270` in `config.imx219_*.json` (verified with `--camera-sign-check`).
  - **Resolution:** Configured to `640×480 @ 15 FPS` via `picamera2` (`dtoverlay=imx219`) — **much lower CPU load than RTSP H.264 decoding on Pi 3!**
  - **Commands:**
    ```bash
    bash hardware/pi3/preflight_pi3.sh observe px4 imx219
    ~/daloft-pi3-venv/bin/python companion/bench_check.py --config hardware/pi3/config.imx219_observe.json --stack px4 --probe-gimbal --camera-sign-check
    bash hardware/pi3/start_pi3.sh observe px4 8080 imx219
    bash hardware/pi3/start_pi3.sh gnss px4 8080 imx219
    bash hardware/pi3/start_pi3.sh gps_denied px4 8080 imx219
    ```
  - **SIYI A8 Mini:** Use `siyi` (default) instead of `imx219`.

---

## Tomorrow's Hardware Test Runbook (Follow in Order!)

### Stage 0 — One-Time Pi 3 Setup (Desk, No Props)
```bash
bash hardware/pi3/setup_pi3.sh
sudo reboot
```
Configure static Ethernet on `eth0` for the SIYI A8 Mini (`192.168.144.25`), keeping `wlan0` for your GCS laptop/phone:
```bash
sudo nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 192.168.144.12/24 ipv4.never-default yes
sudo nmcli con up "Wired connection 1"
```

### Stage 1 — Props-OFF Preflight & Axis Sign Check (MANDATORY)
1. Measure your **real printed AprilTag (36h11 ID 0)** black outer border in mm and **real printed QR code (`DALOFT-ROVER-DECK`)** black border in mm, and update `"tag_edge_mm"` and `"qr_edge_mm"` in all three `hardware/pi3/config.*.json` files.
2. Run the automated Pi 3 preflight + FPS benchmark:
   ```bash
   bash hardware/pi3/preflight_pi3.sh observe px4
   ```
   Confirm: `throttled=0x0`, `/dev/serial0 -> /dev/ttyAMA0`, SIYI ping OK, and vision FPS `>= 6 FPS` (if `< 6 FPS` at 720p, use `rtsp_downscale_pi3.sh`).
3. Verify live MAVLink + Gimbal + 3D FRD camera sign (**PROPS OFF**):
   ```bash
   ~/daloft-pi3-venv/bin/python companion/bench_check.py --config hardware/pi3/config.bench_observe.json --stack px4 --probe-mavlink
   ~/daloft-pi3-venv/bin/python companion/bench_check.py --config hardware/pi3/config.bench_observe.json --stack px4 --probe-gimbal --camera-sign-check
   ```
   Hold the AprilTag in front of the drone nose -> verify `+Forward`; move tag right -> `+Right`; move tag lower -> `+Down`.

### Stage 2 — Props-OFF Read-Only Observe Mode
```bash
bash hardware/pi3/start_pi3.sh observe px4 8080
```
Open `http://<pi3-ip>:8080` (token = your `DALOFT_TOKEN`). Verify all gates (`flight_controller`, `fc_sensors`, `camera`, `rover_tag`, `rover_qr`) turn green when showing the AprilTag and then the QR pad.

### Stage 3 — First Outdoor Flight (RC Safety Pilot Ready!)
1. **Before unlocking autonomy:** Fly a normal manual hover in `POSCTL` / `LOITER` to verify drone trim, rangefinder readings, and RC mode switch (`POSCTL` instant takeover).
2. When range is clear and Stage 1–2 passed: edit `hardware/pi3/config.mission_gnss.json` (or `config.mission_gps_denied.json`) to set:
   - `"allow_auto_takeoff": true` (or leave `false` and take off manually to `6.5 m`, then click **Engage** in GCS!)
   - `"allow_auto_landing": true`
3. Launch the mission:
   ```bash
   # GNSS mission (AprilTag follow -> QR path landing):
   bash hardware/pi3/start_pi3.sh gnss px4 8080

   # GPS-denied mission (Optical Flow + LiDAR):
   bash hardware/pi3/start_pi3.sh gps_denied px4 8080
   ```
4. **Emergency Manual Takeover:** Flip the RC flight-mode switch out of `OFFBOARD`/`GUIDED` (to `POSCTL`/`LOITER`) at any instant — the companion immediately latches out (`manual_takeover`) and stops all velocity setpoints.
