# Daloft Hardware Deployment Profiles (`pi5/` vs `pi3/`)

This directory provides **separate, ready-to-deploy hardware profiles** for **Raspberry Pi 5** and **Raspberry Pi 3 (Model B / B+)** while leaving the verified `companion/` flight software **completely untouched**.

## Mission Architecture (Matched to Verified Gazebo SITL)
1. **Takeoff & Hover** (`6.5 m` AGL) -> enter PX4 `OFFBOARD` (or ArduPilot `GUIDED`).
2. **AprilTag Rover Follow:** Detect **AprilTag 36h11 ID `0`** on the moving rover and follow it with PID + world-NED feedforward + wind rejection.
3. **Ground QR Landing Handover:** While following the AprilTag, as soon as the **QR landing pad (`DALOFT-ROVER-DECK`)** on the rover's path is detected, break off from the rover, lock onto the QR pad with adaptive gimbal pitch (`-45° -> -90°`), descend to `commit_height_m`, and hand off to FC native `AUTO.LAND` (`LAND`).
4. **GPS-Denied + Wind & Manual Failsafe:** Supports GPS-denied local navigation (`vio_external` or `optical_flow_range`), crosswind integral rejection, and instant RC pilot takeover latch (`manual_takeover`).

---

## Suitability Verdict: Raspberry Pi 5 vs Raspberry Pi 3

| Capability / Constraint | **Raspberry Pi 5** ([`hardware/pi5/`](pi5/README.md)) | **Raspberry Pi 3B / 3B+** ([`hardware/pi3/`](pi3/README.md)) |
|---|---|---|
| **CPU & RAM** | Quad Cortex-A76 @ 2.4 GHz, 4–8 GB RAM | Quad Cortex-A53 @ 1.2–1.4 GHz, **1 GB RAM** |
| **Core `companion/server.py` (MAVLink + PID + GCS)** | Runs effortlessly (<15% CPU) | **Suited** (~20–30% CPU) |
| **AprilTag + QR Vision (`pose_estimator.py`)** | **15–25 FPS** at 720p/1080p (`pupil-apriltags` `quad_decimate=1.0`) | **Bottleneck at 1080p (~1.5–2.5 FPS -> timeout!)**; **Suited at 720p / 640×360 (~7–14 FPS)** using SIYI 720p setting or `rtsp_downscale_pi3.sh` |
| **Optional YOLOv8 (`ultralytics`)** | Supported | **DO NOT USE** (OOMs 1 GB RAM / <0.5 FPS) — disabled (`yolo_model_path: ""`) |
| **UART Serial to Flight Controller** | Dedicated PL011 `/dev/ttyAMA0` @ `921600` (Bluetooth independent) | **Requires `dtoverlay=disable-bt`** so `/dev/serial0` maps to stable PL011 (`ttyAMA0`) instead of unstable mini-UART `ttyS0` |
| **SIYI A8 Mini Ethernet (`192.168.144.25`)** | Gigabit `eth0` (`192.168.144.12/24`) | 100 Mbps `eth0` (`192.168.144.12/24`) — **Suited** (RTSP uses 2–4 Mbps) |
| **GPS-Denied Navigation** | Full **OpenVINS / ROS 2** locally (`vio_external`) | **Cannot run local OpenVINS!** Use **Optical Flow + LiDAR (`optical_flow_range`)** on FC, or an **external VIO module** (e.g. RealSense T265 -> `vio_external`) |
| **Power & Cooling** | 5V **5A** BEC + active cooler | Dedicated 5V **3A** UBEC + heatsink/fan (Pi 3B+ soft-throttles at 60°C & brownouts on weak BECs) |
| **Overall Verdict for Tomorrow's Test** | **Fully ready (primary target)** | **Ready with `hardware/pi3/` profile** (720p/360p stream, `disable-bt` UART, no YOLO/OpenVINS, 5V 3A UBEC) |

---

## Supported Cameras (Switchable via Config or CLI Arg)

Both `hardware/pi5/` and `hardware/pi3/` support **both cameras out-of-the-box**:

| Camera | Connection | Config `camera` | `gimbal_type` | `hfov_deg` | Pi 3 Notes | Pi 5 Notes |
|---|---|---|---|---|---|---|
| **SIYI A8 Mini** | Ethernet `eth0` (`192.168.144.25`) | `rtsp://192.168.144.25:8554/main.264` | `"siyi"` (`-45°` to `-90°` UDP gimbal) | `81.0°` | Set SIYI to 720p (or use `rtsp_downscale_pi3.sh`) | Native 720p/1080p RTSP |
| **Waveshare IMX219-83 Stereo Camera** | CSI-2 ribbon (`dtoverlay=imx219`, `picamera2`) | `"csi:0"` | `"fixed"` (`-90°` nadir recommended) | `73.0°` (`83°` DFOV) | **1 CSI port only** -> plug **ONE** ribbon (`CAM0`, monocular `640×480 @ 15 FPS`) | **2 CSI ports** (needs 15-to-22-pin adapter cables) -> `csi:0` (`1280×720 @ 20 FPS`) + optional stereo `csi:1` |

*Switch cameras with the 4th argument to `start_pi3.sh` / `start_pi5.sh` (`siyi` or `imx219`):*
```bash
# SIYI A8 Mini
bash hardware/pi3/start_pi3.sh observe px4 8080 siyi

# Waveshare IMX219-83 CSI Camera
bash hardware/pi3/start_pi3.sh observe px4 8080 imx219
```

---

## Quick Directory Guide
- **[`hardware/pi5/`](pi5/README.md)** — Full-performance configs, setup script, preflight check, launcher, and `systemd` service for **Raspberry Pi 5**.
- **[`hardware/pi3/`](pi3/README.md)** — Lightweight configs, Bluetooth-disabled UART setup, 640×360 RTSP downscale sidecar, thermal/RAM preflight check, launcher, and `systemd` service for **Raspberry Pi 3B / 3B+**.
