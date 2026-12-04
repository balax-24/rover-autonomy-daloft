# Daloft SITL, Calibration & Blackbox Tuning Guide

Use this workflow to validate communications, gain tuning, GPS-denied switchover, and blackbox replay **before touching real propellers**.

---

## 1. Software-in-the-Loop (SITL) Launch

### PX4 Gazebo (`gz_x500`)
```bash
# In your PX4-Autopilot clone:
make px4_sitl gz_x500
```
PX4 listens for companion offboard MAVLink on `udpin:0.0.0.0:14540`. Set `"telemetry": "udpin:0.0.0.0:14540"` and run:
```bash
python3 companion/server.py --source live --stack px4 --control-mode flight --config companion/config.example.json
```

### ArduPilot Copter SITL
```bash
sim_vehicle.py -v ArduCopter --console --map --out=udp:127.0.0.1:14550
```
Set `"telemetry": "udpin:0.0.0.0:14550"` and run:
```bash
python3 companion/server.py --source live --stack ardupilot --control-mode flight --config companion/config.example.json
```

---

## 2. Camera Intrinsics Calibration (SIYI A8 Mini)

Print a `9x6` inner-corner chessboard (`25 mm` square), record a calibration video clip or point the live camera at varied angles, and save `camera_calibration` directly into your JSON config:
```bash
python3 companion/calibrate_camera.py --source rtsp://192.168.144.25:8554/main.264 --save-config companion/config.local.json
```
Once `camera_calibration` is loaded, the dashboard detector badge displays `[CAL]` and 3D PnP distance estimates stay accurate at `1x` to `6x` optical zoom.

---

## 3. Testing GPS-Denied VIO / Optical-Flow Bridges

Set `"nav_mode": "vio_external"` and `"require_gps_fix": false` in `config.local.json`, start `server.py`, and run either:
```bash
# Synthetic self-test (no ROS needed):
python3 companion/bridges/openvins_ros_bridge.py --self-test --udp 127.0.0.1:14600

# Real ROS 2 OpenVINS / RealSense T265 node:
python3 companion/bridges/openvins_ros_bridge.py --topic /ov_msckf/odomimu --udp 127.0.0.1:14600 --frame enu

# Downward optical flow camera fallback:
python3 companion/bridges/optical_flow_bridge.py --camera 0 --udp 127.0.0.1:14600
```
Verify in the dashboard that `ext_nav_ok` turns `OK` and stopping the bridge immediately latches `manual_takeover`.

---

## 4. Gain Tuning & Blackbox Log Replay

Every `--source live` session writes a `10 Hz` blackbox telemetry file into `companion/logs/sortie-<timestamp>.jsonl` along with Raspberry Pi CPU temperature and `vcgencmd get_throttled` flags.

Summarize any flight or SITL run:
```bash
python3 companion/replay_log.py companion/logs/sortie-20261203-120000.jsonl --events
```

Recommended tuning order in `config.local.json`:
1. **`kp` (`0.60–0.85`) & `kd` (`0.08–0.18`)**: Raise `kd` if the drone overshoots above the moving rover; lower `kp` if oscillating.
2. **`max_accel_mps2` (`1.2–2.2`)**: Caps sudden jerk during rover acceleration or wind gusts (`VelocityPIDController` slew limiter).
3. **`commit_height_m` (`1.0–1.5`)**: Tune so FC native `AUTO.LAND` / `LAND` touches down smoothly without floating over the moving deck (enable FC `PRECLAND` so `LANDING_TARGET #149` continues guiding touchdown).
4. **`obstacle_stop_m` (`1.5–2.5`)**: Minimum clearance distance enforced when a LiDAR/depth sensor publishes MAVLink `OBSTACLE_DISTANCE` (`#330`).

---

## 5. Pre-Hardware Closed-Loop Physics Sim & Bench Sign Check

Before powering motors on real hardware, run both built-in verifiers:

```bash
# 1. Closed-loop 20 Hz PX4 + ArduPilot moving-rover + fault physics simulator (zero hardware required)
python3 companion/sitl_sim_test.py

# 2. Live props-off bench audit (config, Pi thermals, SIYI gimbal, live camera FRD signs, MAVLink heartbeat)
python3 companion/bench_check.py --config companion/config.local.json --stack px4 --probe-gimbal --camera-sign-check --probe-mavlink
```

> **Mandatory FRD Camera Sign Verification:** During `--camera-sign-check`, hold AprilTag ID `0` **in front** of the drone's nose (`+Forward > 0`), move it **right** (`+Right > 0`), and place it **below** the drone (`+Down > 0`). Never arm propellers if any axis sign is inverted!
