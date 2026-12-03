# Feature Spec: High-Altitude (`20–70+ m`) & GPS-Denied Flight

**Source Modules:** [`navigation.py`](../../companion/navigation.py), [`mission.py`](../../companion/mission.py), [`inputs.py`](../../companion/inputs.py), [`siyi_gimbal.py`](../../companion/siyi_gimbal.py), [`pose_estimator.py`](../../companion/pose_estimator.py)

---

## 1. Why GPS-Denied Takeoff & `20–70+ m` Require Explicit Sensors

A barometer + IMU alone **cannot** stabilize horizontal velocity or position without GPS — at `20–70 m` altitude, wind speeds (`4–12 m/s`) push a barometer-only drone off-station rapidly. Accordingly, `nav_mode: "baro_alt_only"` explicitly **blocks** `auto_launch` and `engage` (`OFFBOARD` / `GUIDED`); pilot manual `ALT_HOLD` / `STABILIZED` is the only allowed mode without horizontal aiding.

| `nav_mode` | Required Hardware on Drone / Pi 5 | Max Practical Altitude | Software Gate Enforced |
|---|---|---|---|
| **`gnss`** | Standard GNSS + Compass + Baro (+ Rangefinder for `< 15 m` landing) | `120 m+` (site legal limit) | `GPS_RAW_INT >= 3D_FIX` + `LOCAL_POSITION_NED` |
| **`vio_external`** | Onboard VIO / LIO (e.g., stereo global-shutter cam + synchronized IMU on Pi 5, or LiDAR-Inertial Odometry) publishing NED odometry to UDP `14600` -> MAVLink `ODOMETRY (#331)` | `20–70+ m` (requires textured ground / LIO) | `ExternalNavBridge` age `<= 350 ms`, `quality > 0.2`, `cov_xy <= 2.0`, `LOCAL_POSITION_NED` + FC `EKF_STATUS_REPORT`/`ESTIMATOR_STATUS` healthy (`variance <= 1.5`) |
| **`optical_flow_range`** | Downward Optical Flow sensor + **long-range LiDAR** (`LW20` / `TF03` rated `100 m+`) | Up to LiDAR & flow lens limit (`~25–50 m`, standard `8–12 m` ToF is insufficient above `12 m`) | `OPTICAL_FLOW.quality >= 50` + valid `DISTANCE_SENSOR` + `LOCAL_POSITION_NED` |
| **`baro_alt_only`** | Barometer + IMU only (no horizontal aiding) | Manual `ALT_HOLD` only | **Blocks** autonomous `OFFBOARD` / `GUIDED` |

---

## 2. Marker Visibility & Coarse-to-Fine Approach (`70 m -> Touchdown`)

On a `1080p` stream at `1×` wide zoom (`81°` HFOV), a `20 cm` AprilTag at `50–70 m` spans only **`3–5 pixels`**, which is physically undecodable by any classical AprilTag or QR algorithm. To operate from `20–70+ m`:

1. **Above `coarse_approach_alt_m` (`12.0 m`):**
   - Upon reaching cruise altitude (`takeoff_alt_m`, e.g. `25–70 m`), `mission.py` commands SIYI A8 Mini zoom to `search_zoom_factor` (`3.0×`, configurable up to `6.0×` via `0x0F` UDP command).
   - `pose_estimator.py` automatically invalidates `solvePnP` metric depth whenever `zoom > 1.05×` (preventing wrong focal-length range estimates) and guides `following` using normalized centroid offsets while gently stepping down (`vz <= 0.5 m/s`) toward `coarse_approach_alt_m`.
   - For reliable target acquisition at `40–70+ m`, train and configure `yolo_model_path` (`train_yolov8.py` on the rover body + large `>= 1.0 m` roof marker) — classical `cv2.aruco` alone requires much lower altitude (`<= 12–15 m`) or oversized markers (`>= 1.2 m`).
2. **Below `coarse_approach_alt_m` (`<= 12.0 m`):**
   - Gimbal resets zoom to **`1.0×` calibrated geometry** so `SOLVEPNP_IPPE_SQUARE` metric 3D pose, AprilTag `36h11` decoding, and same-deck QR landing evaluation operate accurately down to `commit_height_m` (`1.2 m`) -> FC native `AUTO.LAND` / `LAND`.

---

## 3. Failsafe Rules in GPS-Denied High-Altitude Flight
- **Never `RTL` without GNSS:** Return-to-Launch requires a global home coordinate; in `vio_external` / `optical_flow_range`, loss of VIO, EKF variance blow-up (`> 1.5`), or frozen camera immediately halts setpoints and falls back to `POSCTL`/`LOITER` (or pilot `ALT_HOLD`/native `LAND`).
- **Climb Timeout Scaling:** `taking_off` timeout automatically scales with `takeoff_alt_m` (`max(25.0, takeoff_alt_m / 0.8 + 10.0)`) so `50–70 m` climbs do not false-abort.
- **Wind Penetration:** `max_follow_speed_mps` defaults to `2.5 m/s` (adjust up to vehicle envelope for high-altitude winds), with `geofence_radius_m = 150.0 m` and `max_altitude_m = 90.0 m`.
