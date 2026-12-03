# Daloft UAV — Engineering & Flight-Qualification Roadmap

This roadmap tracks progression from the current bench/SITL companion build to qualified field flight. Every stage has explicit entry prerequisites and hard exit gates; an unmet gate blocks progression to the next stage.

---

## Stage Overview

```text
[Stage 0: Software & Unit] -> [Stage 1: Props-Off Bench & HIL] -> [Stage 2: PX4 & ArduPilot SITL]
         (DONE)                         (IN PROGRESS)                        (NEXT)
                                                                                |
[Stage 5: Moving Deck] <- [Stage 4: GPS-Denied VIO/Flow] <- [Stage 3: Field Hover, Follow & Stationary Pad]
     (BLOCKED/FUTURE)              (DEFERRED)                           (GATED ON STAGE 1-2)
```

---

## Stage 0 — Core Companion Runtime, Control, Bridges, CI & GCS (Complete)
- **Scope:**
  - Bidirectional MAVLink 2 heartbeat, telemetry, `OBSTACLE_DISTANCE (#330)`, `LANDING_TARGET (#149)`, and `ODOMETRY (#331)` bridge (`PX4` & `ArduPilot`).
  - Hardware preflight gate engine (`flight_controller`, `fc_sensors`, `ekf_gnss`, `battery_reserve`, `rc_link`, `geofence_ok`, `obstacle_ok`, `camera`, `not_latched`).
  - Onboard takeover (`OFFBOARD` with `0.6 s` PX4 neutral priming; `GUIDED` for ArduPilot), optional config-gated `auto_launch`, sudden rangefinder-drop guard in `descend`, narrowing approach cone, and fail-closed manual takeover sortie latch (`authority_latched_out`).
  - `pupil-apriltags` + OpenCV `36h11` nested-tag tracking, `SOLVEPNP_IPPE_SQUARE` 3D FRD pose + optional YOLOv8 ROI, `LatestFrameGrabber`, `blake2b` frozen-frame guard, `TargetVelocityTracker` Kalman + `VelocityPIDController` slew limiter, and `calibrate_camera.py`.
  - Ready-to-run GPS-denied UDP bridges (`bridges/openvins_ros_bridge.py`, `bridges/optical_flow_bridge.py`), `10 Hz` blackbox + Pi 5 thermal monitor (`blackbox.py`, `replay_log.py`), GitHub Actions CI, Mermaid architecture docs, and non-IT plain-English PDF (`DALOFT_SYSTEM_PLAIN_GUIDE.pdf`).
  - Responsive mobile/desktop Ground Control dashboard (`dashboard.html`) and read-only QGC Fly View QML overlay (`qgc/DaloftBenchTelemetryPanel.qml`).
- **Evidence:** `22/22` companion unit/HTTP/takeover/PID/obstacle/blackbox tests + `13/13` simulation tests + JS syntax check pass; `ProtocolTests` (`pymavlink` + `cv2`) defined for target hardware `.venv`.

---

## Stage 1 — Props-Off Bench & Hardware-in-Loop (Current Focus)
- **Prerequisites (Open Inputs from `REAL_FLIGHT_PLAN.md`):**
  1. Freeze exact FC board revision, firmware release tag (`PX4 v1.14/1.15` or `ArduCopter 4.4/4.5`), and UART/USB port mapping.
  2. Qualify Pi 5 `5.1 V / 5 A+` regulator under load (`0` throttling/undervoltage flags) and verify UART back-feed protection.
  3. Measure SIYI A8 Mini RTSP codec (`H.265` vs `H.264`), glass-to-decision p95/p99 latency, and gimbal mode (`Follow`/`Lock`/`FPV`).
- **Exit Gates ([PROPS_OFF_VALIDATION.md](PROPS_OFF_VALIDATION.md)):**
  - `100%` pass on `PV-01` – `PV-10` on both PX4 and ArduPilot FCs with props physically removed.
  - Physical Pi power-pull test confirms zero FC EKF disruption and clean `HOLD`/`POSCTL`/`LOITER` behavior.
  - `ProtocolTests` pass inside target `.venv` on Windows/Pi.

---

## Stage 2 — Real PX4 & ArduPilot SITL Qualification
- **Scope:** Execute full fault-injection matrix against real PX4 Gazebo/jMAVSim SITL and ArduPilot Copter SITL binaries:
  - Handover continuity (zero step jump on `OFFBOARD`/`GUIDED` entry).
  - Zombie companion / frozen camera frame (`COM_OF_LOSS_T <= 0.5 s` on PX4; `GUID_TIMEOUT <= 1.0 s` on ArduPilot **with GCS online**).
  - RC switch takeover & stick override (`0` competing `DO_SET_MODE` packets after latch).
- **Exit Gates:** `100%` fault recovery across both stacks verified in `.ulg` and `.bin` flight logs.

---

## Stage 3 — Controlled Field Flight (GNSS-Assisted, Stationary Pad)
- **Progression Ladder (3 consecutive clean trials per tier before advancing):**
  1. **Tier A (Manual Baseline):** Pilot takeoff, hover, manual `POSCTL`/`LOITER` checks, normal landing, compass/vibration audit.
  2. **Tier B (Handover & Exit):** Stable hover -> **Onboard Takeover** -> verify `OFFBOARD`/`GUIDED` hold -> pilot RC **Manual Takeover** -> verify permanent sortie latch.
  3. **Tier C (Bounded Rover Follow):** Follow rover AprilTag under `<= 0.8 m/s` cap inside surveyed geofence; verify abort on tag loss.
  4. **Tier D (Stationary-Pad Landing):** Align over `landing_qr` above `H_commit`, hand off to native `AUTO.LAND`/`LAND` (zero companion trajectory commands after handoff), verify landing error `< 0.30 m` and `>= 25%` battery reserve.

---

## Stage 4 — GPS-Denied Navigation (Later Independent Campaign)
- **Scope:** Rigidly mounted VIO or optical-flow + downward rangefinder feeding `OdometryEstimate` contract (`SOFTWARE_PLAN.md`), calibrated extrinsics, drift envelope characterization, and independent degraded-state recovery when Pi loses power.
- **Exit Gate:** Separate HIL + tethered indoor flight sign-off (`EKF2_EV_CTRL` / `EK3_SRC1_ExtNav` verified).

---

## Stage 5 — Moving-Deck Precision Landing (Future Release)
- **Scope:** Unlock `moving_deck_descent` only after calibrated 3D deck pose/velocity estimation, rangefinder deck-clearance validation, dynamic abort corridor, and moving-target landing trials on a safe test rig.
