# Daloft Aerospace — Autonomous Rover-Following & Deck-Landing UAV Stack

[![Daloft Verification CI](https://github.com/balax-24/rover-autonomy-daloft/actions/workflows/ci.yml/badge.svg)](https://github.com/balax-24/rover-autonomy-daloft/actions/workflows/ci.yml)

**About:** Companion-computer autonomy stack (pre-hardware-validation) for **Raspberry Pi 5 / Pi 3 + SIYI A8 Mini gimbal camera**, supporting both **PX4 (`OFFBOARD` / `AUTO.LAND`)** and **ArduPilot Copter (`GUIDED` / `LAND`)**. Designed for high-altitude (`20–70+ m`) autonomous takeoff, GPS-denied visual navigation (`OpenVINS` / optical flow + rangefinder), `AprilTag 36h11` moving-rover velocity matching, cone-guarded QR deck descent (`DESC`), and fail-closed human takeover safety.

> **Current Release Posture:** All core companion software, 20 Hz closed-loop simulation physics checks (`6/6`), and regression suites (`22/22`) are complete and passing. Live moving-deck descent remains **locked (`allow_auto_landing: false`)** in `config.example.json` until props-off bench checks ([docs/PROPS_OFF_VALIDATION.md](docs/PROPS_OFF_VALIDATION.md)), camera calibration, and staged outdoor flights pass on the target airframe.

---

## Bring-up order and known limits

Only Gazebo/SITL has been run so far; nothing here is flight-proven. Suggested order: props-off bench
(`bench_check.py`, gimbal tilt test, camera latency/zoom checks) -> CUAV X7 Plus on PX4 with GNSS
(`nav_mode: gnss`) -> GPS-denied with real VIO or an FC-attached flow sensor + rangefinder -> Kite H7.

- **GPS-denied needs a horizontal position/velocity source for the FC** (VIO into `ODOMETRY`, or flow + rangefinder on the FC). Vision of the tag alone cannot hold PX4 `OFFBOARD` velocity control. `bridges/optical_flow_bridge.py` is bench-only.
- **Raspberry Pi:** Pi 5 is the flight target. Pi 3 is supported at reduced resolution (`detect_width`, `quad_decimate`); expect roughly 10 m detection range with a 0.5 m tag and a lower frame rate. Preflight blocks below `min_camera_fps`.
- **Zoom is disabled by default** (`search_zoom_factor: 1.0`): digital zoom turns off metric pose and its state is not read back from the gimbal.
- **Landing on a moving rover:** plain PX4 `AUTO.LAND` does not follow the rover. Set `precision_landing: true` (PX4 `AUTO.PRECLAND`, needs `PLD_*` params) or ArduPilot `PLND_*` and verify in SITL first.
- **Tag loss** holds position and re-acquires for `reacquire_timeout_s` before handing back to the pilot. Failure fallback is `ALTCTL`/`ALT_HOLD` when not on GNSS.
- See [docs/AUDIT_REPORT.md](docs/AUDIT_REPORT.md) for the full review and open items.

---

## Key Capabilities & Mission Sequence (`ARM -> DESC -> LAND`)

1. **Pre-Flight Safety Gating (`idle`):** Verifies live FC `HEARTBEAT`, autopilot stack match (`px4` / `ardupilot`), healthy IMU/EKF/GNSS or external VIO/flow odometry, battery reserve, RC receiver link, geofence bounds, obstacle LiDAR (`OBSTACLE_DISTANCE #330`), and fresh unfrozen camera frames (`blake2b`).
2. **Takeoff & High-Altitude Envelope (`arming -> taking_off -> searching`):** Supports pilot manual hover takeover (`engage`) or config-gated autonomous climb (`auto_launch`), pitching SIYI gimbal to `-45°` and engaging `3×` search zoom above `coarse_approach_alt_m` (`12 m`).
3. **Kalman + Anti-Windup Moving-Rover Follow (`following`):** Uses `pupil-apriltags` nested outer/inner tags (`solvePnP` 3D FRD pose) + a latency-compensated 3-axis Constant-Velocity Kalman Filter (`tracker.py`) + slew-limited anti-windup PID + ego-velocity feedforward to smoothly match rover speed while descending into `1×` QR decoding range.
4. **Align & Precision Descent (`align -> DESC / descend -> landing_native -> landed`):** Pitches SIYI gimbal to `-90°` nadir (`1×` calibrated), centers `< 0.30 m` over `landing_qr`, descends at bounded speed (`max_descent_speed_mps`) inside a narrowing safety cone (`max(0.35, agl * 0.28)`), halts instantly on sudden rangefinder drops (`>= 1.2 m`) or obstacles (`< 1.8 m`), streams passive `LANDING_TARGET (#149)` precision-landing beacons through `commit_height_m` (`1.2 m`), and hands touchdown cleanly to native FC `AUTO.LAND` / `LAND`.
5. **Fail-Closed Manual Takeover Lockout (`manual_takeover`):** Physical RC switch override, stale/frozen camera, EKF/VIO loss, or geofence violation halts velocity setpoints immediately and locks companion authority (`authority_latched_out`) until disarmed on the ground.

---

## Repository Map

| Path | Purpose | Status |
|---|---|---|
| [`start_daloft.bat`](start_daloft.bat) | **One-Click Windows Launcher** — auto-creates `.venv`, copies `config.local.json`, and launches PX4, ArduPilot, Demo, Bench Audit, or SITL Tests. | Ready |
| [`companion/`](companion/) | **Primary Companion & GCS Runtime** — MAVLink 2 bridge (`20 Hz`), AprilTag + QR + YOLOv8 pipeline, 6-state KF + anti-windup PID, VIO/flow UDP bridges, `10 Hz` blackbox logger, pre-flight `bench_check.py`, and Ground Control web UI. | Active Release |
| [`docs/`](docs/) | System architecture, feature specs, field & SITL guides, QGC setup, props-off validation checklist, roadmap, and plain-English PDF briefs. | Active Docs |
| [`companion/qgc/`](companion/qgc/) | Reusable read-only QGroundControl mobile Fly View QML overlay (`DaloftBenchTelemetryPanel.qml`) + pinned-version guide. | Active Component |
| [`training/`](training/) | Two-class (`rover_apriltag`, `landing_qr`) YOLOv8 training & export pipeline (`train_yolov8.py`, `run_training_yolov8.bat`) for NVIDIA GPU hosts. | Training Tooling |
| [`docs/ROADMAP.md`](docs/ROADMAP.md) | Staged engineering roadmap from bench props-off -> SITL -> field hover -> GNSS follow -> GPS-denied & moving deck. | Planning |
| [`docs/REAL_FLIGHT_PLAN.md`](docs/REAL_FLIGHT_PLAN.md) | Jointly reconciled real-flight safety plan, failure recovery matrix, and release criteria. | Safety Spec |
| [`docs/REAL_FLIGHT_REVIEW.md`](docs/REAL_FLIGHT_REVIEW.md) | Independent engineering design review (`F-01` – `F-09`) challenging handover, zombie heartbeats, descent, and PX4/ArduPilot deltas. | Design Review |
| [`docs/SOFTWARE_PLAN.md`](docs/SOFTWARE_PLAN.md) | Original software architecture, latency targets, GPS-denied odometry contract, and dataset spec. | Architecture Spec |
| [`CONTRIBUTING.md`](CONTRIBUTING.md), [`SECURITY.md`](SECURITY.md), [`LICENSE`](LICENSE) | Engineering workflow, safety invariants, vulnerability reporting, and proprietary license. | Governance |

---

## Quick Start

### Windows (One-Click `.bat`)
Double-click [`start_daloft.bat`](start_daloft.bat) (or run from PowerShell):
```powershell
.\start_daloft.bat px4        # Live PX4 flight/bench mode (:8080)
.\start_daloft.bat ardupilot  # Live ArduPilot flight/bench mode (:8080)
.\start_daloft.bat demo       # Passive UI demo (zero MAVLink TX)
.\start_daloft.bat check      # Pre-flight hardware & FRD sign check (props off)
.\start_daloft.bat test       # Unit + 20 Hz closed-loop SITL physics suite
```

### Linux / Raspberry Pi 5 (`companion/` Runtime & GCS)

```sh
cd companion
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt

# 1. Edit config.example.json -> config.local.json (telemetry endpoint, baud, camera RTSP URL or index)
# 2. Launch real-hardware GCS (defaults to --source live --control-mode flight; set a private DALOFT_TOKEN before using --bind 0.0.0.0)
python server.py --stack px4 --config config.local.json --bind 0.0.0.0 --port 8080
```

- Open `http://127.0.0.1:8080` (or `http://<pi-ip>:8080` on your isolated test network).
- Use `--stack ardupilot` for ArduPilot Copter.
- Use `--control-mode observe` for strictly passive read-only bench observation (zero MAVLink TX).
- Run all software checks: `python -B -m unittest -v` and `python -B sitl_sim_test.py` inside `companion/`.

---

## Contributors & Maintainers

- **Balaharish S** ([@balax-24](https://github.com/balax-24)) — UAV Intern (Daloft Aerospace).
- **Dhiraj J S** ([@DHIRAJ-J-S](https://github.com/DHIRAJ-J-S)) — UAV Intern (Daloft Aerospace).

### Suggested GitHub "About" Sidebar Metadata
- **Description:** `Autonomous PX4/ArduPilot Raspberry Pi 5 companion stack for high-altitude (20-70m+) GPS-denied flight, AprilTag moving-rover tracking, cone-guarded QR descent, and fail-safe takeover.`
- **Topics:** `px4` · `ardupilot` · `mavlink` · `apriltag` · `raspberry-pi-5` · `siyi-a8-mini` · `autonomous-drone` · `precision-landing` · `kalman-filter` · `computer-vision`

---

## Documentation Index

- **Overall System:** [docs/OVERALL_SYSTEM.md](docs/OVERALL_SYSTEM.md)
- **Architecture:** [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- **Field & Bench Working Guide:** [docs/WORKING_GUIDE.md](docs/WORKING_GUIDE.md)
- **Feature Specs:**
  - [MAVLink 2 & Heartbeat Bridge](docs/features/MAVLINK_AND_HEARTBEAT.md)
  - [Onboard Takeover, Manual Takeover & Failsafe](docs/features/TAKEOVER_AND_FAILSAFE.md)
  - [Vision, Frozen-Frame Guard & Geometry Store](docs/features/VISION_AND_GEOMETRY.md)
  - [GCS Dashboard & HTTP API](docs/features/GCS_DASHBOARD_AND_API.md)
- **QGC & Validation:** [QGC Setup](docs/QGC_SETUP.md) | [Props-Off Validation](docs/PROPS_OFF_VALIDATION.md) | [Mobile & Calibration](docs/MOBILE_AND_CALIBRATION.md) | [Office Submission](docs/OFFICE_SUBMISSION.md)


---

## System Architecture Diagram

```mermaid
flowchart TB
  subgraph ROVER["Moving Rover Deck"]
    TAGS["AprilTag 36h11 Outer + Inner + Deck QR"]
  end

  subgraph AIRFRAME["UAV Airframe Sensors & Autopilot"]
    SIYI["SIYI A8 Mini Gimbal Camera (RTSP + UDP Tilt/Zoom)"]
    LIDAR["Downward Rangefinder + Obstacle LiDAR (#330)"]
    VIO["VIO / Optical-Flow Bridge (bridges/ -> UDP :14600)"]
    FC["Flight Controller (PX4 / ArduPilot Copter)"]
  end

  subgraph PI5["Raspberry Pi 5 Companion (companion/)"]
    CAM["vision.py + gimbal.py + calibrate_camera.py"]
    TRACK["tracker.py (TargetVelocityTracker + VelocityPIDController)"]
    NAV["navigation.py (ExternalNavBridge -> MAVLink ODOMETRY #331)"]
    MISS["mission.py (Safety Gates, Geofence, Approach Cone, Failsafe Latch)"]
    MAV["inputs.py (MAVLink 2 Bidirectional Bridge + LANDING_TARGET #149)"]
    LOG["blackbox.py + replay_log.py (10 Hz Logs + Pi5 Thermal Guard)"]
    HTTP["server.py (HTTP GCS API + Auth Token)"]
  end

  subgraph PILOT["Pilot & Operator"]
    GCS["dashboard.html (Mobile / Browser GCS HUD)"]
    RC["RC Transmitter (Hardware Takeover Switch)"]
  end

  TAGS -->|"Optical View (1x-6x Zoom)"| SIYI
  SIYI -->|"RTSP Video + Gimbal UDP :37260"| CAM
  CAM -->|"3D Pose (Body FRD)"| TRACK
  TRACK -->|"Target Velocity + Smoothed Error"| MISS
  VIO -->|"Local Odometry JSON"| NAV
  NAV -->|"ODOMETRY #331"| MAV
  LIDAR -->|"DISTANCE_SENSOR / OBSTACLE_DISTANCE"| MAV
  FC <-->|"MAVLink 2 Heartbeat + Telemetry + Vel Setpoints"| MAV
  MAV <--> MISS
  MISS --> LOG
  MISS <--> HTTP
  HTTP <-->|"Live JSON + Preview + Actions"| GCS
  RC -->|"Hardware Mode Override -> Latch Out"| FC
```

## Non-IT Overview & Field Guides

- **Plain-English System Guide (Non-IT PDF):** [docs/DALOFT_SYSTEM_PLAIN_GUIDE.pdf](docs/DALOFT_SYSTEM_PLAIN_GUIDE.pdf)
- **SITL, Calibration & Blackbox Tuning Guide:** [docs/SITL_GUIDE.md](docs/SITL_GUIDE.md)
