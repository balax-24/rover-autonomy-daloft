# Daloft Aerospace — Autonomous Rover-Following & Deck-Landing UAV Stack

[![Daloft Verification CI](https://github.com/balax-24/rover-autonomy-daloft/actions/workflows/ci.yml/badge.svg)](https://github.com/balax-24/rover-autonomy-daloft/actions/workflows/ci.yml)

A multi-autopilot (`PX4` & `ArduPilot Copter`) companion architecture for Raspberry Pi 5 + SIYI A8 Mini gimbal camera, covering **AprilTag (`36h11`) moving-rover tracking**, **same-deck QR landing evaluation**, **bidirectional MAVLink 2 telemetry & heartbeat**, **onboard autonomous takeover (`OFFBOARD` / `GUIDED`)**, and **fail-safe manual takeover lockout**.

> **Current Release Posture:** The `companion` companion stack is **bench- and SITL-ready for telemetry, hardware preflight gating, onboard takeover, and manual takeover lockout**. Live moving-deck descent remains **locked (`moving_deck_descent: false`)** until airframe qualification, optical latency benchmarking, and staged flight gates in [docs/REAL_FLIGHT_PLAN.md](docs/REAL_FLIGHT_PLAN.md) pass.

---

## Repository Map

| Path | Purpose | Status |
|---|---|---|
| [`companion/`](companion/) | **Primary Companion & GCS Runtime** — MAVLink 2 telemetry/control bridge, AprilTag + QR vision pipeline, preflight & takeover state machine, mobile/desktop Ground Control web UI, blackbox logger, and VIO/flow bridges. | Active Release |
| [`docs/`](docs/) | System architecture, feature specs, field & SITL guides, QGC setup, props-off validation checklist, flight-readiness roadmap, and plain-English PDF brief. | Active Docs |
| [`companion/qgc/`](companion/qgc/) | Reusable read-only QGroundControl mobile Fly View QML overlay (`DaloftBenchTelemetryPanel.qml`) + pinned-version guide. | Active Component |
| [`training/`](training/) | Two-class (`rover_apriltag`, `landing_qr`) YOLOv8 training & export pipeline (`train_yolov8.py`, `run_training_yolov8.bat`) for NVIDIA GPU hosts. | Training Tooling |
| [`docs/ROADMAP.md`](docs/ROADMAP.md) | Staged engineering roadmap from bench props-off -> SITL -> field hover -> GNSS follow -> GPS-denied & moving deck. | Planning |
| [`docs/REAL_FLIGHT_PLAN.md`](docs/REAL_FLIGHT_PLAN.md) | Jointly reconciled real-flight safety plan, failure recovery matrix, and release criteria. | Safety Spec |
| [`docs/REAL_FLIGHT_REVIEW.md`](docs/REAL_FLIGHT_REVIEW.md) | Independent engineering design review (`F-01` – `F-09`) challenging handover, zombie heartbeats, descent, and PX4/ArduPilot deltas. | Design Review |
| [`docs/SOFTWARE_PLAN.md`](docs/SOFTWARE_PLAN.md) | Original software architecture, latency targets, GPS-denied odometry contract, and dataset spec. | Architecture Spec |
| [`CONTRIBUTING.md`](CONTRIBUTING.md), [`SECURITY.md`](SECURITY.md), [`LICENSE`](LICENSE) | Engineering workflow, safety invariants, vulnerability reporting, and proprietary license. | Governance |

---

## Quick Start (`companion/` Runtime & GCS)

```sh
cd companion
python3 -m venv .venv
# Linux / Raspberry Pi: . .venv/bin/activate
# Windows PowerShell:  .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt

# 1. Edit config.example.json (telemetry endpoint, baud, camera RTSP URL or index)
# 2. Launch real-hardware GCS (defaults to --source live --control-mode flight, fixed pass: daloft_aero)
python server.py --stack px4 --config config.example.json --bind 0.0.0.0 --port 8080
```

- Open `http://127.0.0.1:8080` (or `http://<pi-ip>:8080` on your isolated test network).
- Use `--stack ardupilot` for ArduPilot Copter.
- Use `--control-mode observe` for strictly passive read-only bench observation (zero MAVLink TX).
- Run unit tests: `python -B -m unittest -v` inside `companion/`.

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
