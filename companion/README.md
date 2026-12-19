# Daloft Rover Mission Companion (Companion Stack)

Engineering release for Raspberry Pi 5 + SIYI A8 Mini (`PX4` and `ArduPilot Copter`) featuring bidirectional MAVLink 2 heartbeat/telemetry, hardware preflight gates, AprilTag (`36h11`) moving-rover tracking, same-deck QR landing evaluation, autonomous onboard takeover (`OFFBOARD` / `GUIDED`), and fail-safe manual takeover lockout.

> **Qualification Status:** Bench- and SITL-ready for telemetry, preflight gating, onboard takeover, and manual takeover lockout. **Moving-deck live descent remains locked (`moving_deck_descent: false`)** until airframe qualification and staged flight tests in [`../docs/ROADMAP.md`](../docs/ROADMAP.md) and [`../docs/REAL_FLIGHT_PLAN.md`](../docs/REAL_FLIGHT_PLAN.md) pass.

---

## Quick Start (Real Hardware / SITL)

```sh
cd companion
python3 -m venv .venv
. .venv/bin/activate        # Windows PowerShell: .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python -B -m unittest -v

# Edit config.example.json -> config.local.json (set telemetry port/UDP and camera RTSP or "0")
python server.py --stack px4 --config config.local.json --bind 0.0.0.0 --port 8080
```

- Use `--stack ardupilot` for ArduPilot Copter.
- Use `--control-mode observe` for strictly passive read-only observation (zero MAVLink TX).
- Operator pass (`X-Daloft-Token`) is the `DALOFT_TOKEN` env var. The built-in `daloft_aero` default is for localhost/SITL only; the server refuses it on a network bind for real flight.
- `--source demo` is permitted **only** with `--control-mode observe`; `--control-mode flight` always enforces live hardware preflight checks.

---

## Documentation Suite

- **Non-IT Plain-English PDF Guide:** [docs/DALOFT_SYSTEM_PLAIN_GUIDE.pdf](../docs/DALOFT_SYSTEM_PLAIN_GUIDE.pdf)
- **Overall System:** [docs/OVERALL_SYSTEM.md](../docs/OVERALL_SYSTEM.md)
- **SITL, Calibration & Blackbox Tuning Guide:** [docs/SITL_GUIDE.md](../docs/SITL_GUIDE.md)
- **Working & Troubleshooting Guide:** [docs/WORKING_GUIDE.md](../docs/WORKING_GUIDE.md)
- **Architecture:** [docs/ARCHITECTURE.md](../docs/ARCHITECTURE.md)
- **Feature Specifications:**
  - [MAVLink 2 & Heartbeat Bridge](../docs/features/MAVLINK_AND_HEARTBEAT.md)
  - [Onboard Takeover, Manual Takeover & Failsafe](../docs/features/TAKEOVER_AND_FAILSAFE.md)
  - [High-Altitude (`20–70+ m`) & GPS-Denied Navigation](../docs/features/HIGH_ALT_GPS_DENIED.md)
  - [Vision, Frozen-Frame Guard & Geometry Store](../docs/features/VISION_AND_GEOMETRY.md)
  - [GCS Dashboard & HTTP API](../docs/features/GCS_DASHBOARD_AND_API.md)
- **QGC, Props-Off & Office Submission:**
  - [QGC Setup](../docs/QGC_SETUP.md) | [QGC Mobile QML Overlay](qgc/README.md)
  - [Props-Off Validation Checklist](../docs/PROPS_OFF_VALIDATION.md)
  - [Mobile & Calibration Guide](../docs/MOBILE_AND_CALIBRATION.md)
  - [Open-Source Integrations](../docs/OPEN_SOURCE_INTEGRATIONS.md)
  - [Office Submission Summary](../docs/OFFICE_SUBMISSION.md)
