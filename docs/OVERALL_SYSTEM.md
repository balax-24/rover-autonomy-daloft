# Daloft UAV Mission — Overall System Reference

## 1. Mission & Capabilities Summary
Daloft is a dual-autopilot (`PX4` and `ArduPilot Copter`) companion architecture for Raspberry Pi 5 + SIYI A8 Mini Ethernet gimbal camera.

**Supported Flight Situations:**
1. **Bench / Props-Off Passive Observation (`--control-mode observe`):** Zero MAVLink TX; monitors FC telemetry, camera freshness, AprilTag + same-deck QR detection, and partial deck geometry.
2. **Pilot Takeoff -> Onboard Takeover (`engage`):** Pilot arms and hovers manually; companion streams `0.6 s` neutral priming (`PX4`) and transitions to `OFFBOARD` / `GUIDED` upon FC `HEARTBEAT` confirmation.
3. **Full Autonomous Launch (`auto_launch`, when `allow_auto_takeoff=true`):** Companion runs all hardware preflight gates, commands `ARM` + `NAV_TAKEOFF` to `takeoff_alt_m`, then hands over to `OFFBOARD` / `GUIDED`.
4. **Rover Tracking (`following`):** Uses SIYI A8 Mini (`-45°`) + `cv2.solvePnP` 3D FRD pose (via classical `cv2.aruco` `36h11` or optional YOLOv8 ROI model) for bounded horizontal tracking while enforcing `min_follow_alt_m` and `geofence_radius_m`.
5. **Deck Alignment, Descent & Native Landing (`align -> descend -> landing_native -> landed` when `allow_auto_landing=true`):** Pitches SIYI gimbal to `-90°` nadir, aligns over `landing_qr`, descends at `<= 0.35 m/s` down to `commit_height_m` (`1.2 m` via `DISTANCE_SENSOR` rangefinder), and hands off one-way to FC-native `AUTO.LAND` / `LAND` (never disarming in air).
6. **All Faults & Offboard Manual Takeover:** RC mode-switch override, operator `Offboard Manual Takeover`, geofence breach, frozen camera frame (`blake2b`), sensor/battery fault, or FC disconnect immediately halts setpoints and latches `authority_latched_out = True` until disarmed on the ground (`reset_latch`).

---

## 2. Document Map

| Document | Audience & Purpose |
|---|---|
| [DALOFT_SYSTEM_PLAIN_GUIDE.pdf](DALOFT_SYSTEM_PLAIN_GUIDE.pdf) | **Plain-English visual PDF guide for non-technical readers** — explains hardware roles, flight story, safety rules, and current readiness without code jargon. |
| [DALOFT_Illustrated_Mission_Brief.pdf](DALOFT_Illustrated_Mission_Brief.pdf) & [DALOFT_Presenter_Notes.md](DALOFT_Presenter_Notes.md) | Visual executive briefing PDF and 5-minute walkthrough presenter notes. |
| [SITL_GUIDE.md](SITL_GUIDE.md) | **PX4/ArduPilot SITL, `calibrate_camera.py`, `bridges/` (OpenVINS & Optical Flow), and `replay_log.py` tuning workflow.** |
| [ARCHITECTURE.md](ARCHITECTURE.md) | End-to-end architecture, state machine, preflight gates, and PX4 vs. ArduPilot contract. |
| [WORKING_GUIDE.md](WORKING_GUIDE.md) | Step-by-step setup, config flags, SITL/real-drone workflow, and troubleshooting. |
| [features/MAVLINK_AND_HEARTBEAT.md](features/MAVLINK_AND_HEARTBEAT.md) | MAVLink 2 bidirectional heartbeat, stream intervals, `STATUSTEXT`, `COMMAND_ACK`, and sensor masks. |
| [features/TAKEOVER_AND_FAILSAFE.md](features/TAKEOVER_AND_FAILSAFE.md) | `auto_launch`, `engage`, `align/descend/landing_native`, geofence, RC takeover, and sortie latch. |
| [features/HIGH_ALT_GPS_DENIED.md](features/HIGH_ALT_GPS_DENIED.md) | `20–70+ m` flight envelope, GPS-denied `vio_external`/`optical_flow_range` takeoff, `ODOMETRY #331`, and coarse-to-fine SIYI zoom. |
| [features/VISION_AND_GEOMETRY.md](features/VISION_AND_GEOMETRY.md) | SIYI A8 Mini UDP gimbal driver, `solvePnP` 3D pose, optional YOLOv8 ROI, frozen-frame guard, and SQLite geometry. |
| [features/GCS_DASHBOARD_AND_API.md](features/GCS_DASHBOARD_AND_API.md) | Web GCS UI (`dashboard.html`), fixed `daloft_aero` pass, and HTTP REST contract. |
| [QGC_SETUP.md](QGC_SETUP.md) | QGroundControl setup alongside the companion, parameter audit, and `.ulg`/`.bin` log export. |
| [PROPS_OFF_VALIDATION.md](PROPS_OFF_VALIDATION.md) | Props-off bench & HIL test checklist (`PV-01` – `PV-10`) and sign-off sheet. |
| [MOBILE_AND_CALIBRATION.md](MOBILE_AND_CALIBRATION.md) | Mobile ergonomics, A8 Mini zoom/calibration, and deck/altitude measurements. |
| [OFFICE_SUBMISSION.md](OFFICE_SUBMISSION.md) | Executive engineering summary, deliverables inventory, and verification status. |
| [OPEN_SOURCE_INTEGRATIONS.md](OPEN_SOURCE_INTEGRATIONS.md) | Open-source GitHub repositories and integrated algorithms (`pupil-apriltags`, `Nadir`, `MLLCV`, `siyi_sdk`, `open_vins`, `vision_to_mavros`). |
| [ROADMAP.md](ROADMAP.md) | Program roadmap from Stage 0 (unit) to Stage 5 (moving-deck landing). |
