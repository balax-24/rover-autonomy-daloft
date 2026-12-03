![Daloft Aerospace](../companion/assets/daloft-aerospace.png)

# Daloft — Office Submission & Engineering Summary

- **Release Baseline:** `companion` (Full-Envelope Companion & GCS Release)
- **Mission Scope:** Supports both **pilot-takeoff + onboard handover (`engage`)** and **autonomous `ARM -> TAKEOFF` (`auto_launch`, config-gated)**, **AprilTag (`36h11`) rover tracking** with SIYI A8 Mini gimbal + `cv2.solvePnP` 3D pose (plus optional YOLOv8 ROI detector), **same-deck QR alignment/descent** to commit height (`1.2 m`) + **FC-native `AUTO.LAND`/`LAND` handover**, and **fail-safe RC/operator manual takeover lockout**.
- **Qualification Gate:** `allow_auto_takeoff` and `allow_auto_landing` default to `false` in `config.example.json` until SITL and props-off HIL sign-off complete.

---

## Deliverables Inventory

| Artifact | Role |
|---|---|
| [`dashboard.html`](../companion/dashboard.html) | Mobile/desktop Daloft GCS console (offline logo, SVG attitude horizon, heartbeat Rx/Tx, GNSS/rangefinder/geofence/gimbal/3D-pose cards, `Auto Launch` + `Onboard Takeover` + `Manual Takeover` deck, partial geometry editor, camera HUD, `STATUSTEXT` console, fixed pass `daloft_aero`). |
| [`mission.py`](../companion/mission.py) | Full-envelope mission & safety supervisor (`idle -> arming -> taking_off -> ready_to_engage -> searching -> following -> align -> descend -> landing_native -> landed`, geofence, commit height, manual sortie latch). |
| [`inputs.py`](../companion/inputs.py) | Bidirectional MAVLink 2 bridge (`HEARTBEAT` compid `191`, stream requests, `ARM`/`TAKEOFF`/`DO_SET_MODE`/`LAND`, `DISTANCE_SENSOR`, `LOCAL_POSITION_NED`, `ATTITUDE`, `GPS_RAW_INT`, `RC_CHANNELS`, `STATUSTEXT`, `COMMAND_ACK`) + frozen-frame camera loop. |
| [`siyi_gimbal.py`](../companion/siyi_gimbal.py) | SIYI A8 Mini UDP gimbal driver (`port 37260`, CRC-16/XMODEM, `-45°`/`-90°` pitch control, zoom & attitude query). |
| [`pose_estimator.py`](../companion/pose_estimator.py) | `SOLVEPNP_IPPE_SQUARE` 3D FRD pose solver + `pupil-apriltags` nested outer/inner `36h11` + optional YOLOv8 `.pt`/`.onnx` ROI + OpenCV fallback. |
| [`tracker.py`](../companion/tracker.py) & [`navigation.py`](../companion/navigation.py) | Alpha-beta `TargetVelocityTracker`, slew-limited `VelocityPIDController`, and `ExternalNavBridge` (`ENU -> NED`, MAVLink `ODOMETRY #331`). |
| [`blackbox.py`](../companion/blackbox.py), [`replay_log.py`](../companion/replay_log.py) & [`calibrate_camera.py`](../companion/calibrate_camera.py) | `10 Hz` blackbox flight recorder, Pi 5 thermal/throttling monitor, offline log summary CLI, and checkerboard camera intrinsics calibration. |
| [`bridges/`](../companion/bridges/openvins_ros_bridge.py) | ROS 2 OpenVINS/VINS-Fusion UDP bridge (`openvins_ros_bridge.py`) and downward optical-flow bridge (`optical_flow_bridge.py`). |
| [`server.py`](../companion/server.py) | Live-first HTTP/CLI server, blackbox thread, partial SQLite geometry store, demo-in-flight guard. |
| [`qgc/`](../companion/qgc/README.md) | Reusable read-only QGroundControl mobile Fly View QML overlay (`DaloftBenchTelemetryPanel.qml`). |
| [`docs/`](OVERALL_SYSTEM.md) | Master overall doc, 5 feature specs (`docs/features/`), `SITL_GUIDE.md`, `DALOFT_SYSTEM_PLAIN_GUIDE.pdf`, working manual, QGC setup, props-off checklist. |

---

## Verification Record

| Check | Scope & Observed Result |
|---|---|
| **Companion Unit, HTTP, Geometry, Takeover, PID, Obstacle & Blackbox Suite** (`python3 -B -m unittest test_companion.MissionTests test_companion.GeometryTests test_companion.HttpTests test_companion.TakeoverTests -v`) | **22 / 22 passed** — covers `observe` & `flight` lifecycles, partial geometry (`tag_edge_mm` only), full `auto_launch` (`arm -> takeoff -> OFFBOARD -> follow -> align -> descend -> AUTO.LAND -> landed`), PID slew-rate limits, narrowing approach cone, sudden rangefinder drop latch, `OBSTACLE_DISTANCE` stop gate, geofence lockout, RC takeover latch, frozen camera rejection, SIYI CRC/attitude, `cam_to_body_frd`, and blackbox/replay + bridge transforms. |
| **Wire Protocol & OpenCV Suite (`ProtocolTests`)** | Defined in `test_companion.py` (`pymavlink` + `cv2`); run inside target Windows/Pi `.venv` before live hardware bench tests. |
| **Hardware, SITL & Field Flight** | Remaining: push repo to GitHub (`git push -u origin main`), calibrate SIYI A8 Mini lens (`calibrate_camera.py`), run PX4/ArduPilot SITL gain tuning ([SITL_GUIDE.md](SITL_GUIDE.md)), complete [`PROPS_OFF_VALIDATION.md`](PROPS_OFF_VALIDATION.md), and execute staged field flight tiers in [`ROADMAP.md`](ROADMAP.md). |
