# Daloft — Props-Off Bench & HIL Validation Checklist

> **MANDATORY SAFETY RULE:** Remove all propellers physically before powering the flight controller or running `--control-mode flight` on a bench or test stand.

---

## 1. Test Setup
- Environment: `companion/.venv` with `pymavlink`, `pyserial`, `opencv-python`.
- Automated Closed-Loop Physics Sim (run BEFORE connecting hardware): `python3 companion/sitl_sim_test.py` (`6/6` 20 Hz scenarios).
- Pre-Flight Sign & Link Audit: `python3 companion/bench_check.py --config companion/config.local.json --stack px4 --probe-gimbal --camera-sign-check --probe-mavlink`.
- Config: Copy `config.example.json` to `config.local.json`; for indoor desk testing without GPS lock, set `"require_gps_fix": false` and `"allow_disarmed_bench_takeover": true` (must be `true`/`false` respectively for outdoor flight!).
- Operator pass: `daloft_aero`.

---

## 2. Props-Off Validation Matrix (`PV-01` – `PV-10`)

| ID | Test Case | Procedure | Pass Criteria | Result |
|---|---|---|---|---|
| **PV-01** | **Demo-in-Flight Rejection** | Run `python server.py --stack px4 --source demo --control-mode flight`. | Startup exits non-zero; fake demo is blocked in flight mode. | [ ] Pass / [ ] Fail |
| **PV-02** | **Offline Preflight Block** | Run `python server.py --stack px4` with FC & camera unplugged; click **Prepare** and **Onboard Takeover**. | Both return HTTP `409` citing missing `FC HEARTBEAT` and missing camera frames. | [ ] Pass / [ ] Fail |
| **PV-03** | **Real FC Heartbeat & Stack Match** | Connect real PX4/ArduPilot FC (or SITL); check `dashboard.html` & QGC. | `FC Heartbeat` = `CONNECTED`, `Companion HB` increments (`1 Hz`), `GPS`, `Battery`, `Attitude`, and `STATUSTEXT` match QGC; wrong `--stack` fails `flight_controller` gate. | [ ] Pass / [ ] Fail |
| **PV-04** | **Auth & Partial Geometry** | Send `POST /api/mission` with wrong pass; save only `AprilTag Edge = 200 mm` leaving other 4 fields empty. | Wrong pass returns `403`; partial save returns `200` and persists `{"tag_edge_mm": 200}`; `Prepare` starts cleanly. | [ ] Pass / [ ] Fail |
| **PV-05** | **Frozen Camera Frame Guard** | Feed static identical RTSP/image frames for `> 1.5 s` during active tracking. | `CAM: FROZEN` badge appears, `camera` gate fails, setpoints halt immediately, and companion latches/aborts. | [ ] Pass / [ ] Fail |
| **PV-06** | **AprilTag + Same-Deck QR Handover** | Present `36h11` ID `0` -> `following`; present `DALOFT-ROVER-DECK` QR **without** tag -> ignored; present both -> `landing_review`. | Bounded velocity setpoint active in `following`; `landing_review` holds `(0, 0, 0)` with `moving_deck_descent` locked `false`. | [ ] Pass / [ ] Fail |
| **PV-07** | **Onboard Takeover (`OFFBOARD`/`GUIDED`)** | Pass all preflight gates, click **Onboard Takeover** (`engage`). | PX4 primes neutral setpoints (`0.6 s`) before `DO_SET_MODE(OFFBOARD)`; ArduPilot enters `GUIDED`; `COMMAND_ACK` shows `ACCEPTED`; `control_owner = companion_onboard`. | [ ] Pass / [ ] Fail |
| **PV-08** | **RC Switch Manual Takeover Latch** | While in `companion_onboard`, flip physical RC switch to `POSCTL`/`LOITER` (and toggle back!). | Within `< 100 ms` of mode change, companion transitions to `manual_takeover`, halts all setpoints (`active: false`), sends **zero** `DO_SET_MODE` retries, and stays locked even if switch flips back. | [ ] Pass / [ ] Fail |
| **PV-09** | **Armed Reset-Latch Block** | While `armed == true` and latched, click **Reset Latch**; then disarm and click **Reset Latch**. | Blocked (`409`) while armed; clears to `idle` only after confirmed `DISARMED`. | [ ] Pass / [ ] Fail |
| **PV-10** | **Observe-Only Zero-TX & Pi Power Pull** | Run `--control-mode observe` and check wire capture; in `flight` mode physically pull Pi USB/BEC power during active control. | `observe` emits `0` MAVLink bytes; Pi power pull leaves FC EKF intact and FC executes native `COM_OF_LOSS_T`/`GUID_TIMEOUT` recovery. | [ ] Pass / [ ] Fail |

---

## 3. Bench Sign-Off

| Field | Value |
|---|---|
| Date / Engineer / Safety Pilot | |
| Stack & Exact Firmware Tag (`PX4` / `ArduPilot`) | |
| FC Hardware & Telemetry Endpoint | |
| Camera URI / Resolution / Measured Latency | |
| Outcome (`PASS` for Stage 2 SITL / `FAIL`) | |
