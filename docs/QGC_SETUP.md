# Daloft — QGroundControl (QGC) Integration & Bench Setup

Run QGroundControl alongside the Daloft GCS (`dashboard.html`) and/or embed the read-only Fly View QML panel ([`../qgc/`](../companion/qgc/README.md)). QGC retains full native vehicle configuration, prearm audit, and manual GCS supervision.

---

## 1. Telemetry & MAVLink 2 Routing Topology

- **Direct RC:** Bind the pilot RC transmitter directly to the FC receiver (independent of Pi 5, Wi-Fi, and QGC).
- **Routing (`udpin` / `mavlink-router` / Dual UART):**
  - **Bench / Pi + QGC simultaneously:** Run `mavlink-router` (or QGC MAVLink forwarding) so QGC receives UDP `14550` and Daloft companion connects via `udpin:0.0.0.0:14540` (or serial `/dev/ttyAMA0` on Pi while QGC connects over telemetry radio).
  - Companion transmits its own `HEARTBEAT` using `srcComponent = 191` (`MAV_COMP_ID_ONBOARD_COMPUTER`), preventing ID collisions with the FC (`compid 1`) and QGC (`compid 190`/`255`).

---

## 2. QGC Parameter Audit Before Enabling `--control-mode flight`

| Check | PX4 (in QGC) | ArduPilot Copter (in QGC) |
|---|---|---|
| **Firmware & Frame** | Pin exact PX4 release; propellers **removed** for bench checks. | Pin exact ArduCopter release; propellers **removed** for bench checks. |
| **Companion UART / Baud** | `MAV_SYS_ID = 1`, `MAV_1_CONFIG = TELEM2`, `SER_TEL2_BAUD = 921600`, `MAV_1_MODE = Onboard`. | `SYSID_THISMAV = 1`, `SERIAL2_PROTOCOL = 2` (MAVLink 2), `SERIAL2_BAUD = 921`. |
| **Offboard / Guided Loss** | Set `COM_OF_LOSS_T <= 0.5 s` and verify `COM_OBL_RC_ACT` (`Position`/`Hold`/`Land`). | Set `GUID_TIMEOUT <= 1.0 s`; remember ArduPilot stops moving but **stays in `GUIDED`** on timeout. |
| **Pilot Takeover** | Verify `COM_RC_OVERRIDE` (stick override) AND physical RC mode switch (`POSCTL` / `ALTCTL`). | Brief pilots that sticks are ignored in `GUIDED`; physical RC mode switch (`LOITER` / `ALT_HOLD`) is **mandatory**. |
| **EKF Isolation (Stage 1–3)** | Verify `EKF2_EV_CTRL = 0` (onboard GNSS+IMU+Baro+Mag only; no Pi EKF dependency). | Verify `EK3_SRC1_*` uses onboard GNSS+IMU+Baro+Mag only. |
| **Bench-Only Disarmed Switch** | For indoor props-off `OFFBOARD` mode-switch tests without RC/GPS, check `COM_RCL_EXCEPT` / `COM_ARM_WO_GPS` temporarily and restore before flight! | Verify `GUIDED` entry on bench; restore any bench-only `ARMING_CHECK` overrides before flight. |

---

## 3. Simultaneous Operation & Log Verification

1. Open QGC and verify `Connected`, healthy IMU/compass/GPS, and zero critical prearm errors.
2. Start `server.py --stack px4 --config config.local.json` (or `--stack ardupilot`).
3. Verify `dashboard.html` mirrors QGC `Armed`, `Mode`, `Battery`, `GPS Fix`, and `FC Log` (`STATUSTEXT`) messages.
4. Test **Onboard Takeover** -> verify QGC announces `OFFBOARD` / `GUIDED` mode change -> flip RC mode switch to `POSCTL` / `LOITER` -> verify QGC returns to pilot mode and Daloft locks into `LATCHED MANUAL`.
5. Export **`.ulg` (PX4)** or **`.bin` (ArduPilot)** via QGC and inspect `commander_state` / `MODE` / `ATT` / `LPSP` logs alongside companion events.
