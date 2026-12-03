# Feature Spec: Bidirectional MAVLink 2 Bridge & Heartbeat Supervision

**Source Module:** [`inputs.py`](../../companion/inputs.py), [`mission.py`](../../companion/mission.py)

## 1. Purpose
Establish a deterministic, dual-stack (`PX4` and `ArduPilot Copter`) MAVLink 2 link over UDP (`udpin`, `udpout`), TCP (`tcp`), or serial UART (`/dev/tty*`, `COM*`), supporting both strictly passive bench observation (`--control-mode observe`) and active real-drone heartbeat/takeover (`--control-mode flight`).

## 2. Companion & Flight-Controller Heartbeats

| Direction | Component ID | Rate | Payload & Behavior |
|---|---|---|---|
| **FC -> Companion (RX)** | `1` (`MAV_COMP_ID_AUTOPILOT1`) | `>= 1 Hz` | Filtered by `settings["system_id"]` and `srcComponent == 1`. Maps `autopilot == 12` to `"px4"` and `autopilot == 3` to `"ardupilot"`. Extracts `armed` (`base_mode & 128`), `mode` (`mavutil.mode_string_v10`), and `system_status` (`MAV_STATE`). |
| **Companion -> FC (TX)** | `191` (`MAV_COMP_ID_ONBOARD_COMPUTER`) | `1.0 Hz` | Sent **only** when `--control-mode flight` is active (`MAV_TYPE_ONBOARD_CONTROLLER = 18`, `MAV_AUTOPILOT_INVALID = 8`, `MAV_STATE_ACTIVE = 4`). Increments `companion_hb_count`. |

> **Observe Mode Guarantee:** When `--control-mode observe` is selected, `telemetry_loop` never calls any MAVLink send method, ensuring zero wire replies on UDP/serial ports.

## 3. Telemetry Stream Requests & Parsed Messages

Upon receiving the first valid FC `HEARTBEAT` in `flight` mode, `_request_telemetry_streams` issues `MAV_CMD_SET_MESSAGE_INTERVAL` (`511`) (plus legacy `request_data_stream_send` on ArduPilot) for:

| MAVLink Message | ID | Requested Rate | Extracted State in `Mission` |
|---|---|---|---|
| `SYS_STATUS` | `1` | `2 Hz` | `battery_v`, `battery_pct`, `CRITICAL_SENSOR_MASK` (`0x17`: gyro, accel, mag, baro), `RC_RECEIVER_SENSOR_BIT` (`1 << 16`) |
| `GPS_RAW_INT` | `24` | `2 Hz` | `gps_fix` (`0..6`), `gps_satellites`, `gps_hdop` (`eph / 100`) |
| `ATTITUDE` | `30` | `10 Hz` | `roll_deg`, `pitch_deg`, `yaw_deg` (drives GCS horizon SVG) |
| `LOCAL_POSITION_NED` | `32` | `10 Hz` | `altitude_m` (`-z`), `groundspeed_mps`, `vz_mps` |
| `RC_CHANNELS` | `65` | `5 Hz` | `rc_rssi`, `rc_chancount` |
| `EXTENDED_SYS_STATE` | `245` | `2 Hz` | `landed_state` (`unknown`, `on_ground`, `in_air`, `takeoff`, `landing`) |
| `STATUSTEXT` | `253` | Event | Recorded in `fc_messages` (severity `<= 4` also mirrored into `events`) |
| `COMMAND_ACK` | `77` | Event | Records `last_ack` (`ACCEPTED`, `TEMPORARILY_REJECTED`, `DENIED`, `FAILED`, etc.) |

## 4. Hardware Preflight Gates Driven by Telemetry

- `flight_controller`: FC `HEARTBEAT` age `<= telemetry_timeout_s` (`2.5 s`) and observed stack equals configured `--stack`.
- `fc_sensors`: `system_status` is not `CRITICAL`/`EMERGENCY`/`POWEROFF`/`TERMINATING` (`5..8`) and `CRITICAL_SENSOR_MASK` bits are healthy.
- `ekf_gnss`: Fresh `GPS_RAW_INT` with `fix_type >= 3` (`3D_FIX`+) and fresh `LOCAL_POSITION_NED` (gated by `require_gps_fix`).
- `battery_reserve`: Fresh `SYS_STATUS` with `battery_pct >= min_battery_pct` (default `20%`).
- `rc_link`: Fresh `RC_CHANNELS` (`chancount >= 4`) or `SYS_STATUS` RC receiver healthy bit (gated by `require_rc_link`).
