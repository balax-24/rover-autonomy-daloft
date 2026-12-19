# Feature Spec: Ground Control Web UI & HTTP Operator API

**Source Files:** [`dashboard.html`](../../companion/dashboard.html), [`server.py`](../../companion/server.py)

## 1. Ground Control Dashboard (`dashboard.html`)
- **Offline-Ready Single-File App:** Zero external CDNs or fonts; embeds the Daloft Aerospace PNG logo inline (`data:image/png;base64,...`) for offline Raspberry Pi AP, mobile USB tethering, and PC bench operation.
- **Mobile & Desktop Ergonomics:**
  - Sticky header displaying Daloft logo, source (`LIVE HARDWARE` / `DEMO`), control owner (`PILOT / FC`, `PRIMING`, `ONBOARD AUTO`, `LATCHED MANUAL`), and live API poll link badge.
  - 5-stage visual mission stepper (`Standby / Precheck -> Onboard Prime -> Search Rover -> Follow AprilTag -> Deck QR Eval`).
  - Live SVG Artificial Horizon (`roll`, `pitch`, `yaw`), FC Heartbeat Rx/Tx counters, Stack Match, Armed/Mode, GNSS Fix/Sats/HDOP, Battery, Altitude/Speed, and Setpoint vector cards.
  - Tabbed **Events** + **FC `STATUSTEXT` Log** console.
  - 16:9 Camera HUD with live target dot and `1×` / `2×` / `3×` segmented zoom selector.
  - Polished token input shell (Show/Hide, Clear, `READY` badge) and optional partial Geometry input cards (`mm` unit suffix).

## 2. HTTP Endpoint Contract

### `GET /`
Returns `dashboard.html` (`200 OK`, `Cache-Control: no-store`, `X-Frame-Options: DENY`).

### `GET /api/status`
Polled every `750 ms`. Returns JSON snapshot:
```json
{
  "source": "live",
  "stack": "px4",
  "observed_stack": "px4",
  "connected": true,
  "armed": false,
  "mode": "POSCTL",
  "fc_system_status": "STANDBY",
  "camera_ok": true,
  "camera_frozen": false,
  "camera_fps": 30.0,
  "camera_error": null,
  "phase": "idle",
  "gates": {
    "flight_controller": true,
    "fc_sensors": true,
    "ekf_gnss": true,
    "battery_reserve": true,
    "rc_link": true,
    "camera": true,
    "rover_tag": false,
    "rover_qr": false,
    "not_latched": true,
    "flight_authorized": false,
    "moving_deck_descent": false
  },
  "reason": "Waiting for FC heartbeat and camera stream",
  "events": [],
  "fc_messages": [],
  "control_mode": "flight",
  "control_owner": "pilot_fc",
  "authority_latched_out": false,
  "fc_hb_count": 42,
  "fc_hb_age_ms": 112.4,
  "companion_hb_count": 12,
  "battery_pct": 88,
  "battery_v": 16.12,
  "gps_fix": "3D_FIX",
  "gps_satellites": 14,
  "gps_hdop": 0.85,
  "altitude_m": 0.0,
  "groundspeed_mps": 0.0,
  "vz_mps": 0.0,
  "attitude": {"roll": 0.2, "pitch": -0.4, "yaw": 182.1},
  "rc_rssi": 95,
  "rc_chancount": 8,
  "landed_state": "on_ground",
  "last_ack": null,
  "telemetry_endpoint": "udpin:0.0.0.0:14540",
  "camera_source": "rtsp://192.168.144.25:8554/main.264",
  "target_offset": null,
  "setpoint": {"vx": 0.0, "vy": 0.0, "vz": 0.0, "active": false}
}
```

### `POST /api/mission` (requires `X-Daloft-Token`, value of `DALOFT_TOKEN`; `daloft_aero` only for localhost/SITL)
- Body: `{"action": "prepare" | "engage" | "manual_takeover" | "abort" | "reset_latch"}`
- Responses: `200 {"ok": true, "reason": "..."}` | `403` (bad pass) | `400` (bad JSON/action) | `409` (preflight or state lock rejected).

### `GET /api/geometry` & `POST /api/geometry`
- `GET` returns saved JSON object (or `{}`).
- `POST` (requires `X-Daloft-Token`) validates and saves partial/full `mm` dimensions (`200` / `400` / `403` / `409`).

### `GET /api/preview.jpg`
- Returns fresh JPEG frame (`200`) or `503` when unavailable/expired.
