# Daloft — System Architecture (`companion`)

## 1. Operational Modes & Command Boundary

`companion` unifies **telemetry/vision ingestion**, **SIYI gimbal + 3D PnP pose estimation**, **hardware preflight & geofence supervision**, and **PX4/ArduPilot MAVLink 2 flight handover**:

- **`--control-mode flight` (default, `--source live`):** Bidirectional MAVLink 2 (`1 Hz` companion `HEARTBEAT` compid `191`, stream interval requests, `ARM`/`TAKEOFF` when `allow_auto_takeoff=true`, `OFFBOARD`/`GUIDED`/`LAND`/`POSCTL`/`LOITER` mode handovers, and `10 Hz` bounded velocity setpoints gated by `Mission.fresh_setpoint()`).
- **`--control-mode observe`:** Strictly read-only observation mode; emits **zero** bytes onto MAVLink ports.
- **`--source demo`:** Permitted **only** with `--control-mode observe`; rejected at startup with `--control-mode flight`.

```mermaid
flowchart LR
    FC["PX4 / ArduPilot FC<br/>(HEARTBEAT, SYS_STATUS, GPS, ATT, POS, DIST, RC, STATUSTEXT, ACK)"] <-->|"MAVLink 2 (inputs.py)<br/>Comp HB 191 + Setpoints + DO_SET_MODE + ARM/TAKEOFF"| M["Mission & Safety Supervisor<br/>(mission.py)"]
    SIYI["SIYI A8 Mini<br/>(RTSP Stream + UDP 37260 Gimbal)"] <-->|"camera_loop + SiyiGimbalClient<br/>(OpenCV / optional YOLOv8 + solvePnP)"| M
    M -->|"GET /api/status, /api/preview.jpg"| UI["Daloft GCS Dashboard (dashboard.html)<br/>& QGC QML Overlay (qgc/)"]
    UI -->|"POST /api/mission & /api/geometry<br/>Header: X-Daloft-Token (daloft_aero)"| M
```

## 2. Full Mission Lifecycle

```text
  [idle] --(auto_launch, allow_auto_takeoff=true)--> [arming] -> [taking_off]
    |                                                                  |
    |--(prepare)--> [searching]                                        v
    |--(engage)------------------------------------------------> [ready_to_engage]
                                                                       | (OFFBOARD / GUIDED confirmed)
                                                                       v
  [landed] <- [landing_native] <- (<= commit_height_m) <- [descend] <- [align] <- [following] <- [searching]
                                                                                     |
                                              (allow_auto_landing=false) ---------> [landing_review]

  * Any RC switch override, operator manual_takeover, geofence breach, or sensor/camera fault -> [manual_takeover] (latched until disarmed + reset_latch)
```

## 3. PX4 vs. ArduPilot Copter Contract

| Behavior | PX4 | ArduPilot Copter |
|---|---|---|
| `HEARTBEAT.autopilot` | `12` (`px4`) | `3` (`ardupilot`) |
| Autonomous Mode | `OFFBOARD` (`main=6, sub=0`) after `0.6 s` `10 Hz` neutral priming | `GUIDED` (`custom=4`) |
| Takeoff | `MAV_CMD_NAV_TAKEOFF` + `AUTO.TAKEOFF` (`main=4, sub=2`) | `GUIDED` + `MAV_CMD_NAV_TAKEOFF` |
| Native Land | `AUTO.LAND` (`main=4, sub=6`) | `LAND` (`custom=9`) |
| Manual Fallback | `POSCTL` (`main=3, sub=0`) | `LOITER` (`custom=5`) |
| Pilot Takeover | RC switch OR stick override (`COM_RC_OVERRIDE`) exits `OFFBOARD` -> latch | Pilot **must** flip RC mode switch (sticks ignored in `GUIDED`) -> latch |
