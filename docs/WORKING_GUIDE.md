# Daloft — Engineer & Operator Working Guide

Practical step-by-step instructions to wire, configure, launch, test, and troubleshoot the `companion` companion stack on **Windows bench PC**, **SITL**, **Raspberry Pi 5**, and **real PX4 / ArduPilot hardware**.

---

## 1. Prerequisites & Installation

```sh
cd companion
python3 -m venv .venv
# Linux / Raspberry Pi:
. .venv/bin/activate
# Windows PowerShell:
# .\.venv\Scripts\Activate.ps1

pip install -r requirements.txt
```

Verify core libraries import cleanly:
```sh
python -c "import pymavlink, serial, cv2; print('cv2:', cv2.__version__)"
```

---

## 2. Configuration (`config.example.json` -> `config.local.json`)

Copy `config.example.json` to `config.local.json` and edit for your bench or aircraft:

| Key | Example Value | Notes |
|---|---|---|
| `telemetry` | `"udpin:0.0.0.0:14540"` / `"/dev/ttyAMA0"` / `"COM5"` | PX4 SITL uses `udpin:0.0.0.0:14540`; ArduPilot SITL uses `tcp:127.0.0.1:5760` or `udpout:127.0.0.1:14550`; real Pi UART uses `/dev/ttyAMA0`; USB FC on Windows uses `COMx`. |
| `baud` | `921600` | Must match FC `SER_TELx_BAUD` (PX4) or `SERIALx_BAUD` (ArduPilot) for serial links. |
| `system_id` | `1` | Target MAVLink `MAV_SYS_ID` / `SYSID_THISMAV` of the flight controller. |
| `camera` | `"rtsp://192.168.144.25:8554/main.264"` or `"0"` | SIYI A8 Mini RTSP URI, or `"0"` for local USB webcam during bench testing. Can also override via `DALOFT_RTSP_URL`. |
| `tag_id` / `qr_payload` | `0` / `"DALOFT-ROVER-DECK"` | Exact `DICT_APRILTAG_36h11` ID on rover and matching QR string on deck. |
| `require_gps_fix` | `true` (outdoor) / `false` (indoor desk) | Set `false` ONLY for indoor props-off desk tests without GPS lock. Keep `true` outdoors! |
| `require_rc_link` | `true` (real drone) / `false` (SITL w/o RC) | Keep `true` on real aircraft so safety pilot RC takeover is guaranteed before engagement. |
| `allow_disarmed_bench_takeover` | `false` (flight) / `true` (props-off desk) | Keep `false` on real aircraft (requires FC armed in stable hover for `engage`). Set `true` ONLY with props removed to test `OFFBOARD`/`GUIDED` switching on the bench. |
| `allow_auto_takeoff` | `false` (default) / `true` (SITL / qualified) | Enables `Auto Launch` (`ARM -> NAV_TAKEOFF` to `takeoff_alt_m` -> `OFFBOARD`/`GUIDED`). |
| `allow_auto_landing` | `false` (default) / `true` (SITL / qualified) | Enables `align -> descend -> landing_native` (`AUTO.LAND`/`LAND` at `commit_height_m`). Keep `false` to hold safely in `landing_review`. |
| `siyi_host` / `siyi_port` | `"192.168.144.25"` / `37260` | SIYI A8 Mini UDP gimbal telemetry & pitch control (`-45°` follow, `-90°` nadir align/descend). |
| `yolo_model_path` | `""` (empty) or `"best.onnx"` / `"best.pt"` | Optional YOLOv8 model for long-range ROI cropping; leaves classical `cv2.aruco` + `QRCodeDetector` active when empty. |

---

## 3. Running the Companion Server

Default operator access pass is fixed to **`daloft_aero`** (overrideable via `DALOFT_TOKEN` env var if desired).

- **Real Drone / Live Hardware (Flight Control Enabled):**
  ```sh
  python server.py --stack px4 --config config.local.json --bind 0.0.0.0 --port 8080
  # For ArduPilot Copter:
  python server.py --stack ardupilot --config config.local.json --bind 0.0.0.0 --port 8080
  ```
- **Strictly Passive Read-Only Bench Monitor (Zero MAVLink TX):**
  ```sh
  python server.py --stack px4 --control-mode observe --config config.local.json --bind 0.0.0.0 --port 8080
  ```
- **Offline UI Check Only (`observe` mode only; rejected in `flight` mode):**
  ```sh
  python server.py --stack px4 --source demo --control-mode observe
  ```

Open **`http://<host-ip>:8080`** on desktop or phone. The pass box is prefilled with `daloft_aero`.

---

## 4. Standard Bench & Flight Workflow

1. **Power & Telemetry Check:** Verify `FC Heartbeat` = `CONNECTED`, `Stack Match` passes (`PX4` or `ARDUPILOT`), `Companion HB` increments (`1 Hz`), `Camera` shows live FPS, and `FC Log` (`STATUSTEXT`) shows no critical prearm errors.
2. **Rover & Deck Dimensions (Optional):** Enter `AprilTag Edge` (e.g., `200 mm`) alone or all 5 deck measurements and click **Save Dimensions**.
3. **Disarmed Precheck (`Prepare`):** With drone disarmed and all preflight gates green, tap **Prepare** -> phase moves to `searching`.
4. **Pilot Takeoff & Hover (Real Flight):** Pilot arms via RC, takes off manually, and establishes stable hover in `POSCTL` (PX4) or `LOITER` (ArduPilot).
5. **Onboard Takeover (`Onboard Takeover`):** Tap **Onboard Takeover** -> companion streams `10 Hz` neutral hover setpoints, requests `OFFBOARD` / `GUIDED`, confirms mode in `HEARTBEAT`, tracks rover AprilTag (`following`), and pauses at `landing_review` when deck QR appears.
6. **Manual Takeover Test (`Offboard Manual Takeover` or RC Switch):** Pilot flips RC mode switch (or taps **Offboard Manual Takeover**) -> companion immediately cuts setpoints (`HALTED`) and locks `authority_latched_out = True`.
7. **Post-Sortie Reset:** Land, confirm `DISARMED`, then tap **Reset Latch** on the ground before starting another run.

---

## 5. Troubleshooting Real-Drone Blockers

| Symptom / Blocked Reason | Likely Cause | Fix |
|---|---|---|
| `No live FC HEARTBEAT` | Wrong port/baud, TX/RX swapped, or QGC holding exclusive COM port. | Check `telemetry` endpoint & baud; on USB/COM close QGC or route via `mavlink-router` UDP `14540`/`14551`. |
| `GNSS 3D fix / local position missing` | Testing indoors without GPS lock. | Move outdoors for GPS lock, or set `"require_gps_fix": false` in `config.local.json` for indoor props-off bench test only. |
| `Pilot RC receiver link missing` | RC transmitter off or SITL has no virtual joystick. | Turn on RC transmitter & verify receiver bind in QGC, or set `"require_rc_link": false` for SITL-only bench runs. |
| `Onboard takeover timed out awaiting FC OFFBOARD` | PX4 rejected `OFFBOARD` (missing EKF local pos, `COM_OF_LOSS_T`, or `COM_RCL_EXCEPT` on bench). | Check `FC Log` (`STATUSTEXT`) tab for exact PX4 Commander rejection reason. |
| `Camera stream frozen` | RTSP stream froze or camera disconnected while socket lingered. | Verify SIYI A8 Mini Ethernet IP/RTSP playback via `ffplay` / VLC; check PoE/12V supply. |
| `Authority latched out` | Pilot took over or sensor/camera fault occurred mid-run. | Land & disarm (`ARMED: DISARMED`), verify fault cleared, then click **Reset Latch**. |
