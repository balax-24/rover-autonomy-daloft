# Daloft Aerospace — Full PX4 + Gazebo Harmonic SITL Simulation (WSL2 / Windows)

Hardware-fidelity **PX4 SITL (`v1.15.4`) + Gazebo Harmonic (`8.16.0`)** simulation for the Daloft Autonomous Rover-Following & Deck-Landing UAV stack, runnable in one click from Windows via WSL2 (`start_px4_gazebo_sim.bat`) or directly inside WSL2 (`launch_all.sh`).

---

## Quick Start (Windows One-Click — Native Gazebo 3D App)

Double-click **`start_px4_gazebo_sim.bat`** in the repository root (or run from PowerShell / Command Prompt):

```bat
REM Default: Native Gazebo 3D App Window (via VcXsrv / WSLg) + circular rover inside grid (0.5 m/s)
start_px4_gazebo_sim.bat

REM GPS-denied VIO + 4.0 m/s crosswind & gusts on circular grid path
start_px4_gazebo_sim.bat --rover-mode circle --rover-speed 0.5 --gps-denied --wind 4.0

REM Stationary / linear / oval rover modes
start_px4_gazebo_sim.bat --rover-mode stationary
start_px4_gazebo_sim.bat --rover-mode linear --rover-speed 0.5
start_px4_gazebo_sim.bat --rover-mode oval --rover-speed 0.5

REM Headless server-only mode (no 3D Gazebo window; GCS Web UI still live on :8080)
start_px4_gazebo_sim.bat --headless --rover-mode circle
```

- **Fully Automatic Flight (No Browser or Second Click Needed):** `start_px4_gazebo_sim.bat` passes `--auto-launch` by default, so once the Gazebo 3D window opens and PX4 passes preflight (~12 s), the drone automatically arms, takes off (`6.5 m`), the rover starts circling inside the `20 m × 20 m` grid (`R = 6.5 m`), and the drone follows the rover's AprilTag until it spots the ground QR landing pad along the rover's path, locks onto the QR pad, descends, and lands directly on the QR code. (Pass `--no-auto-launch` if you prefer to trigger takeoff manually with `trigger_auto_launch.bat` or the GCS HUD.)
- **Optional Daloft GCS Web HUD:** Available at `http://127.0.0.1:8080` (operator pass: `daloft_aero`) if you also want live telemetry, preflight gate indicators, camera preview, and manual takeover controls.
- **Windows 3D Display Note:** The Gazebo sensor renderer runs decoupled with EGL offscreen rendering (`env -u DISPLAY gz sim -s -r --headless-rendering`). `start_px4_gazebo_sim.bat` automatically pairs `VcXsrv` (`:1`) with the reverse-TCP X11 bridge (`x11_win_bridge.py` + `x11_wsl_bridge.py` on `DISPLAY=127.0.0.1:2`) when VcXsrv is installed so the native Gazebo 3D app opens reliably even if WSLg resets after Windows sleep.

---

## Running Directly in WSL2

```bash
# Full stack (GNSS moving rover)
/mnt/d/Projects/Internship/Daloft/px4_gazebo_sim/launch_all.sh --rover-mode linear --rover-speed 0.5

# Full stack (GPS-denied VIO + 4.0 m/s crosswind & gusts on moving rover)
/mnt/d/Projects/Internship/Daloft/px4_gazebo_sim/launch_all.sh --rover-mode linear --rover-speed 0.5 --gps-denied --wind 4.0

# Run automated 4-scenario live PX4 + Gazebo E2E verification suite (headless)
~/daloft-venv/bin/python -u /mnt/d/Projects/Internship/Daloft/px4_gazebo_sim/verify_e2e_mission.py
```

---

## Simulated Components

| Component | Details |
|---|---|
| **World** ([`worlds/daloft_rover_field.sdf`](worlds/daloft_rover_field.sdf)) | Daylight outdoor airfield (`elevation=0 m`), `20 m × 20 m` grid centered at `(0, 0)`, rover spawned on the `R = 6.5 m` circle at `(6.5, 0)` facing `+Y`, and ground QR landing pad (`daloft_qr_pad`) placed along the circular path at `(-1.5, 6.32)`. |
| **UAV** ([`models/daloft_x500/model.sdf`](models/daloft_x500/model.sdf)) | PX4 `x500` quadrotor (`PX4_SYS_AUTOSTART=4001`, `6.5 m` SITL hover) + 2-axis horizon-stabilized SIYI A8 Mini gimbal (`1280x720`, `81°` HFOV, `12 Hz`) + downward 1D `gpu_lidar` rangefinder (`0.05–40 m`, `12 Hz`). |
| **Rover & QR Pad** ([`models/daloft_rover/model.sdf`](models/daloft_rover/model.sdf), [`models/daloft_qr_pad/model.sdf`](models/daloft_qr_pad/model.sdf)) | Planar velocity-controlled UGV carrying **only** AprilTag 36h11 ID `0` (`500 mm`, `deck_markers.png`), plus dedicated `1.40 m × 1.40 m` ground QR landing pad (`"DALOFT-ROVER-DECK"`, `600 mm`, `qr_pad.png`) positioned along the rover's circular patrol path. |
| **Bridge & Wind** ([`daloft_gz_bridge.py`](daloft_gz_bridge.py)) | Bridges `/daloft/camera` -> low-latency MediaMTX RTSP (`rtsp://127.0.0.1:8554/daloft`, `12 Hz`, `-muxdelay 0`, `sliced-threads=1`), SIYI A8 Mini UDP (`:37260`, smooth `120 deg/s` slew), `/daloft/rangefinder` -> MAVLink `DISTANCE_SENSOR (#132)` (`:18570`), rover trajectory controller, optional aerodynamic crosswind + sinusoidal gusts (`--wind <mps>`, Gazebo `ApplyLinkWrench`, `CdA = 0.09 m²`), and MAVLink 2.0 VIO UDP (`:14600` -> `ODOMETRY #331` + `SET_GPS_GLOBAL_ORIGIN #48`). |
| **PX4 Boot & Moving-Deck Params** | [`launch_all.sh`](launch_all.sh) isolates mode-specific EKF2 startup parameters via PX4's `px4-rc.params` hook (`EKF2_GPS_CTRL=0`, `EKF2_EV_CTRL=15`, `EKF2_HGT_REF=3`, `COM_ARM_WO_GPS=1` in `--gps-denied`; standard GNSS defaults otherwise), plus moving-deck land-detector tuning (`LNDMC_TRIG_TIME=0.3`, `COM_DISARM_LAND=0.2`, `MPC_LAND_SPEED=1.6`, `MPC_LAND_CRWL=0.5`, `LNDMC_XY_VEL_MAX=2.0`, `LNDMC_ROT_MAX=35.0`). |
| **Companion Configs** | [`config.px4_sitl.json`](config.px4_sitl.json) (GNSS) and [`config.px4_sitl_gps_denied.json`](config.px4_sitl_gps_denied.json) (VIO external nav), leaving [`../companion/config.example.json`](../companion/config.example.json) safety-locked for real hardware. |

---

## Verified End-to-End Results

1. **Live Gazebo `--gui` Circular Rover + Ground QR Landing (`--rover-mode circle --rover-speed 0.5 --gps-denied --wind 4.0`):**
   - `idle -> taking_off -> following` (followed the circling AprilTag-only rover along `R = 6.5 m`) -> detected ground QR pad at `(-1.5, 6.32)` -> `align -> descend -> landing_native -> landed` in `97.8 s` wall-time (`qr_horiz_err = 0.322 m`, rover holding `r = 6.495 m` inside the grid).
2. **Live PX4 + Gazebo E2E Suite (`verify_e2e_mission.py` — 4/4 Passing on moving-deck benchmark):**
   - `stationary_rover`: **PASS** — `arming -> taking_off -> ready_to_engage -> following -> align -> descend -> landing_native -> landed` in `42.4 s` (`dz = 0.437 m` on deck, horizontal touchdown error `0.308 m`).
   - `moving_rover_0.5mps` (`linear @ 0.5 m/s`): **PASS** — landed and auto-disarmed on moving deck in `88.9 s` (`dz = 0.437 m`, horizontal touchdown error `0.447 m`).
   - `gps_denied_wind_moving_rover` (`linear @ 0.5 m/s`, `--gps-denied`, `--wind 4.0`): **PASS** — GPS-denied VIO (`nav = vio_external`, `ext_ok = True`) under `4.0 m/s` crosswind + gusts (`peak_wind = 1.55 N`), landed and auto-disarmed on moving deck in `86.4 s` (`dz = 0.437 m`, horizontal touchdown error `0.276 m`).
   - `manual_takeover_failsafe`: **PASS** — during live `OFFBOARD` following, `POST /api/mission {"action": "manual_takeover"}` latched `authority_latched_out = true`, exited `OFFBOARD` to `POSCTL`, and halted setpoints (`setpoint_active = False`).
2. **Companion Regression Suites:**
   - `companion/test_companion.py`: `25/25` passing.
   - `companion/sitl_sim_test.py`: `6/6` passing.
