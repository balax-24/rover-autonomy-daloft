# Daloft Real-Flight Design Review

- **Reviewer:** Antigravity (independent review assigned in `COORDINATION.md`)
- **Documents reviewed:** `REAL_FLIGHT_PLAN.md`, `SOFTWARE_PLAN.md`
- **Existing mission baseline inspected:** `Simulation/python/daloft_sim/` (`mission_fsm.py`, `safety_supervisor.py`, `autopilot_adapters.py`, `target_refinement.py`, `odometry_estimator.py`, `models.py`, `scenarios.py`), `Simulation/python/run_cli_sim.py`, `Simulation/docs/VERIFICATION_REPORT.md`
- **Scope:** Controlled civilian GNSS-assisted rover-following and stationary-pad landing demo (Raspberry Pi 5 + SIYI A8 Mini + PX4 / ArduPilot Copter)
- **Current Release Verdict:** **NO-GO / BLOCKED** — `REAL_FLIGHT_PLAN.md` sets the right safety direction, but multiple control-handover, stale-guidance, descent, takeover, Pi/camera hardware, and PX4-vs-ArduPilot behavioral gaps remain underspecified or contradicted by `SOFTWARE_PLAN.md` and the existing simulation code, and essential hardware/envelope inputs are still open.

---

## Severity definitions

- **Blocker:** Can cause loss of control, flyaway, mid-air disarm, ground impact, or unrecoverable ambiguity; must be resolved in the plan and verified before any props-on autonomous test.
- **Critical:** Causes wrong fault recovery, mode confusion, or invalid release evidence; must be resolved before field flight.
- **High:** Degrades perception/guidance reliability or creates operational fragility under real outdoor conditions.
- **Medium:** Documentation contradiction, missing threshold, or test-matrix gap that impairs repeatability.

---

## 1. Prioritized Findings (Failure Modes, Handovers, and Code/Plan Contradictions)

### F-01 [Blocker] Control handover race and pre-entry setpoint conflict (`Takeoff and control handover`)

- **Challenge:**
  - `REAL_FLIGHT_PLAN.md` moves takeoff to the safety pilot ("pilot-controlled takeoff and stable hover. Pilot explicitly enables mission authority. Allow guided control only after FC reports the expected mode and all continuous health gates pass"). However, `SOFTWARE_PLAN.md` and `Simulation/python/daloft_sim/mission_fsm.py` (`PRECHECK -> TAKEOFF`, lines 97–113) still implement autonomous takeoff without checking FC `armed` state, FC flight mode, or an explicit pilot enable switch.
  - More importantly, the handover condition in `REAL_FLIGHT_PLAN.md` has a chicken-and-egg ordering hazard:
    - **PX4** will reject a switch into `OFFBOARD` unless a valid `OffboardControlMode` + setpoint stream is *already* arriving at `>= 2 Hz`. If the Pi waits until *after* `OFFBOARD` is observed before streaming setpoints, PX4 never enters `OFFBOARD`. If the Pi streams non-neutral setpoints *before* handover, entering `OFFBOARD` causes an immediate step jump.
    - **ArduPilot** accepts `GUIDED` with no prior setpoint stream and hovers, **except** if the pilot switches into `GUIDED` while a Pi health gate is failing, the aircraft sits in `GUIDED` with no active guidance instead of staying under pilot `LOITER`/`POSCTL`.
- **Proposed plan change:**
  - Define an explicit four-state authority model above the mission FSM: `PASSIVE_MONITOR` -> `ARMED_PILOT_FLIGHT` -> `READY_TO_ENGAGE` -> `GUIDED_ACTIVE` (plus `LATCHED_OUT`).
  - Specify the exact engagement trigger (e.g., pilot flips dedicated RC mode/enable switch after GCS/HUD shows `READY_TO_ENGAGE` green).
  - For **PX4 only**, allow `READY_TO_ENGAGE` to stream neutral hold setpoints (current local position / zero velocity) so PX4 accepts `OFFBOARD`, strictly gated on all continuous health checks passing; if any health gate fails while FC is in `OFFBOARD`/`GUIDED`, the Pi must immediately cease setpoints and command a safe exit (`POSCTL`/`HOLD` on PX4, `LOITER`/`BRAKE` on ArduPilot) and latch out.
- **Verification test:**
  - **SITL + Props-off Bench Handover Test (PX4 & ArduPilot):** (1) Attempt to engage `OFFBOARD`/`GUIDED` with camera unplugged or stale health -> confirm vehicle does not move, Pi refuses authority and commands safe pilot/hold mode within `< 200 ms`; (2) Engage `OFFBOARD`/`GUIDED` from steady hover with healthy gates -> confirm zero-step continuity (commanded velocity step `< 0.1 m/s`, position jump `< 0.05 m`).

### F-02 [Blocker] Stale guidance with live heartbeat ("zombie companion") and frame-age measurement flaw

- **Challenge:**
  - `REAL_FLIGHT_PLAN.md` identifies the risk of a live publisher thread concealing stalled guidance, but does not specify the enforcement architecture or address how existing code measures freshness.
  - In `Simulation/python/run_cli_sim.py` line 177, `camera_age_ms = lat.stream_decode_ms + lat.yolo_inference_ms` measures **processing duration**, not true age (`now - capture_time`). A frozen RTSP stream repeating the last frame or a stalled capture thread yields constant low duration and passes the freshness gate.
  - On **PX4**, if a MAVLink TX thread keeps re-sending `HEARTBEAT` and the last cached velocity/position setpoint, `COM_OF_LOSS_T` never triggers and the aircraft continues flying on stale velocity commands.
  - On **ArduPilot Copter**, `GUID_TIMEOUT` only expires when guided velocity/acceleration/attitude commands stop arriving; **position targets do not expire under `GUID_TIMEOUT`**, and re-sending a stale velocity target keeps `GUID_TIMEOUT` reset. Additionally, `FS_GCS_ENABLE` monitors the GCS heartbeat (`SYSID_MYGCS`), so when the GCS remains connected and the Pi stalls or dies, **ArduPilot GCS failsafe does not trigger**.
- **Proposed plan change:**
  - Require an end-to-end monotonic `guidance_epoch` + `frame_capture_monotonic_ns` token generated *only* by the perception/FSM loop and verified at the MAVLink TX gate immediately before socket/UART write. Any expired frame age, repeated frame sequence/content hash, or stagnant `guidance_epoch` must **halt setpoint emission** (never repeat the last nonzero velocity/position command).
  - In `GUIDED`/`OFFBOARD` following, use velocity/bounded-step commands that actively rely on `COM_OF_LOSS_T` (PX4, target `<= 0.5 s`) and `GUID_TIMEOUT` (ArduPilot, target `<= 1.0 s`), and explicitly test Pi loss/freeze with the GCS **online**.
  - Define RTSP freeze detection using frame sequence/CRC change in addition to monotonic arrival time.
- **Verification test:**
  - **Zombie-Thread & Frozen-Frame Fault Injection (SITL + Bench):** Keep MAVLink heartbeat/TX thread alive while (a) `SIGSTOP`-ing the YOLO/FSM worker thread, and (b) feeding an identical static RTSP frame buffer with active RTP/RTSP packets. Pass criteria: TX gate stops setpoints within `<= 100 ms`; PX4 exits `OFFBOARD` within `<= 0.6 s`; ArduPilot stops rover pursuit within `<= 1.2 s` while GCS heartbeat remains active.

### F-03 [Blocker] Pilot takeover detection and illegal re-assertion in existing FSM

- **Challenge:**
  - `REAL_FLIGHT_PLAN.md` mandates: "Pilot takeover, failsafe entry and Pi reboot latch the mission out for the remainder of the sortie during initial validation."
  - `Simulation/python/daloft_sim/mission_fsm.py` lines 188–190 directly violate this:
    ```python
    elif self.state == MissionState.MANUAL:
        if not safety.manual_takeover_active:
            self.transition_to(MissionState.HOLD, "Manual pilot takeover disengaged; resuming autonomous hold")
    ```
    Any transient clearing of `manual_takeover_active` re-arms autonomous `HOLD -> ALIGN/FOLLOW`.
  - Worse, `SafetySupervisor` detects manual takeover only via a software flag (`set_manual_takeover`), not from FC telemetry. And PX4 vs ArduPilot differ sharply on stick movement:
    - **PX4** can auto-exit `OFFBOARD` on stick deflection if `COM_RC_OVERRIDE` is enabled.
    - **ArduPilot Copter** ignores roll/pitch/yaw/throttle stick inputs while in `GUIDED` unless the pilot toggles the flight-mode switch (and an in-flight `DO_SET_MODE` packet from the Pi arriving just after the switch flip can override the RC switch back into `GUIDED` because ArduPilot mode switches act on PWM edge transitions).
- **Proposed plan change:**
  - Implement a monotonic sortie-wide `authority_latched_out` latch in the command gateway and FSM, cleared **only** when disarmed on the ground plus explicit operator reset.
  - Trigger `authority_latched_out = True` immediately on: observed FC mode != expected autonomous mode (`OFFBOARD`/`GUIDED`) after engagement, any FC failsafe bit, RC stick override/takeover flag, or Pi process restart while armed/airborne. Once latched, **block all outbound setpoints and `DO_SET_MODE` commands**.
  - Require a physical RC flight-mode takeover switch for both stacks, verify PX4 `COM_RC_OVERRIDE` setting, and explicitly document in pilot procedures that ArduPilot `GUIDED` requires flipping the mode switch (sticks alone do not override).
- **Verification test:**
  - **Switch-Fight & Stick-Override Test (PX4 & ArduPilot SITL + Bench):** During active `FOLLOW` and `DESCEND`, (1) flip RC mode switch to `POSCTL`/`LOITER` and then flip back to `OFFBOARD`/`GUIDED` -> verify Pi emits `0` setpoints and `0` `DO_SET_MODE` packets after takeover and stays latched out; (2) move RC sticks without changing mode switch -> verify documented FC behavior matches pilot briefing on both stacks.

### F-04 [Blocker] Combined Pi and navigation loss / EKF contamination

- **Challenge:**
  - `SOFTWARE_PLAN.md` and `Simulation/` configure the FC EKF to depend on companion odometry (`EKF2: EV_POS | EV_YAW` in `PX4Adapter`, `EKF3: ExtNav` in `ArduPilotAdapter`). `REAL_FLIGHT_PLAN.md` defers GPS-denied flight to a later release, but does not explicitly forbid companion odometry fusion during the GNSS-assisted first flight. If any companion `ODOMETRY`/`VISION_POSITION_ESTIMATE` message is enabled in the FC EKF, a Pi reboot or brownout causes EKF innovation spikes or source loss mid-flight.
  - On hardware, Raspberry Pi 5 requires `5 V / 5 A` (`25 W`) peak power and **has no hardware H.264 decoder** (unlike Pi 4; only H.265 hardware decode exists). Running RTSP decode + YOLOv8 + logging on a marginal drone BEC during climb battery sag can trigger Pi brownout/throttling. Furthermore, an unpowered Pi connected via UART TX/RX to an active FC can back-feed `3.3 V` into Pi GPIO pins, preventing clean reboot or loading down the FC UART.
- **Proposed plan change:**
  - Explicitly mandate for First Flight (GNSS-assisted): FC EKF must run purely on onboard GNSS + IMU + Baro + Mag (+ optional FC-connected downward rangefinder), with companion external-vision fusion **disabled** (`EKF2_EV_CTRL = 0` on PX4; `EK3_SRC1_*` GNSS-only on ArduPilot).
  - Specify a dedicated `5.1 V >= 5 A` continuous (`>= 6 A` peak) regulator for the Pi 5 separate from the FC/RC BEC, isolated/buffered UART (or Ethernet-to-FC bridge if supported, or series current-limiting/tri-state buffer on UART) to prevent phantom powering, and undervoltage/throttle telemetry monitoring (`vcgencmd get_throttled` + Pi health flag).
  - Explicitly ban `RTL` in any non-GNSS or degraded-position profile; require pre-briefed `HOLD` -> pilot recovery or `LAND`/`ALT_HOLD` depending on site obstacles.
- **Verification test:**
  - **Physical Pi Power-Pull & Battery-Sag Stress Test:** (1) On bench/SITL with FC powered and armed/flying, physically unplug Pi 5 power -> verify FC EKF position/attitude innovation stays nominal (`< 0.1 m` step) and FC enters configured safe mode within `< 1.0 s`; (2) Run Pi 5 under full RTSP + YOLOv8 + QR + logging workload powered from the flight regulator down to minimum battery landing voltage (`3.5 V/cell` under load) for `20 min` -> verify `0` throttling/undervoltage events (`get_throttled == 0x0`).

### F-05 [Critical] Target loss during descent, ground-effect oscillation, and premature mid-air disarm

- **Challenge:**
  - `Simulation/python/daloft_sim/mission_fsm.py` has three severe real-flight bugs in `ALIGN` and `DESCEND`:
    1. **Ground-effect yo-yo loop:** On `qr_pose` loss in `DESCEND` (line 169–171), it transitions to `HOLD` at *any* altitude (even `0.15 m` AGL!), and in `HOLD` (line 180) immediately jumps back to `ALIGN` if the QR reappears. At `< 1 m` AGL in propwash, this oscillates `DESCEND <-> HOLD <-> ALIGN` right above the pad.
    2. **Mid-air disarm / ground-drive risk:** Touchdown in line 173–175 checks `odometry.position[2] <= 0.08 m` and disarms! Baro/VIO Z drift of `±0.5 m` or a `0.3 m` raised pad will either **disarm the UAV in mid-air** or fail to trigger while motors grind into the ground.
    3. **Wrong fallback target in `SafetySupervisor`:** `Simulation/python/run_cli_sim.py` line 176 passes `target_pose = qr_pose or tag_pose` to `safety.evaluate(..., is_descending=True)`. If `qr_pose` drops out while the rover `apriltag` is still visible, `SafetySupervisor` sees a valid `target_pose` and allows descent! Also `SEARCH_LANDING_MARKER` (line 148–149) falls back to `FOLLOW` after `5.0 s`, which contradicts a stationary separate pad or stopped rover.
  - Physically, `target_refinement.py` line 29 models a fixed `-45°` gimbal pitch. At `-45°` pitch, as altitude drops below `~1.0–1.5 m`, a pad directly beneath the aircraft exits the bottom of the camera FOV completely!
- **Proposed plan change:**
  - Separate `ALIGN`/`DESCEND` perception strictly from `rover_apriltag` (only `landing_qr` is valid in `ALIGN`/`DESCEND`). Remove `SEARCH_LANDING_MARKER -> FOLLOW` re-entry once landing is committed, or cap retries.
  - Define an explicit **gimbal pitch schedule** (`-45°` search/follow -> `-90°` nadir locked for `ALIGN`/`DESCEND`) and compute numeric `H_commit` from actual camera FOV, marker size, and downward rangefinder AGL.
  - Above `H_commit`: loss of `landing_qr` freezes descent -> `HOLD` (or small bounded climb) with at most `N` (`1–2`) realignment retries before `ABORT` (hover hold for pilot recovery).
  - Below `H_commit`: **one-way latch to FC-native vertical `LAND`/`AUTO.LAND`** (stop Pi trajectory setpoints; never re-enter `HOLD` or `ALIGN`).
  - **Never disarm from Pi altitude estimation.** Rely exclusively on FC native landing detection (`COM_DISARM_LAND` on PX4; native land detector on ArduPilot) and pilot RC disarm.
- **Verification test:**
  - **Descent Target-Loss & Elevated-Pad Test (SITL + Tethered Flight):** Inject QR loss at (a) `3.5 m` AGL (`> H_commit`), (b) `H_commit`, and (c) `0.4 m` AGL (`< H_commit`), plus land on a `+0.3 m` raised platform with `+0.5 m` simulated baro offset. Pass criteria: zero `HOLD <-> ALIGN` oscillation, descent freezes `< 0.2 s` above `H_commit`, clean one-way native `LAND` below `H_commit`, zero mid-air disarm, and FC disarms within `<= 3 s` after physical touchdown.

### F-06 [Critical] Touchdown offboarding and log loss on battery disconnect

- **Challenge:**
  - `REAL_FLIGHT_PLAN.md` says "Get native landing mode confirmation before committing" (line 27) and "Release mission authority and stop setpoints after confirmed handover" (line 29), which leaves the exact landing control split ambiguous: if native `AUTO.LAND`/`LAND` is entered at transition to landing (or at `H_commit`), trajectory setpoints must stop *at mode handover*, not at touchdown. If FC-native precision landing (`PX4 AUTO.PRECLAND` or `ArduPilot LAND + PLND`) is used instead, the Pi must send `LANDING_TARGET` (#149) during descent and **not** `SET_POSITION_TARGET_LOCAL_NED`.
  - Pulling the LiPo shortly after landing without clean Pi shutdown risks corrupting SD/NVMe logs needed for post-flight verification.
- **Proposed plan change:**
  - Commit to **one** landing execution pattern for First Flight:
    - **Recommended for First Flight:** Pi `OFFBOARD`/`GUIDED` aligns over stationary pad down to `H_commit` -> Pi commands FC `AUTO.LAND`/`LAND` -> confirms FC mode change -> **immediately stops all setpoints** -> FC executes native vertical touchdown and auto-disarms. (Only add `LANDING_TARGET` #149 precision landing if wind/pad size requires active correction below `H_commit`.)
  - Require atomic/periodic `fsync` log flushing (`<= 1 s` interval) and an explicit operator "Logs Flushed / Safe to Power Off" signal (plus `systemd` shutdown button/command) before removing Pi power.
- **Verification test:**
  - **Bench Power-Off Endurance Test:** Run full mission logging + video recording, transition through `LANDED -> DISARMED`, wait `3 s`, cut battery power abruptly without SSH shutdown. Verify `100%` of flight logs up to `DISARMED + 2 s` remain intact and readable.

---

## 2. PX4 vs. ArduPilot Copter Differences Flagged

| Topic | PX4 Behavior | ArduPilot Copter Behavior | Plan / Adapter Impact |
|---|---|---|---|
| **Transport in `SOFTWARE_PLAN.md` vs `REAL_FLIGHT_PLAN.md`** | `SOFTWARE_PLAN.md` & `PX4Adapter` use **uXRCE-DDS / ROS 2**; `REAL_FLIGHT_PLAN.md` specifies **MAVLink 2**. | Uses **MAVLink 2** (`ODOMETRY` #331, `SET_POSITION_TARGET_LOCAL_NED` #84). | Contradiction must be resolved. If MAVLink 2 is chosen for First Flight, `PX4Adapter` specs, rates, and `type_mask` rules must be rewritten for MAVLink 2 (not uXRCE-DDS). |
| **Mode entry (`OFFBOARD` vs `GUIDED`)** | Rejects `OFFBOARD` unless valid setpoints are already streaming at `>= 2 Hz` prior to mode switch. | Enters `GUIDED` with zero prior setpoints and hovers in place. | PX4 requires pre-entry neutral hover setpoint priming; ArduPilot must ensure no stale buffered setpoint sits on the link at mode entry. |
| **Setpoint timeout (`COM_OF_LOSS_T` vs `GUID_TIMEOUT`)** | `COM_OF_LOSS_T` exits `OFFBOARD` into `COM_OBL_RC_ACT` (e.g., `Hold`, `Land`, or `RTL` — firmware-dependent). | `GUID_TIMEOUT` applies **only** to velocity/accel/attitude setpoints (NOT position setpoints), and on expiry it stops moving while **staying in `GUIDED`**. | ArduPilot adapter must use velocity/timeout-guarded commands for tracking and cannot assume `GUID_TIMEOUT` exits `GUIDED` or activates `RTL`/`LAND`. |
| **GCS vs Companion Heartbeat loss** | `COM_OF_LOSS_T` (offboard stream loss) is separate from `NAV_DLL_ACT` (GCS data link loss). | `FS_GCS_ENABLE` monitors `SYSID_MYGCS` heartbeats; if GCS stays online, losing the Pi triggers **no GCS failsafe**. | Must test Pi link/process loss **with GCS actively connected** on both stacks. |
| **Pilot stick override** | Moving sticks exits `OFFBOARD` when `COM_RC_OVERRIDE` is configured. | Moving roll/pitch/throttle sticks is **ignored** in `GUIDED`; pilot **must** flip the mode switch. | Pilot briefing, RC switch mapping, and bench verification cannot assume identical stick takeover across stacks. |
| **Precision landing (`LANDING_TARGET` #149)** | Uses `AUTO.PRECLAND` (distinct from `AUTO.LAND`), `PLD_*` params, rangefinder, and `MAV_FRAME_LOCAL_NED` or `BODY_FRD`. | Uses `LAND` + `PLND_ENABLED=1`, `PLND_TYPE=1`, `PLND_STRICT`, and camera angular offsets or NED/FRD depending on version. | Adapter profile cannot share one `LANDING_TARGET` frame/unit assumption or loss fallback (`PLND_STRICT` vs `PLD_BTOUT`). |
| **Coordinate frames & sign conventions** | Native `NED` / `FRD`. | Native `NED` / `FRD`. | `Simulation/python/daloft_sim/models.py` uses `ENU`/`FLU`, and `run_cli_sim.py` line 134 has swapped `ty`/`tz` signs (`0.707*cam_x + 0.707*cam_z`) relative to `target_refinement.py`. Physical sign calibration against real FC telemetry is mandatory. |

---

## 3. Pi 5, A8 Mini, and Vision Pipeline Integration Risks

### F-07 [High] Pi 5 H.264 decode CPU contention, RTSP latency, and gimbal frame-sync error

- **Challenge:**
  - **Codec bottleneck:** Pi 5 lacks a hardware H.264 decoder. Decoding 1080p H.264 RTSP in software alongside YOLOv8n/s, QR decode, and MAVLink/logging can saturate CPU cores and blow past the provisional `100 ms` p95 latency target (`SOFTWARE_PLAN.md` line 27) or trigger thermal throttling.
  - **Gimbal stabilization mismatch:** SIYI A8 Mini is a 3-axis stabilized gimbal (`Follow` / `Lock` / `FPV`). Transforming target coordinates from camera frame to UAV body frame using a hardcoded pitch (`-45°` in `target_refinement.py`) ignores real-time UAV roll/pitch relative to the horizon-stabilized gimbal and asynchronous gimbal attitude telemetry (`50–100 ms` skew). During braking/acceleration (`10°–20°` pitch), a fixed body-relative assumption injects `~0.9–1.8 m` lateral error from `5 m` altitude.
- **Proposed plan change:**
  - Test A8 Mini H.265 (HEVC hardware decode on Pi 5) vs 720p H.264 low-latency RTSP profile; measure full pipeline + thermal soak.
  - Lock gimbal stabilization mode explicitly (`FPV` or earth-stabilized with synchronized FC attitude + gimbal telemetry fusion) and reject target poses when angular velocity exceeds a calibrated blur/sync threshold.
- **Verification test:**
  - **Hardware Latency & Tilt-Rig Bench Test:** Measure glass-to-MAVLink-output latency via physical LED/counter-in-frame at `40°C` ambient soak for `30 min` (`get_throttled == 0x0`, p95/p99 measured), and verify lateral pose error `< 0.15 m` at `5 m` range under `±15°` dynamic pitch/roll excitation.

### F-08 [High] Marker pixel scale, AprilTag ID validation, and 2D corner extraction gap

- **Challenge:**
  - `target_refinement.py` (line 16) uses `APRILTAG_SIZE_M = 0.20` (`20 cm`). At `5 m` cruise altitude and `-45°` camera angle (`~7 m` slant range), an A8 Mini 1x wide FOV yields only `~20–35 px` across the entire `0.20 m` tag—too small for reliable tag-ID decoding under motion blur or sunlight glare.
  - `target_refinement.py` validates `landing_qr` payload, **but does not decode or verify the `rover_apriltag` ID**, allowing false-positive squares or wrong tags to trigger pursuit.
  - Standard YOLOv8 object detection outputs axis-aligned bounding boxes `(xmin, ymin, xmax, ymax)`, **not** the 4 projective marker corners (`corners_2d` in `models.py`) needed for `solvePnP`. Running `solvePnP` on bbox corners fails completely whenever yaw or camera tilt rotates the marker.
- **Proposed plan change:**
  - Require AprilTag family + ID decoding (`tag36h11` or pinned family) for `rover_apriltag` and QR payload validation for `landing_qr` on **full-resolution crops** extracted from the raw camera frame (not the downscaled YOLO input), using dedicated corner extraction (`apriltag` detector / `QRCodeDetector` + subpixel quad refinement) and `SOLVEPNP_IPPE_SQUARE` with normal-vector & reprojection checks.
  - Re-size physical tags/QR to meet `>= 3–4 px/module` at maximum operating slant range (or reduce follow altitude).
- **Verification test:**
  - **Optical Range & False-Positive Test:** Evaluate decode rate, wrong-ID rejection (`100%` rejection of distractor tags/QRs), and PnP pose error across `0.5–8.0 m` range and `0°–45°` viewing angles on recorded A8 Mini video.

### F-09 [High] Unenforced minimum altitude, undefined rover-follow frame, and unverified pad clearance

- **Challenge:**
  - `SafetySupervisor` (`safety_supervisor.py` line 25) initializes `self.min_alt = min_altitude_m` (`0.15 m`), **but never checks `min_alt` anywhere in `evaluate()`** (lines 89–101 only check `max_alt` and horizontal radius). During `FOLLOW`, nothing prevents a bad vertical setpoint from descending into the rover/ground.
  - `run_cli_sim.py` line 101 follows `-2.5 m` in world X (`apriltag_pos[0] - 2.5`). Real rover following must handle arbitrary rover heading changes without swinging the UAV into obstacles when noisy single-tag yaw jitters.
  - `REAL_FLIGHT_PLAN.md` lists "clear approach and landing zone" as a transition criterion to landing, without stating that the **safety pilot/observer** owns obstacle/person clearance visually (YOLOv8 only detects the 2 marker classes and cannot detect bystanders, cables, or brush).
- **Proposed plan change:**
  - Enforce a phase-dependent **minimum altitude floor** (e.g., `>= 2.5 m` AGL via rangefinder during `SEARCH`/`FOLLOW`; disabled only below `H_commit` in native `LAND`).
  - Define rover-follow guidance using **offset along UAV-to-rover line-of-sight** (range + bearing hold) rather than raw tag yaw, and require bounded rover speed (`<= TBD m/s`) and explicit pilot visual confirmation for "clear landing zone" and "rover stopped" (plus vision stationarity check `< 0.1 m/s` over `2 s`).
- **Verification test:**
  - **Minimum-Floor & Turning-Rover SITL Test:** Inject downward vertical setpoint in `FOLLOW` -> verify supervisor clamps/aborts above `min_follow_alt`; run `90°` and `180°` rover turn with noisy tag yaw -> verify UAV holds safe standoff without lateral whip or altitude dip.

---

## 4. Missing Inputs Blocking a Release Decision

The following open items in `REAL_FLIGHT_PLAN.md` and `SOFTWARE_PLAN.md` are **hard blockers** that prevent finalizing parameters, latency limits, power sizing, or field sign-off:

1. **Multirotor Airframe & Performance Envelope:** Exact frame/AUW, battery cell count/capacity (`mAh`), hover current, max safe horizontal/descent speeds, max stopping distance, and wind limit (needed to derive hard frame-age timeout and geofence margins).
2. **Exact FC Hardware & Pinned Firmware Versions:** Specific FC board revision (for both PX4 and ArduPilot Copter), exact firmware release tags (e.g. PX4 `v1.14.x`/`v1.15.x`, ArduPilot `4.4.x`/`4.5.x`), and UART/port mapping. *(Note: `Vendor/custom firmware` from `SOFTWARE_PLAN.md` must remain explicitly out of scope/blocked.)*
3. **First-Flight Sensor Baseline:** GNSS/compass model, downward rangefinder model (min/max range, interface, FOV), and explicit confirmation that **zero** Pi-side VIO/odometry feeds the FC EKF during First Flight.
4. **Power & Wiring Bill of Materials:** Exact `5.1 V / 5 A+` Pi 5 regulator, A8 Mini power converter, FC BEC separation, UART isolation/protection against back-feeding, and active cooling/heatsink setup.
5. **A8 Mini Mounting & Stream Config:** Rigid vs damped mount, exact lever arm `(dx, dy, dz)` to FC/CG, fixed gimbal angle(s) and stabilization mode (`Follow`/`Lock`/`FPV`), RTSP URI, codec (H.265 vs H.264), resolution, FPS, and GOP settings.
6. **Target & Pad Physical Specification:** Exact AprilTag family/ID/size, QR payload/size, whether pad is separate from rover or on stopped rover, and pad height above takeoff ground.
7. **Test Range & Release Authority:** Surveyed field dimensions, obstacle/spectator standoff distances, max `RTL`/abort altitude, and named Pilot-in-Command + Flight Release Authority.

---

## 5. Release Acceptance Evidence Gaps (`Validation sequence and release criteria`)

- **Current evidence is non-flight-representative:** `Simulation/docs/VERIFICATION_REPORT.md` reports 13 unit tests, 6 CLI runs, and 7 browser UI checks passing, all using mocked detectors, synthetic kinematics, and stubbed `PX4Adapter`/`ArduPilotAdapter` classes that do not communicate with real PX4/ArduPilot firmware. It provides **zero evidence** of MAVLink framing, timeouts, EKF behavior, or hardware timing.
- **No quantitative pass/fail gates:** `REAL_FLIGHT_PLAN.md` Step 5 requires "repeated nominal passes... with objective criteria" without defining numeric thresholds. Add explicit minimum acceptance bars:
  1. **Hardware Bench & Replay Gate:** `>= 30 min` continuous soak at `40°C` ambient with `0` Pi throttling/undervoltage flags (`vcgencmd get_throttled == 0x0`), measured glass-to-output p95/p99 within the stopping-distance budget, `100%` frozen/stale frame rejection, `0` unrecoverable log losses on battery cut, and `<= 5%` pose error across operating distances/angles.
  2. **SITL Gate (Real PX4 SITL & Real ArduPilot SITL binaries):** `100%` pass across nominal runs + every fault branch (`zombie heartbeat`, `frozen frame`, `Pi power kill with GCS alive`, `mode switch fight`, `target loss above/below H_commit`, `geofence`, `RC loss`, `low battery`), verified from FC `.ulg`/`.bin` logs.
  3. **Props-Off Hardware-in-Loop Gate:** Measured takeover `< 200 ms`, PX4 `COM_OF_LOSS_T` `< 0.6 s`, ArduPilot `GUID_TIMEOUT` `< 1.2 s` (with GCS alive), physical ruler/protractor sign check for camera-to-body pose.
  4. **Staged Flight Progression Gate (per stack & profile):** `3/3` manual recovery & hover-handover trials -> `3/3` bounded follow & abort trials -> `5/5` consecutive end-to-end rover-follow + stationary-pad landings with landing error `< 0.30 m` (or within `0.5 * pad_width`), `0` uncommanded excursions, and `>= 25%` remaining battery reserve before profile sign-off.
