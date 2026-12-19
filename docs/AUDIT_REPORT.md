# Daloft audit: status after the `fix/hardware-readiness-audit` branch

Original findings are kept below. Nothing here has been run on hardware; verification so far is unit tests and the closed-loop sim.

## Fixed in code (with tests)
- ENU/FLU -> NED/FRD quaternion conversion for external-vision odometry; Kite/CUAV EKF no longer gets a mis-framed heading.
- Optical-flow bridge forward-axis sign fixed and the bridge is marked bench-only.
- Estimator-health bit test now uses horizontal position (0x08/0x10), not vertical velocity (0x04).
- SIYI gimbal poll keeps one socket, skips command ACKs and returns the 0x0D attitude; pose is dropped when the gimbal is not connected.
- Tag loss holds position and re-acquires for `reacquire_timeout_s`, then hands back; no permanent latch from a 1.5 s dropout. Following no longer descends on stale target data.
- GPS-denied failure fallback is `ALTCTL` / `ALT_HOLD`; GNSS keeps `POSCTL` / `LOITER`.
- PX4 takeoff altitude is sent as AMSL (ground AMSL from `GLOBAL_POSITION_INT`); falls back to `MIS_TAKEOFF_ALT` with a warning.
- `AUTO.PRECLAND` (PX4) available via `precision_landing`; GPS origin sent in every non-GNSS mode.
- Tag-to-QR fallback no longer depends on `tag_id != 0`; it requires a learned QR offset.
- Image-offset-only guidance scales with height (constant loop gain) instead of a fixed gain.
- Calibration matrix is scaled to the real frame size (`detect_width`, resized streams).
- `camera_latency_s` compensation, `min_camera_fps` preflight gate, Pi 3 `detect_width`, zoom disabled by default.
- Descent on image offset alone (e.g. gimbal link lost) now centres laterally but never descends; ENU packets already converted by the Gazebo bridge carry `q_frame: frd_ned` so they are not converted twice; the failure fallback is `POSCTL` only while the GPS-denied source is healthy, else `ALTCTL`; PX4 `auto_launch` is refused until ground AMSL is known.
- Found by running full PX4 v1.15.4 + Gazebo SITL (WSL2): each camera frame is now paired with the gimbal pitch at its capture time (pitch history, real replies only), and every tag/QR fix is projected from the drone pose at capture time to the current pose, so a 1-2 s old frame no longer drives the drone past the target. Gimbal pitch requests while following are quantised and rate-limited (poses taken mid-slew are wrong). When the tag is lost mid-mission the gimbal sweeps nadir/oblique/wide and the drone creeps back toward the last-seen rover position (a pitch-only gimbal cannot look behind).
- `sim_time_scale` only adapts in SITL (`adapt_sim_time`); the public default token is refused on a network bind for real flight (only `DALOFT_SIM=1`, set by `launch_all.sh`, exempts SITL).

## Still open (needs hardware or a decision)
- **A horizontal position/velocity source for the FC is required for GPS-denied flight** (real VIO, or flow sensor + rangefinder on the FC). Not solved in software here.
- Gimbal frame: confirm with the hand-tilt bench test whether SIYI 0x0D pitch is earth- or body-referenced; feed aircraft attitude to the gimbal if its horizon drifts. Gimbal yaw / follow mode is not commanded.
- Measure real camera latency and set `camera_latency_s` (0.2 s is a default, not a measurement).
- Moving-rover landing needs PX4 `AUTO.PRECLAND` (`PLD_*`) or ArduPilot `PLND_*` validated in SITL before use.
- The mode-change request on latch is sent once (no ACK/retry); the GPS origin is also sent once.
- Image-offset-only guidance is a slow degraded mode (loop gain ~0.14/s); it cannot keep up with a rover faster than ~0.5 m/s.
- Each following->searching transition restarts the re-acquire window, so a tag flickering about every 5 s keeps the drone hovering instead of handing back.
- PX4 `optical_flow_range` gate listens for `OPTICAL_FLOW` (#100); PX4 may only publish `OPTICAL_FLOW_RAD` (#106).
- **TRD altitude of 100-120 m:** a 0.5 m tag at 1080p / 81 deg HFOV is ~6 px at 100 m and will not be detected. Roughly 1.8-2.2 m tags (or a real zoom path) are needed at that range, and VIO at that height needs a suitable global-shutter camera + synced IMU.
- **Full SITL (WSL2, PX4 v1.15.4 + Gazebo), after the latency fixes:** the circling-rover mission completes end to end (`following -> align -> descend -> landing_native -> landed`, ~66 s), both with GNSS and with `--gps-denied --wind 4.0` (VIO). The sim video lags ground truth by about 1.6 s here (software rendering + x264 + RTSP), set as `camera_latency_s` in the SITL configs; it is a sim estimate, not a measurement of the real SIYI link.
- `manual_takeover_failsafe` passes in full PX4 SITL (latches out, FC to POSCTL, setpoints stop).
- **`verify_e2e_mission.py stationary_rover` / `moving_rover_0.5mps` / `gps_denied_wind_moving_rover` still time out in `following`:** the rover deck carries only an AprilTag, and the QR pad is a fixed ground model at (-1.5, 6.32) that only the circling rover passes over, so `align` never triggers. The README's earlier PASS results for these could not be reproduced here. Fix: put a QR on the deck or move the pad under the rover for those scenarios.
- Kite H7 behaviour is unknown; validate on the CUAV X7 Plus first.

---

# Daloft rover-autonomy: audit report

Scope: full read of `companion/`, `hardware/pi5`, configs, launchers, CI. I ran the repo's tests here:
26 unit tests and 6 closed-loop sim tests pass. Nothing was flown or run against real hardware.
I could not install `pupil-apriltags`, so the detector itself was not exercised.

**Why "passing" is weaker than it sounds:** the sim (`sitl_sim_test.py`) feeds the controller the true
relative position with no tilt, UAV yaw always 0, no gimbal error and only 60 ms latency. It proves the
state machine is consistent, not that the real vision-to-velocity chain is correct.

## A. Likely sources of position/heading error in GPS-denied tag following (fix/verify first)

> Found by code review. Drift was reported on a different project, not observed on this code; these are the places where this stack could produce the same class of error.

| # | Issue | Where | Why it matters |
|---|---|---|---|
| A1 | **No horizontal position/velocity source for the FC in the GPS-denied config.** `hardware/pi5/config.mission_gps_denied.json` uses `nav_mode: vio_external`, which needs an external VIO feed on UDP :14600. Nothing in the described hardware (SIYI gimbal camera + Pi) produces VIO. | `hardware/pi5/*gps_denied.json`, `navigation.py` | PX4 OFFBOARD / ArduPilot GUIDED velocity setpoints are only held if the EKF has horizontal velocity. Without it the vehicle drifts with wind/IMU bias regardless of vision. This is the classic "random direction drift". |
| A2 | **Quaternion is not converted ENU->NED.** `ExternalNavBridge.ingest_dict` converts position and velocity from ENU but passes `q` through unchanged (ROS body=FLU/world=ENU, MAVLink needs FRD/NED). The optical-flow bridge sends identity `q` always. | `navigation.py:22-57`, `bridges/*.py` | If the FC fuses external-vision yaw (EKF2_EV_CTRL yaw bit / ArduPilot ExtNav yaw), heading becomes wrong or pinned to north, so every body-frame velocity command points the wrong way. |
| A3 | **Drone roll/pitch is never used.** `ATTITUDE` roll/pitch is stored but never applied. Only gimbal pitch goes into `cam_to_body_frd`. | `pose_estimator.py:95-103`, `mission.py` (grep shows no use) | If SIYI 0x0D pitch is body-relative, every degree of airframe tilt is ~1.7% of altitude as position error (5 deg at 20 m = 1.7 m). It also feeds back: the drone tilts to move, which shifts the apparent target. Bench test below settles it. |
| A4 | **Camera/stream latency not compensated.** `capture_ts` is stamped when Pi `read()` returns, not at exposure. RTSP H.264 adds ~100-300 ms. | `inputs.py:410-427` | Error = relative velocity x latency (0.2 s x 2 m/s = 0.4 m), and a delayed loop with gain oscillates. Add a `camera_latency_s` config and subtract it from `capture_ts`. |
| A5 | **Offset-only fallback has no altitude scaling.** When zoom != 1 PnP is disabled; control becomes `normalized_offset x max_follow_speed`. | `mission.py:936-940`, `pose_estimator.py:192` | Loop gain rises as altitude falls (same offset = smaller ground distance), so it can oscillate at low altitude. Velocity should scale with altitude x tan(fov x offset), through the PID. |
| A6 | **Zoom is assumed, never read back.** `request_zoom` sets `zoom_level` immediately; SIYI 0x0F support on A8 mini is unconfirmed. | `siyi_gimbal.py:68-73` | If zoom silently fails, the code believes zoom=3 and discards pose, flying on the crude offset path (A5). If it works, you still lose metric pose above 12 m. |
| A7 | **SIYI ACK steals the attitude read.** After 0x0E/0x08/0x0F (need-ack set) one `recvfrom` often returns the ACK, not the 0x0D reply; the real reply is dropped when the socket closes. A new socket is created per poll. | `siyi_gimbal.py:88-118` | Pitch stays stale exactly when the gimbal is moving, so the camera-to-body rotation is wrong exactly when pitch changes. Use one persistent socket and match on cmd_id. |

## B. Mission-level design risks

1. **Tag lost for ~1.5 s latches the companion out until disarmed on the ground** (`mission.py:804-809`, `_latch_manual`). One glare/blur/gimbal-slew dropout ends the sortie. Prefer: hold position, re-acquire for N s, then escalate.
2. **Fallback mode is POSCTL/LOITER.** Latches fire on EKF loss; in a GPS-denied setup those modes may not be available or will drift. Choose ALT_HOLD / ALTCTL, or a defined hover/land, and test it.
3. **Handover to native LAND at commit height does not follow a moving rover.** ArduPilot LAND uses PLND only if configured. Plain PX4 `AUTO.LAND` does not do precision landing (needs the precland mode). At 2 m/s the rover moves ~3 m during a 1.5 s final descent. The sim hides this by modelling an ideal precland.
4. **PX4 takeoff altitude:** `MAV_CMD_NAV_TAKEOFF` param7 is sent as relative metres; PX4 treats it as AMSL (`inputs.py:132`). Verify; the takeoff phase may never reach `takeoff_alt_m`.
5. **Rover velocity feed-forward** depends on `LOCAL_POSITION_NED`; with only optical flow the local position drifts, and over the 1.5 s differencing window that is acceptable, but `rover_vel_frd` (relative velocity, not rover velocity) is used as the fallback feed-forward and is the wrong quantity.
6. **No yaw control** (yaw_rate = 0 always): fine for hovering, but the rover turning away will leave the tag at the image edge.
7. QR pose uses `qr_edge_mm` = symbol edge. Quiet zone must not be included or range is off by 10-20%.

## C. Perception / compute

- Detection runs on the full 1080p RTSP main stream on the Pi, serially with QR decode on every frame in `following`. Expect low FPS on a Pi. Use `quad_decimate` 2.0 (the Pi 3 profile already does) or the `sub.264` stream, and decode QR only when near.
- No `camera_calibration` in any shipped config (bench audit warns). `hfov_deg` 81 nominal with no distortion correction; calibration image_size is never checked against the streamed resolution.
- `optical_flow_bridge.py` uses a fixed `--agl-m 5.0` (docstring says rangefinder), no gyro/tilt compensation, and `cv2.VideoCapture(0)` will not open a CSI camera on Pi OS Bookworm. Prefer feeding the FC native `OPTICAL_FLOW_RAD` + rangefinder so the EKF handles gyro compensation. Note `nav_mode: optical_flow_range` never instantiates the UDP bridge; it expects the FC to report flow itself.

## D. Security / ops

- Default HTTP token `daloft_aero` is printed in the README and launchers, server binds `0.0.0.0`, plain HTTP. Anyone on the drone's network can POST `engage`, `auto_launch`. Make `DALOFT_TOKEN` mandatory (or random at startup) and don't bind 0.0.0.0 by default.
- `/api/status` and `/api/preview.jpg` are unauthenticated.
- ODOMETRY is sent with `time_usec=0`; confirm your FC build handles that (set a real timestamp).
- Default EKF origin is Zurich (`vio_origin_lat/lon`), harmless but set your site.
- `start_companion.bat` uses `requirements.txt`; the Pi 5 `setup_pi5.sh` installs from `hardware/pi5/requirements.txt`. Keep them in sync.

## E. Checked and found OK

- SIYI packet framing/CRC, command IDs 0x08/0x0D/0x0E, A8 mini angle limits.
- `cam_to_body_frd` math and PnP corner order (matches apriltag/OpenCV convention).
- MAVLink type mask `0x05C7` (velocity + yaw rate), BODY_NED velocity, mode IDs for PX4 and ArduPilot.
- PID: integrator clamp, anti-windup, slew limiter behave.
- **Kalman latency buffer:** I suspected an interleaving bug; a simulation with 30-250 ms processing time showed no bias (<2 cm) and correct velocity. Not a problem.

## E2. Second opinion (Opus advisor), checked against the code by me

Confirmed, and worse than I first wrote:
- **Optical-flow bridge forward axis is inverted** (`bridges/optical_flow_bridge.py:26`). Moving forward makes ground features move toward the image bottom (+dy), so forward speed should be `+dy`; the code uses `-dy`. Fed into the EKF this is positive feedback on the forward axis. The sideways axis is correct. It also sends camera-frame speeds as NED with no yaw rotation, a fixed height (`z = -agl`), identity orientation, and `time_usec = 0`. PX4's default external-vision fusion (`EKF2_EV_CTRL`) then pins heading and height to those constants. This bridge alone can explain "drifts in random directions".
- **Estimator health check is wrong** (`inputs.py:273,278`). Bit 0x04 is vertical velocity, not horizontal position, so `ekf_horiz_ok` can pass with no horizontal position. Test 0x08 or 0x10 instead.
- **`tag_id: 0` disables a fallback.** `mission.py:1053` and `:1089` require `active_tag_id not in (None, 0)`, so the "estimate the QR position from the tag" path never runs with the shipped config (`tag_id: 0`). Use a non-zero tag id or fix the check.
- **Latch fallback is fire-and-forget** (`_latch_manual`): one POSCTL/LOITER request, no acknowledgement check or retry. Without a horizontal source PX4 downgrades POSCTL and the drone drifts. Use ALTCTL / ALT_HOLD for GPS-denied.
- **Gimbal nothing gates on `gimbal_connected`.** If the UDP link is dead the code assumes -45 deg, while the gimbal boots near 0 deg. Gimbal yaw is also ignored and follow mode is never commanded (0x0C), so a lagging or locked gimbal yaw rotates the whole error vector.
- **PX4 takeoff:** with the AMSL reading, a 6.5 m target is below the minimum, so PX4 climbs only to `MIS_TAKEOFF_ALT` (default 2.5 m) and `taking_off` then waits up to 120 s and latches. PX4/ArduPilot also need an EKF origin without GPS, and `SET_GPS_GLOBAL_ORIGIN` is sent only in `vio_external` mode.
- **Precision landing:** PX4 needs `AUTO.PRECLAND`; ArduPilot needs `PLND_ENABLED=1`, `PLND_TYPE=1` and moving-target support in `PLND_OPTIONS`.
- **Bind address:** the code defaults to 127.0.0.1, but `start_pi5.sh` and `start_companion.bat` pass `--bind 0.0.0.0`.
- Descent using only the image offset runs at full descent speed with no lateral gate (`mission.py:1100-1102`), and `_is_aligned` by offset assumes the camera looks straight down even at -60 deg.
- `sim_time_scale` (`mission.py:259-271`) is re-estimated from FC time in real flight and scales the PID, tracker and rover speed. Pin it to 1.0 for real flights.

Disagreement with my own findings:
- **Drone tilt (A3): probably less serious.** The advisor believes (about 70% confidence, not verified against the SIYI SDK) that 0x0D pitch/roll are earth-referenced from the gimbal's own IMU. If so, `cam_to_body_frd` already gives a level, heading-aligned frame, which is what BODY_NED velocity expects. The residual risk is the gimbal horizon drifting under acceleration unless the FC attitude is fed to it (0x22): about 1.7 cm per metre of height per degree. Run bench test 1 to settle it.
- **Kalman rollback (H3):** the advisor reads the snapshot timing as an interleaving bug. By the code that is right, but my simulation (30-250 ms processing time) showed under 2 cm error, so treat it as low priority. The cheap fix is to save the snapshot under the capture time, not the processing time.
- **PX4 flow message:** PX4 mainly streams `OPTICAL_FLOW_RAD` (#106), not #100, so the `optical_flow_range` gate may never pass on PX4. Verify on the bench (low-medium confidence).

Not verified by anyone: the SIYI 0x0D reference frame against the official SDK, and PX4 mode requirements without GPS.

## F. Quick bench tests (props off) to confirm the big ones

1. **Gimbal frame (A3):** hold the airframe, tilt it by hand +/-15 deg pitch with gimbal enabled, and log SIYI 0x0D pitch. Unchanged = earth-stabilised (then A3 is mostly moot); changes = body-relative (add attitude compensation).
2. **Heading/yaw (A2):** with VIO/flow on, rotate the airframe by hand and confirm FC yaw follows, not pinned.
3. **Latency (A4):** point at a blinking LED/screen timer, compare the frame timestamp with wall clock.
4. **Zoom (A6):** command 3x, read the stream and confirm the field of view actually changed.
5. **Dry-run velocity direction:** props off, offboard setpoints logged, move the tag left/right/forward and check the sign of vx/vy in the blackbox.
