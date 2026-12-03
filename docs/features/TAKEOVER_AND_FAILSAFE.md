# Feature Spec: Autonomous Sortie, Takeover, Descent & Failsafe Latch

**Source Modules:** [`mission.py`](../../companion/mission.py), [`inputs.py`](../../companion/inputs.py)

## 1. Two Entry Paths (Pilot Takeover & Full Autonomous Launch)

| Entry Action | Preconditions | Lifecycle |
|---|---|---|
| **`engage`** (Pilot Hover -> Onboard Takeover) | `--control-mode flight`, `!authority_latched_out`, all hardware preflight gates green, `armed == True` (unless `allow_disarmed_bench_takeover: true`). | `ready_to_engage` (`0.6 s` PX4 neutral priming) -> `OFFBOARD`/`GUIDED` -> `searching` -> `following` -> `align`/`descend` or `landing_review`. |
| **`auto_launch`** (Full Autonomous Arm & Takeoff) | `--control-mode flight`, `allow_auto_takeoff: true`, `!authority_latched_out`, all preflight gates green, `armed == False`. | `arming` (`MAV_CMD_COMPONENT_ARM_DISARM`) -> `taking_off` (`MAV_CMD_NAV_TAKEOFF` to `takeoff_alt_m`) -> `ready_to_engage` -> `OFFBOARD`/`GUIDED` -> `searching` -> ... |

## 2. Tracking, Alignment, Commit Height & Native Landing
- **`following`:** Uses 3D `tag_body_frd` (or normalized 2D offset fallback) to emit bounded horizontal velocity (`<= max_follow_speed_mps`, default `0.8 m/s`). Enforces `min_follow_alt_m` (`2.0 m` AGL floor via rangefinder/local alt).
- **`align` & `descend` (`allow_auto_landing: true`):**
  - When `rover_qr` is observed in the same frame as `rover_tag`, gimbal pitches to `-90°` nadir and `align` centers over `qr_body_frd` (`<= 0.30 m` for 3 consecutive ticks).
  - `descend` commands bounded vertical speed (`max_descent_speed_mps = 0.35 m/s` down) while continuously checking `rover_qr` and `rangefinder_m`.
  - **Above `commit_height_m` (`1.2 m`):** QR loss freezes descent back to `align` (with `camera_timeout` re-acquire window, max 2 retries before manual latch).
  - **At/below `commit_height_m` (`<= 1.2 m`):** One-way handoff to FC-native `AUTO.LAND` (PX4) or `LAND` (ArduPilot), immediately halting all companion setpoints (`landing_native`). Touchdown and FC auto-disarm (`EXTENDED_SYS_STATE == on_ground` + `armed == False`) transition to `landed`. Companion **never** sends an in-air disarm command.
- **When `allow_auto_landing: false` (default):** `following` + `rover_qr` holds safely in `landing_review` (`0, 0, 0` hover) with `moving_deck_descent: false`.

## 3. Geofence, Manual Takeover & Sortie Lockout (`F-03`)
- **Geofence & Ceiling:** `hypot(pos_n_m, pos_e_m) > geofence_radius_m` (`50 m`) or `altitude_m > max_altitude_m` (`25 m`) immediately halts setpoints and triggers `manual_takeover` latch.
- **RC Mode Switch Takeover:** Any FC `HEARTBEAT` leaving `OFFBOARD` / `GUIDED` during `companion_onboard` immediately latches `authority_latched_out = True` with **zero** competing `DO_SET_MODE` packets.
- **Operator Manual Takeover (`manual_takeover`):** Immediately stops setpoints, sends one `POSCTL` (PX4) / `LOITER` (ArduPilot) fallback command, and latches out until ground `DISARMED` + `reset_latch`.
