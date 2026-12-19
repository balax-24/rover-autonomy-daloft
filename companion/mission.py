"""Companion mission lifecycle, full flight-envelope supervisor, and takeover authority."""
from collections import deque
from datetime import datetime, timezone
import math
from threading import Lock
from time import monotonic

from tracker import TargetVelocityTracker, VelocityPIDController

AUTONOMOUS_MODES = {"px4": "OFFBOARD", "ardupilot": "GUIDED"}
FALLBACK_MODES = {"px4": "POSCTL", "ardupilot": "LOITER"}
# Position-hold modes need a horizontal position source; without GPS fall back to altitude hold only
FALLBACK_MODES_NO_GPS = {"px4": "ALTCTL", "ardupilot": "ALT_HOLD"}
NATIVE_LAND_MODES = {"px4": "AUTO.LAND", "ardupilot": "LAND"}
LANDED_STATE_NAMES = {0: "unknown", 1: "on_ground", 2: "in_air", 3: "takeoff", 4: "landing"}
MAV_STATE_NAMES = {
    0: "UNINIT", 1: "BOOT", 2: "CALIBRATING", 3: "STANDBY",
    4: "ACTIVE", 5: "CRITICAL", 6: "EMERGENCY", 7: "POWEROFF", 8: "TERMINATING",
}
GPS_FIX_NAMES = {0: "NO_GPS", 1: "NO_FIX", 2: "2D_FIX", 3: "3D_FIX", 4: "DGPS", 5: "RTK_FLOAT", 6: "RTK_FIXED"}


class Mission:
    def __init__(
        self,
        source,
        stack,
        timeout=2.5,
        camera_timeout=None,
        clock=monotonic,
        control_mode="observe",
        nav_mode="gnss",
        min_battery_pct=20,
        require_gps_fix=False,
        require_rc_link=False,
        geofence_radius_m=150.0,
        max_altitude_m=90.0,
        min_follow_alt_m=3.0,
        takeoff_alt_m=25.0,
        coarse_approach_alt_m=12.0,
        search_zoom_factor=3.0,
        commit_height_m=1.2,
        max_follow_speed_mps=2.5,
        max_descent_speed_mps=0.6,
        px4_prime_delay_s=0.6,
        kp=0.75,
        ki=0.05,
        kd=0.12,
        max_accel_mps2=1.8,
        obstacle_stop_m=1.8,
        allow_disarmed_bench_takeover=True,
        allow_auto_takeoff=False,
        allow_auto_landing=False,
        precision_landing=False,
        reacquire_timeout_s=6.0,
        min_camera_fps=5.0,
        adapt_sim_time=False,
    ):
        if control_mode not in ("observe", "flight"):
            raise ValueError("control_mode must be 'observe' or 'flight'")
        if nav_mode not in ("gnss", "vio_external", "optical_flow_range", "baro_alt_only"):
            raise ValueError("Invalid nav_mode")
        self.source = source
        self.stack = stack
        self.timeout = float(timeout)
        self.camera_timeout = float(camera_timeout if camera_timeout is not None else timeout)
        self.clock = clock
        self.control_mode = control_mode
        self.nav_mode = nav_mode
        self.min_battery_pct = int(min_battery_pct)
        self.require_gps_fix = bool(require_gps_fix) and (nav_mode == "gnss")
        self.require_rc_link = bool(require_rc_link)
        self.geofence_radius_m = float(geofence_radius_m)
        self.max_altitude_m = float(max_altitude_m)
        self.min_follow_alt_m = float(min_follow_alt_m)
        self.takeoff_alt_m = float(takeoff_alt_m)
        self.coarse_approach_alt_m = float(coarse_approach_alt_m)
        self.search_zoom_factor = float(search_zoom_factor)
        self.commit_height_m = float(commit_height_m)
        self.max_follow_speed_mps = float(max_follow_speed_mps)
        self.max_descent_speed_mps = float(max_descent_speed_mps)
        self.px4_prime_delay_s = float(px4_prime_delay_s)
        self.obstacle_stop_m = float(obstacle_stop_m)
        self.allow_disarmed_bench_takeover = bool(allow_disarmed_bench_takeover)
        self.allow_auto_takeoff = bool(allow_auto_takeoff)
        self.allow_auto_landing = bool(allow_auto_landing)
        # PX4 plain AUTO.LAND ignores LANDING_TARGET; AUTO.PRECLAND needs the PLD_* params set
        self.land_mode = "AUTO.PRECLAND" if (stack == "px4" and precision_landing) else NATIVE_LAND_MODES[stack]
        self.reacquire_timeout_s = float(reacquire_timeout_s)
        self.min_camera_fps = float(min_camera_fps)
        # only Gazebo/SITL runs below real time; on real hardware the clock must stay at 1.0
        self.adapt_sim_time = bool(adapt_sim_time)
        self.reacquire_deadline = None
        self.ground_amsl_m = None

        self.lock = Lock()
        self.preview = None
        self.events = deque(maxlen=80)
        self.fc_messages = deque(maxlen=24)
        self.phase = "idle"
        self.reason = "Waiting for FC heartbeat and camera stream"

        self.fc = None
        self.camera = self.tag = self.qr = None
        self.camera_frozen = False
        self.camera_fps = 0.0
        self.camera_error = None
        self.telemetry_endpoint = ""
        self.camera_source = ""

        self.fc_hb_count = 0
        self.companion_hb_count = 0
        self.companion_hb_ts = None

        self.battery_pct = self.battery_v = None
        self.sensors_healthy = self.rc_healthy_flag = None
        self.sys_status_ts = None

        self.gps_fix_type = self.gps_satellites = self.gps_hdop = self.gps_ts = None
        self.altitude_m = self.groundspeed_mps = self.vz_mps = self.position_ts = None
        self.pos_n_m = self.pos_e_m = 0.0
        self.vel_n_mps = self.vel_e_mps = 0.0
        self.rangefinder_m = self.rangefinder_ts = None
        self.prev_rangefinder_m = None
        self.obstacle_min_m = self.obstacle_ts = None
        self.roll_deg = self.pitch_deg = self.yaw_deg = self.attitude_ts = None
        self.rc_rssi = self.rc_chancount = self.rc_ts = None
        self.landed_state = "unknown"
        self.last_ack = None

        # Gimbal & 3D pose state
        self.gimbal_connected = False
        self.gimbal_pitch_deg = -45.0
        self.gimbal_zoom = 1.0
        self.last_gimbal_move_ts = None
        self.requested_gimbal_pitch_deg = None
        self._pitch_req_ts = -1e9
        self.last_rover_ned = None  # (clock time, north, east) of the last rover/QR fix
        self.requested_gimbal_zoom = None
        self.pose_calibrated = False

        # GPS-denied / EKF local navigation health
        self.ekf_horiz_ok = None
        self.ekf_variance = None
        self.ekf_ts = None
        self.ext_nav_ok = False
        self.ext_nav_age_ms = None
        self.ext_nav_quality = None
        self.ext_nav_ts = None
        self.flow_quality = None
        self.flow_ts = None
        self.yolo_active = False
        self.detector_backend = "opencv-aruco"
        self.active_tag_id = None
        self.decision_margin = None
        self.tag_body_frd = None
        self.qr_body_frd = None
        self.rover_vel_frd = (0.0, 0.0, 0.0)
        self.qr_vel_frd = (0.0, 0.0, 0.0)
        self.uav_pose_hist = deque(maxlen=120)
        self.rover_ned_hist = deque(maxlen=45)
        self.rover_vel_ned = (0.0, 0.0)
        self.fc_time_s = None
        self.fc_time_wall_ts = None
        self.sim_time_scale = 1.0
        self._last_phys_wall_ts = None
        self._phys_clock_s = 0.0
        self.qr_tag_offsets = {}
        self.tag_tracker = TargetVelocityTracker()
        self.qr_tracker = TargetVelocityTracker(alpha=0.6, beta=0.3, max_jump_m=2.0, coast_timeout_s=0.35)
        self.xy_pid = VelocityPIDController(
            kp=kp, ki=ki, kd=kd, max_speed=self.max_follow_speed_mps, max_accel=max_accel_mps2,
        )
        self.pi_health = {"cpu_temp_c": None, "throttled": None, "undervoltage_or_throttled": False}
        self.landing_target_tx_count = 0
        self.target_offset = None
        self.align_stable_ticks = 0
        self.align_retries = 0

        # Authority & command queues
        self.control_owner = "pilot_fc"
        self.authority_latched_out = False
        self.phase_enter_ts = self.clock()
        self.engage_requested_ts = None
        self.pending_mode_request = None
        self.pending_fc_command = None  # ("arm", True) | ("takeoff", alt_m)
        self.mode_request_dispatched = False
        self.last_mode_dispatch_ts = None
        self.guidance_epoch = 0

    def _request_pitch(self, pitch, min_interval=2.5):
        """Rate-limited gimbal pitch request: poses taken while the gimbal slews are unreliable."""
        now = self.clock()
        if now - self._pitch_req_ts >= min_interval:
            self.requested_gimbal_pitch_deg = pitch
            self._pitch_req_ts = now

    def _sweep_gimbal_for_lost_tag(self):
        """Tag left the view mid-mission: cycle nadir / oblique / wide so it can be seen again."""
        self._request_pitch((-90.0, -60.0, -45.0)[int(self.clock() / 1.5) % 3], min_interval=1.5)

    def _project_to_now(self, body_frd, capture_ts):
        """Re-express a body-frame fix taken at capture_ts in the body frame of the drone's current pose.

        Video is old by the time it is processed; without this the drone keeps flying at a target it has
        already reached. Needs a fresh position source; otherwise the fix is returned unchanged.
        """
        if body_frd is None or capture_ts is None or not self.uav_pose_hist or not self._fresh(self.position_ts, 2.0):
            return body_frd, False
        t_cap, un, ue, uyaw = min(self.uav_pose_hist, key=lambda q: abs(q[0] - capture_ts))
        if abs(t_cap - capture_ts) > 0.3 or self.clock() - capture_ts > 3.0:
            return body_frd, False
        yc, yn = math.radians(uyaw), math.radians(self.yaw_deg or 0.0)
        tn = un + body_frd[0] * math.cos(yc) - body_frd[1] * math.sin(yc)
        te = ue + body_frd[0] * math.sin(yc) + body_frd[1] * math.cos(yc)
        dn, de = tn - self.pos_n_m, te - self.pos_e_m
        return (dn * math.cos(yn) + de * math.sin(yn), -dn * math.sin(yn) + de * math.cos(yn), body_frd[2]), True

    def _recover_toward_last_rover(self):
        """Tag lost mid-mission: creep back toward where the rover was last seen (a pitch-only gimbal cannot look behind)."""
        last = self.last_rover_ned
        if last is None or not self._fresh(self.position_ts, 2.0) or self.clock() - last[0] > 15.0:
            return 0.0, 0.0
        dn, de = last[1] - self.pos_n_m, last[2] - self.pos_e_m
        if math.hypot(dn, de) < 1.0:
            return 0.0, 0.0
        yr = math.radians(self.yaw_deg or 0.0)
        bf = dn * math.cos(yr) + de * math.sin(yr)
        br = -dn * math.sin(yr) + de * math.cos(yr)
        lim = min(0.8, self.max_follow_speed_mps)
        return round(max(-lim, min(lim, 0.5 * bf)), 3), round(max(-lim, min(lim, 0.5 * br)), 3)

    def _fallback_mode(self):
        # POSCTL/LOITER are refused by the FC without a horizontal position source, so use
        # altitude-hold unless the GPS-denied source is healthy right now
        has_position = self.nav_mode == "gnss" or self._gates()["ekf_gnss"]
        return (FALLBACK_MODES if has_position else FALLBACK_MODES_NO_GPS)[self.stack]

    def update_ground_amsl(self, amsl_m):
        with self.lock:
            self.ground_amsl_m = float(amsl_m)

    def _add_event(self, message):
        self.events.append({
            "time": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "message": message,
        })

    def _transition(self, phase, reason):
        if (phase, reason) != (self.phase, self.reason):
            qr_phases = ("align", "descend")
            if phase != self.phase and not (phase in qr_phases and self.phase in qr_phases):
                self.xy_pid.reset()
                self.rover_vel_ned = (0.0, 0.0)
                self.rover_ned_hist.clear()
            if phase == "searching" and self.phase in ("following", "align", "descend", "landing_review"):
                self.reacquire_deadline = self.clock() + self.reacquire_timeout_s
            elif phase != "searching":
                self.reacquire_deadline = None
            self.phase, self.reason = phase, reason
            self.phase_enter_ts = self.clock()
            self._add_event(f"{phase}: {reason}")

    def set_link_info(self, telemetry_endpoint="", camera_source=""):
        with self.lock:
            self.telemetry_endpoint = telemetry_endpoint
            self.camera_source = camera_source

    def set_camera_error(self, msg):
        with self.lock:
            self.camera_error = msg

    def _phys_now(self):
        """Monotonic physical time (matches wall-clock at 1x RTF and sim-time at sub-real-time RTF)."""
        now = self.clock()
        if self._last_phys_wall_ts is None:
            self._last_phys_wall_ts = now
            self._phys_clock_s = now
            return self._phys_clock_s
        dw = max(0.0, now - self._last_phys_wall_ts)
        self._last_phys_wall_ts = now
        self._phys_clock_s += dw * self.sim_time_scale
        return self._phys_clock_s

    def _mode_matches(self, mode_str, expected_mode):
        if not mode_str or not expected_mode:
            return False
        norm = str(mode_str).strip().upper()
        exp = expected_mode.upper()
        return norm == exp or exp in norm

    def telemetry(self, stack, armed, mode, system_status=4):
        with self.lock:
            self._advance()
            now = self.clock()
            self.fc = (now, stack, armed, mode, system_status)
            self.fc_hb_count += 1
            self._advance()

    def update_sys_status(self, battery_mv=None, battery_pct=None, sensors_healthy=None, rc_healthy=None):
        with self.lock:
            if battery_mv is not None and battery_mv > 0:
                self.battery_v = round(battery_mv / 1000.0, 2)
            if battery_pct is not None and 0 <= battery_pct <= 100:
                self.battery_pct = int(battery_pct)
            if sensors_healthy is not None:
                self.sensors_healthy = bool(sensors_healthy)
            if rc_healthy is not None:
                self.rc_healthy_flag = bool(rc_healthy)
            self.sys_status_ts = self.clock()

    def update_gps(self, fix_type, satellites, eph=None):
        with self.lock:
            self.gps_fix_type = int(fix_type)
            self.gps_satellites = int(satellites)
            if eph is not None and eph < 65535:
                self.gps_hdop = round(float(eph) / 100.0, 2)
            self.gps_ts = self.clock()

    def update_position(self, alt_m, vx=0.0, vy=0.0, vz=0.0, x_n=0.0, y_e=0.0, fc_time_s=None):
        with self.lock:
            now = self.clock()
            self.altitude_m = round(float(alt_m), 2)
            self.pos_n_m = float(x_n)
            self.pos_e_m = float(y_e)
            self.vel_n_mps = float(vx)
            self.vel_e_mps = float(vy)
            self.groundspeed_mps = round(math.hypot(float(vx), float(vy)), 2)
            self.vz_mps = round(float(vz), 2)
            self.position_ts = now
            if fc_time_s is not None and self.adapt_sim_time:
                ft = float(fc_time_s)
                if self.fc_time_s is None or self.fc_time_wall_ts is None or ft < self.fc_time_s:
                    self.fc_time_s = ft
                    self.fc_time_wall_ts = now
                else:
                    dw = now - self.fc_time_wall_ts
                    df = ft - self.fc_time_s
                    if dw >= 0.4 and 0.05 <= df <= 5.0:
                        inst_scale = max(0.2, min(1.5, df / dw))
                        self.sim_time_scale = 0.8 * self.sim_time_scale + 0.2 * inst_scale
                        self.fc_time_s = ft
                        self.fc_time_wall_ts = now
            self.uav_pose_hist.append((self.position_ts, self.pos_n_m, self.pos_e_m, self.yaw_deg or 0.0))

    def update_rangefinder(self, dist_m):
        with self.lock:
            if dist_m is not None and dist_m > 0.0:
                new_val = round(float(dist_m), 2)
                prev_val = self.rangefinder_m
                if (
                    self.phase == "descend"
                    and prev_val is not None
                    and (prev_val - new_val) >= 1.2
                    and (self.control_owner == "companion_onboard" or self.control_mode == "flight")
                ):
                    self.prev_rangefinder_m = prev_val
                    self.rangefinder_m = new_val
                    self.rangefinder_ts = self.clock()
                    self._latch_manual(
                        f"Sudden rangefinder drop ({prev_val:.2f}m -> {new_val:.2f}m); obstacle/deck hazard in descent",
                        request_fallback=(self.control_owner == "companion_onboard"),
                    )
                    return
                self.prev_rangefinder_m = prev_val
                self.rangefinder_m = new_val
                self.rangefinder_ts = self.clock()

    def update_obstacle_distance(self, min_m):
        with self.lock:
            if min_m is not None and min_m > 0.0:
                self.obstacle_min_m = round(float(min_m), 2)
                self.obstacle_ts = self.clock()

    def update_pi_health(self, health):
        with self.lock:
            if isinstance(health, dict):
                self.pi_health = dict(health)

    def update_attitude(self, roll_deg, pitch_deg, yaw_deg):
        with self.lock:
            self.roll_deg = round(float(roll_deg), 1)
            self.pitch_deg = round(float(pitch_deg), 1)
            self.yaw_deg = round(float(yaw_deg) % 360.0, 1)
            self.attitude_ts = self.clock()

    def update_rc(self, rssi, chancount):
        with self.lock:
            self.rc_rssi = int(rssi)
            self.rc_chancount = int(chancount)
            self.rc_ts = self.clock()

    def update_landed_state(self, state_code):
        with self.lock:
            self.landed_state = LANDED_STATE_NAMES.get(state_code, "unknown")

    def update_gimbal(self, connected, pitch_deg, zoom_level=1.0):
        with self.lock:
            self.gimbal_connected = bool(connected)
            new_pitch = round(float(pitch_deg), 1)
            if abs(new_pitch - self.gimbal_pitch_deg) > 1.5:
                self.last_gimbal_move_ts = self.clock()
            self.gimbal_pitch_deg = new_pitch
            self.gimbal_zoom = round(float(zoom_level), 1)

    def consume_gimbal_request(self):
        with self.lock:
            p = self.requested_gimbal_pitch_deg
            z = self.requested_gimbal_zoom
            self.requested_gimbal_pitch_deg = None
            self.requested_gimbal_zoom = None
            return p, z

    def update_ekf_status(self, horiz_ok, variance=0.0):
        with self.lock:
            self.ekf_horiz_ok = bool(horiz_ok)
            self.ekf_variance = round(float(variance), 3)
            self.ekf_ts = self.clock()

    def update_external_nav(self, ok, age_ms, quality, cov_xy=0.0):
        with self.lock:
            self.ext_nav_ok = bool(ok)
            self.ext_nav_age_ms = float(age_ms)
            self.ext_nav_quality = round(float(quality), 2)
            self.ext_nav_ts = self.clock()

    def update_optical_flow(self, quality):
        with self.lock:
            self.flow_quality = int(quality)
            self.flow_ts = self.clock()

    def record_statustext(self, severity, text):
        with self.lock:
            clean = str(text).strip()
            if not clean:
                return
            self.fc_messages.append({
                "time": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                "severity": int(severity),
                "text": clean,
            })
            if severity <= 4:
                self._add_event(f"FC[{severity}]: {clean}")

    def record_command_ack(self, command, result_text):
        with self.lock:
            self.last_ack = f"CMD {command}: {result_text}"
            self._add_event(f"ACK {self.last_ack}")

    def mark_companion_heartbeat(self):
        with self.lock:
            self.companion_hb_ts = self.clock()
            self.companion_hb_count += 1

    def mark_landing_target_sent(self):
        with self.lock:
            self.landing_target_tx_count += 1

    def consume_pending_mode_request(self):
        with self.lock:
            if self.pending_mode_request is None:
                return None
            kind, target_mode = self.pending_mode_request
            prime_wall_s = min(2.0, self.px4_prime_delay_s / max(0.25, self.sim_time_scale))
            if (
                kind == "engage"
                and self.stack == "px4"
                and not self.mode_request_dispatched
                and self.engage_requested_ts is not None
                and (self.clock() - self.engage_requested_ts) < prime_wall_s
            ):
                return None
            self.mode_request_dispatched = True
            self.last_mode_dispatch_ts = self.clock()
            self.pending_mode_request = None
            return (kind, target_mode)

    def consume_pending_fc_command(self):
        with self.lock:
            cmd = self.pending_fc_command
            self.pending_fc_command = None
            return cmd

    def store_preview(self, jpeg):
        with self.lock:
            self.preview = (self.clock(), jpeg)

    def fresh_preview(self):
        with self.lock:
            if self.preview and self._fresh(self.preview[0], self.camera_timeout):
                return self.preview[1]
            return None

    def vision(
        self, tag, qr, target_offset=None, frozen=False, fps=0.0,
        tag_body_frd=None, qr_body_frd=None, pose_calibrated=False, yolo_used=False,
        detector_backend=None, active_tag_id=None, decision_margin=None, capture_ts=None,
    ):
        with self.lock:
            self._advance()
            now = self.clock()
            self.camera_frozen = bool(frozen)
            self.camera_fps = round(float(fps), 1)
            self.pose_calibrated = bool(pose_calibrated)
            self.yolo_active = bool(yolo_used)
            if detector_backend:
                self.detector_backend = str(detector_backend)
            self.camera_error = "Camera stream frozen (repeated identical frames)" if frozen else None
            raw_tag_frd, raw_qr_frd = tag_body_frd, qr_body_frd  # capture-time fixes (before projection to the current pose)
            if not frozen:
                self.camera = now
                self.guidance_epoch += 1
                pnow = self._phys_now()
                pcapture = (pnow - max(0.0, now - float(capture_ts)) * self.sim_time_scale) if capture_ts is not None else pnow
                tag_body_frd, tag_projected = self._project_to_now(tag_body_frd if tag else None, capture_ts)
                qr_body_frd, qr_projected = self._project_to_now(qr_body_frd, capture_ts)
                tracked = self.tag_tracker.update(tag_body_frd, pnow, capture_ts=pnow if tag_projected else pcapture)
                if tag:
                    self.tag = now
                    self.target_offset = target_offset
                    self.active_tag_id = active_tag_id
                    self.decision_margin = decision_margin
                    self.tag_body_frd = tracked["pos_frd"] if tracked else tag_body_frd
                    self.rover_vel_frd = tracked["vel_frd"] if tracked else (0.0, 0.0, 0.0)
                else:
                    self.target_offset = None
                    self.active_tag_id = None
                    self.decision_margin = None
                    self.tag_body_frd = tracked["pos_frd"] if tracked else None
                    self.rover_vel_frd = tracked["vel_frd"] if tracked else (0.0, 0.0, 0.0)
                qr_active = bool(qr and (tag or self.phase in ("following", "align", "descend", "landing_native")))
                tracked_qr = self.qr_tracker.update(qr_body_frd if qr_active else None, pnow, capture_ts=pnow if qr_projected else pcapture)
                if qr_active:
                    self.qr = now
                    if target_offset is not None and not tag:
                        self.target_offset = target_offset
                    self.qr_body_frd = tracked_qr["pos_frd"] if tracked_qr else qr_body_frd
                    self.qr_vel_frd = tracked_qr["vel_frd"] if tracked_qr else (0.0, 0.0, 0.0)
                    if tag and self.qr_body_frd is not None and self.tag_body_frd is not None:
                        ox = self.qr_body_frd[0] - self.tag_body_frd[0]
                        oy = self.qr_body_frd[1] - self.tag_body_frd[1]
                        prev = self.qr_tag_offsets.get(self.active_tag_id, (ox, oy))
                        self.qr_tag_offsets[self.active_tag_id] = (
                            0.8 * prev[0] + 0.2 * ox,
                            0.8 * prev[1] + 0.2 * oy,
                        )
                else:
                    self.qr_body_frd = None
                    self.qr_vel_frd = (0.0, 0.0, 0.0)
            meas_xy = None
            if not frozen:
                if self.phase in ("align", "descend"):
                    if qr_active and raw_qr_frd is not None:
                        meas_xy = (float(raw_qr_frd[0]), float(raw_qr_frd[1]))
                elif qr_active and raw_qr_frd is not None:
                    meas_xy = (float(raw_qr_frd[0]), float(raw_qr_frd[1]))
                elif tag and raw_tag_frd is not None:
                    off = self.qr_tag_offsets.get(active_tag_id, (0.0, 0.0))
                    meas_xy = (float(raw_tag_frd[0]) + off[0], float(raw_tag_frd[1]) + off[1])
            gimbal_slewing = (
                self.last_gimbal_move_ts is not None
                and 0.0 <= (now - self.last_gimbal_move_ts) < 0.7
            )
            if meas_xy is not None and not gimbal_slewing and self._fresh(self.position_ts, 2.0):
                t_meas = float(capture_ts) if capture_ts is not None else now
                if self.uav_pose_hist:
                    _, uav_n, uav_e, uav_yaw = min(self.uav_pose_hist, key=lambda p: abs(p[0] - t_meas))
                else:
                    uav_n, uav_e, uav_yaw = self.pos_n_m, self.pos_e_m, (self.yaw_deg or 0.0)
                yr = math.radians(uav_yaw)
                cy, sy = math.cos(yr), math.sin(yr)
                rn = uav_n + meas_xy[0] * cy - meas_xy[1] * sy
                re = uav_e + meas_xy[0] * sy + meas_xy[1] * cy
                if self.rover_ned_hist and (t_meas - self.rover_ned_hist[-1][0] > 2.0 or t_meas < self.rover_ned_hist[-1][0]):
                    self.rover_ned_hist.clear()
                skip_outlier = False
                if self.rover_ned_hist:
                    last_t, last_rn, last_re = self.rover_ned_hist[-1]
                    dt_prev = t_meas - last_t
                    if dt_prev > 0.0 and math.hypot(rn - last_rn, re - last_re) / max(0.05, dt_prev) > 4.0:
                        skip_outlier = True
                if not skip_outlier:
                    self.rover_ned_hist.append((t_meas, rn, re))
                    self.last_rover_ned = (now, rn, re)
                ref = None
                for entry in self.rover_ned_hist:
                    if t_meas - entry[0] >= 1.5:
                        ref = entry
                if ref is None and self.rover_ned_hist and (t_meas - self.rover_ned_hist[0][0]) >= 0.4:
                    ref = self.rover_ned_hist[0]
                if ref is not None:
                    dt_r = max(0.1, (t_meas - ref[0]) * max(0.2, self.sim_time_scale))
                    lim = self.max_follow_speed_mps
                    raw_vn = max(-lim, min(lim, (rn - ref[1]) / dt_r))
                    raw_ve = max(-lim, min(lim, (re - ref[2]) / dt_r))
                    alpha = 0.08
                    self.rover_vel_ned = (
                        (1.0 - alpha) * self.rover_vel_ned[0] + alpha * raw_vn,
                        (1.0 - alpha) * self.rover_vel_ned[1] + alpha * raw_ve,
                    )
            self._advance()

    def _fresh(self, timestamp, limit=None):
        if timestamp is None:
            return False
        bound = self.timeout if limit is None else limit
        return 0 <= self.clock() - timestamp <= bound

    def _current_agl_m(self):
        if self._fresh(self.rangefinder_ts, 2.0) and self.rangefinder_m is not None:
            return self.rangefinder_m
        if self._fresh(self.position_ts, 3.0) and self.altitude_m is not None:
            return self.altitude_m
        return None

    def _geofence_ok(self):
        if not self._fresh(self.position_ts, max(self.timeout, 4.0)):
            return True
        horiz = math.hypot(self.pos_n_m, self.pos_e_m)
        alt_ok = (self.altitude_m is None) or (self.altitude_m <= self.max_altitude_m)
        return horiz <= self.geofence_radius_m and alt_ok

    def _gates(self):
        fc_fresh = self.fc is not None and self._fresh(self.fc[0])
        fc_stack_ok = fc_fresh and self.fc[1] == self.stack
        fc_state_ok = fc_fresh and self.fc[4] not in (5, 6, 7, 8)
        sensors_ok = fc_state_ok and (self.sensors_healthy is not False)

        ekf_ok = True
        if self.nav_mode == "baro_alt_only":
            ekf_ok = False
        elif self.nav_mode == "vio_external":
            ext_fresh = self._fresh(self.ext_nav_ts, 0.6) and self.ext_nav_ok
            pos_fresh = self._fresh(self.position_ts, max(self.timeout, 4.0))
            ekf_healthy = (self.ekf_horiz_ok is not False) and ((self.ekf_variance or 0.0) <= 1.5)
            ekf_ok = ext_fresh and pos_fresh and ekf_healthy
        elif self.nav_mode == "optical_flow_range":
            flow_fresh = self._fresh(self.flow_ts, 1.5) and ((self.flow_quality or 0) >= 50)
            rf_fresh = self._fresh(self.rangefinder_ts, 1.5) and (self.rangefinder_m is not None)
            pos_fresh = self._fresh(self.position_ts, max(self.timeout, 4.0))
            ekf_ok = flow_fresh and rf_fresh and pos_fresh
        elif self.require_gps_fix:
            gps_fresh = self._fresh(self.gps_ts, max(self.timeout, 4.0))
            pos_fresh = self._fresh(self.position_ts, max(self.timeout, 4.0))
            ekf_ok = gps_fresh and (self.gps_fix_type is not None and self.gps_fix_type >= 3) and pos_fresh

        battery_ok = True
        if self.battery_pct is not None:
            battery_ok = self.battery_pct >= self.min_battery_pct
        elif self.control_mode == "flight" and self.require_gps_fix:
            battery_ok = self._fresh(self.sys_status_ts, max(self.timeout, 5.0)) and (self.battery_v is not None)

        rc_ok = True
        if self.require_rc_link:
            rc_via_channels = self._fresh(self.rc_ts, max(self.timeout, 4.0)) and (self.rc_chancount or 0) >= 4
            rc_via_sys = self._fresh(self.sys_status_ts, max(self.timeout, 4.0)) and (self.rc_healthy_flag is True)
            rc_ok = rc_via_channels or rc_via_sys

        camera_ok = self._fresh(self.camera, self.camera_timeout) and not self.camera_frozen
        geofence_ok = self._geofence_ok()
        obstacle_ok = True
        if self._fresh(self.obstacle_ts, 2.0) and self.obstacle_min_m is not None:
            obstacle_ok = self.obstacle_min_m >= self.obstacle_stop_m
        flight_auth = (
            self.control_mode == "flight"
            and self.control_owner == "companion_onboard"
            and not self.authority_latched_out
            and fc_stack_ok
            and sensors_ok
            and geofence_ok
            and obstacle_ok
        )

        return {
            "flight_controller": fc_stack_ok,
            "fc_sensors": fc_stack_ok and sensors_ok,
            "ekf_gnss": fc_stack_ok and ekf_ok,
            "battery_reserve": fc_stack_ok and battery_ok,
            "rc_link": fc_stack_ok and rc_ok,
            "geofence_ok": geofence_ok,
            "obstacle_ok": obstacle_ok,
            "camera": camera_ok,
            "rover_tag": camera_ok and self._fresh(self.tag, self.camera_timeout),
            "rover_qr": camera_ok and self._fresh(self.qr, self.camera_timeout),
            "not_latched": not self.authority_latched_out,
            "flight_authorized": flight_auth,
            "moving_deck_descent": bool(self.control_mode == "flight" and self.allow_auto_landing),
        }

    def _preflight_failures(self, gates):
        failures = []
        if not gates["flight_controller"]:
            if self.fc is None or not self._fresh(self.fc[0]):
                failures.append("No live FC HEARTBEAT")
            else:
                failures.append(f"FC stack mismatch (expected {self.stack}, got {self.fc[1]})")
        if not gates["fc_sensors"]:
            failures.append("FC sensors unhealthy or critical state")
        if not gates["ekf_gnss"]:
            if self.nav_mode == "baro_alt_only":
                failures.append("Baro-only mode cannot stabilize horizontal flight without GPS, VIO, or Optical Flow")
            elif self.nav_mode == "vio_external":
                failures.append("GPS-denied VIO external odometry or FC EKF local position unhealthy")
            elif self.nav_mode == "optical_flow_range":
                failures.append("GPS-denied Optical Flow + Rangefinder solution missing or out of range")
            else:
                failures.append("GNSS 3D fix / local position missing")
        if not gates["battery_reserve"]:
            failures.append(f"Battery reserve below {self.min_battery_pct}% or missing")
        if not gates["rc_link"]:
            failures.append("Pilot RC receiver link missing")
        if not gates["geofence_ok"]:
            failures.append("Aircraft outside geofence or altitude ceiling")
        if not gates["obstacle_ok"]:
            failures.append(f"Obstacle closer than {self.obstacle_stop_m:.1f}m safety radius")
        if not gates["camera"]:
            failures.append(self.camera_error or "Camera frames missing or stale")
        elif 0.0 < self.camera_fps < self.min_camera_fps:
            failures.append(f"Vision frame rate {self.camera_fps:.1f} Hz below {self.min_camera_fps:.1f} Hz (lower detect_width / raise quad_decimate)")
        return failures

    def _latch_manual(self, reason, request_fallback=False):
        was_onboard = self.control_owner in ("companion_priming", "companion_onboard")
        self.authority_latched_out = True
        self.control_owner = "latched_manual"
        self.engage_requested_ts = None
        self.pending_fc_command = None
        self.mode_request_dispatched = False
        if request_fallback and self.control_mode == "flight" and was_onboard:
            self.pending_mode_request = ("manual", self._fallback_mode())
        else:
            self.pending_mode_request = None
        self._transition("manual_takeover", reason)

    def _advance(self):
        gates = self._gates()
        expected_auto = AUTONOMOUS_MODES[self.stack]

        if self.phase in {"idle", "aborted", "manual_takeover", "landed"}:
            return

        # Monitor external RC takeover during onboard flight phases
        if self.control_owner == "companion_onboard" and self.phase not in {"landing_native"}:
            if not gates["flight_controller"]:
                self._latch_manual("FC telemetry lost during onboard control; companion latched out")
                return
            if not self._mode_matches(self.fc[3], expected_auto):
                self._latch_manual(
                    f"Pilot or FC takeover detected (mode changed to {self.fc[3]}); companion latched out"
                )
                return
            if (
                not gates["fc_sensors"]
                or not gates["battery_reserve"]
                or not gates["geofence_ok"]
                or not gates["ekf_gnss"]
                or not gates["obstacle_ok"]
            ):
                self._latch_manual(
                    "Navigation/EKF, geofence, obstacle, sensor, or battery failsafe during onboard control; companion latched out",
                    request_fallback=True,
                )
                return

        if self.phase == "arming":
            if not gates["flight_controller"] or not gates["fc_sensors"]:
                self._transition("aborted", "Arming aborted: FC telemetry or sensor fault")
                return
            if self.fc[2] is True:
                self.pending_fc_command = ("takeoff", self.takeoff_alt_m)
                self._transition("taking_off", f"FC armed; commanding autonomous takeoff to {self.takeoff_alt_m:.1f}m")
                return
            if (self.clock() - self.phase_enter_ts) > max(self.timeout, 5.0):
                self._transition("aborted", "Arming timed out; verify prearm checks in FC Log")
                return
            return

        if self.phase == "taking_off":
            if not gates["flight_controller"] or self.fc[2] is False:
                self._transition("aborted", "Takeoff aborted: FC link lost or disarmed")
                return
            agl = self._current_agl_m()
            if agl is not None and agl >= (self.takeoff_alt_m - 0.5):
                self.control_owner = "companion_priming"
                self.engage_requested_ts = self.clock()
                self.mode_request_dispatched = False
                self.pending_mode_request = ("engage", expected_auto)
                self.requested_gimbal_pitch_deg = -45.0
                if agl > self.coarse_approach_alt_m and self.search_zoom_factor > 1.0:
                    self.requested_gimbal_zoom = self.search_zoom_factor
                self._transition("ready_to_engage", f"Reached {agl:.1f}m AGL; requesting FC {expected_auto} handover")
                return
            climb_budget_s = max(120.0, self.takeoff_alt_m / 0.4 + 20.0)
            if (self.clock() - self.phase_enter_ts) > climb_budget_s:
                self._latch_manual("Autonomous takeoff timeout; switching to pilot fallback", request_fallback=True)
                return
            return

        if self.phase == "ready_to_engage":
            if self.authority_latched_out:
                self.control_owner = "latched_manual"
                self._transition("manual_takeover", "Authority latched out; reset while disarmed")
                return
            if not gates["flight_controller"] or not gates["camera"]:
                self.control_owner = "pilot_fc"
                self.engage_requested_ts = None
                self.pending_mode_request = None
                self.mode_request_dispatched = False
                self._transition("aborted", "Handover aborted: FC or camera telemetry expired")
                return
            if self._mode_matches(self.fc[3], expected_auto):
                self.control_owner = "companion_onboard"
                self.engage_requested_ts = None
                self.pending_mode_request = None
                self.requested_gimbal_pitch_deg = -45.0
                self._transition(
                    "searching",
                    f"Onboard takeover confirmed in {self.fc[3]}; searching for designated rover",
                )
                gates = self._gates()
            elif (
                self.engage_requested_ts is not None
                and (self.clock() - self.engage_requested_ts) > (self.timeout + self.px4_prime_delay_s + 1.0)
            ):
                self.control_owner = "pilot_fc"
                self.engage_requested_ts = None
                self.pending_mode_request = None
                self.mode_request_dispatched = False
                self._transition("aborted", f"Onboard takeover timed out awaiting FC {expected_auto} confirmation")
                return
            else:
                if (
                    self.pending_mode_request is None
                    and self.mode_request_dispatched
                    and self.last_mode_dispatch_ts is not None
                    and (self.clock() - self.last_mode_dispatch_ts) >= 1.2
                ):
                    self.pending_mode_request = ("engage", expected_auto)
                return

        if self.phase == "landing_native":
            if not gates["flight_controller"]:
                self._latch_manual("FC telemetry lost during native landing")
                return
            if self.fc[2] is False and self.landed_state in ("on_ground", "unknown"):
                self.control_owner = "pilot_fc"
                self._transition("landed", "Touchdown and FC auto-disarm confirmed; sortie complete")
            return

        # Active observation / follow / align / descend phases
        if not gates["flight_controller"] or not gates["camera"]:
            if self.control_owner == "companion_onboard":
                self._latch_manual("Expected FC or camera observations expired during onboard control", request_fallback=True)
            else:
                self._transition("aborted", "Expected FC or camera observations expired")
            return

        if self.control_mode == "observe" and self.fc[2] is not False:
            self._transition("aborted", "Bench observation stopped because FC is armed")
            return

        if self.phase == "searching":
            if self.reacquire_deadline is not None and not gates["rover_tag"]:
                self._sweep_gimbal_for_lost_tag()
            if gates["rover_tag"]:
                self.align_retries = 0
                note = "onboard velocity follow active" if self.control_owner == "companion_onboard" else "observation only"
                self._transition("following", f"Designated rover detected; {note}")
            elif self.reacquire_deadline is not None and self.clock() > self.reacquire_deadline:
                if self.control_owner == "companion_onboard":
                    self._latch_manual("Rover marker not re-acquired in time; handing back to pilot", request_fallback=True)
                else:
                    self._transition("aborted", "Rover marker not re-acquired in time")
            return

        if self.phase == "following":
            if gates["rover_qr"]:
                agl = self._current_agl_m()
                if agl is None or agl <= 7.5:
                    if self.control_mode == "flight" and self.allow_auto_landing:
                        self.align_stable_ticks = 0
                        self.requested_gimbal_zoom = 1.0
                        if self.qr_body_frd is None or math.hypot(self.qr_body_frd[0], self.qr_body_frd[1]) <= 1.2:
                            self.requested_gimbal_pitch_deg = -90.0
                        self._transition("align", "QR landing pad detected while following rover; aligning over QR to land")
                    else:
                        self._transition("landing_review", "Deck QR observed; moving-deck landing remains locked")
                    return
            if not gates["rover_tag"]:
                self._transition("searching", "Designated rover marker lost; holding and re-acquiring")
            return

        if self.phase == "landing_review":
            if not gates["rover_qr"]:
                if self.control_owner == "companion_onboard":
                    self._latch_manual("Deck marker lost after landing evaluation; halting setpoints", request_fallback=True)
                else:
                    self._transition("aborted", "Deck marker lost after landing evaluation")
            elif not gates["rover_tag"]:
                if self.control_owner == "companion_onboard":
                    self._latch_manual("Designated rover marker lost; halting setpoints", request_fallback=True)
                else:
                    self._transition("aborted", "Designated rover marker lost")
            return

        if self.phase == "align":
            if not gates["rover_qr"]:
                if (self.clock() - self.phase_enter_ts) < self.camera_timeout:
                    return
                agl = self._current_agl_m()
                if gates["rover_tag"] and agl is not None and agl > 5.0:
                    self._transition("following", "QR not resolved above 5.0m AGL; continuing AprilTag descent")
                    return
                self.align_retries += 1
                if self.align_retries > 2:
                    self._latch_manual("Deck QR lost during alignment; aborting approach", request_fallback=True)
                else:
                    self._transition("searching", "Deck QR momentarily lost in align; holding and re-acquiring")
                return
            if self._is_aligned():
                self.align_stable_ticks += 1
                if self.align_stable_ticks >= 3:
                    self._transition("descend", "Deck alignment stable; initiating bounded descent to commit height")
            else:
                self.align_stable_ticks = 0
            return

        if self.phase == "descend":
            agl = self._current_agl_m()
            if agl is not None and agl <= self.commit_height_m:
                # One-way handoff to FC native LAND at/below commit height; stop all setpoints
                self.control_owner = "pilot_fc"
                self.pending_mode_request = ("land", self.land_mode)
                self._transition(
                    "landing_native",
                    f"Reached commit height ({agl:.2f}m <= {self.commit_height_m:.2f}m); handed off to FC {self.land_mode}",
                )
                return
            if not gates["rover_qr"]:
                # Above commit height: stop descent immediately and hold/re-align
                self.align_retries += 1
                if self.align_retries > 2:
                    self._latch_manual("Deck QR lost above commit height (retry limit reached); latching out", request_fallback=True)
                else:
                    self.align_stable_ticks = 0
                    self._transition("align", "Deck QR lost above commit height; halting descent to re-align")
                return
            if (
                self.qr_body_frd is None
                and self.tag_body_frd is None
                and self.target_offset is None
                and agl is not None
                and agl > self.commit_height_m + 0.35
                and self.qr is not None
                and (self.clock() - self.qr) * self.sim_time_scale > 0.8
            ):
                self.align_stable_ticks = 0
                self._transition("align", "Deck markers lost above commit height; halting descent to re-acquire")
                return
            if self.qr_body_frd is not None:
                ref_h = max(agl if agl is not None else 2.0, abs(self.qr_body_frd[2]))
                allowed_err = max(0.60, ref_h * 0.36)
                lat_err = math.hypot(self.qr_body_frd[0], self.qr_body_frd[1])
                if lat_err > allowed_err:
                    self.align_stable_ticks = 0
                    self._transition(
                        "align",
                        f"Approach cone exceeded ({lat_err:.2f}m > {allowed_err:.2f}m); halting descent to re-align",
                    )
                    return

    def _is_aligned(self):
        if self.qr_body_frd is not None:
            pos_ok = math.hypot(self.qr_body_frd[0], self.qr_body_frd[1]) <= 0.35
            vel_ok = math.hypot(self.qr_vel_frd[0], self.qr_vel_frd[1]) <= 0.45
            return pos_ok and vel_ok
        if self.target_offset is not None:
            return math.hypot(self.target_offset[0], self.target_offset[1]) <= 0.15
        return False

    def _rover_ff_frd(self, scale=0.85):
        """Project estimated world-NED rover velocity into body FRD, bounded to follow limit."""
        if not self._fresh(self.position_ts, 2.0):
            return 0.0, 0.0
        lim = self.max_follow_speed_mps
        yaw_rad = math.radians(self.yaw_deg or 0.0)
        vn, ve = self.rover_vel_ned
        bf = vn * math.cos(yaw_rad) + ve * math.sin(yaw_rad)
        br = -vn * math.sin(yaw_rad) + ve * math.cos(yaw_rad)
        return (
            round(max(-lim, min(lim, bf * scale)), 3),
            round(max(-lim, min(lim, br * scale)), 3),
        )

    def _compute_xy_velocity(self, body_frd, gain=0.8, use_feedforward=False, ff_source="tag", use_pid=True):
        if body_frd is not None:
            if not use_feedforward:
                ff_x, ff_y = 0.0, 0.0
            else:
                rel_x, rel_y = (self.qr_vel_frd[0], self.qr_vel_frd[1]) if ff_source == "qr" else (self.rover_vel_frd[0], self.rover_vel_frd[1])
                if self._fresh(self.position_ts, 2.0):
                    ff_x, ff_y = self._rover_ff_frd(0.85)
                else:
                    ff_x, ff_y = rel_x * 0.65, rel_y * 0.65
            if use_pid:
                return self.xy_pid.step(
                    float(body_frd[0]),
                    float(body_frd[1]),
                    self._phys_now(),
                    ff_vx=ff_x,
                    ff_vy=ff_y,
                    engaged=(self.control_owner == "companion_onboard"),
                )
            vx = max(-self.max_follow_speed_mps, min(self.max_follow_speed_mps, float(body_frd[0]) * gain + ff_x))
            vy = max(-self.max_follow_speed_mps, min(self.max_follow_speed_mps, float(body_frd[1]) * gain + ff_y))
            return round(vx, 3), round(vy, 3)
        if self.target_offset is not None:
            dx, dy = self.target_offset
            agl = self._current_agl_m()
            # offset spans ~0.85*agl on the ground, so speed ~0.12*agl keeps loop gain constant (~0.14 /s)
            lim = min(self.max_follow_speed_mps, max(0.2, 0.12 * agl) if agl is not None else 0.4)
            vx = max(-lim, min(lim, -float(dy) * lim))
            vy = max(-lim, min(lim, float(dx) * lim))
            return round(vx, 3), round(vy, 3)
        return 0.0, 0.0

    def set_pid_gains(self, kp=None, ki=None, kd=None, max_accel=None):
        """Safely update horizontal PID gains with non-negative validation and integrator reset."""
        for name, val in (("kp", kp), ("ki", ki), ("kd", kd)):
            if val is not None and float(val) < 0.0:
                raise ValueError(f"{name} must be >= 0")
        if max_accel is not None and float(max_accel) <= 0.0:
            raise ValueError("max_accel must be > 0")
        with self.lock:
            self.xy_pid.set_gains(kp=kp, ki=ki, kd=kd, max_accel=max_accel)
            self.xy_pid.reset()
            return {
                "kp": self.xy_pid.kp,
                "ki": self.xy_pid.ki,
                "kd": self.xy_pid.kd,
                "max_accel": self.xy_pid.max_accel,
            }

    def fresh_landing_target(self):
        """Return MAVLink LANDING_TARGET (#149) payload dict during align/descend/landing_native when QR pose is fresh."""
        with self.lock:
            if self.control_mode != "flight" or self.authority_latched_out:
                return None
            if self.phase not in ("align", "descend", "landing_native"):
                return None
            if self.phase != "landing_native" and self.control_owner != "companion_onboard":
                return None
            gates = self._gates()
            if not gates["camera"] or not gates["rover_qr"]:
                return None
            if self.qr_body_frd is not None:
                x, y, z = self.qr_body_frd
                dist = max(0.1, math.sqrt(x * x + y * y + z * z))
                payload = {
                    "x": float(x), "y": float(y), "z": float(z),
                    "angle_x": math.atan2(y, max(0.1, abs(z))),
                    "angle_y": math.atan2(x, max(0.1, abs(z))),
                    "distance": dist,
                }
                if self._fresh(self.position_ts, 1.0) and self._fresh(self.attitude_ts, 1.0):
                    yr = math.radians(self.yaw_deg or 0.0)
                    cy, sy = math.cos(yr), math.sin(yr)
                    uav_d = -(self.altitude_m or 0.0)
                    payload["ned_x"] = round(self.pos_n_m + float(x) * cy - float(y) * sy, 3)
                    payload["ned_y"] = round(self.pos_e_m + float(x) * sy + float(y) * cy, 3)
                    payload["ned_z"] = round(uav_d + float(z), 3)
                return payload
            return None

    def fresh_setpoint(self):
        """Return (vx, vy, vz, yaw_rate) in FRD only when guidance is fresh and gates pass."""
        with self.lock:
            self._advance()
            if self.control_mode != "flight" or self.authority_latched_out:
                return None
            gates = self._gates()
            if not gates["flight_controller"] or not gates["camera"] or not gates["fc_sensors"] or not gates["geofence_ok"] or not gates["obstacle_ok"]:
                return None
            if self.phase == "ready_to_engage":
                return (0.0, 0.0, 0.0, 0.0)
            if self.control_owner != "companion_onboard":
                return None
            if self.phase == "searching" and self.reacquire_deadline is not None:
                vx, vy = self._recover_toward_last_rover()
                return (vx, vy, 0.0, 0.0)
            if self.phase in ("searching", "landing_review"):
                return (0.0, 0.0, 0.0, 0.0)
            if self.phase == "following":
                if not gates["rover_tag"]:
                    return None
                if self.tag_body_frd is None and self.target_offset is None:
                    self._sweep_gimbal_for_lost_tag()
                    vx, vy = self._recover_toward_last_rover()
                    return (vx, vy, 0.0, 0.0)
                if self.tag_body_frd is not None:
                    tf, _, td = self.tag_body_frd
                    if td > 0.5:
                        # aim where the tag will be by the time the gimbal has moved (~0.6 s), not where it was
                        tf += max(-1.0, min(1.0, self.rover_vel_frd[0] * 0.6))
                        desired_pitch = -90.0 if tf <= 0.1 else -math.degrees(math.atan2(td, tf))
                        desired_pitch = max(-90.0, min(-45.0, round(desired_pitch / 5.0) * 5.0))
                        if abs(desired_pitch - self.gimbal_pitch_deg) >= 5.0:
                            self._request_pitch(desired_pitch, min_interval=0.5)
                vx, vy = self._compute_xy_velocity(self.tag_body_frd, use_feedforward=True)
                agl = self._current_agl_m()
                if agl is not None and agl < self.min_follow_alt_m:
                    vz = -0.3  # climb above floor
                elif agl is not None and agl > self.coarse_approach_alt_m:
                    # High-altitude (20-70m+) coarse approach: step down gently toward 1x tag/QR zone
                    vz = round(min(0.5, self.max_descent_speed_mps), 3)
                else:
                    if self.gimbal_zoom > 1.05:
                        self.requested_gimbal_zoom = 1.0
                    qr_acquire_alt = max(self.min_follow_alt_m + 1.0, 4.5)
                    tag_centered = (
                        self.tag_body_frd is not None
                        and math.hypot(self.tag_body_frd[0], self.tag_body_frd[1]) <= max(1.2, (agl or 6.0) * 0.28)
                    ) or (
                        self.target_offset is not None
                        and math.hypot(self.target_offset[0], self.target_offset[1]) <= 0.35
                    )
                    if agl is not None and agl > qr_acquire_alt and tag_centered:
                        vz = round(min(0.4, self.max_descent_speed_mps), 3)
                    else:
                        vz = 0.0
                return (vx, vy, vz, 0.0)
            if self.phase == "align":
                if self.qr_body_frd is not None:
                    qf, qr_r, qd = self.qr_body_frd
                    lat_err = math.hypot(qf, qr_r)
                    if lat_err <= 1.2:
                        desired_pitch = -90.0
                    elif qd > 0.5:
                        desired_pitch = max(-90.0, min(-45.0, round(-math.degrees(math.atan2(qd, max(0.1, qf))), 1)))
                    else:
                        desired_pitch = -90.0
                    if abs(desired_pitch - self.gimbal_pitch_deg) >= 4.0:
                        self.requested_gimbal_pitch_deg = desired_pitch
                    vx, vy = self._compute_xy_velocity(self.qr_body_frd, gain=0.6, use_feedforward=True, ff_source="qr")
                    return (vx, vy, 0.0, 0.0)
                if self.tag_body_frd is not None and self.active_tag_id in self.qr_tag_offsets:
                    off = self.qr_tag_offsets.get(self.active_tag_id, (0.0, 0.0))
                    est_qr = (
                        self.tag_body_frd[0] + off[0],
                        self.tag_body_frd[1] + off[1],
                        self.tag_body_frd[2],
                    )
                    vx, vy = self._compute_xy_velocity(est_qr, gain=0.6, use_feedforward=True, ff_source="tag")
                    agl = self._current_agl_m()
                    vz = -0.3 if (agl is not None and agl < 2.2) else 0.0
                    return (vx, vy, vz, 0.0)
                if gates["rover_qr"] and self.target_offset is not None:
                    vx, vy = self._compute_xy_velocity(None, gain=0.6, use_feedforward=False)
                    return (vx, vy, 0.0, 0.0)
                vx, vy = self._rover_ff_frd(0.7)
                agl = self._current_agl_m()
                if self.qr is not None and (self.clock() - self.qr) > 1.5 and self.gimbal_pitch_deg < -65.0:
                    self.requested_gimbal_pitch_deg = -60.0
                vz = -0.45 if (agl is not None and agl < 6.0) else 0.0
                return (vx, vy, vz, 0.0)
            if self.phase == "descend":
                if not gates["rover_qr"]:
                    return (0.0, 0.0, 0.0, 0.0)
                if self.qr_body_frd is not None:
                    vx, vy = self._compute_xy_velocity(self.qr_body_frd, gain=0.6, use_feedforward=True, ff_source="qr")
                    agl = self._current_agl_m()
                    ref_h = max(agl if agl is not None else 2.0, abs(self.qr_body_frd[2]))
                    lat_err = math.hypot(self.qr_body_frd[0], self.qr_body_frd[1])
                    vz_zero_err = max(0.55, min(0.95, ref_h * 0.28))
                    if lat_err <= 0.25:
                        vz_scale = 1.0
                    elif lat_err >= vz_zero_err:
                        vz_scale = 0.0
                    else:
                        vz_scale = (vz_zero_err - lat_err) / max(0.05, vz_zero_err - 0.25)
                    return (vx, vy, round(self.max_descent_speed_mps * vz_scale, 3), 0.0)
                if self.tag_body_frd is not None and self.active_tag_id in self.qr_tag_offsets:
                    off = self.qr_tag_offsets.get(self.active_tag_id, (0.0, 0.0))
                    est_qr = (
                        self.tag_body_frd[0] + off[0],
                        self.tag_body_frd[1] + off[1],
                        self.tag_body_frd[2],
                    )
                    vx, vy = self._compute_xy_velocity(est_qr, gain=0.6, use_feedforward=True, ff_source="tag")
                    agl = self._current_agl_m()
                    vz = round(self.max_descent_speed_mps * 0.6, 3) if (agl is not None and agl <= 1.2 and math.hypot(est_qr[0], est_qr[1]) <= 0.35) else 0.0
                    return (vx, vy, vz, 0.0)
                if self.target_offset is not None:
                    # no metric pose means no approach-cone check: centre laterally but never descend
                    vx, vy = self._compute_xy_velocity(None, gain=0.6, use_feedforward=False)
                    return (vx, vy, 0.0, 0.0)
                vx, vy = self._rover_ff_frd(0.75)
                return (vx, vy, 0.0, 0.0)
            return None

    def action(self, action):
        with self.lock:
            self._advance()
            if action == "abort":
                if self.control_owner in ("companion_priming", "companion_onboard"):
                    self.authority_latched_out = True
                    self.control_owner = "latched_manual"
                    self.pending_mode_request = ("manual", self._fallback_mode())
                self.engage_requested_ts = None
                self.pending_fc_command = None
                self.mode_request_dispatched = False
                self._transition("aborted", "Operator stopped companion workflow")
                return True, self.reason

            if action == "manual_takeover":
                self._latch_manual(
                    f"Operator triggered offboard manual takeover ({self._fallback_mode()}); companion latched out",
                    request_fallback=True,
                )
                return True, self.reason

            if action == "reset_latch":
                if self.fc is not None and self._fresh(self.fc[0]) and self.fc[2] is True:
                    return False, "Cannot reset authority latch while FC is armed"
                self.authority_latched_out = False
                self.control_owner = "pilot_fc"
                self.engage_requested_ts = None
                self.pending_mode_request = None
                self.pending_fc_command = None
                self.mode_request_dispatched = False
                self._transition("idle", "Authority latch cleared on ground; waiting for operator")
                return True, self.reason

            if action == "auto_launch":
                if self.control_mode != "flight" or not self.allow_auto_takeoff:
                    return False, "Autonomous takeoff disabled (set allow_auto_takeoff=true in config for SITL/qualified field test)"
                if self.authority_latched_out:
                    return False, "Authority latched out; disarm and reset latch first"
                gates = self._gates()
                failures = self._preflight_failures(gates)
                if failures:
                    return False, "Preflight blocked: " + "; ".join(failures)
                if self.fc[2] is True:
                    return False, "Auto launch requires disarmed vehicle on ground (use Onboard Takeover if already hovering)"
                if self.stack == "px4" and self.ground_amsl_m is None:
                    return False, "Ground AMSL unknown (no GLOBAL_POSITION_INT): PX4 would climb only to MIS_TAKEOFF_ALT; take off manually and use Onboard Takeover"
                if self.phase not in {"idle", "aborted", "landed"}:
                    return False, f"Cannot auto launch from phase '{self.phase}'"
                self.tag = self.qr = None
                self.pending_fc_command = ("arm", True)
                self._transition("arming", "Preflight passed; commanding FC ARM for autonomous takeoff")
                return True, self.reason

            if action == "engage":
                if self.control_mode != "flight":
                    return False, "Onboard takeover requires --control-mode flight"
                if self.authority_latched_out:
                    return False, "Authority latched out; disarm and reset latch first"
                gates = self._gates()
                failures = self._preflight_failures(gates)
                if failures:
                    return False, "Preflight blocked: " + "; ".join(failures)
                if not self.allow_disarmed_bench_takeover and self.fc[2] is not True:
                    return False, "Drone must be armed (in stable pilot hover) before onboard takeover"
                if self.phase not in {"idle", "aborted", "searching", "landed"}:
                    return False, f"Cannot engage onboard takeover from phase '{self.phase}'"
                self.tag = self.qr = None
                self.control_owner = "companion_priming"
                self.engage_requested_ts = self.clock()
                self.mode_request_dispatched = False
                self.requested_gimbal_pitch_deg = -45.0
                target_mode = AUTONOMOUS_MODES[self.stack]
                self.pending_mode_request = ("engage", target_mode)
                self._transition("ready_to_engage", f"Priming neutral hover setpoints; requesting FC {target_mode} takeover")
                return True, self.reason

            if action != "prepare":
                return False, "Unknown action"
            if self.authority_latched_out:
                return False, "Authority latched out; reset latch while disarmed first"
            if self.phase not in {"idle", "aborted", "landed"}:
                return False, "Observation is already active"
            gates = self._gates()
            failures = self._preflight_failures(gates)
            if failures:
                return False, "Preflight blocked: " + "; ".join(failures)
            if self.fc[2] is not False:
                return False, "Prepare requires confirmed disarm"
            self.tag = self.qr = None
            self._transition("searching", "Preflight passed; awaiting designated rover AprilTag")
            return True, self.reason

    def snapshot(self):
        with self.lock:
            self._advance()
            now = self.clock()
            connected = self.fc is not None and self._fresh(self.fc[0])
            fc_age_ms = round((now - self.fc[0]) * 1000.0, 1) if self.fc is not None else None
            gates = self._gates()
            sp = None
            if (
                self.control_mode == "flight"
                and not self.authority_latched_out
                and gates["flight_controller"]
                and gates["camera"]
                and gates["fc_sensors"]
                and gates["geofence_ok"]
                and self.phase in ("ready_to_engage", "searching", "following", "landing_review", "align", "descend")
            ):
                if self.phase == "following" and gates["rover_tag"]:
                    vx, vy = self._compute_xy_velocity(self.tag_body_frd, use_feedforward=True, use_pid=False)
                    agl = self._current_agl_m()
                    vz = -0.3 if (agl is not None and agl < self.min_follow_alt_m) else 0.0
                    sp = {"vx": vx, "vy": vy, "vz": vz, "active": True}
                elif self.phase == "align" and gates["rover_qr"]:
                    if self.qr_body_frd is not None:
                        vx, vy = self._compute_xy_velocity(self.qr_body_frd, gain=0.6, use_feedforward=True, ff_source="qr", use_pid=False)
                    elif self.tag_body_frd is not None:
                        off = self.qr_tag_offsets.get(self.active_tag_id, (0.0, 0.0))
                        est_qr = (self.tag_body_frd[0] + off[0], self.tag_body_frd[1] + off[1], self.tag_body_frd[2])
                        vx, vy = self._compute_xy_velocity(est_qr, gain=0.6, use_feedforward=True, ff_source="tag", use_pid=False)
                    else:
                        vx, vy = self._compute_xy_velocity(None, gain=0.6, use_feedforward=False, use_pid=False)
                    sp = {"vx": vx, "vy": vy, "vz": 0.0, "active": True}
                elif self.phase == "descend" and gates["rover_qr"]:
                    if self.qr_body_frd is not None:
                        vx, vy = self._compute_xy_velocity(self.qr_body_frd, gain=0.6, use_feedforward=True, ff_source="qr", use_pid=False)
                        vz = round(self.max_descent_speed_mps, 3)
                    elif self.tag_body_frd is not None:
                        off = self.qr_tag_offsets.get(self.active_tag_id, (0.0, 0.0))
                        est_qr = (self.tag_body_frd[0] + off[0], self.tag_body_frd[1] + off[1], self.tag_body_frd[2])
                        vx, vy = self._compute_xy_velocity(est_qr, gain=0.6, use_feedforward=True, ff_source="tag", use_pid=False)
                        vz = 0.0
                    else:
                        vx, vy = self._compute_xy_velocity(None, gain=0.6, use_feedforward=False, use_pid=False)
                        vz = 0.0
                    sp = {"vx": vx, "vy": vy, "vz": vz, "active": True}
                else:
                    active = self.phase == "ready_to_engage" or self.control_owner == "companion_onboard"
                    sp = {"vx": 0.0, "vy": 0.0, "vz": 0.0, "active": active}
            else:
                sp = {"vx": 0.0, "vy": 0.0, "vz": 0.0, "active": False}

            gps_fix_label = GPS_FIX_NAMES.get(self.gps_fix_type, "UNKNOWN") if self._fresh(self.gps_ts, max(self.timeout, 4.0)) else "NO_DATA"
            fc_state_label = MAV_STATE_NAMES.get(self.fc[4], "UNKNOWN") if connected else "OFFLINE"

            return {
                "source": self.source,
                "stack": self.stack,
                "observed_stack": self.fc[1] if connected else None,
                "connected": connected,
                "armed": self.fc[2] if connected else None,
                "mode": self.fc[3] if connected else "unknown",
                "fc_system_status": fc_state_label,
                "camera_ok": gates["camera"],
                "camera_frozen": self.camera_frozen,
                "camera_fps": self.camera_fps if gates["camera"] else 0.0,
                "camera_error": self.camera_error,
                "phase": self.phase,
                "gates": gates,
                "reason": self.reason,
                "events": list(self.events),
                "fc_messages": list(self.fc_messages),
                "control_mode": self.control_mode,
                "nav_mode": self.nav_mode,
                "control_owner": self.control_owner,
                "authority_latched_out": self.authority_latched_out,
                "allow_auto_takeoff": self.allow_auto_takeoff,
                "allow_auto_landing": self.allow_auto_landing,
                "ekf_horiz_ok": self.ekf_horiz_ok,
                "ekf_variance": self.ekf_variance,
                "ext_nav_ok": self._fresh(self.ext_nav_ts, 0.6) and self.ext_nav_ok,
                "ext_nav_age_ms": self.ext_nav_age_ms,
                "fc_hb_count": self.fc_hb_count,
                "fc_hb_age_ms": fc_age_ms,
                "companion_hb_count": self.companion_hb_count,
                "battery_pct": self.battery_pct if self._fresh(self.sys_status_ts, 6.0) else None,
                "battery_v": self.battery_v if self._fresh(self.sys_status_ts, 6.0) else None,
                "gps_fix": gps_fix_label,
                "gps_satellites": self.gps_satellites if self._fresh(self.gps_ts, 6.0) else None,
                "gps_hdop": self.gps_hdop if self._fresh(self.gps_ts, 6.0) else None,
                "altitude_m": self.altitude_m if self._fresh(self.position_ts, 4.0) else None,
                "rangefinder_m": self.rangefinder_m if self._fresh(self.rangefinder_ts, 3.0) else None,
                "obstacle_min_m": self.obstacle_min_m if self._fresh(self.obstacle_ts, 3.0) else None,
                "pi_health": dict(self.pi_health),
                "geofence_dist_m": round(math.hypot(self.pos_n_m, self.pos_e_m), 2) if self._fresh(self.position_ts, 4.0) else None,
                "groundspeed_mps": self.groundspeed_mps if self._fresh(self.position_ts, 4.0) else None,
                "vz_mps": self.vz_mps if self._fresh(self.position_ts, 4.0) else None,
                "attitude": (
                    {"roll": self.roll_deg, "pitch": self.pitch_deg, "yaw": self.yaw_deg}
                    if self._fresh(self.attitude_ts, 4.0) else None
                ),
                "gimbal": {
                    "connected": self.gimbal_connected,
                    "pitch_deg": self.gimbal_pitch_deg,
                    "zoom": self.gimbal_zoom,
                },
                "pose_calibrated": self.pose_calibrated,
                "yolo_active": self.yolo_active,
                "detector_backend": self.detector_backend,
                "active_tag_id": self.active_tag_id,
                "decision_margin": self.decision_margin,
                "rover_vel_frd": list(self.rover_vel_frd),
                "tracking_err_m": (
                    round(math.hypot(self.qr_body_frd[0], self.qr_body_frd[1]), 3)
                    if self.qr_body_frd is not None else (
                        round(math.hypot(self.tag_body_frd[0], self.tag_body_frd[1]), 3)
                        if self.tag_body_frd is not None else None
                    )
                ),
                "landing_target_tx_count": self.landing_target_tx_count,
                "tag_body_frd": list(self.tag_body_frd) if self.tag_body_frd is not None else None,
                "qr_body_frd": list(self.qr_body_frd) if self.qr_body_frd is not None else None,
                "rc_rssi": self.rc_rssi if self._fresh(self.rc_ts, 5.0) else None,
                "rc_chancount": self.rc_chancount if self._fresh(self.rc_ts, 5.0) else None,
                "landed_state": self.landed_state if connected else "unknown",
                "last_ack": self.last_ack,
                "telemetry_endpoint": self.telemetry_endpoint,
                "camera_source": self.camera_source,
                "target_offset": list(self.target_offset) if self.target_offset is not None else None,
                "setpoint": sp,
            }
