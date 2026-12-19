"""Closed-loop 20 Hz MAVLink/Physics SITL Verification Suite for Daloft Companion.

Simulates multi-phase autonomous sorties (PX4 & ArduPilot) against a moving rover
with realistic 3D FRD projection, RTSP capture delay, Kalman latency compensation,
anti-windup PID control, GPS-denied VIO switchover, and hazard fault injection.
"""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from blackbox import BlackboxRecorder
from mission import Mission
from navigation import ExternalNavBridge
from pose_estimator import MarkerPoseEstimator
from replay_log import summarize_log


class SimClock:
    def __init__(self, start=100.0):
        self.t = float(start)

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += float(dt)


class SimUAVAndRover:
    """20 Hz closed-loop kinematic quadrotor + moving rover + gimbal camera plant."""

    def __init__(self, stack="px4", start_alt=0.0, rover_pos=(6.0, 2.0), rover_vel=(1.0, 0.35), clock=None):
        self.stack = stack
        self.clock = clock or SimClock()
        self.armed = False
        self.mode = "POSCTL" if stack == "px4" else "LOITER"
        self.landed_state = 1  # 1=on_ground, 2=in_air, 4=landing
        self.uav_pos = [0.0, 0.0, -float(start_alt)]  # NED (Down is negative alt)
        self.uav_vel = [0.0, 0.0, 0.0]
        self.rover_pos = [float(rover_pos[0]), float(rover_pos[1]), -0.4]  # Deck height 0.4 m
        self.rover_vel = [float(rover_vel[0]), float(rover_vel[1]), 0.0]
        self.gimbal_pitch = -45.0
        self.gimbal_zoom = 1.0
        self.takeoff_target_alt = 0.0
        self.max_tracking_err = 0.0
        self.land_started_t = None

    @property
    def agl(self):
        return max(0.05, -self.uav_pos[2])

    def step(self, mission: Mission, dt: float = 0.05, inject_lat_offset=(0.0, 0.0)):
        self.clock.advance(dt)
        t = self.clock()

        # Process pending FC commands & mode requests just like real PX4/ArduPilot firmware
        cmd = mission.consume_pending_fc_command()
        if cmd is not None:
            kind, val = cmd
            if kind == "arm" and val is True:
                self.armed = True
            elif kind == "takeoff":
                self.takeoff_target_alt = float(val)
                self.mode = "AUTO.TAKEOFF" if self.stack == "px4" else "GUIDED"
                self.landed_state = 2

        req = mission.consume_pending_mode_request()
        if req is not None:
            kind, target_mode = req
            self.mode = target_mode
            if kind == "land":
                self.landed_state = 4
                self.land_started_t = t

        # Advance rover
        self.rover_pos[0] += self.rover_vel[0] * dt
        self.rover_pos[1] += self.rover_vel[1] * dt

        # Advance quadrotor physics according to current autopilot mode
        sp = mission.fresh_setpoint()
        if self.mode in ("OFFBOARD", "GUIDED") and self.armed:
            if self.mode == "GUIDED" and self.takeoff_target_alt > 0.0 and self.agl < self.takeoff_target_alt - 0.5 and sp is None:
                self.uav_vel = [0.0, 0.0, -1.8]
            elif sp is not None:
                vx, vy, vz, _ = sp
                # First-order airframe velocity lag (tau = 0.15s)
                alpha = min(1.0, dt / 0.15)
                self.uav_vel[0] += alpha * (vx - self.uav_vel[0])
                self.uav_vel[1] += alpha * (vy - self.uav_vel[1])
                self.uav_vel[2] += alpha * (vz - self.uav_vel[2])
            else:
                self.uav_vel = [0.0, 0.0, 0.0]
        elif self.mode == "AUTO.TAKEOFF" and self.armed:
            err_alt = self.takeoff_target_alt - self.agl
            self.uav_vel = [0.0, 0.0, -min(2.2, max(0.4, err_alt * 0.8)) if err_alt > 0.2 else 0.0]
        elif self.mode in ("AUTO.LAND", "LAND") and self.armed:
            # Model native FC Precision Landing (PRECLAND) consuming LANDING_TARGET (#149)
            lt = mission.fresh_landing_target()
            if lt is not None:
                mission.mark_landing_target_sent()
                vx_land = max(-2.5, min(2.5, lt["x"] * 1.8 + self.rover_vel[0] * 0.9))
                vy_land = max(-2.5, min(2.5, lt["y"] * 1.8 + self.rover_vel[1] * 0.9))
                self.uav_vel = [vx_land, vy_land, 0.85]
            else:
                self.uav_vel = [0.0, 0.0, 0.7]
            if self.agl <= 0.15:
                self.uav_pos[2] = 0.0
                self.uav_vel = [0.0, 0.0, 0.0]
                self.armed = False
                self.landed_state = 1
        else:
            self.uav_vel = [0.0, 0.0, 0.0]

        self.uav_pos[0] += self.uav_vel[0] * dt
        self.uav_pos[1] += self.uav_vel[1] * dt
        self.uav_pos[2] = min(0.0, self.uav_pos[2] + self.uav_vel[2] * dt)

        # Update gimbal state from companion requests
        gp, gz = mission.consume_gimbal_request()
        if gp is not None:
            self.gimbal_pitch = gp
        if gz is not None:
            self.gimbal_zoom = gz

        # Emit FC telemetry into mission
        mission.update_sys_status(battery_mv=23600, battery_pct=85, sensors_healthy=True, rc_healthy=True)
        mission.update_gps(fix_type=4, satellites=16, eph=75)
        mission.update_position(
            alt_m=self.agl, vx=self.uav_vel[0], vy=self.uav_vel[1], vz=self.uav_vel[2],
            x_n=self.uav_pos[0], y_e=self.uav_pos[1],
        )
        mission.update_rangefinder(self.agl)
        mission.update_ground_amsl(488.0)
        mission.update_rc(rssi=255, chancount=8)
        mission.update_landed_state(self.landed_state)
        mission.update_gimbal(True, self.gimbal_pitch, self.gimbal_zoom)
        mission.telemetry(self.stack, self.armed, self.mode)

        # Emit synthetic camera projection with realistic 60ms capture lag
        rel_n = self.rover_pos[0] - self.uav_pos[0] + inject_lat_offset[0]
        rel_e = self.rover_pos[1] - self.uav_pos[1] + inject_lat_offset[1]
        rel_d = max(0.2, self.agl - 0.4)
        horiz_dist = math.hypot(rel_n, rel_e)
        # Camera sees rover within generous wide+gimbal FOV cone (slope < 2.2x AGL)
        visible = horiz_dist <= max(6.0, rel_d * 2.2)
        tag_frd = (round(rel_n, 3), round(rel_e, 3), round(rel_d, 3)) if (visible and abs(self.gimbal_zoom - 1.0) <= 0.1) else None
        norm_off = (
            max(-0.95, min(0.95, rel_e / max(1.0, rel_d))),
            max(-0.95, min(0.95, -rel_n / max(1.0, rel_d))),
        ) if visible else None
        qr_visible = visible and rel_d <= 6.5 and horiz_dist <= 2.2
        qr_frd = (round(rel_n, 3), round(rel_e, 3), round(rel_d, 3)) if qr_visible else None

        mission.vision(
            tag=visible,
            qr=qr_visible,
            target_offset=norm_off,
            frozen=False,
            fps=20.0,
            tag_body_frd=tag_frd,
            qr_body_frd=qr_frd,
            pose_calibrated=(abs(self.gimbal_zoom - 1.0) <= 0.1),
            detector_backend="pupil-apriltags",
            active_tag_id=0 if visible else None,
            decision_margin=65.0 if visible else None,
            capture_ts=t - 0.06,
        )
        return mission.snapshot()


class ClosedLoopSitlTests(unittest.TestCase):
    def test_sim01_px4_full_sortie_high_alt_moving_rover_and_blackbox(self):
        clock = SimClock(1000.0)
        plant = SimUAVAndRover(stack="px4", start_alt=0.0, rover_pos=(5.0, 2.5), rover_vel=(0.9, 0.3), clock=clock)
        mission = Mission(
            "live", "px4", clock=clock, control_mode="flight",
            require_gps_fix=True, require_rc_link=True,
            takeoff_alt_m=22.0, coarse_approach_alt_m=12.0, commit_height_m=1.2,
            max_follow_speed_mps=3.0, allow_auto_takeoff=True, allow_auto_landing=True,
        )
        with TemporaryDirectory() as tmp:
            rec = BlackboxRecorder(tmp, prefix="sim01")
            plant.step(mission)
            self.assertTrue(mission.action("auto_launch")[0])
            phases_seen = {mission.snapshot()["phase"]}
            for _ in range(1800):  # up to 90s simulated time
                snap = plant.step(mission, dt=0.05)
                phases_seen.add(snap["phase"])
                rec.write(snap, {"cpu_temp_c": 58.0, "throttled": "0x0", "undervoltage_or_throttled": False})
                if snap["phase"] == "landed":
                    break
            path = rec.path
            rec.close()
            summary = summarize_log(path)

        self.assertEqual(snap["phase"], "landed")
        event_phases = {ev["message"].split(":", 1)[0] for ev in snap["events"]} | phases_seen
        for expected in ("arming", "taking_off", "ready_to_engage", "searching", "following", "align", "descend", "landing_native", "landed"):
            self.assertIn(expected, event_phases)
        # Touchdown occurred right over moving rover deck (< 0.40 m lateral error!)
        touchdown_err = math.hypot(plant.rover_pos[0] - plant.uav_pos[0], plant.rover_pos[1] - plant.uav_pos[1])
        self.assertLess(touchdown_err, 0.45)
        self.assertGreater(summary["records"], 200)
        self.assertGreater(summary["max_alt_m"], 20.0)

    def test_sim02_ardupilot_guided_fast_rover_and_runtime_pid_update(self):
        clock = SimClock(2000.0)
        plant = SimUAVAndRover(stack="ardupilot", start_alt=5.0, rover_pos=(4.0, -1.5), rover_vel=(1.4, -0.5), clock=clock)
        plant.armed = True
        plant.landed_state = 2
        mission = Mission(
            "live", "ardupilot", clock=clock, control_mode="flight",
            require_gps_fix=True, require_rc_link=True,
            commit_height_m=1.2, max_follow_speed_mps=3.5, allow_auto_landing=True,
        )
        # Validate runtime gain tuning rejects invalid negatives and applies positive gains cleanly
        with self.assertRaises(ValueError):
            mission.set_pid_gains(kp=-0.5)
        tuned = mission.set_pid_gains(kp=0.95, ki=0.04, kd=0.14)
        self.assertAlmostEqual(tuned["kp"], 0.95)

        plant.step(mission)
        self.assertTrue(mission.action("engage")[0])
        for _ in range(800):
            snap = plant.step(mission, dt=0.05)
            if snap["phase"] == "landed":
                break
        self.assertEqual(snap["phase"], "landed")
        self.assertLess(
            math.hypot(plant.rover_pos[0] - plant.uav_pos[0], plant.rover_pos[1] - plant.uav_pos[1]),
            0.45,
        )

    def test_sim03_gps_denied_vio_45m_and_odometry_dropout_failsafe(self):
        clock = SimClock(3000.0)
        plant = SimUAVAndRover(stack="px4", start_alt=45.0, rover_pos=(8.0, -3.0), rover_vel=(0.5, 0.2), clock=clock)
        plant.armed = True
        plant.landed_state = 2
        bridge = ExternalNavBridge(timeout_s=0.35, clock=clock)
        mission = Mission(
            "live", "px4", clock=clock, control_mode="flight", nav_mode="vio_external",
            require_gps_fix=False, require_rc_link=True,
            takeoff_alt_m=45.0, coarse_approach_alt_m=15.0, search_zoom_factor=3.0,
        )

        def push_vio(ok=True):
            if ok:
                bridge.ingest_dict({
                    "frame": "enu",
                    "position_enu": [plant.uav_pos[1], plant.uav_pos[0], plant.agl],
                    "velocity_enu": [plant.uav_vel[1], plant.uav_vel[0], -plant.uav_vel[2]],
                    "quality": 0.92,
                    "cov_xy": 0.02,
                })
            sample = bridge.fresh_sample()
            if sample is not None:
                _, age_ms = sample
                mission.update_external_nav(True, age_ms, sample[0]["quality"], sample[0]["cov_xy"])
            mission.update_ekf_status(ok, 0.03 if ok else 2.2)

        push_vio(True)
        plant.step(mission)
        self.assertTrue(mission.action("engage")[0])
        for _ in range(30):
            push_vio(True)
            snap = plant.step(mission, dt=0.05)
        self.assertIn(snap["phase"], ("searching", "following"))
        self.assertTrue(snap["ext_nav_ok"])

        # Simulate VIO node crash at 45m AGL -> must latch out and halt setpoints cleanly
        for _ in range(15):
            push_vio(False)
            snap = plant.step(mission, dt=0.05)
            if snap["phase"] == "manual_takeover":
                break
        self.assertEqual(snap["phase"], "manual_takeover")
        self.assertTrue(snap["authority_latched_out"])
        self.assertIsNone(mission.fresh_setpoint())

    def test_sim04_descent_hazards_cone_rangefinder_drop_and_obstacle(self):
        clock = SimClock(4000.0)
        plant = SimUAVAndRover(stack="px4", start_alt=3.5, rover_pos=(0.05, 0.0), rover_vel=(0.0, 0.0), clock=clock)
        plant.armed = True
        plant.landed_state = 2
        mission = Mission(
            "live", "px4", clock=clock, control_mode="flight",
            require_gps_fix=True, require_rc_link=True, allow_auto_landing=True,
            obstacle_stop_m=1.8, commit_height_m=1.2,
        )
        plant.step(mission)
        self.assertTrue(mission.action("engage")[0])
        for _ in range(25):
            snap = plant.step(mission, dt=0.05)
            if snap["phase"] == "descend":
                break
        self.assertEqual(snap["phase"], "descend")

        # 1. Sudden rover swerve outside narrowing approach cone -> pause descent back to align
        for _ in range(6):
            snap = plant.step(mission, dt=0.05, inject_lat_offset=(1.8, 0.0))
            if snap["phase"] == "align":
                break
        self.assertEqual(snap["phase"], "align")

        # Re-align into descend, then test MAVLink OBSTACLE_DISTANCE (#330) hazard stop
        for _ in range(25):
            snap = plant.step(mission, dt=0.05)
            if snap["phase"] == "descend":
                break
        mission.update_obstacle_distance(1.3)
        snap = plant.step(mission, dt=0.05)
        self.assertEqual(snap["phase"], "manual_takeover")
        self.assertIsNone(mission.fresh_setpoint())

    def test_sim05_frozen_camera_and_rc_override_latch(self):
        clock = SimClock(5000.0)
        plant = SimUAVAndRover(stack="px4", start_alt=10.0, rover_pos=(2.0, 1.0), rover_vel=(0.4, 0.0), clock=clock)
        plant.armed = True
        plant.landed_state = 2
        mission = Mission("live", "px4", clock=clock, control_mode="flight", camera_timeout=1.5)
        plant.step(mission)
        self.assertTrue(mission.action("engage")[0])
        for _ in range(20):
            snap = plant.step(mission, dt=0.05)
        self.assertEqual(snap["phase"], "following")

        # Physical RC switch flips mode to POSCTL -> companion permanently latches out
        plant.mode = "POSCTL"
        snap = plant.step(mission, dt=0.05)
        self.assertEqual(snap["phase"], "manual_takeover")
        self.assertTrue(snap["authority_latched_out"])
        self.assertIsNone(mission.consume_pending_mode_request())

        # Even if pilot flips back, companion stays latched while armed
        ok, _ = mission.action("reset_latch")
        self.assertFalse(ok)
        plant.armed = False
        plant.step(mission, dt=0.05)  # deliver FC disarm heartbeat
        self.assertTrue(mission.action("reset_latch")[0])

    def test_sim07_tag_loss_holds_and_reacquires_then_hands_back(self):
        clock = SimClock(7000.0)
        plant = SimUAVAndRover(stack="px4", start_alt=10.0, rover_pos=(2.0, 1.0), rover_vel=(0.4, 0.0), clock=clock)
        plant.armed = True
        plant.landed_state = 2
        mission = Mission("live", "px4", clock=clock, control_mode="flight", camera_timeout=1.5, reacquire_timeout_s=6.0)
        plant.step(mission)
        self.assertTrue(mission.action("engage")[0])
        for _ in range(20):
            snap = plant.step(mission, dt=0.05)
        self.assertEqual(snap["phase"], "following")

        # rover hidden for 2.5 s: companion holds (zero setpoint) instead of latching out
        for _ in range(50):
            snap = plant.step(mission, dt=0.05, inject_lat_offset=(200.0, 0.0))
        self.assertEqual(snap["phase"], "searching")
        self.assertFalse(snap["authority_latched_out"])
        self.assertEqual(mission.fresh_setpoint(), (0.0, 0.0, 0.0, 0.0))

        # rover back in view: follow resumes
        for _ in range(10):
            snap = plant.step(mission, dt=0.05)
        self.assertEqual(snap["phase"], "following")

        # rover gone for good: after the re-acquire window the pilot gets control back
        for _ in range(200):
            snap = plant.step(mission, dt=0.05, inject_lat_offset=(200.0, 0.0))
            if snap["phase"] == "manual_takeover":
                break
        self.assertEqual(snap["phase"], "manual_takeover")
        self.assertTrue(snap["authority_latched_out"])

    def test_sim06_cam_to_body_frd_geometry_invariant_across_pitches(self):
        # Pitch -90 (nadir): top of image (-ty) = +forward, center depth (+tz) = +down, right (+tx) = +right
        self.assertEqual(MarkerPoseEstimator.cam_to_body_frd(0.5, -1.2, 10.0, -90.0), (1.2, 0.5, 10.0))
        # Pitch 0 (horizontal forward): +tz = +forward, +tx = +right, +ty = +down
        self.assertEqual(MarkerPoseEstimator.cam_to_body_frd(0.5, -1.2, 10.0, 0.0), (10.0, 0.5, -1.2))
        # Pitch -45 (45 deg down): forward and down share equal projection
        f, r, d = MarkerPoseEstimator.cam_to_body_frd(0.0, 0.0, 10.0, -45.0)
        self.assertAlmostEqual(f, 7.071, places=2)
        self.assertAlmostEqual(r, 0.0, places=3)
        self.assertAlmostEqual(d, 7.071, places=2)


def run_summary():
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(ClosedLoopSitlTests)
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    raise SystemExit(0 if result.wasSuccessful() else 1)


if __name__ == "__main__":
    run_summary()
