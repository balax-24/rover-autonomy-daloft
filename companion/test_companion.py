import json
from functools import partial
from http.server import ThreadingHTTPServer
import socket
from threading import Event, Thread
from time import monotonic, sleep
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from inputs import decode_heartbeat, detect_markers, telemetry_loop
from mission import Mission
from navigation import ExternalNavBridge
from pose_estimator import MarkerPoseEstimator
from server import Handler
from siyi_gimbal import build_siyi_packet, crc16_xmodem, parse_siyi_attitude
from tracker import TargetVelocityTracker


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.mission = Mission("demo", "px4", clock=lambda: self.now)

    def engage(self):
        self.mission.telemetry("px4", False, "Position")
        self.mission.vision(False, False)
        self.assertTrue(self.mission.action("prepare")[0])

    def phase(self):
        return self.mission.snapshot()["phase"]

    def test_tag_follow_qr_handover_and_loss(self):
        self.engage()
        self.mission.vision(False, True)
        self.assertEqual(self.phase(), "searching")
        self.mission.vision(True, False)
        self.assertEqual(self.phase(), "following")
        self.mission.vision(True, True)
        self.assertEqual(self.phase(), "landing_review")
        self.assertFalse(self.mission.snapshot()["gates"]["flight_authorized"])
        for self.now in (1, 2, 3, 4):
            self.mission.telemetry("px4", False, "Position")
            self.mission.vision(True, False)
        self.assertEqual(self.phase(), "aborted")

    def test_reject_wrong_stack_and_armed_prepare(self):
        self.mission.vision(True, True)
        self.mission.telemetry("ardupilot", False, "Loiter")
        self.assertFalse(self.mission.action("prepare")[0])
        self.mission.telemetry("px4", True, "Position")
        self.assertFalse(self.mission.action("prepare")[0])

    def test_arming_during_observation_latches_abort(self):
        self.engage()
        self.mission.telemetry("px4", True, "Position")
        self.assertEqual(self.phase(), "aborted")

    def test_preview_expires_independently_of_telemetry(self):
        self.assertIsNone(self.mission.fresh_preview())
        self.mission.store_preview(b"jpeg")
        self.assertEqual(self.mission.fresh_preview(), b"jpeg")
        self.now = 4
        self.mission.telemetry("ardupilot", False, "Loiter")
        self.assertIsNone(self.mission.fresh_preview())
        self.assertEqual(self.mission.snapshot()["observed_stack"], "ardupilot")
        self.assertFalse(self.mission.snapshot()["gates"]["flight_controller"])

    def test_loss_makes_armed_unknown(self):
        self.engage()
        self.now = 4
        status = self.mission.snapshot()
        self.assertEqual(status["phase"], "aborted")
        self.assertIsNone(status["armed"])
        self.assertEqual(status["mode"], "unknown")

    def test_expired_telemetry_cannot_silently_resume(self):
        self.engage()
        self.now = 4
        self.mission.telemetry("px4", False, "Position")
        self.mission.vision(True, True)
        self.assertEqual(self.phase(), "aborted")

    def test_operator_abort_requires_new_observations_after_prepare(self):
        self.engage()
        self.mission.vision(True, True)
        self.mission.action("abort")
        self.mission.vision(True, True)
        self.assertEqual(self.phase(), "aborted")
        self.assertTrue(self.mission.action("prepare")[0])
        self.assertEqual(self.phase(), "searching")


class GeometryTests(unittest.TestCase):
    def test_replace_profile_transactionally(self):
        import os
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        import os
        from server import geometry, GEOMETRY_FIELDS

        with TemporaryDirectory() as directory:
            with patch.dict(os.environ, DALOFT_GEOMETRY_DB=str(Path(directory) / "bench.db")):
                self.assertEqual(geometry(), {})
                first = dict.fromkeys(GEOMETRY_FIELDS, 120)
                geometry(first)
                for invalid in ({}, dict(first, deck_width_mm=-1), dict(first, tag_edge_mm=True)):
                    with self.assertRaises(ValueError):
                        geometry(invalid)
                    self.assertEqual(geometry(), first)
                revised = dict(first, tag_edge_mm=150, deck_height_mm=0)
                geometry(revised)
                self.assertEqual(geometry(), revised)
                # Partial update (e.g. AprilTag edge only) must be accepted
                partial_only = {"tag_edge_mm": 200}
                geometry(partial_only)
                self.assertEqual(geometry(), partial_only)


class ProtocolTests(unittest.TestCase):
    def test_real_mavlink_wire_heartbeat_for_both_stacks(self):
        from pymavlink import mavutil

        for autopilot, expected in ((3, "ardupilot"), (12, "px4")):
            for system, component in ((1, 1), (1, 100), (2, 1)):
                with self.subTest(stack=expected, system=system, component=component):
                    tx = mavutil.mavlink.MAVLink(None, srcSystem=system, srcComponent=component)
                    rx = mavutil.mavlink.MAVLink(None)
                    packet = mavutil.mavlink.MAVLink_heartbeat_message(2, autopilot, 128, 0, 4, 3).pack(tx)
                    heartbeat = rx.parse_char(packet)
                    observed = decode_heartbeat(heartbeat, 1, mavutil.mode_string_v10)
                    if (system, component) == (1, 1):
                        self.assertEqual(observed[:2], (expected, True))
                        self.assertIsInstance(observed[2], str)
                    else:
                        self.assertIsNone(observed)

    def test_udp_telemetry_is_received_without_a_reply(self):
        from pymavlink import mavutil

        for autopilot, stack in ((3, "ardupilot"), (12, "px4")):
            with self.subTest(stack=stack), socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
                    reservation.bind(("127.0.0.1", 0))
                    port = reservation.getsockname()[1]
                state = Mission("live", stack)
                stop = Event()
                settings = {"telemetry": f"udpin:127.0.0.1:{port}", "baud": 115200, "system_id": 1}
                worker = Thread(target=telemetry_loop, args=(state, settings, stop), daemon=True)
                tx = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
                packet = mavutil.mavlink.MAVLink_heartbeat_message(2, autopilot, 0, 0, 3, 3).pack(tx)
                worker.start()
                try:
                    deadline = monotonic() + 2
                    while monotonic() < deadline and not state.snapshot()["connected"]:
                        sender.sendto(packet, ("127.0.0.1", port))
                        sleep(0.02)
                    status = state.snapshot()
                    self.assertTrue(status["gates"]["flight_controller"])
                    self.assertIs(status["armed"], False)
                    # A fresh socket avoids delayed ICMP errors from pre-bind probes.
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                        armed = mavutil.mavlink.MAVLink_heartbeat_message(2, autopilot, 128, 0, 4, 3).pack(tx)
                        probe.sendto(armed, ("127.0.0.1", port))
                        deadline = monotonic() + 1
                        while monotonic() < deadline and not state.snapshot()["armed"]:
                            sleep(0.01)
                        self.assertTrue(state.snapshot()["armed"])
                        probe.settimeout(0.1)
                        with self.assertRaises(TimeoutError):
                            probe.recv(256)
                finally:
                    stop.set()
                    worker.join(2)
                self.assertFalse(worker.is_alive())

    def test_opencv_apriltag_and_qr(self):
        import cv2
        import numpy as np

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        detector = cv2.aruco.ArucoDetector(dictionary)
        decoder = cv2.QRCodeDetector()
        image = np.full((420, 800), 255, dtype=np.uint8)
        image[64:304, 64:304] = cv2.aruco.generateImageMarker(dictionary, 17, 240)
        qr = cv2.QRCodeEncoder_create().encode("rover-deck")
        image[64:304, 450:690] = cv2.resize(qr, (240, 240), interpolation=cv2.INTER_NEAREST)
        self.assertEqual(detect_markers(image, detector, decoder, 17, "rover-deck"), (True, True))
        self.assertEqual(detect_markers(image, detector, decoder, 17, "wrong"), (True, False))
        self.assertEqual(detect_markers(image, detector, decoder, 18, "rover-deck"), (False, False))


class HttpTests(unittest.TestCase):
    def test_status_and_workflow(self):
        mission = Mission("demo", "ardupilot")
        mission.telemetry("ardupilot", False, "DEMO")
        mission.vision(False, False)
        token = "local-test-token-123"
        with ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, mission=mission, token=token)) as server:
            worker = Thread(target=server.serve_forever)
            worker.start()
            try:
                base = f"http://127.0.0.1:{server.server_port}"
                with urlopen(base + "/api/status", timeout=4) as response:
                    self.assertEqual(json.load(response)["phase"], "idle")
                with self.assertRaises(HTTPError) as missing:
                    urlopen(base + "/api/preview.jpg", timeout=4)
                self.assertEqual(missing.exception.code, 503)
                mission.store_preview(b"sample frame")
                with urlopen(base + "/api/preview.jpg", timeout=4) as image:
                    self.assertEqual(image.headers.get_content_type(), "image/jpeg")
                    self.assertEqual(image.read(), b"sample frame")
                request = Request(base + "/api/mission", b'{"action":"prepare"}',
                                  {"Content-Type": "application/json"})
                with self.assertRaises(HTTPError) as rejected:
                    urlopen(request, timeout=4)
                self.assertEqual(rejected.exception.code, 403)
                request.add_header("X-Daloft-Token", token)
                with urlopen(request, timeout=4) as response:
                    self.assertTrue(json.load(response)["ok"])
                with self.assertRaises(HTTPError) as repeated:
                    urlopen(request, timeout=4)
                self.assertEqual(repeated.exception.code, 409)
            finally:
                server.shutdown()
                worker.join()

    def test_http_onboard_and_manual_takeover_endpoints(self):
        mission = Mission("demo", "px4", control_mode="flight")
        mission.telemetry("px4", False, "POSCTL")
        mission.vision(False, False)
        token = "local-test-token-123"
        with ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, mission=mission, token=token)) as server:
            worker = Thread(target=server.serve_forever)
            worker.start()
            try:
                base = f"http://127.0.0.1:{server.server_port}"

                def post(action):
                    req = Request(
                        base + "/api/mission",
                        json.dumps({"action": action}).encode(),
                        {"Content-Type": "application/json", "X-Daloft-Token": token},
                    )
                    with urlopen(req, timeout=4) as resp:
                        return json.load(resp)

                self.assertTrue(post("engage")["ok"])
                mission.telemetry("px4", False, "OFFBOARD")
                with urlopen(base + "/api/status", timeout=4) as resp:
                    st = json.load(resp)
                    self.assertEqual(st["phase"], "searching")
                    self.assertEqual(st["control_owner"], "companion_onboard")
                    self.assertTrue(st["gates"]["flight_authorized"])

                self.assertTrue(post("manual_takeover")["ok"])
                with urlopen(base + "/api/status", timeout=4) as resp:
                    st = json.load(resp)
                    self.assertEqual(st["phase"], "manual_takeover")
                    self.assertTrue(st["authority_latched_out"])

                self.assertTrue(post("reset_latch")["ok"])
                with urlopen(base + "/api/status", timeout=4) as resp:
                    st = json.load(resp)
                    self.assertEqual(st["phase"], "idle")
                    self.assertFalse(st["authority_latched_out"])
            finally:
                server.shutdown()
                worker.join()


class TakeoverTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0

    def test_px4_and_ardupilot_onboard_takeover_and_follow_setpoint(self):
        for stack, init_mode, auto_mode in (("px4", "POSCTL", "OFFBOARD"), ("ardupilot", "LOITER", "GUIDED")):
            with self.subTest(stack=stack):
                self.now = 0.0
                m = Mission("live", stack, clock=lambda: self.now, control_mode="flight")
                m.mark_companion_heartbeat()
                m.telemetry(stack, True, init_mode)
                m.vision(False, False)

                ok, _ = m.action("engage")
                self.assertTrue(ok)
                self.assertEqual(m.snapshot()["phase"], "ready_to_engage")
                # PX4 neutral priming delay holds DO_SET_MODE until px4_prime_delay_s elapses
                if stack == "px4":
                    self.assertIsNone(m.consume_pending_mode_request())
                    self.now = 0.65
                self.assertEqual(m.consume_pending_mode_request(), ("engage", auto_mode))
                # Neutral priming setpoint before mode confirms
                self.assertEqual(m.fresh_setpoint(), (0.0, 0.0, 0.0, 0.0))

                # FC confirms transition to OFFBOARD / GUIDED
                self.now = 0.8
                m.telemetry(stack, True, auto_mode)
                self.assertEqual(m.snapshot()["phase"], "searching")
                self.assertEqual(m.snapshot()["control_owner"], "companion_onboard")

                # Rover AprilTag detected -> following with bounded velocity
                m.vision(True, False, target_offset=(0.5, -0.25))
                self.assertEqual(m.snapshot()["phase"], "following")
                sp = m.fresh_setpoint()
                self.assertIsNotNone(sp)
                self.assertGreater(sp[0], 0.0)
                self.assertGreater(sp[1], 0.0)
                self.assertEqual(sp[2], 0.0)

    def test_offboard_manual_takeover_from_rc_mode_change_latches_out(self):
        m = Mission("live", "px4", clock=lambda: self.now, control_mode="flight")
        m.telemetry("px4", True, "POSCTL")
        m.vision(False, False)
        self.assertTrue(m.action("engage")[0])
        m.telemetry("px4", True, "OFFBOARD")
        m.vision(True, False, target_offset=(0.2, -0.2))
        self.assertEqual(m.snapshot()["phase"], "following")

        # Pilot flips RC switch back to POSCTL
        self.now = 1.0
        m.telemetry("px4", True, "POSCTL")
        st = m.snapshot()
        self.assertEqual(st["phase"], "manual_takeover")
        self.assertEqual(st["control_owner"], "latched_manual")
        self.assertTrue(st["authority_latched_out"])
        self.assertIsNone(m.fresh_setpoint())
        # Must not emit competing DO_SET_MODE on pilot takeover
        self.assertIsNone(m.consume_pending_mode_request())

        # Cannot re-engage or clear latch while armed
        self.assertFalse(m.action("engage")[0])
        self.assertFalse(m.action("reset_latch")[0])

        # Disarm on ground allows latch reset
        m.telemetry("px4", False, "POSCTL")
        self.assertTrue(m.action("reset_latch")[0])
        self.assertFalse(m.snapshot()["authority_latched_out"])
        self.assertEqual(m.snapshot()["phase"], "idle")

    def test_stale_camera_with_live_fc_heartbeat_halts_setpoints(self):
        m = Mission("live", "ardupilot", clock=lambda: self.now, control_mode="flight")
        m.telemetry("ardupilot", True, "LOITER")
        m.vision(False, False)
        self.assertTrue(m.action("engage")[0])
        m.telemetry("ardupilot", True, "GUIDED")
        m.vision(True, False, target_offset=(0.3, -0.1))
        self.assertIsNotNone(m.fresh_setpoint())

        # Camera freezes while FC heartbeat keeps arriving every 2s
        self.now = 2.0
        m.telemetry("ardupilot", True, "GUIDED")
        self.now = 4.0
        m.telemetry("ardupilot", True, "GUIDED")
        self.assertIsNone(m.fresh_setpoint())
        st = m.snapshot()
        self.assertEqual(st["phase"], "manual_takeover")
        self.assertTrue(st["authority_latched_out"])
        self.assertEqual(m.consume_pending_mode_request(), ("manual", "LOITER"))

    def test_real_drone_preflight_blocks_without_gps_rc_battery_or_arm(self):
        m = Mission(
            "live", "px4", clock=lambda: self.now, control_mode="flight",
            require_gps_fix=True, require_rc_link=True, min_battery_pct=20,
            allow_disarmed_bench_takeover=False,
        )
        # No FC or camera yet -> blocked
        ok, msg = m.action("prepare")
        self.assertFalse(ok)
        self.assertIn("No live FC HEARTBEAT", msg)

        # FC connected disarmed + camera ok, but missing GNSS/battery/RC -> blocked
        m.telemetry("px4", False, "POSCTL")
        m.vision(False, False, fps=30.0)
        ok, msg = m.action("prepare")
        self.assertFalse(ok)
        self.assertIn("GNSS 3D fix", msg)
        self.assertIn("Battery reserve", msg)
        self.assertIn("RC receiver", msg)

        # Provide healthy sensors, GNSS 3D fix, battery, and RC
        m.update_sys_status(battery_mv=16200, battery_pct=85, sensors_healthy=True, rc_healthy=True)
        m.update_gps(fix_type=3, satellites=14, eph=95)
        m.update_position(alt_m=0.0)
        m.update_rc(rssi=90, chancount=8)

        # Now disarmed prepare passes
        self.assertTrue(m.action("prepare")[0])
        # Reset back to idle; disarmed engage must be blocked when allow_disarmed_bench_takeover=False
        m.action("abort")
        ok, msg = m.action("engage")
        self.assertFalse(ok)
        self.assertIn("armed", msg.lower())

        # Armed in stable pilot hover -> engage succeeds
        m.telemetry("px4", True, "POSCTL")
        self.assertTrue(m.action("engage")[0])

    def test_frozen_camera_frames_rejected(self):
        m = Mission("live", "px4", clock=lambda: self.now, control_mode="flight")
        m.telemetry("px4", True, "POSCTL")
        m.vision(False, False, frozen=True, fps=30.0)
        ok, msg = m.action("engage")
        self.assertFalse(ok)
        self.assertIn("frozen", msg.lower())

    def test_full_autonomous_arm_takeoff_follow_align_descend_land(self):
        m = Mission(
            "live", "px4", clock=lambda: self.now, control_mode="flight",
            allow_auto_takeoff=True, allow_auto_landing=True,
            takeoff_alt_m=4.0, commit_height_m=1.2,
        )
        m.telemetry("px4", False, "POSCTL")
        m.update_position(alt_m=0.0)
        m.vision(False, False, fps=30.0)
        m.update_ground_amsl(488.0)

        self.assertTrue(m.action("auto_launch")[0])
        self.assertEqual(m.snapshot()["phase"], "arming")
        self.assertEqual(m.consume_pending_fc_command(), ("arm", True))

        # FC arms -> taking_off
        self.now = 0.5
        m.telemetry("px4", True, "POSCTL")
        self.assertEqual(m.snapshot()["phase"], "taking_off")
        self.assertEqual(m.consume_pending_fc_command(), ("takeoff", 4.0))

        # Climb to 3.8m -> ready_to_engage (with ongoing camera frames)
        self.now = 2.0
        m.update_position(alt_m=3.8)
        m.vision(False, False, fps=30.0)
        m.telemetry("px4", True, "AUTO.TAKEOFF")
        self.assertEqual(m.snapshot()["phase"], "ready_to_engage")
        self.now = 2.7
        m.vision(False, False, fps=30.0)
        self.assertEqual(m.consume_pending_mode_request(), ("engage", "OFFBOARD"))

        # OFFBOARD confirmed -> searching -> following -> align -> descend -> landing_native -> landed
        m.telemetry("px4", True, "OFFBOARD")
        self.assertEqual(m.snapshot()["phase"], "searching")

        m.vision(True, False, target_offset=(0.2, -0.3), tag_body_frd=(1.5, 0.3, 3.8))
        self.assertEqual(m.snapshot()["phase"], "following")
        sp_follow = m.fresh_setpoint()
        self.assertGreater(sp_follow[0], 0.0)

        m.vision(True, True, target_offset=(0.05, 0.02), qr_body_frd=(0.1, 0.05, 3.8))
        self.assertEqual(m.snapshot()["phase"], "align")
        for step in range(3):
            self.now += 0.2
            m.vision(True, True, target_offset=(0.02, 0.01), qr_body_frd=(0.05, 0.02, 3.8))
        self.assertEqual(m.snapshot()["phase"], "descend")
        self.assertGreater(m.fresh_setpoint()[2], 0.0)  # positive down velocity in FRD

        # Reach commit height via rangefinder -> handoff to FC AUTO.LAND & halt setpoints
        self.now += 0.5
        m.update_rangefinder(1.1)
        m.telemetry("px4", True, "OFFBOARD")
        self.assertEqual(m.snapshot()["phase"], "landing_native")
        self.assertEqual(m.consume_pending_mode_request(), ("land", "AUTO.LAND"))
        self.assertIsNone(m.fresh_setpoint())

        # FC lands and auto-disarms
        m.update_landed_state(1)
        m.telemetry("px4", False, "AUTO.LAND")
        self.assertEqual(m.snapshot()["phase"], "landed")

    def test_qr_loss_above_commit_height_and_geofence_breach(self):
        m = Mission(
            "live", "ardupilot", clock=lambda: self.now, control_mode="flight",
            allow_auto_landing=True, geofence_radius_m=30.0, commit_height_m=1.2,
        )
        m.telemetry("ardupilot", True, "LOITER")
        m.update_position(alt_m=3.5)
        m.vision(False, False, fps=30.0)
        self.assertTrue(m.action("engage")[0])
        m.telemetry("ardupilot", True, "GUIDED")
        m.vision(True, True, target_offset=(0.0, 0.0), qr_body_frd=(0.0, 0.0, 3.5))
        for _ in range(3):
            self.now += 0.2
            m.vision(True, True, target_offset=(0.0, 0.0), qr_body_frd=(0.0, 0.0, 3.5))
        self.assertEqual(m.snapshot()["phase"], "descend")

        # Lose QR at 2.5m (> commit 1.2m) while FC & camera stay fresh -> halts descent back to align
        m.update_rangefinder(2.5)
        self.now += 1.5
        m.telemetry("ardupilot", True, "GUIDED")
        m.vision(True, False, target_offset=(0.0, 0.0), fps=30.0)
        self.now += 1.5
        m.telemetry("ardupilot", True, "GUIDED")
        m.vision(True, False, target_offset=(0.0, 0.0), fps=30.0)
        self.assertEqual(m.snapshot()["phase"], "align")

        # Geofence breach -> immediate manual_takeover latch
        m.update_position(alt_m=3.5, x_n=35.0, y_e=0.0)
        m.telemetry("ardupilot", True, "GUIDED")
        self.assertEqual(m.snapshot()["phase"], "manual_takeover")
        self.assertTrue(m.snapshot()["authority_latched_out"])
        self.assertIsNone(m.fresh_setpoint())

    def test_siyi_gimbal_packet_and_pnp_frame_transform(self):
        import struct
        pkt = build_siyi_packet(0x0D, b"", seq=7)
        self.assertEqual(pkt[:2], b"\x55\x66")
        # Construct valid 0x0D response: yaw=15.0 deg (150), pitch=-45.0 deg (-450), roll=0
        body = struct.pack("<HBHHBhhh", 0x6655, 0x02, 6, 7, 0x0D, 150, -450, 0)
        resp = body + struct.pack("<H", crc16_xmodem(body))
        self.assertEqual(parse_siyi_attitude(resp), (15.0, -45.0, 0.0))

        # Target straight down 5.0m below UAV when gimbal is -90 deg nadir -> (Forward=0, Right=0, Down=5.0)
        frd = MarkerPoseEstimator.cam_to_body_frd(0.0, 0.0, 5.0, -90.0)
        self.assertEqual(frd, (0.0, 0.0, 5.0))

    def test_gps_denied_vio_takeoff_high_alt_zoom_and_vio_loss(self):
        m = Mission(
            "live", "px4", clock=lambda: self.now, control_mode="flight",
            nav_mode="vio_external", allow_auto_takeoff=True,
            takeoff_alt_m=55.0, max_altitude_m=90.0, geofence_radius_m=150.0,
            coarse_approach_alt_m=12.0, search_zoom_factor=3.0,
        )
        m.telemetry("px4", False, "POSCTL")
        m.update_position(alt_m=0.0)
        m.vision(False, False, fps=30.0)

        # Blocked without external VIO odometry
        ok, msg = m.action("auto_launch")
        self.assertFalse(ok)
        self.assertIn("VIO", msg)

        # Provide healthy VIO + EKF -> auto_launch up to 55m succeeds
        m.update_external_nav(True, age_ms=20.0, quality=0.95, cov_xy=0.05)
        m.update_ekf_status(True, variance=0.1)
        m.update_ground_amsl(488.0)
        self.assertTrue(m.action("auto_launch")[0])
        m.telemetry("px4", True, "POSCTL")
        self.assertEqual(m.snapshot()["phase"], "taking_off")

        # Climb smoothly to 55m with ongoing telemetry/VIO/camera (exceeding old 25m ceiling) -> triggers 3x search zoom
        for climb_alt in (15.0, 30.0, 45.0, 55.0):
            self.now += 2.0
            m.update_external_nav(True, age_ms=15.0, quality=0.95, cov_xy=0.05)
            m.update_position(alt_m=climb_alt)
            m.vision(False, False, fps=30.0)
            m.telemetry("px4", True, "AUTO.TAKEOFF")
        self.assertEqual(m.snapshot()["phase"], "ready_to_engage")
        _, req_zoom = m.consume_gimbal_request()
        self.assertEqual(req_zoom, 3.0)

        self.now += 0.7
        m.update_external_nav(True, age_ms=15.0, quality=0.95, cov_xy=0.05)
        m.vision(False, False, fps=30.0)
        m.telemetry("px4", True, "OFFBOARD")
        m.vision(True, False, target_offset=(0.1, -0.2), fps=30.0)
        sp = m.fresh_setpoint()
        self.assertGreater(sp[2], 0.0)  # gentle coarse descent from 55m toward 12m

        # VIO variance spikes / drops out at 40m -> immediate manual latch & setpoint halt
        m.update_ekf_status(False, variance=2.8)
        m.telemetry("px4", True, "OFFBOARD")
        self.assertEqual(m.snapshot()["phase"], "manual_takeover")
        self.assertTrue(m.snapshot()["authority_latched_out"])
        self.assertIsNone(m.fresh_setpoint())

    def test_baro_only_blocks_autonomous_flight_and_ext_nav_validation(self):
        m = Mission("live", "ardupilot", clock=lambda: self.now, control_mode="flight", nav_mode="baro_alt_only", allow_auto_takeoff=True)
        m.telemetry("ardupilot", False, "ALT_HOLD")
        m.vision(False, False, fps=30.0)
        ok, msg = m.action("auto_launch")
        self.assertFalse(ok)
        self.assertIn("Baro-only", msg)

        bridge = ExternalNavBridge(timeout_s=0.3, clock=lambda: self.now)
        self.assertFalse(bridge.ingest_dict({"position_ned": [0, 0, float("nan")]}))
        self.assertFalse(bridge.ingest_dict({"position_ned": [0, 0, -10], "quality": 0.05}))
        self.assertTrue(bridge.ingest_dict({"position_ned": [1.0, 2.0, -30.0], "velocity_ned": [0.1, 0.0, 0.0], "quality": 0.9, "cov_xy": 0.04}))
        self.assertIsNotNone(bridge.fresh_sample())
        self.now += 0.5
        self.assertIsNone(bridge.fresh_sample())

    def test_kalman_tracker_enu_ned_bridge_and_landing_target(self):
        # 1. TargetVelocityTracker jump rejection, velocity estimation, and blur coasting
        tr = TargetVelocityTracker(max_jump_m=3.0, coast_timeout_s=0.4)
        self.assertEqual(tr.update((1.0, 0.0, 4.0), 0.0)["pos_frd"], (1.0, 0.0, 4.0))
        res = tr.update((1.4, 0.2, 4.0), 0.2)
        self.assertGreater(res["vel_frd"][0], 0.0)
        # Outlier jump (> 3.0 m) rejected and predicted instead
        rej = tr.update((9.5, 0.0, 4.0), 0.3)
        self.assertTrue(rej["coasting"])
        self.assertEqual(tr.rejected_jumps, 1)
        self.assertLess(rej["pos_frd"][0], 3.0)
        # Brief blur (< 0.4s) coasts; > 0.4s expires
        self.assertTrue(tr.update(None, 0.4)["coasting"])
        self.assertIsNone(tr.update(None, 0.9))

        # 2. ExternalNavBridge ROS/OpenVINS ENU -> MAVLink NED conversion
        bridge = ExternalNavBridge(timeout_s=0.5, clock=lambda: self.now)
        self.assertTrue(bridge.ingest_dict({
            "frame": "enu",
            "position_enu": [3.0, 5.0, 12.0],  # East=3, North=5, Up=12
            "velocity_enu": [0.4, 1.2, -0.2],
            "quality": 0.95,
        }))
        sample, _ = bridge.fresh_sample()
        self.assertEqual((sample["x"], sample["y"], sample["z"]), (5.0, 3.0, -12.0))
        self.assertEqual((sample["vx"], sample["vy"], sample["vz"]), (1.2, 0.4, 0.2))

        # 3. LANDING_TARGET (#149) payload generation during align/descend
        m = Mission("live", "px4", clock=lambda: self.now, control_mode="flight", allow_auto_landing=True)
        m.telemetry("px4", True, "POSCTL")
        m.update_position(alt_m=5.0, x_n=10.0, y_e=2.0)
        m.update_attitude(0.0, 0.0, 0.0)
        m.vision(False, False, fps=30.0)
        self.assertTrue(m.action("engage")[0])
        m.telemetry("px4", True, "OFFBOARD")
        m.vision(True, True, target_offset=(0.0, 0.0), tag_body_frd=(0.2, 0.1, 3.5), qr_body_frd=(0.2, 0.1, 3.5))
        self.assertEqual(m.snapshot()["phase"], "align")
        lt = m.fresh_landing_target()
        self.assertIsNotNone(lt)
        self.assertAlmostEqual(lt["x"], 0.2)
        self.assertAlmostEqual(lt["ned_x"], 10.2)
        self.assertAlmostEqual(lt["ned_y"], 2.1)
        self.assertAlmostEqual(lt["ned_z"], -1.5)
        self.assertGreater(lt["distance"], 3.0)

        from inputs import _send_landing_target
        sent = []
        class _FakeMav:
            def landing_target_send(self, *a):
                sent.append(a)
        _send_landing_target(_FakeMav(), lt, "px4")
        _send_landing_target(_FakeMav(), lt, "ardupilot")
        self.assertEqual(sent[0][2], 1)   # PX4 uses MAV_FRAME_LOCAL_NED
        self.assertEqual(sent[0][13], 1)  # position_valid = 1
        self.assertAlmostEqual(sent[0][8], 10.2)
        self.assertEqual(sent[1][2], 12)  # ArduPilot uses MAV_FRAME_BODY_FRD
        self.assertAlmostEqual(sent[1][8], 0.2)

    def test_pid_slew_cone_obstacle_rangefinder_blackbox_and_bridges(self):
        from tempfile import TemporaryDirectory
        from blackbox import BlackboxRecorder
        from replay_log import summarize_log
        from tracker import VelocityPIDController
        from bridges.openvins_ros_bridge import odom_to_udp_payload
        from bridges.optical_flow_bridge import flow_px_to_velocity_mps

        # 1. VelocityPIDController slew-rate limiter caps acceleration per step and max_speed
        pid = VelocityPIDController(kp=2.0, ki=0.0, kd=0.0, max_speed=2.5, max_accel=1.0)
        vx1, vy1 = pid.step(3.0, 0.0, now_s=0.0)
        self.assertEqual((vx1, vy1), (0.1, 0.0))  # 1.0 m/s^2 * 0.1s ramp from standstill
        vx2, _ = pid.step(3.0, 0.0, now_s=0.2)
        self.assertAlmostEqual(vx2, 0.3, places=3)  # 0.1 + 1.0 * 0.2
        pid_fast = VelocityPIDController(kp=2.0, ki=0.0, kd=0.0, max_speed=2.5, max_accel=50.0)
        self.assertEqual(pid_fast.step(3.0, 0.0, now_s=0.0), (2.5, 0.0))

        # 2. Moving-deck QR velocity matching + narrowing approach cone in descend
        m = Mission(
            "live", "px4", clock=lambda: self.now, control_mode="flight",
            allow_auto_landing=True, commit_height_m=1.2, obstacle_stop_m=1.8,
        )
        m.telemetry("px4", True, "POSCTL")
        m.update_position(alt_m=3.0)
        m.update_rangefinder(3.0)
        m.vision(False, False, fps=30.0)
        self.assertTrue(m.action("engage")[0])
        m.telemetry("px4", True, "OFFBOARD")
        for _ in range(4):
            self.now += 0.2
            m.vision(True, True, target_offset=(0.0, 0.0), qr_body_frd=(0.05, 0.0, 2.5))
        self.assertEqual(m.snapshot()["phase"], "descend")
        # Drift laterally outside cone at 2.0m AGL (allowed = max(0.35, 2.0 * 0.28) = 0.56m)
        m.update_rangefinder(2.0)
        for _ in range(2):
            self.now += 0.2
            m.vision(True, True, target_offset=(0.4, 0.0), qr_body_frd=(0.9, 0.0, 2.0))
        self.assertEqual(m.snapshot()["phase"], "align")

        # 3. Sudden rangefinder drop (>= 1.2m) in descend triggers safety latch
        for _ in range(4):
            self.now += 0.2
            m.vision(True, True, target_offset=(0.0, 0.0), qr_body_frd=(0.02, 0.0, 3.0))
        m.update_rangefinder(3.0)
        self.assertEqual(m.snapshot()["phase"], "descend")
        self.now += 0.1
        m.update_rangefinder(1.4)  # sudden 1.6m drop (e.g. person/object under drone)
        self.assertEqual(m.snapshot()["phase"], "manual_takeover")
        self.assertTrue(m.snapshot()["authority_latched_out"])
        self.assertIsNone(m.fresh_setpoint())

        # 4. MAVLink OBSTACLE_DISTANCE stop gate blocks preflight & onboard flight
        m.telemetry("px4", False, "POSCTL")
        self.assertTrue(m.action("reset_latch")[0])
        m.update_obstacle_distance(1.2)
        ok, msg = m.action("engage")
        self.assertFalse(ok)
        self.assertIn("Obstacle", msg)
        m.update_obstacle_distance(4.5)
        m.telemetry("px4", True, "POSCTL")
        self.assertTrue(m.action("engage")[0])
        m.telemetry("px4", True, "OFFBOARD")
        self.assertIsNotNone(m.fresh_setpoint())
        m.update_obstacle_distance(1.1)
        self.assertIsNone(m.fresh_setpoint())
        self.assertEqual(m.snapshot()["phase"], "manual_takeover")

        # 5. BlackboxRecorder + replay_log summary
        with TemporaryDirectory() as tmp:
            rec = BlackboxRecorder(tmp, prefix="test", flush_every=2)
            rec.write(m.snapshot(), {"cpu_temp_c": 61.5, "throttled": "0x0", "undervoltage_or_throttled": False})
            snap2 = m.snapshot()
            snap2["phase"] = "landed"
            rec.write(snap2, {"cpu_temp_c": 82.0, "throttled": "0x80000", "undervoltage_or_throttled": True})
            path = rec.path
            rec.close()
            summary = summarize_log(path)
            self.assertEqual(summary["records"], 2)
            self.assertEqual(summary["throttled_samples"], 1)
            self.assertEqual(len(summary["transitions"]), 2)

        # 6. VIO & Optical-Flow bridge payload conversions
        pkt = odom_to_udp_payload(1.0, 2.0, 10.0, 0.2, 0.1, 0.0, 1.0, 0.0, 0.0, 0.0, cov_xy=0.04)
        self.assertEqual(pkt["frame"], "enu")
        self.assertEqual(pkt["position_enu"], [1.0, 2.0, 10.0])
        vx_f, vy_f = flow_px_to_velocity_mps(10.0, 10.0, 0.1, 10.0, 500.0)  # features move down+right = flying forward+left
        self.assertGreater(vx_f, 0.0)
        self.assertLess(vy_f, 0.0)

        # 7. Capture-timestamp latency buffer & conditional anti-windup on TargetVelocityTracker / VelocityPIDController
        kf = TargetVelocityTracker(q_std=1.5, r_std=0.05)
        kf.update((0.0, 0.0, 5.0), now_s=1.0, capture_ts=0.95)
        kf.update((0.2, 0.0, 5.0), now_s=1.2, capture_ts=1.15)
        lagged = kf.update((0.35, 0.0, 5.0), now_s=1.4, capture_ts=1.30)
        self.assertIsNotNone(lagged)
        self.assertGreater(lagged["vel_frd"][0], 0.5)
        aw_pid = VelocityPIDController(kp=2.0, ki=1.0, kd=0.0, max_speed=1.0, max_accel=20.0)
        aw_pid.step(5.0, 0.0, now_s=0.0, engaged=True)  # saturated -> integrator stays 0
        self.assertEqual(aw_pid._int_x, 0.0)
        aw_pid.step(0.2, 0.0, now_s=0.1, engaged=False)  # disengaged -> integrator stays 0
        self.assertEqual(aw_pid._int_x, 0.0)

    def test_dual_camera_siyi_and_imx219_csi_fixed_mount(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        import os
        from inputs import parse_csi_source, rotate_frame_if_needed
        from server import live_settings
        from siyi_gimbal import FixedMountGimbal, SiyiGimbalClient, make_gimbal_client

        # CSI source parser accepts Waveshare IMX219-83 CSI/picamera2 URIs and ignores RTSP/USB
        self.assertEqual(parse_csi_source("csi:0"), 0)
        self.assertEqual(parse_csi_source("picamera2:1"), 1)
        self.assertIsNone(parse_csi_source("rtsp://192.168.144.25:8554/main.264"))
        self.assertIsNone(parse_csi_source("0"))

        # Gimbal factory selects FixedMountGimbal for IMX219-83 and SiyiGimbalClient for SIYI A8 Mini
        fixed = make_gimbal_client({"gimbal_type": "fixed", "default_gimbal_pitch_deg": -90.0})
        self.assertIsInstance(fixed, FixedMountGimbal)
        fixed.request_pitch(-45.0)
        fixed.request_zoom(3.0)
        self.assertEqual(fixed.poll_and_command(), (True, -90.0, 0.0, 0.0))
        self.assertEqual(fixed.zoom_level, 1.0)

        siyi = make_gimbal_client({"siyi_host": "192.168.144.25", "siyi_port": 37260})
        self.assertIsInstance(siyi, SiyiGimbalClient)

        # Frame rotation helper works for 0/90/180/270 deg even without OpenCV on CI runners
        class _FakeCv2:
            ROTATE_90_CLOCKWISE = 0
            ROTATE_180 = 1
            ROTATE_90_COUNTERCLOCKWISE = 2

            @staticmethod
            def rotate(frame, code):
                return (frame, code)

        self.assertEqual(rotate_frame_if_needed("img", 0, _FakeCv2), "img")
        self.assertEqual(rotate_frame_if_needed("img", 90, _FakeCv2), ("img", 0))
        self.assertEqual(rotate_frame_if_needed("img", 180, _FakeCv2), ("img", 1))
        self.assertEqual(rotate_frame_if_needed("img", 270, _FakeCv2), ("img", 2))

        # live_settings accepts csi:0 config cleanly
        with TemporaryDirectory() as tmp:
            cfg_path = Path(tmp) / "imx219.json"
            cfg_path.write_text(json.dumps({
                "telemetry": "/dev/serial0",
                "baud": 921600,
                "system_id": 1,
                "camera": "csi:0",
                "gimbal_type": "fixed",
                "tag_family": "DICT_APRILTAG_36h11",
                "tag_id": 0,
                "qr_payload": "DALOFT-ROVER-DECK",
            }), encoding="utf-8")
            with patch("importlib.util.find_spec", return_value=object()):
                loaded = live_settings(cfg_path)
            self.assertEqual(loaded["camera"], "csi:0")
            with patch("importlib.util.find_spec", return_value=object()), patch.dict(os.environ, {"DALOFT_TELEMETRY": "/dev/ttyACM0"}):
                overridden = live_settings(cfg_path)
            self.assertEqual(overridden["telemetry"], "/dev/ttyACM0")

        from pose_estimator import MarkerPoseEstimator
        est_pi3 = MarkerPoseEstimator(tag_edge_m=0.5, qr_edge_m=0.6, tag_nthreads=2, tag_quad_decimate=1.5)
        self.assertEqual((est_pi3.tag_nthreads, est_pi3.tag_quad_decimate), (2, 1.5))


class AuditFixTests(unittest.TestCase):
    def test_enu_flu_quaternion_converts_to_ned_frd(self):
        import math
        from navigation import quat_flu_enu_to_frd_ned
        # level body facing East in ENU (identity) == yaw +90 deg in NED
        q = quat_flu_enu_to_frd_ned([1.0, 0.0, 0.0, 0.0])
        for got, want in zip(q, (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))):
            self.assertAlmostEqual(got, want, places=6)
        bridge = ExternalNavBridge()
        self.assertTrue(bridge.ingest_dict({"frame": "enu", "position_enu": [1, 2, 3], "q": [1, 0, 0, 0]}))
        self.assertAlmostEqual(bridge.latest["q"][3], math.sqrt(0.5), places=6)
        self.assertTrue(bridge.ingest_dict({"frame": "ned", "position_ned": [1, 2, 3], "q": [1, 0, 0, 0]}))
        self.assertEqual(bridge.latest["q"], [1.0, 0.0, 0.0, 0.0])

    def test_estimator_health_uses_horizontal_position_bits(self):
        from types import SimpleNamespace
        from inputs import _handle_fc_message

        def status(flags):
            msg = SimpleNamespace(flags=flags, pos_horiz_accuracy=0.1)
            msg.get_type = lambda: "ESTIMATOR_STATUS"
            msg.get_srcSystem = lambda: 1
            m = Mission("live", "px4")
            _handle_fc_message(m, msg, {"system_id": 1}, None)
            return m.ekf_horiz_ok

        self.assertFalse(status(0x02 | 0x04))  # horizontal + VERTICAL velocity only
        self.assertTrue(status(0x02 | 0x08))
        self.assertTrue(status(0x02 | 0x10))

    def test_calibration_scales_to_frame_size(self):
        est = MarkerPoseEstimator(calibration={
            "image_size": [1920, 1080],
            "camera_matrix": [[1000.0, 0.0, 960.0], [0.0, 1000.0, 540.0], [0.0, 0.0, 1.0]],
            "dist_coeffs": [0.0] * 5,
        })
        mtx, _ = est._camera_matrix(960, 540)
        self.assertEqual((mtx[0, 0], mtx[1, 1], mtx[0, 2], mtx[1, 2]), (500.0, 500.0, 480.0, 270.0))
        mtx, _ = est._camera_matrix(1920, 1080)
        self.assertEqual(mtx[0, 0], 1000.0)

    def test_gimbal_poll_skips_command_acks(self):
        import struct
        from siyi_gimbal import SiyiGimbalClient
        srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        srv.bind(("127.0.0.1", 0))
        srv.settimeout(1.0)

        def serve():
            try:
                for _ in range(2):
                    data, addr = srv.recvfrom(256)
                    if data[7] == 0x0D:
                        srv.sendto(build_siyi_packet(0x0D, struct.pack("<hhhhhh", 0, -450, 5, 0, 0, 0)), addr)
                    else:
                        srv.sendto(build_siyi_packet(data[7], b"\x01"), addr)  # ACK arrives first
            except OSError:
                pass

        t = Thread(target=serve, daemon=True)
        t.start()
        gimbal = SiyiGimbalClient(host="127.0.0.1", port=srv.getsockname()[1])
        gimbal.request_pitch(-45.0)
        ok, pitch, roll, _ = gimbal.poll_and_command(timeout_s=0.5)
        t.join(1.5)
        srv.close()
        self.assertTrue(ok)
        self.assertEqual((pitch, roll), (-45.0, 0.5))

    def test_px4_takeoff_altitude_is_amsl_and_modes_exist(self):
        from inputs import PX4_MODES, ARDUPILOT_MODES, _send_fc_command

        calls = []
        mav = SimpleNamespace_cmd(calls)
        takeoff = lambda: [c for c in calls if c[2] == 22][-1][-1]  # MAV_CMD_NAV_TAKEOFF param7
        _send_fc_command(mav, "px4", 1, "takeoff", 25.0, ground_amsl_m=488.0)
        self.assertEqual(takeoff(), 513.0)
        _send_fc_command(mav, "px4", 1, "takeoff", 25.0)
        self.assertNotEqual(takeoff(), takeoff())  # NaN -> PX4 MIS_TAKEOFF_ALT
        self.assertEqual(PX4_MODES["ALTCTL"], (2, 0))
        self.assertEqual(PX4_MODES["AUTO.PRECLAND"], (4, 9))
        self.assertEqual(ARDUPILOT_MODES["ALT_HOLD"], 2)

    def test_px4_auto_launch_blocked_without_ground_amsl(self):
        m = Mission("live", "px4", control_mode="flight", allow_auto_takeoff=True)
        m.telemetry("px4", False, "POSCTL")
        m.update_position(alt_m=0.0)
        m.vision(False, False, fps=30.0)
        ok, msg = m.action("auto_launch")
        self.assertFalse(ok)

    def test_lost_tag_recovery_heads_back_toward_last_rover_fix(self):
        t = [100.0]
        m = Mission("live", "px4", clock=lambda: t[0], control_mode="flight")
        m.update_position(alt_m=5.0, x_n=12.0, y_e=0.0); m.yaw_deg = 0.0
        m.last_rover_ned = (t[0], 10.0, 0.0)  # rover was 2 m behind (north is forward at yaw 0)
        vx, vy = m._recover_toward_last_rover()
        self.assertLess(vx, 0.0)
        self.assertAlmostEqual(vy, 0.0, places=2)
        t[0] += 20.0  # fix too old: stay put
        m.update_position(alt_m=5.0, x_n=12.0, y_e=0.0); m.yaw_deg = 0.0
        self.assertEqual(m._recover_toward_last_rover(), (0.0, 0.0))

    def test_gimbal_pitch_is_interpolated_at_frame_capture_time(self):
        from inputs import pitch_at

        hist = [(10.0, -45.0), (10.4, -85.0)]
        self.assertEqual(pitch_at([], 5.0, -45.0), -45.0)
        self.assertAlmostEqual(pitch_at(hist, 10.2, 0.0), -65.0)
        self.assertEqual(pitch_at(hist, 9.0, 0.0), -45.0)  # older than history
        self.assertEqual(pitch_at(hist, 11.0, 0.0), -85.0)  # newer than history

    def test_old_fix_is_projected_to_the_current_drone_pose(self):
        now = [100.0]
        m = Mission("live", "px4", clock=lambda: now[0], control_mode="flight")
        m.yaw_deg = 0.0
        m.update_position(alt_m=5.0, x_n=0.0, y_e=0.0)
        now[0] = 101.5
        m.update_position(alt_m=5.0, x_n=2.0, y_e=0.0)  # flew 2 m north since the frame was captured
        fix, projected = m._project_to_now((5.0, 0.5, 4.0), capture_ts=100.0)
        self.assertTrue(projected)
        self.assertAlmostEqual(fix[0], 3.0, places=2)
        self.assertAlmostEqual(fix[1], 0.5, places=2)
        self.assertEqual(m._project_to_now((5.0, 0.0, 4.0), capture_ts=90.0)[1], False)  # no pose that old

    def test_already_converted_quaternion_is_not_converted_twice(self):
        bridge = ExternalNavBridge()
        q = [0.7071067811865476, 0.0, 0.0, 0.7071067811865476]
        self.assertTrue(bridge.ingest_dict({"frame": "enu", "position_enu": [0, 0, 5], "q": q, "q_frame": "frd_ned"}))
        self.assertEqual(bridge.latest["q"], q)

    def test_descent_on_image_offset_alone_never_descends(self):
        t = [100.0]
        m = Mission("live", "px4", clock=lambda: t[0], control_mode="flight", allow_auto_landing=True, commit_height_m=1.2)
        m.fc = (t[0], "px4", True, "OFFBOARD", 4)
        m.phase, m.control_owner = "descend", "companion_onboard"
        m.camera = m.tag = m.qr = t[0]
        m.position_ts = m.rangefinder_ts = t[0]
        m.altitude_m = m.rangefinder_m = 4.0
        m.target_offset = (0.1, 0.0)  # no metric pose (e.g. gimbal link lost)
        sp = m.fresh_setpoint()
        self.assertIsNotNone(sp)
        self.assertEqual(sp[2], 0.0)

    def test_fallback_holds_position_only_when_gps_denied_source_is_healthy(self):
        t = [100.0]
        m = Mission("live", "px4", clock=lambda: t[0], nav_mode="vio_external")
        m.fc = (t[0], "px4", True, "OFFBOARD", 4)
        m.ext_nav_ts, m.ext_nav_ok, m.position_ts = t[0], True, t[0]
        self.assertEqual(m._fallback_mode(), "POSCTL")
        m.ext_nav_ok = False
        self.assertEqual(m._fallback_mode(), "ALTCTL")

    def test_gps_denied_fallback_is_altitude_hold(self):
        self.assertEqual(Mission("live", "px4", nav_mode="vio_external")._fallback_mode(), "ALTCTL")
        self.assertEqual(Mission("live", "ardupilot", nav_mode="vio_external")._fallback_mode(), "ALT_HOLD")
        self.assertEqual(Mission("live", "px4")._fallback_mode(), "POSCTL")


class SimpleNamespace_cmd:
    def __init__(self, calls):
        self.calls = calls

    def command_long_send(self, *args):
        self.calls.append(args)


try:
    import cv2
    import numpy as np
except ImportError:  # CI runs without optional vision deps
    cv2 = None


@unittest.skipUnless(cv2 is not None and hasattr(cv2, "aruco"), "needs opencv + aruco")
class SyntheticTagPoseTests(unittest.TestCase):
    def test_rendered_tag_pose_matches_ground_truth_in_body_frd(self):
        import math
        from inputs import _make_outdoor_aruco_detector

        w, h = 1920, 1080
        f = (w / 2) / math.tan(math.radians(81 / 2))
        k = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        marker = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(dic, 0, 240), 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
        s, half = marker.shape[0], 0.5 / 2 / (240 / 320)
        corners3d = np.array([[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0]], float)
        est = MarkerPoseEstimator(tag_edge_m=0.5, qr_edge_m=0.6, hfov_deg=81.0)
        detector = _make_outdoor_aruco_detector(cv2, dic)
        for pitch in (-45.0, -90.0):
            t = (1.5, -0.8, 9.0)  # camera optical frame: right, down, forward
            cam = (cv2.Rodrigues(np.array([0.2, -0.15, 0.6]))[0] @ corners3d.T).T + np.array(t)
            px = (k @ cam.T).T
            px = (px[:, :2] / px[:, 2:3]).astype(np.float32)
            m = cv2.getPerspectiveTransform(np.array([[0, 0], [s, 0], [s, s], [0, s]], np.float32), px)
            img = np.full((h, w), 120, np.uint8)
            warped = cv2.warpPerspective(marker, m, (w, h), borderValue=120)
            mask = cv2.warpPerspective(np.full((s, s), 255, np.uint8), m, (w, h))
            img[mask > 0] = warped[mask > 0]
            res = est.detect_and_estimate(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), detector, cv2.QRCodeDetector(), 0, "x", gimbal_pitch_deg=pitch)
            want = MarkerPoseEstimator.cam_to_body_frd(*t, pitch)
            self.assertIsNotNone(res["tag_body_frd"])
            self.assertLess(math.dist(res["tag_body_frd"], want), 0.03 * math.dist((0, 0, 0), want))


if __name__ == "__main__":
    unittest.main()
