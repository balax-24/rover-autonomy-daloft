"""MAVLink 2 telemetry/control bridge and SIYI A8 Mini / OpenCV / YOLO vision ingestion."""
import hashlib
import logging
import math
import os
os.environ.setdefault("MAVLINK20", "1")
from collections import deque
from threading import Lock, Thread
from time import monotonic

from navigation import send_mavlink_odometry
from pose_estimator import MarkerPoseEstimator
from siyi_gimbal import SiyiGimbalClient, make_gimbal_client


def pitch_at(history, t, default):
    """Gimbal pitch interpolated at time t from (time, pitch) readings; video lags the gimbal angle readout."""
    if not history:
        return default
    if t <= history[0][0]:
        return history[0][1]
    for (t0, p0), (t1, p1) in zip(history, list(history)[1:]):
        if t0 <= t <= t1:
            return p0 + (p1 - p0) * ((t - t0) / (t1 - t0) if t1 > t0 else 0.0)
    return history[-1][1]

LOG = logging.getLogger(__name__)
AUTOPILOTS = {3: "ardupilot", 12: "px4"}

MAV_COMP_ID_ONBOARD_COMPUTER = 191
MAV_TYPE_ONBOARD_CONTROLLER = 18
MAV_AUTOPILOT_INVALID = 8
MAV_STATE_ACTIVE = 4
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_FRAME_BODY_NED = 8
VELOCITY_YAW_RATE_MASK = 0x05C7

# PX4 (main_mode, sub_mode)
PX4_MODES = {
    "ALTCTL": (2, 0),
    "POSCTL": (3, 0),
    "OFFBOARD": (6, 0),
    "AUTO.TAKEOFF": (4, 2),
    "AUTO.LAND": (4, 6),
    "AUTO.PRECLAND": (4, 9),
}
# ArduPilot Copter custom_mode
ARDUPILOT_MODES = {
    "ALT_HOLD": 2,
    "GUIDED": 4,
    "LOITER": 5,
    "LAND": 9,
}

MAV_RESULT_NAMES = {
    0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED",
    3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS", 6: "CANCELLED",
}

CRITICAL_SENSOR_MASK = 0x01 | 0x02 | 0x04 | 0x10
RC_RECEIVER_SENSOR_BIT = 1 << 16


def decode_heartbeat(message, system_id, mode_decoder):
    if message.get_type() != "HEARTBEAT":
        return None
    if message.get_srcSystem() != system_id or message.get_srcComponent() != 1:
        return None
    stack = AUTOPILOTS.get(message.autopilot)
    if stack is None:
        return None
    return stack, bool(message.base_mode & 128), mode_decoder(message)


def _send_companion_heartbeat(mav):
    mav.heartbeat_send(
        MAV_TYPE_ONBOARD_CONTROLLER,
        MAV_AUTOPILOT_INVALID,
        0, 0,
        MAV_STATE_ACTIVE,
    )


def _request_telemetry_streams(mav, target_system, stack):
    intervals = (
        (1, 500_000),    # SYS_STATUS @ 2 Hz
        (24, 500_000),   # GPS_RAW_INT @ 2 Hz
        (30, 100_000),   # ATTITUDE @ 10 Hz
        (32, 50_000),    # LOCAL_POSITION_NED @ 20 Hz
        (33, 500_000),   # GLOBAL_POSITION_INT @ 2 Hz (ground AMSL for PX4 takeoff)
        (65, 200_000),   # RC_CHANNELS @ 5 Hz
        (100, 200_000),  # OPTICAL_FLOW @ 5 Hz
        (132, 100_000),  # DISTANCE_SENSOR @ 10 Hz
        (193, 500_000),  # EKF_STATUS_REPORT (ArduPilot) @ 2 Hz
        (230, 500_000),  # ESTIMATOR_STATUS (PX4) @ 2 Hz
        (245, 500_000),  # EXTENDED_SYS_STATE @ 2 Hz
        (330, 200_000),  # OBSTACLE_DISTANCE @ 5 Hz
    )
    for msg_id, interval_us in intervals:
        mav.command_long_send(
            target_system, 1, 511, 0,
            float(msg_id), float(interval_us), 0.0, 0.0, 0.0, 0.0, 0.0,
        )
    if stack == "ardupilot":
        mav.request_data_stream_send(target_system, 1, 0, 4, 1)


def _send_mode_request(mav, stack, target_system, target_mode):
    if stack == "px4":
        pair = PX4_MODES.get(target_mode)
        if pair is None:
            return False
        main_mode, sub_mode = pair
        mav.command_long_send(
            target_system, 1, 176, 0,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, float(main_mode), float(sub_mode),
            0.0, 0.0, 0.0, 0.0,
        )
        return True
    if stack == "ardupilot":
        custom_mode = ARDUPILOT_MODES.get(target_mode)
        if custom_mode is None:
            return False
        mav.command_long_send(
            target_system, 1, 176, 0,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, float(custom_mode), 0.0,
            0.0, 0.0, 0.0, 0.0,
        )
        return True
    return False


def _send_fc_command(mav, stack, target_system, kind, value, ground_amsl_m=None):
    if kind == "arm" and value is True:
        mav.command_long_send(
            target_system, 1, 400, 0,  # MAV_CMD_COMPONENT_ARM_DISARM
            1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )
        return True
    if kind == "takeoff":
        alt_m = float(value)
        if stack == "ardupilot":
            _send_mode_request(mav, stack, target_system, "GUIDED")
            mav.command_long_send(
                target_system, 1, 22, 0,  # MAV_CMD_NAV_TAKEOFF
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, alt_m,
            )
        else:
            # PX4 reads param7 as AMSL; without a known ground AMSL fall back to MIS_TAKEOFF_ALT (NaN)
            amsl = ground_amsl_m + alt_m if ground_amsl_m is not None else float("nan")
            if ground_amsl_m is None:
                LOG.warning("Ground AMSL unknown; PX4 takeoff will use MIS_TAKEOFF_ALT, not %.1f m", alt_m)
            mav.command_long_send(
                target_system, 1, 22, 0,  # MAV_CMD_NAV_TAKEOFF
                0.0, 0.0, 0.0, float("nan"), float("nan"), float("nan"), amsl,
            )
            _send_mode_request(mav, stack, target_system, "AUTO.TAKEOFF")
        return True
    return False


def _send_velocity_setpoint(mav, target_system, vx, vy, vz, yaw_rate):
    mav.set_position_target_local_ned_send(
        0, target_system, 1, MAV_FRAME_BODY_NED, VELOCITY_YAW_RATE_MASK,
        0.0, 0.0, 0.0, float(vx), float(vy), float(vz), 0.0, 0.0, 0.0, 0.0, float(yaw_rate),
    )


def _send_landing_target(mav, lt: dict, stack: str = "px4"):
    """Send MAVLink LANDING_TARGET (#149): LOCAL_NED (1) or IRLOCK angle for PX4, BODY_FRD (12) for ArduPilot."""
    if stack == "px4":
        if "ned_x" in lt and "ned_y" in lt and "ned_z" in lt:
            mav.landing_target_send(
                0,                      # time_usec
                0,                      # target_num
                1,                      # MAV_FRAME_LOCAL_NED (required by PX4 landing_target_pose)
                float(lt["angle_x"]),
                float(lt["angle_y"]),
                float(lt["distance"]),
                0.0, 0.0,
                float(lt["ned_x"]),
                float(lt["ned_y"]),
                float(lt["ned_z"]),
                [1.0, 0.0, 0.0, 0.0],
                2,                      # LANDING_TARGET_TYPE_VISION_FIDUCIAL
                1,                      # position_valid
            )
            return
        # Angle-only fallback (IRLOCK) avoids PX4 unsupported-frame error when local NED pose is absent
        mav.landing_target_send(
            0, 0, 12,
            float(lt["angle_x"]),
            float(lt["angle_y"]),
            float(lt["distance"]),
            0.0, 0.0, 0.0, 0.0, 0.0,
            [1.0, 0.0, 0.0, 0.0],
            2,
            0,
        )
        return
    mav.landing_target_send(
        0,                      # time_usec
        0,                      # target_num
        12,                     # MAV_FRAME_BODY_FRD (ArduPilot PLND)
        float(lt["angle_x"]),
        float(lt["angle_y"]),
        float(lt["distance"]),
        0.0, 0.0,               # size_x, size_y
        float(lt["x"]),
        float(lt["y"]),
        float(lt["z"]),
        [1.0, 0.0, 0.0, 0.0],
        2,                      # LANDING_TARGET_TYPE_VISION_FIDUCIAL
        1,                      # position_valid
    )


def _handle_fc_message(mission, msg, settings, mode_decoder, link_mav=None, allow_tx=False, streams_requested=False) -> bool:
    """Decode inbound FC MAVLink telemetry cleanly in both passive observe and active flight modes."""
    mtype = msg.get_type()
    src_sys = msg.get_srcSystem()
    if mtype == "HEARTBEAT":
        observation = decode_heartbeat(msg, settings["system_id"], mode_decoder)
        if observation is not None:
            mission.telemetry(*observation, system_status=int(getattr(msg, "system_status", 4)))
            if allow_tx and not streams_requested and link_mav is not None:
                _request_telemetry_streams(link_mav, settings["system_id"], observation[0])
                return True
        return streams_requested
    if src_sys != settings["system_id"]:
        return streams_requested

    if mtype == "SYS_STATUS":
        enabled = int(getattr(msg, "onboard_control_sensors_enabled", 0))
        health = int(getattr(msg, "onboard_control_sensors_health", 0))
        req_mask = enabled & CRITICAL_SENSOR_MASK
        sensors_ok = (health & req_mask) == req_mask if req_mask else True
        rc_ok = bool((enabled & RC_RECEIVER_SENSOR_BIT) and (health & RC_RECEIVER_SENSOR_BIT))
        mission.update_sys_status(
            battery_mv=getattr(msg, "voltage_battery", None),
            battery_pct=getattr(msg, "battery_remaining", None),
            sensors_healthy=sensors_ok,
            rc_healthy=rc_ok,
        )
    elif mtype == "GPS_RAW_INT":
        mission.update_gps(
            fix_type=getattr(msg, "fix_type", 0),
            satellites=getattr(msg, "satellites_visible", 0),
            eph=getattr(msg, "eph", None),
        )
    elif mtype == "LOCAL_POSITION_NED":
        t_boot_ms = getattr(msg, "time_boot_ms", None)
        mission.update_position(
            alt_m=-float(msg.z),
            vx=float(msg.vx),
            vy=float(msg.vy),
            vz=float(msg.vz),
            x_n=float(msg.x),
            y_e=float(msg.y),
            fc_time_s=(float(t_boot_ms) * 1e-3 if t_boot_ms is not None else None),
        )
    elif mtype == "GLOBAL_POSITION_INT":
        mission.update_ground_amsl((int(msg.alt) - int(msg.relative_alt)) / 1000.0)
    elif mtype == "DISTANCE_SENSOR":
        curr_cm = int(getattr(msg, "current_distance", 0))
        min_cm = int(getattr(msg, "min_distance", 0))
        max_cm = int(getattr(msg, "max_distance", 10000))
        if min_cm <= curr_cm <= max_cm and curr_cm > 0:
            mission.update_rangefinder(curr_cm / 100.0)
    elif mtype == "OBSTACLE_DISTANCE":
        min_cm = int(getattr(msg, "min_distance", 20))
        max_cm = int(getattr(msg, "max_distance", 12000))
        dists = getattr(msg, "distances", ()) or ()
        valid = [int(d) for d in dists if min_cm <= int(d) <= max_cm and int(d) < 65535]
        if valid:
            mission.update_obstacle_distance(min(valid) / 100.0)
    elif mtype == "ATTITUDE":
        mission.update_attitude(
            roll_deg=math.degrees(float(msg.roll)),
            pitch_deg=math.degrees(float(msg.pitch)),
            yaw_deg=math.degrees(float(msg.yaw)),
        )
    elif mtype == "RC_CHANNELS":
        mission.update_rc(
            rssi=getattr(msg, "rssi", 255),
            chancount=getattr(msg, "chancount", 0),
        )
    elif mtype == "EXTENDED_SYS_STATE":
        mission.update_landed_state(int(getattr(msg, "landed_state", 0)))
    elif mtype == "EKF_STATUS_REPORT":
        flags = int(getattr(msg, "flags", 0))
        pos_var = max(
            float(getattr(msg, "pos_horiz_variance", 0.0)),
            float(getattr(msg, "velocity_variance", 0.0)),
        )
        horiz_ok = bool(flags & 0x02) and bool(flags & (0x08 | 0x10))
        mission.update_ekf_status(horiz_ok, pos_var)
    elif mtype == "ESTIMATOR_STATUS":
        flags = int(getattr(msg, "flags", 0))
        acc = float(getattr(msg, "pos_horiz_accuracy", 0.0))
        horiz_ok = bool(flags & 0x02) and bool(flags & (0x08 | 0x10))
        mission.update_ekf_status(horiz_ok, acc)
    elif mtype == "OPTICAL_FLOW":
        mission.update_optical_flow(int(getattr(msg, "quality", 0)))
    elif mtype == "STATUSTEXT":
        raw_txt = getattr(msg, "text", "")
        if isinstance(raw_txt, bytes):
            raw_txt = raw_txt.decode("utf-8", errors="replace")
        mission.record_statustext(int(getattr(msg, "severity", 6)), raw_txt)
    elif mtype == "COMMAND_ACK":
        res_code = int(getattr(msg, "result", 4))
        mission.record_command_ack(
            int(getattr(msg, "command", 0)),
            MAV_RESULT_NAMES.get(res_code, f"CODE_{res_code}"),
        )
    return streams_requested


def telemetry_loop(mission, settings, stop, ext_nav_bridge=None):
    os.environ.setdefault("MAVLINK20", "1")
    from pymavlink import mavutil

    comp_id = int(settings.get("companion_component_id", MAV_COMP_ID_ONBOARD_COMPUTER))
    while not stop.is_set():
        link = None
        try:
            link = mavutil.mavlink_connection(
                settings["telemetry"],
                baud=settings["baud"],
                autoreconnect=False,
                source_system=settings["system_id"],
                source_component=comp_id,
            )
            flight_mode_active = getattr(mission, "control_mode", "observe") == "flight"
            next_hb = 0.0
            next_sp = 0.0
            next_odom = 0.0
            streams_requested = False
            global_origin_sent = False

            while not stop.is_set():
                if not flight_mode_active:
                    # Strictly read-only in observe mode: zero bytes transmitted to FC
                    msg = link.recv_match(blocking=True, timeout=0.5)
                    while msg is not None and not stop.is_set():
                        _handle_fc_message(mission, msg, settings, mavutil.mode_string_v10)
                        msg = link.recv_match(blocking=False)
                    continue

                now = monotonic()
                if now >= next_hb:
                    _send_companion_heartbeat(link.mav)
                    mission.mark_companion_heartbeat()
                    next_hb = now + 1.0

                if ext_nav_bridge is not None and now >= next_odom:
                    res = ext_nav_bridge.fresh_sample()
                    if res is not None:
                        sample, _ = res
                        send_mavlink_odometry(link.mav, sample)
                    next_odom = now + 0.05  # 20 Hz ODOMETRY (#331)

                if (
                    not global_origin_sent and streams_requested
                    and getattr(mission, "nav_mode", "gnss") != "gnss"
                ):
                    # GPS-denied EKFs need a global origin (configure vio_origin_* for the test site)
                    origin_lat = int(round(float(settings.get("vio_origin_lat", 47.3979711)) * 1e7))
                    origin_lon = int(round(float(settings.get("vio_origin_lon", 8.5461637)) * 1e7))
                    origin_alt_mm = int(round(float(settings.get("vio_origin_alt_m", 0.0)) * 1000.0))
                    link.mav.set_gps_global_origin_send(settings["system_id"], origin_lat, origin_lon, origin_alt_mm)
                    global_origin_sent = True

                fc_cmd = mission.consume_pending_fc_command()
                if fc_cmd is not None:
                    _send_fc_command(
                        link.mav, mission.stack, settings["system_id"], *fc_cmd,
                        ground_amsl_m=mission.ground_amsl_m,
                    )

                req = mission.consume_pending_mode_request()
                if req is not None:
                    _, target_mode = req
                    _send_mode_request(link.mav, mission.stack, settings["system_id"], target_mode)

                if now >= next_sp:
                    sp = mission.fresh_setpoint()
                    if sp is not None:
                        _send_velocity_setpoint(link.mav, settings["system_id"], *sp)
                    lt = mission.fresh_landing_target()
                    if lt is not None:
                        _send_landing_target(link.mav, lt, mission.stack)
                        mission.mark_landing_target_sent()
                    next_sp = now + 0.05  # 20 Hz offboard stream rate

                msg = link.recv_match(blocking=True, timeout=0.05)
                while msg is not None and not stop.is_set():
                    streams_requested = _handle_fc_message(
                        mission, msg, settings, mavutil.mode_string_v10,
                        link_mav=link.mav, allow_tx=True, streams_requested=streams_requested,
                    )
                    msg = link.recv_match(blocking=False)

        except (OSError, ValueError, TypeError) as err:
            LOG.warning("Telemetry unavailable (%s); retrying", type(err).__name__)
        finally:
            if link is not None:
                link.close()
        stop.wait(2.0)


def detect_markers(image, detector, qr_decoder, tag_id, qr_payload):
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None or tag_id not in ids.flatten().tolist():
        return False, False
    payload, _, _ = qr_decoder.detectAndDecode(image)
    return True, payload == qr_payload


class LatestFrameGrabber:
    """Continuously drains OpenCV VideoCapture so inference reads newest capture-timestamped frame."""

    def __init__(self, capture, stop_event, max_misses: int = 10):
        from threading import Event
        self.capture = capture
        self.stop_event = stop_event
        self.local_stop = Event()
        self.max_misses = int(max_misses)
        self.lock = Lock()
        self.frame = None
        self.frame_ts = None
        self.seq = 0
        self.ok = True
        self._thread = Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self.local_stop.set()
        self._thread.join(timeout=1.5)

    def _run(self):
        misses = 0
        while not self.stop_event.is_set() and not self.local_stop.is_set() and self.capture.isOpened():
            ok, frame = self.capture.read()
            if not ok or frame is None:
                misses += 1
                if misses >= self.max_misses:
                    with self.lock:
                        self.ok = False
                    break
                self.stop_event.wait(0.005)
                continue
            misses = 0
            cap_ts = monotonic()
            with self.lock:
                self.frame = frame
                self.frame_ts = cap_ts
                self.seq += 1

    def read_latest(self, last_seq: int):
        with self.lock:
            return self.ok, self.frame, (self.seq if self.seq != last_seq else last_seq), self.frame_ts


class PiCamera2Capture:
    """OpenCV VideoCapture-compatible wrapper for Raspberry Pi CSI-2 cameras (e.g. Waveshare IMX219-83)."""

    def __init__(self, camera_num: int = 0, width: int = 640, height: int = 480, fps: int = 15):
        self.camera_num = int(camera_num)
        self.width = int(width)
        self.height = int(height)
        self.fps = max(1, int(fps))
        self._opened = False
        self._picam = None
        self._fallback_cap = None
        self._open()

    def _open(self):
        # 1. Primary path on Raspberry Pi OS (Bullseye/Bookworm): Picamera2 (libcamera)
        try:
            from picamera2 import Picamera2

            picam = Picamera2(camera_num=self.camera_num)
            frame_us = int(round(1_000_000 / self.fps))
            cfg = picam.create_video_configuration(
                main={"size": (self.width, self.height), "format": "RGB888"},
                controls={"FrameDurationLimits": (frame_us, frame_us)},
                buffer_count=2,
            )
            picam.configure(cfg)
            picam.start()
            self._picam = picam
            self._opened = True
            return
        except Exception as err:
            LOG.warning("Picamera2 unavailable for CSI camera %d (%s); trying GStreamer libcamerasrc", self.camera_num, err)

        # 2. Fallback: OpenCV GStreamer libcamerasrc pipeline
        try:
            import cv2

            pipe = (
                f"libcamerasrc camera-name={self.camera_num} ! "
                f"video/x-raw,width={self.width},height={self.height},framerate={self.fps}/1,format=RGB ! "
                "videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1 sync=false"
            )
            cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
            if not cap.isOpened():
                # Retry without camera-name filter for single-CSI boards (Pi 3)
                pipe = (
                    f"libcamerasrc ! video/x-raw,width={self.width},height={self.height},framerate={self.fps}/1,format=RGB ! "
                    "videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1 sync=false"
                )
                cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
            if cap.isOpened():
                self._fallback_cap = cap
                self._opened = True
                return
            cap.release()
        except Exception:
            pass

    def isOpened(self) -> bool:
        return self._opened

    def read(self):
        if not self._opened:
            return False, None
        if self._picam is not None:
            try:
                frame = self._picam.capture_array("main")
                return (frame is not None), frame
            except Exception:
                return False, None
        if self._fallback_cap is not None:
            return self._fallback_cap.read()
        return False, None

    def release(self):
        self._opened = False
        if self._picam is not None:
            try:
                self._picam.stop()
                self._picam.close()
            except Exception:
                pass
            self._picam = None
        if self._fallback_cap is not None:
            try:
                self._fallback_cap.release()
            except Exception:
                pass
            self._fallback_cap = None


def parse_csi_source(source_val: str):
    """Return CSI camera index if source_val is 'csi:<n>' or 'picamera2:<n>', else None."""
    low = str(source_val).strip().lower()
    for prefix in ("csi:", "picamera2:"):
        if low.startswith(prefix):
            idx_str = low[len(prefix):].strip()
            if idx_str.isdigit():
                return int(idx_str)
    return None


def rotate_frame_if_needed(frame, rotate_deg: int, cv2_mod):
    """Rotate frame by 0/90/180/270 deg clockwise when camera PCB is mounted rotated."""
    deg = int(rotate_deg) % 360
    if deg == 90:
        return cv2_mod.rotate(frame, cv2_mod.ROTATE_90_CLOCKWISE)
    if deg == 180:
        return cv2_mod.rotate(frame, cv2_mod.ROTATE_180)
    if deg == 270:
        return cv2_mod.rotate(frame, cv2_mod.ROTATE_90_COUNTERCLOCKWISE)
    return frame


def open_camera_capture(source_val: str, settings: dict, cv2_mod):
    """Open RTSP (SIYI A8 Mini), CSI-2 (Waveshare IMX219-83 via Picamera2), or USB V4L2 camera."""
    csi_idx = parse_csi_source(source_val)
    if csi_idx is not None:
        return PiCamera2Capture(
            camera_num=csi_idx,
            width=int(settings.get("camera_width", 640)),
            height=int(settings.get("camera_height", 480)),
            fps=int(settings.get("camera_fps", 15)),
        )
    if source_val.isdigit() or source_val.startswith("/dev/video"):
        cap = cv2_mod.VideoCapture(int(source_val) if source_val.isdigit() else source_val)
        if settings.get("camera_width"):
            cap.set(cv2_mod.CAP_PROP_FRAME_WIDTH, int(settings["camera_width"]))
        if settings.get("camera_height"):
            cap.set(cv2_mod.CAP_PROP_FRAME_HEIGHT, int(settings["camera_height"]))
        if settings.get("camera_fps"):
            cap.set(cv2_mod.CAP_PROP_FPS, int(settings["camera_fps"]))
        cap.set(cv2_mod.CAP_PROP_BUFFERSIZE, 1)
        return cap
    params = [cv2_mod.CAP_PROP_OPEN_TIMEOUT_MSEC, 2000, cv2_mod.CAP_PROP_READ_TIMEOUT_MSEC, 1000]
    if source_val.lower().startswith("rtsp://"):
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0")
    cap = cv2_mod.VideoCapture(source_val, cv2_mod.CAP_FFMPEG, params)
    cap.set(cv2_mod.CAP_PROP_BUFFERSIZE, 1)
    return cap


def _make_outdoor_aruco_detector(cv2_mod, dictionary):
    det_params = cv2_mod.aruco.DetectorParameters()
    det_params.cornerRefinementMethod = cv2_mod.aruco.CORNER_REFINE_SUBPIX
    det_params.adaptiveThreshWinSizeMin = 3
    det_params.adaptiveThreshWinSizeMax = 35
    det_params.adaptiveThreshWinSizeStep = 8
    return cv2_mod.aruco.ArucoDetector(dictionary, det_params)


def camera_loop(mission, settings, stop):
    import cv2

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, settings["tag_family"]))
    tag_detector = _make_outdoor_aruco_detector(cv2, dictionary)
    qr_decoder = cv2.QRCodeDetector()
    source_val = (os.environ.get("DALOFT_RTSP_URL") or os.environ.get("DALOFT_CAMERA_SOURCE") or settings.get("camera") or "").strip()
    cam_timeout = float(settings.get("camera_timeout_s", 1.5))
    rotate_deg = int(settings.get("camera_rotate_deg", 0))
    # RTSP encode + network + decode delay; the Pi only sees the frame after all of it
    cam_latency_s = max(0.0, float(settings.get("camera_latency_s", 0.2)))
    detect_width = int(settings.get("detect_width", 0))

    gimbal = make_gimbal_client(settings)
    inner_id = settings.get("inner_tag_id")
    inner_mm = settings.get("inner_tag_edge_mm")
    pose_est = MarkerPoseEstimator(
        tag_edge_m=float(settings.get("tag_edge_mm", 200)) / 1000.0,
        qr_edge_m=float(settings.get("qr_edge_mm", 400)) / 1000.0,
        inner_tag_id=int(inner_id) if inner_id is not None else None,
        inner_tag_edge_m=float(inner_mm) / 1000.0 if inner_mm is not None else None,
        hfov_deg=float(settings.get("hfov_deg", 81.0)),
        calibration=settings.get("camera_calibration"),
        yolo_model_path=settings.get("yolo_model_path") or None,
        tag_nthreads=int(settings.get("tag_nthreads", 4)),
        tag_quad_decimate=float(settings.get("tag_quad_decimate", 1.0)),
    )

    while not stop.is_set():
        capture = None
        grabber = None
        try:
            if not source_val:
                mission.set_camera_error("No camera source configured (set config 'camera' or DALOFT_RTSP_URL)")
                stop.wait(2.0)
                continue
            capture = open_camera_capture(source_val, settings, cv2)

            if not capture.isOpened():
                mission.set_camera_error(f"Camera stream offline: {source_val}")
                stop.wait(1.5)
                continue

            grabber = LatestFrameGrabber(capture, stop)
            last_seq = 0
            next_preview = 0.0
            next_gimbal = 0.0
            last_digest = None
            last_change_ts = monotonic()
            last_frame_ts = monotonic()
            fps_ema = 0.0
            gimbal_pitch = float(settings.get("default_gimbal_pitch_deg", -45.0))
            gimbal_ok = False  # pose needs a measured gimbal pitch; never trust the assumed default
            pitch_hist = deque(maxlen=40)
            last_rx_seen = None

            while not stop.is_set() and capture.isOpened():
                ok, frame, seq, capture_ts = grabber.read_latest(last_seq)
                if not ok:
                    mission.set_camera_error(f"Camera read failed: {source_val}")
                    break
                if frame is None or seq == last_seq:
                    stop.wait(0.01)
                    continue
                last_seq = seq
                if rotate_deg:
                    frame = rotate_frame_if_needed(frame, rotate_deg, cv2)
                if detect_width and frame.shape[1] > detect_width:
                    scale = detect_width / float(frame.shape[1])
                    frame = cv2.resize(frame, (detect_width, max(1, round(frame.shape[0] * scale))), interpolation=cv2.INTER_AREA)

                now = monotonic()
                dt = max(1e-3, now - last_frame_ts)
                last_frame_ts = now
                inst_fps = min(120.0, 1.0 / dt)
                fps_ema = inst_fps if fps_ema == 0.0 else (0.8 * fps_ema + 0.2 * inst_fps)

                if now >= next_gimbal:
                    req_pitch, req_zoom = mission.consume_gimbal_request()
                    if req_pitch is not None:
                        gimbal.request_pitch(req_pitch)
                    if req_zoom is not None:
                        gimbal.request_zoom(req_zoom)
                    g_ok, g_pitch, _, _ = gimbal.poll_and_command(timeout_s=0.02)
                    gimbal_pitch = g_pitch
                    gimbal_ok = bool(g_ok)
                    rx_ts = getattr(gimbal, "last_rx_ts", None)  # None for fixed mounts: pitch never changes
                    if g_ok and (rx_ts is None or rx_ts != last_rx_seen):  # only real replies, not stale pitch after a miss
                        pitch_hist.append((now, g_pitch))
                        last_rx_seen = rx_ts
                    mission.update_gimbal(g_ok, g_pitch, zoom_level=gimbal.zoom_level)
                    next_gimbal = now + 0.1

                digest = hashlib.blake2b(frame[::16, ::16].tobytes(), digest_size=8).digest()
                if digest != last_digest:
                    last_digest = digest
                    last_change_ts = now
                is_frozen = (now - last_change_ts) > cam_timeout

                allow_qr = mission.phase in ("following", "align", "descend", "landing_native")
                est = pose_est.detect_and_estimate(
                    frame, tag_detector, qr_decoder,
                    settings["tag_id"], settings["qr_payload"],
                    gimbal_pitch_deg=pitch_at(pitch_hist, capture_ts - cam_latency_s, gimbal_pitch),
                    zoom_level=gimbal.zoom_level,
                    allow_standalone_qr=allow_qr,
                )
                if not gimbal_ok:
                    est["tag_body_frd"] = est["qr_body_frd"] = None
                    est["pose_calibrated"] = False
                mission.vision(
                    est["tag_ok"],
                    est["qr_ok"],
                    target_offset=est["offset_norm"],
                    frozen=is_frozen,
                    fps=fps_ema,
                    tag_body_frd=est["tag_body_frd"],
                    qr_body_frd=est["qr_body_frd"],
                    pose_calibrated=est["pose_calibrated"],
                    yolo_used=est["yolo_used"],
                    detector_backend=est["detector_backend"],
                    active_tag_id=est["active_tag_id"],
                    decision_margin=est["decision_margin"],
                    capture_ts=capture_ts - cam_latency_s,
                )

                if not is_frozen and now >= next_preview:
                    height, width = frame.shape[:2]
                    scale = min(1.0, 640 / width)
                    small = cv2.resize(frame, (round(width * scale), max(1, round(height * scale))))
                    success, encoded = cv2.imencode(".jpg", small)
                    if success:
                        mission.store_preview(encoded.tobytes())
                    next_preview = now + 0.5
        except cv2.error as err:
            mission.set_camera_error(f"OpenCV camera error: {type(err).__name__}")
            LOG.warning("Camera processing unavailable; retrying")
        finally:
            if grabber is not None:
                grabber.stop()
            if capture is not None:
                capture.release()
        stop.wait(1.0)


def demo_loop(mission, stop):
    ticks = 0
    while not stop.is_set():
        mission.telemetry(mission.stack, False, "DEMO")
        phase = mission.snapshot()["phase"]
        ticks = ticks + 1 if phase in {"searching", "following", "landing_review"} else 0
        offset = (round(0.25 - 0.02 * ticks, 3), round(0.18 - 0.01 * ticks, 3)) if (3 <= ticks < 26) else None
        mission.vision(tag=3 <= ticks < 26, qr=10 <= ticks < 26, target_offset=offset, fps=30.0)
        stop.wait(0.5)
