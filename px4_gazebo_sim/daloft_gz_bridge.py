#!/usr/bin/env python3
"""Hardware-fidelity Gazebo Harmonic <-> Daloft Companion & PX4 SITL bridge.

Bridges:
  1. Gazebo camera (/daloft/camera) -> virtual SIYI zoom crop -> ffmpeg -> RTSP (rtsp://127.0.0.1:8554/daloft)
  2. SIYI A8 Mini UDP protocol (0x08/0x0D/0x0E/0x0F on :37260) <-> Gazebo gimbal joint (/daloft/gimbal/pitch_cmd)
  3. Gazebo downward rangefinder (/daloft/rangefinder) -> MAVLink DISTANCE_SENSOR (#132) to PX4 (:18570)
  4. Moving rover velocity controller (/model/daloft_rover/cmd_vel) supporting stationary/linear/circle/oval
  5. Optional GPS-denied external VIO UDP publisher (:14600) + ground-truth telemetry snapshot (/tmp/daloft_sim_truth.json)
"""
import argparse
import json
import logging
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
from threading import Event, Lock, Thread
import time

import cv2
from gz.msgs10 import double_pb2, entity_pb2, entity_wrench_pb2, image_pb2, laserscan_pb2, pose_v_pb2, twist_pb2
from gz.transport13 import Node
import numpy as np
from pymavlink import mavutil

COMPANION_DIR = Path(__file__).resolve().parent.parent / "companion"
if str(COMPANION_DIR) not in sys.path:
    sys.path.insert(0, str(COMPANION_DIR))

from siyi_gimbal import build_siyi_packet, crc16_xmodem  # noqa: E402

LOG = logging.getLogger("daloft_gz_bridge")
TRUTH_PATH = Path("/tmp/daloft_sim_truth.json")


class BridgeState:
    """Thread-safe shared state across Gazebo callbacks, SIYI server, and FFmpeg feeder."""

    def __init__(self, initial_pitch_deg: float = -45.0):
        self.lock = Lock()
        self.latest_bgr = None
        self.cam_w = 1280
        self.cam_h = 720
        self.cam_seq = 0
        self.cam_fps = 0.0
        self._last_cam_ts = None

        self.gimbal_pitch_deg = float(initial_pitch_deg)
        self.gimbal_pitch_target_deg = float(initial_pitch_deg)
        self.gimbal_yaw_deg = 0.0
        self.gimbal_zoom = 1.0

        self.rangefinder_m = None
        self.rangefinder_ts = None

        self.drone_pose_enu = None  # (x, y, z)
        self.drone_vel_enu = (0.0, 0.0, 0.0)
        self.drone_quat_enu = (1.0, 0.0, 0.0, 0.0)  # (w, x, y, z) FLU -> ENU
        self.drone_roll_rad = 0.0
        self.drone_pitch_rad = 0.0
        self.drone_yaw_enu_rad = 0.0
        self._last_drone_pose_ts = None

        self.wind_mps = 0.0
        self.wind_force_n = (0.0, 0.0, 0.0)

        self.rover_pose_enu = None  # (x, y, z)
        self.rover_yaw_enu_rad = 0.0

    def update_frame(self, bgr: np.ndarray) -> None:
        now = time.monotonic()
        with self.lock:
            self.latest_bgr = bgr
            self.cam_h, self.cam_w = bgr.shape[:2]
            self.cam_seq += 1
            if self._last_cam_ts is not None:
                dt = max(1e-3, now - self._last_cam_ts)
                inst = min(60.0, 1.0 / dt)
                self.cam_fps = inst if self.cam_fps == 0.0 else (0.8 * self.cam_fps + 0.2 * inst)
            self._last_cam_ts = now

    def get_zoomed_frame(self) -> np.ndarray | None:
        with self.lock:
            if self.latest_bgr is None:
                return None
            frame = self.latest_bgr
            zoom = self.gimbal_zoom
        if zoom <= 1.02:
            return frame
        h, w = frame.shape[:2]
        cw = max(16, int(round(w / zoom)))
        ch = max(16, int(round(h / zoom)))
        x0 = (w - cw) // 2
        y0 = (h - ch) // 2
        crop = frame[y0 : y0 + ch, x0 : x0 + cw]
        return cv2.resize(crop, (w, h), interpolation=cv2.INTER_LINEAR)


def _quat_to_rpy(q) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _quat_to_yaw(q) -> float:
    return _quat_to_rpy(q)[2]


def _qmul(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def flu_enu_to_frd_ned_quat(q_flu_enu: tuple[float, float, float, float]) -> list[float]:
    """Convert Gazebo FLU->ENU quaternion (w,x,y,z) to PX4 FRD->NED quaternion (w,x,y,z)."""
    s = math.sqrt(0.5)
    q_enu_to_ned = (0.0, s, s, 0.0)
    q_flu_to_frd_inv = (0.0, -1.0, 0.0, 0.0)
    qw, qx, qy, qz = _qmul(_qmul(q_enu_to_ned, q_flu_enu), q_flu_to_frd_inv)
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz) or 1.0
    return [qw / norm, qx / norm, qy / norm, qz / norm]


def _wait_tcp(host: str, port: int, stop: Event, timeout_s: float = 20.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while not stop.is_set() and time.monotonic() < deadline:
        try:
            with socket.create_connection((host, port), timeout=1.0):
                return True
        except OSError:
            stop.wait(0.25)
    return False


def rtsp_stream_loop(state: BridgeState, rtsp_url: str, stop: Event) -> None:
    """Push 20 Hz H.264 frames from Gazebo camera into MediaMTX RTSP server."""
    # Wait for RTSP broker (mediamtx) and first camera frame
    host_port = rtsp_url.split("://", 1)[1].split("/", 1)[0]
    host, port_s = host_port.split(":")
    if not _wait_tcp(host, int(port_s), stop, timeout_s=30.0):
        LOG.error("RTSP server %s:%s did not become reachable", host, port_s)
        return

    while not stop.is_set():
        frame = state.get_zoomed_frame()
        if frame is None:
            stop.wait(0.1)
            continue
        h, w = frame.shape[:2]
        cmd = [
            "ffmpeg",
            "-loglevel", "warning",
            "-y",
            "-fflags", "nobuffer",
            "-flags", "low_delay",
            "-f", "rawvideo",
            "-pix_fmt", "bgr24",
            "-s", f"{w}x{h}",
            "-r", "12",
            "-i", "-",
            "-c:v", "libx264",
            "-threads", "2",
            "-preset", "ultrafast",
            "-tune", "zerolatency",
            "-x264-params", "sliced-threads=1:rc-lookahead=0:sync-lookahead=0",
            "-profile:v", "baseline",
            "-crf", "22",
            "-pix_fmt", "yuv420p",
            "-g", "6",
            "-bf", "0",
            "-muxdelay", "0",
            "-muxpreload", "0",
            "-flush_packets", "1",
            "-f", "rtsp",
            "-rtsp_transport", "tcp",
            rtsp_url,
        ]
        LOG.info("Starting ffmpeg RTSP stream -> %s (%dx%d @ 12 Hz)", rtsp_url, w, h)
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        try:
            period = 1.0 / 12.0
            next_tick = time.monotonic()
            while not stop.is_set() and proc.poll() is None:
                frame = state.get_zoomed_frame()
                if frame is not None and proc.stdin is not None:
                    try:
                        proc.stdin.write(frame.tobytes())
                        proc.stdin.flush()
                    except (BrokenPipeError, OSError):
                        break
                next_tick += period
                sleep_s = next_tick - time.monotonic()
                if sleep_s > 0:
                    stop.wait(sleep_s)
                else:
                    next_tick = time.monotonic()
        finally:
            if proc.stdin:
                try:
                    proc.stdin.close()
                except OSError:
                    pass
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
        if not stop.is_set():
            LOG.warning("ffmpeg RTSP exited; restarting in 1s")
            stop.wait(1.0)


def gimbal_stabilization_loop(state: BridgeState, gimbal_roll_pub, gimbal_pitch_pub, stop: Event) -> None:
    """Continuously stabilize 2-axis SIYI gimbal in world pitch/roll at 50 Hz."""
    while not stop.is_set():
        with state.lock:
            diff = state.gimbal_pitch_target_deg - state.gimbal_pitch_deg
            if abs(diff) > 2.4:
                state.gimbal_pitch_deg += math.copysign(2.4, diff)
            else:
                state.gimbal_pitch_deg = state.gimbal_pitch_target_deg
            target_pitch_deg = state.gimbal_pitch_deg
            d_roll = state.drone_roll_rad
            d_pitch = state.drone_pitch_rad
        r_msg = double_pb2.Double()
        r_msg.data = max(-0.75, min(0.75, -d_roll))
        p_msg = double_pb2.Double()
        p_msg.data = max(-0.75, min(2.05, -math.radians(target_pitch_deg) - d_pitch))
        gimbal_roll_pub.publish(r_msg)
        gimbal_pitch_pub.publish(p_msg)
        stop.wait(0.02)


def siyi_udp_server(state: BridgeState, gimbal_pub, host: str, port: int, stop: Event) -> None:
    """Serve SIYI A8 Mini UDP protocol (0x08/0x0D/0x0E/0x0F) and command Gazebo gimbal."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((host, port))
    sock.settimeout(0.2)
    LOG.info("SIYI A8 Mini UDP emulator listening on %s:%d", host, port)

    msg = double_pb2.Double()
    msg.data = -math.radians(state.gimbal_pitch_deg)
    gimbal_pub.publish(msg)

    try:
        while not stop.is_set():
            try:
                pkt, addr = sock.recvfrom(512)
            except (TimeoutError, OSError):
                continue
            if len(pkt) < 10 or pkt[:2] != b"\x55\x66":
                continue
            data_len = struct.unpack_from("<H", pkt, 3)[0]
            if len(pkt) < 10 + data_len:
                continue
            expected_crc = struct.unpack_from("<H", pkt, 8 + data_len)[0]
            if crc16_xmodem(pkt[: 8 + data_len]) != expected_crc:
                continue
            seq = struct.unpack_from("<H", pkt, 5)[0]
            cmd_id = pkt[7]
            payload = pkt[8 : 8 + data_len]

            if cmd_id == 0x08:  # Center
                with state.lock:
                    state.gimbal_pitch_target_deg = 0.0
                    state.gimbal_yaw_deg = 0.0
            elif cmd_id == 0x0E and len(payload) >= 4:  # Control angle
                yaw_raw, pitch_raw = struct.unpack_from("<hh", payload, 0)
                pitch_deg = max(-90.0, min(25.0, pitch_raw / 10.0))
                yaw_deg = max(-135.0, min(135.0, yaw_raw / 10.0))
                with state.lock:
                    state.gimbal_pitch_target_deg = pitch_deg
                    state.gimbal_yaw_deg = yaw_deg
            elif cmd_id == 0x0F and len(payload) >= 2:  # Absolute zoom
                z_int, z_frac = struct.unpack_from("<BB", payload, 0)
                zoom = max(1.0, min(6.0, z_int + z_frac / 10.0))
                with state.lock:
                    state.gimbal_zoom = zoom
            elif cmd_id == 0x0D:  # Attitude request
                with state.lock:
                    y_raw = round(state.gimbal_yaw_deg * 10)
                    p_raw = round(state.gimbal_pitch_deg * 10)
                resp = build_siyi_packet(0x0D, struct.pack("<hhh", y_raw, p_raw, 0), seq=seq)
                sock.sendto(resp, addr)
    finally:
        sock.close()


def _configure_px4_sitl_params(link, gps_denied: bool) -> None:
    """Apply clean SITL parameters via MAVLink PARAM_SET without touching PX4 ROMFS."""
    int_t = mavutil.mavlink.MAV_PARAM_TYPE_INT32
    flt_t = mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    params = [
        ("COM_RCL_EXCEPT", 4.0, int_t),     # Allow Offboard without RC transmitter
        ("NAV_RCL_ACT", 0.0, int_t),        # Disable RC-loss failsafe in SITL
        ("NAV_DLL_ACT", 0.0, int_t),        # Disable datalink-loss failsafe
        ("COM_DISARM_LAND", 0.2, flt_t),    # Auto-disarm promptly after touchdown on moving deck
        ("MIS_TAKEOFF_ALT", 7.0, flt_t),    # Slight margin above config.px4_sitl.json takeoff_alt_m (6.5m)
        ("MPC_TKO_SPEED", 2.5, flt_t),      # Brisk climb so 10m takeoff completes well under 25s even on battery RTF
        ("MPC_LAND_SPEED", 1.6, flt_t),     # Crisp final touchdown on moving deck
        ("MPC_LAND_CRWL", 0.5, flt_t),      # Crawl speed above LNDMC_Z_VEL_MAX threshold
        ("LNDMC_TRIG_TIME", 0.3, flt_t),    # Fast land detection on moving deck
        ("LNDMC_XY_VEL_MAX", 2.0, flt_t),   # Allow deck velocity while seated
        ("LNDMC_ROT_MAX", 35.0, flt_t),     # Tolerate deck-contact settle
        ("EKF2_RNG_CTRL", 1.0, int_t),      # Conditional rangefinder fusion
    ]
    if gps_denied:
        params.extend([
            ("EKF2_GPS_CTRL", 0.0, int_t),
            ("EKF2_EV_CTRL", 15.0, int_t),
            ("EKF2_HGT_REF", 3.0, int_t),
            ("COM_ARM_WO_GPS", 1.0, int_t),
            ("EKF2_EV_DELAY", 0.0, flt_t),
        ])
    else:
        params.extend([
            ("EKF2_GPS_CTRL", 7.0, int_t),
            ("EKF2_EV_CTRL", 0.0, int_t),
            ("EKF2_HGT_REF", 1.0, int_t),
            ("COM_ARM_WO_GPS", 0.0, int_t),
        ])
    for name, val, ptype in params:
        wire_val = struct.unpack("<f", struct.pack("<i", int(val)))[0] if ptype == int_t else float(val)
        link.mav.param_set_send(1, 1, name.encode("ascii"), wire_val, ptype)
        time.sleep(0.02)
    LOG.info("Applied %d PX4 SITL parameters (gps_denied=%s)", len(params), gps_denied)


def rangefinder_mavlink_loop(state: BridgeState, px4_gcs_endpoint: str, gps_denied: bool, stop: Event) -> None:
    """Forward downward Gazebo LaserScan AGL to PX4 via MAVLink DISTANCE_SENSOR (#132) and set SITL params."""
    link = mavutil.mavlink_connection(px4_gcs_endpoint, source_system=1, source_component=192)
    LOG.info("Rangefinder MAVLink bridge streaming DISTANCE_SENSOR -> %s", px4_gcs_endpoint)
    next_hb = 0.0
    params_sent = False
    try:
        while not stop.is_set():
            now = time.monotonic()
            if now >= next_hb:
                link.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GENERIC,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
                next_hb = now + 1.0
            # Wait briefly for PX4 heartbeat on GCS port before applying SITL params once
            if not params_sent:
                msg = link.recv_match(type="HEARTBEAT", blocking=False)
                if msg is not None and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
                    _configure_px4_sitl_params(link, gps_denied)
                    params_sent = True
            else:
                while link.recv_match(blocking=False) is not None:
                    pass
            with state.lock:
                rng = state.rangefinder_m
                rts = state.rangefinder_ts
            if rng is not None and rts is not None and (now - rts) < 1.0:
                cm = max(5, min(4000, int(round(rng * 100.0))))
                link.mav.distance_sensor_send(
                    int((now * 1000) % (2**32)),
                    5,     # min_distance cm
                    4000,  # max_distance cm
                    cm,    # current_distance cm
                    0,     # MAV_DISTANCE_SENSOR_LASER
                    0,     # id
                    25,    # MAV_SENSOR_ROTATION_PITCH_270 (downward)
                    255,   # covariance unknown
                )
            stop.wait(0.05)
    finally:
        link.close()


def rover_motion_loop(state: BridgeState, cmd_pub, mode: str, speed: float, stop: Event) -> None:
    """Drive daloft_rover smoothly according to the selected trajectory mode once UAV is airborne."""
    LOG.info("Rover motion controller active: mode=%s, speed=%.2f m/s", mode, speed)
    t0 = None
    mission_started = False
    while not stop.is_set():
        msg = twist_pb2.Twist()
        with state.lock:
            dz = state.drone_pose_enu[2] if state.drone_pose_enu else 0.0
            rx = state.rover_pose_enu[0] if state.rover_pose_enu else 6.5
            ry = state.rover_pose_enu[1] if state.rover_pose_enu else 0.0
            ryaw = state.rover_yaw_enu_rad
        if not mission_started and dz > 0.80:
            mission_started = True
            t0 = time.monotonic()
            LOG.info("UAV airborne (z=%.2fm); starting rover trajectory (%s @ %.2f m/s)", dz, mode, speed)

        if not mission_started or mode == "stationary" or speed <= 0.0:
            pass
        elif mode == "linear":
            # Drive forward (+X) until 65 m, then gently hold so it never leaves airfield
            msg.linear.x = float(speed) if rx < 65.0 else 0.0
        elif mode == "circle":
            # Closed-loop CCW circle of radius 6.5 m centered at (0, 0) inside the visible 20x20 m grid
            radius = 6.5
            r_cur = math.hypot(rx, ry)
            theta = math.atan2(ry, rx) if r_cur > 0.2 else 0.0
            r_err = r_cur - radius
            # CCW tangent is theta + pi/2; positive radial error (outside) steers left (+yaw) inward
            yaw_des = theta + math.pi / 2.0 + max(-0.55, min(0.55, r_err * 0.28))
            yaw_err = math.atan2(math.sin(yaw_des - ryaw), math.cos(yaw_des - ryaw))
            msg.linear.x = float(speed)
            msg.angular.z = float(speed) / radius + 1.8 * yaw_err
        elif mode == "oval":
            # Smooth stadium/oval loop using oscillating yaw rate
            elapsed = time.monotonic() - (t0 or time.monotonic())
            seg = elapsed % 20.0
            msg.linear.x = float(speed)
            msg.angular.z = 0.0 if (seg < 6.0 or 10.0 <= seg < 16.0) else (math.pi / 4.0)
        cmd_pub.publish(msg)
        stop.wait(0.05)


def wind_disturbance_loop(state: BridgeState, wrench_pub, wrench_clear_pub, wind_mps: float, stop: Event) -> None:
    """Apply realistic steady crosswind + sinusoidal gusts onto daloft_x500_0::base_link while airborne."""
    with state.lock:
        state.wind_mps = float(wind_mps)
    if wind_mps <= 0.0:
        return
    LOG.info("Aerodynamic wind disturbance active: base=%.2f m/s + gusts", wind_mps)
    t0 = time.monotonic()
    active_last = False
    target_entity = entity_pb2.Entity()
    target_entity.name = "daloft_x500_0::base_link"
    target_entity.type = entity_pb2.Entity.LINK
    try:
        while not stop.is_set():
            with state.lock:
                dz = state.drone_pose_enu[2] if state.drone_pose_enu else 0.0
                vx, vy, vz = state.drone_vel_enu
                rng = state.rangefinder_m
            if dz > 0.55 and (rng is None or rng > 0.25):
                t = time.monotonic() - t0
                gust = 1.0 + 0.22 * math.sin(2.0 * math.pi * 0.25 * t) + 0.12 * math.sin(2.0 * math.pi * 0.6 * t)
                wx = 0.65 * wind_mps * gust
                wy = 0.76 * wind_mps * gust
                rvx = wx - vx
                rvy = wy - vy
                rvz = -vz
                rel_mag = math.sqrt(rvx * rvx + rvy * rvy + rvz * rvz)
                # Aerodynamic drag F = 0.5 * rho * CdA * |v_rel| * v_rel (rho=1.225, x500 CdA=0.09), capped at 6.0 N
                k = 0.5 * 1.225 * 0.09 * rel_mag
                fx = k * rvx
                fy = k * rvy
                fz = 0.3 * k * rvz
                fmag = math.sqrt(fx * fx + fy * fy + fz * fz)
                if fmag > 6.0:
                    s = 6.0 / fmag
                    fx, fy, fz = fx * s, fy * s, fz * s

                # Clear previous persistent wrench, wait >1 physics step at throttled RTF, then apply new persistent wrench
                wrench_clear_pub.publish(target_entity)
                time.sleep(0.008)
                msg = entity_wrench_pb2.EntityWrench()
                msg.entity.CopyFrom(target_entity)
                msg.wrench.force.x = fx
                msg.wrench.force.y = fy
                msg.wrench.force.z = fz
                wrench_pub.publish(msg)
                with state.lock:
                    state.wind_force_n = (round(fx, 3), round(fy, 3), round(fz, 3))
                active_last = True
            elif active_last:
                wrench_clear_pub.publish(target_entity)
                with state.lock:
                    state.wind_force_n = (0.0, 0.0, 0.0)
                active_last = False
            stop.wait(0.35)
    finally:
        wrench_clear_pub.publish(target_entity)


def truth_and_vio_loop(state: BridgeState, gps_denied: bool, vio_port: int, stop: Event) -> None:
    """Write ground-truth sim snapshot (/tmp/daloft_sim_truth.json) and optional VIO UDP packets."""
    vio_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if gps_denied else None
    tmp_path = TRUTH_PATH.with_suffix(".tmp")
    try:
        while not stop.is_set():
            with state.lock:
                drone = state.drone_pose_enu
                dvel = state.drone_vel_enu
                dquat_enu = state.drone_quat_enu
                rover = state.rover_pose_enu
                rng = state.rangefinder_m
                pitch = state.gimbal_pitch_deg
                zoom = state.gimbal_zoom
                fps = state.cam_fps
                wind_mps = state.wind_mps
                wind_force_n = state.wind_force_n
            if vio_sock is not None and drone is not None:
                pkt = json.dumps({
                    "frame": "enu",
                    "position_enu": list(drone),
                    "velocity_enu": list(dvel),
                    "q": flu_enu_to_frd_ned_quat(dquat_enu),
                    "q_frame": "frd_ned",  # already converted; ExternalNavBridge must not convert again
                    "quality": 0.96,
                    "cov_xy": 0.01,
                }).encode("utf-8")
                try:
                    vio_sock.sendto(pkt, ("127.0.0.1", vio_port))
                except OSError:
                    pass
            horiz_err = None
            if drone is not None and rover is not None:
                horiz_err = round(math.hypot(drone[0] - rover[0], drone[1] - rover[1]), 3)
            truth = {
                "ts": time.time(),
                "drone_enu": list(drone) if drone else None,
                "rover_enu": list(rover) if rover else None,
                "horiz_error_m": horiz_err,
                "rangefinder_m": round(rng, 3) if rng is not None else None,
                "gimbal_pitch_deg": round(pitch, 1),
                "gimbal_zoom": round(zoom, 1),
                "cam_fps": round(fps, 1),
                "wind_mps": wind_mps,
                "wind_force_n": list(wind_force_n),
            }
            try:
                tmp_path.write_text(json.dumps(truth))
                tmp_path.replace(TRUTH_PATH)
            except OSError:
                pass
            stop.wait(0.05)
    finally:
        if vio_sock is not None:
            vio_sock.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtsp-url", default="rtsp://127.0.0.1:8554/daloft")
    parser.add_argument("--siyi-host", default="127.0.0.1")
    parser.add_argument("--siyi-port", type=int, default=37260)
    parser.add_argument("--px4-gcs", default="udpout:127.0.0.1:18570")
    parser.add_argument("--rover-mode", choices=["stationary", "linear", "circle", "oval"], default="circle")
    parser.add_argument("--rover-speed", type=float, default=0.5)
    parser.add_argument("--gps-denied", action="store_true")
    parser.add_argument("--vio-port", type=int, default=14600)
    parser.add_argument("--wind", type=float, default=0.0, help="Crosswind speed in m/s (with gusts)")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s [bridge] %(levelname)s %(message)s")
    stop = Event()

    def _sig_handler(_signum, _frame):
        stop.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    state = BridgeState(initial_pitch_deg=-45.0)
    node = Node()

    def _on_camera(msg: image_pb2.Image) -> None:
        if not msg.data or msg.width <= 0 or msg.height <= 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        expected = msg.width * msg.height * 3
        if arr.size < expected:
            return
        rgb = arr[:expected].reshape((msg.height, msg.width, 3))
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        state.update_frame(bgr)

    def _on_rangefinder(msg: laserscan_pb2.LaserScan) -> None:
        if not msg.ranges:
            return
        r = float(msg.ranges[0])
        if math.isnan(r):
            return
        if math.isinf(r):
            r = 40.0
        with state.lock:
            state.rangefinder_m = max(0.05, min(40.0, r))
            state.rangefinder_ts = time.monotonic()

    def _on_pose_info(msg: pose_v_pb2.Pose_V) -> None:
        sim_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
        if sim_t <= 0.0:
            sim_t = time.monotonic()
        with state.lock:
            for p in msg.pose:
                if p.name == "daloft_x500_0" or p.name == "daloft_x500":
                    new_pos = (p.position.x, p.position.y, p.position.z)
                    if state.drone_pose_enu is not None and state._last_drone_pose_ts is not None:
                        dt_sim = sim_t - state._last_drone_pose_ts
                        if dt_sim >= 0.008:
                            old = state.drone_pose_enu
                            ovx, ovy, ovz = state.drone_vel_enu
                            ivx = max(-15.0, min(15.0, (new_pos[0] - old[0]) / dt_sim))
                            ivy = max(-15.0, min(15.0, (new_pos[1] - old[1]) / dt_sim))
                            ivz = max(-15.0, min(15.0, (new_pos[2] - old[2]) / dt_sim))
                            state.drone_vel_enu = (
                                0.4 * ovx + 0.6 * ivx,
                                0.4 * ovy + 0.6 * ivy,
                                0.4 * ovz + 0.6 * ivz,
                            )
                            state.drone_pose_enu = new_pos
                            state._last_drone_pose_ts = sim_t
                    else:
                        state.drone_pose_enu = new_pos
                        state._last_drone_pose_ts = sim_t
                    state.drone_quat_enu = (
                        float(p.orientation.w),
                        float(p.orientation.x),
                        float(p.orientation.y),
                        float(p.orientation.z),
                    )
                    r, pch, yw = _quat_to_rpy(p.orientation)
                    state.drone_roll_rad = r
                    state.drone_pitch_rad = pch
                    state.drone_yaw_enu_rad = yw
                elif p.name == "daloft_rover":
                    state.rover_pose_enu = (p.position.x, p.position.y, p.position.z)
                    state.rover_yaw_enu_rad = _quat_to_yaw(p.orientation)

    if not node.subscribe(image_pb2.Image, "/daloft/camera", _on_camera):
        raise RuntimeError("Failed to subscribe to /daloft/camera")
    if not node.subscribe(laserscan_pb2.LaserScan, "/daloft/rangefinder", _on_rangefinder):
        raise RuntimeError("Failed to subscribe to /daloft/rangefinder")
    if not node.subscribe(pose_v_pb2.Pose_V, "/world/daloft_rover_field/pose/info", _on_pose_info):
        raise RuntimeError("Failed to subscribe to /world/daloft_rover_field/pose/info")

    gimbal_roll_pub = node.advertise("/daloft/gimbal/roll_cmd", double_pb2.Double)
    gimbal_pub = node.advertise("/daloft/gimbal/pitch_cmd", double_pb2.Double)
    rover_pub = node.advertise("/model/daloft_rover/cmd_vel", twist_pb2.Twist)
    wrench_pub = node.advertise("/world/daloft_rover_field/wrench/persistent", entity_wrench_pb2.EntityWrench)
    wrench_clear_pub = node.advertise("/world/daloft_rover_field/wrench/clear", entity_pb2.Entity)

    threads = [
        Thread(target=rtsp_stream_loop, args=(state, args.rtsp_url, stop), daemon=True),
        Thread(target=gimbal_stabilization_loop, args=(state, gimbal_roll_pub, gimbal_pub, stop), daemon=True),
        Thread(target=siyi_udp_server, args=(state, gimbal_pub, args.siyi_host, args.siyi_port, stop), daemon=True),
        Thread(target=rangefinder_mavlink_loop, args=(state, args.px4_gcs, args.gps_denied, stop), daemon=True),
        Thread(target=rover_motion_loop, args=(state, rover_pub, args.rover_mode, args.rover_speed, stop), daemon=True),
        Thread(target=wind_disturbance_loop, args=(state, wrench_pub, wrench_clear_pub, args.wind, stop), daemon=True),
        Thread(target=truth_and_vio_loop, args=(state, args.gps_denied, args.vio_port, stop), daemon=True),
    ]
    for t in threads:
        t.start()

    LOG.info("Daloft Gazebo Bridge running (rover_mode=%s, gps_denied=%s, wind=%.1fm/s)", args.rover_mode, args.gps_denied, args.wind)
    while not stop.is_set():
        stop.wait(0.5)


if __name__ == "__main__":
    main()
