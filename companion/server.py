"""HTTP operator interface and real-hardware companion entry point."""
import argparse
from functools import partial
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib.util
import json
import logging
import math
import sqlite3
from contextlib import closing
import os
from pathlib import Path
import re
from threading import Event, Thread

from blackbox import BlackboxRecorder, read_pi_health
from inputs import camera_loop, demo_loop, telemetry_loop
from mission import Mission
from navigation import ExternalNavBridge, external_nav_loop

ROOT = Path(__file__).resolve().parent

GEOMETRY_FIELDS = ("tag_edge_mm", "qr_edge_mm", "deck_length_mm", "deck_width_mm", "deck_height_mm")
ALLOWED_ACTIONS = ("prepare", "auto_launch", "engage", "manual_takeover", "abort", "reset_latch")


def geometry(values=None):
    if values is not None:
        if not isinstance(values, dict):
            raise ValueError("Dimensions payload must be a JSON object")
        unknown = set(values) - set(GEOMETRY_FIELDS)
        if unknown:
            raise ValueError(f"Unknown dimension field(s): {', '.join(sorted(unknown))}")
        cleaned = {}
        for key, value in values.items():
            if value is None or value == "":
                continue
            if type(value) not in (float, int) or not 0 <= value <= 100000 or not math.isfinite(value):
                raise ValueError("Enter finite nonnegative millimetres")
            if key != "deck_height_mm" and value == 0:
                raise ValueError("Edge lengths and deck dimensions must be positive")
            cleaned[key] = value
        if not cleaned:
            raise ValueError("Enter at least one dimension in millimetres")
        values = cleaned
    db = Path(os.environ.get("DALOFT_GEOMETRY_DB", ROOT / "geometry.local.sqlite"))
    with closing(sqlite3.connect(db)) as connection, connection:
        connection.execute("CREATE TABLE IF NOT EXISTS geometry (id INTEGER PRIMARY KEY, payload TEXT)")
        if values is not None:
            connection.execute("INSERT OR REPLACE INTO geometry VALUES (1, ?)", (json.dumps(values),))
        row = connection.execute("SELECT payload FROM geometry WHERE id=1").fetchone()
        return json.loads(row[0]) if row else {}


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, mission, token, **kwargs):
        self.mission, self.token = mission, token.encode()
        super().__init__(*args, **kwargs)

    def _send(self, status, data, content_type="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _json(self, status, value):
        self._send(status, json.dumps(value).encode())

    def do_GET(self):
        if self.path == "/":
            try:
                dashboard = (ROOT / "dashboard.html").read_bytes()
            except OSError:
                self._json(503, {"ok": False, "reason": "Dashboard asset missing"})
                return
            self._send(200, dashboard, "text/html; charset=utf-8")
        elif self.path == "/api/preview.jpg":
            preview = self.mission.fresh_preview()
            if preview is None:
                self._json(503, {"ok": False, "reason": "Fresh camera preview unavailable"})
            else:
                self._send(200, preview, "image/jpeg")
        elif self.path == "/api/geometry":
            try:
                self._json(200, geometry())
            except sqlite3.Error:
                self._json(503, {"reason": "Geometry storage unavailable"})
        elif self.path == "/api/status":
            self._json(200, self.mission.snapshot())
        else:
            self._json(404, {"ok": False, "reason": "Unknown endpoint"})

    def do_POST(self):
        if self.path not in ("/api/mission", "/api/geometry", "/api/pid"):
            self._json(404, {"ok": False, "reason": "Unknown endpoint"})
            return
        if not hmac.compare_digest(self.headers.get("X-Daloft-Token", "").encode(), self.token):
            self._json(403, {"ok": False, "reason": "Invalid or missing pass (X-Daloft-Token)"})
            return
        try:
            if self.headers.get_content_type() != "application/json":
                raise ValueError
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024:
                raise ValueError
            self.connection.settimeout(5)
            payload = json.loads(self.rfile.read(length))
            if self.path == "/api/geometry":
                with self.mission.lock:
                    if self.mission.phase not in ("idle", "aborted", "manual_takeover", "landed"):
                        self._json(409, {"ok": False, "reason": "Stop active flight/observation before editing geometry"})
                        return
                    try:
                        geometry(payload)
                    except ValueError as err:
                        self._json(400, {"ok": False, "reason": str(err)})
                        return
                    except sqlite3.Error:
                        self._json(503, {"ok": False, "reason": "Geometry storage unavailable"})
                        return
                self._json(200, {"ok": True, "reason": "Dimensions saved"})
                return
            if self.path == "/api/pid":
                if not isinstance(payload, dict):
                    raise ValueError
                updated = self.mission.set_pid_gains(
                    kp=payload.get("kp"),
                    ki=payload.get("ki"),
                    kd=payload.get("kd"),
                    max_accel=payload.get("max_accel"),
                )
                self._json(200, {"ok": True, "pid": updated, "reason": "PID gains updated"})
                return
            if not isinstance(payload, dict) or payload.get("action") not in ALLOWED_ACTIONS:
                raise ValueError
        except (ValueError, TimeoutError):
            self._json(400, {"ok": False, "reason": "Invalid mission action"})
            return
        ok, reason = self.mission.action(payload["action"])
        self._json(200 if ok else 409, {"ok": ok, "reason": reason})


def live_settings(path):
    settings = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(settings, dict):
        raise ValueError("Config must be a JSON object")
    env_tel = (os.environ.get("DALOFT_TELEMETRY") or "").strip()
    if env_tel:
        settings["telemetry"] = env_tel
    endpoint = settings.get("telemetry")
    if not isinstance(endpoint, str) or not re.fullmatch(
        r"(?:(?:udpin|udpout|tcp):[\w.-]+:[0-9]+|/dev/[\w./-]+|COM[1-9][0-9]*)", endpoint
    ):
        raise ValueError("Use a udpin, udpout, tcp, or serial telemetry endpoint")
    for key, minimum, maximum in (("system_id", 1, 255), ("baud", 1200, 4_000_000), ("tag_id", 0, 586)):
        if type(settings.get(key)) is not int or not minimum <= settings[key] <= maximum:
            raise ValueError(f"Invalid {key}")
    if settings.get("tag_family") != "DICT_APRILTAG_36h11":
        raise ValueError("This release supports AprilTag 36h11")
    if not isinstance(settings.get("qr_payload"), str) or not settings["qr_payload"].strip():
        raise ValueError("Supply a nonblank qr_payload")
    if any(importlib.util.find_spec(name) is None for name in ("pymavlink", "serial", "cv2")):
        raise ValueError("Install requirements.txt (pymavlink, pyserial, opencv-python) for live hardware")
    cam_src = (os.environ.get("DALOFT_RTSP_URL") or os.environ.get("DALOFT_CAMERA_SOURCE") or settings.get("camera") or "").strip()
    low_cam = cam_src.lower()
    valid_cam = (
        low_cam.startswith("rtsp://")
        or cam_src.isdigit()
        or cam_src.startswith("/dev/video")
        or (low_cam.startswith("csi:") and low_cam[4:].strip().isdigit())
        or (low_cam.startswith("picamera2:") and low_cam[10:].strip().isdigit())
    )
    if not valid_cam:
        raise ValueError("Set camera to rtsp://..., csi:0, picamera2:0, /dev/video0, or numeric camera index")
    return settings


def blackbox_loop(mission, recorder, stop):
    tick = 0
    health = read_pi_health()
    mission.update_pi_health(health)
    while not stop.is_set():
        if tick % 10 == 0:
            health = read_pi_health()
            mission.update_pi_health(health)
        if recorder is not None:
            recorder.write(mission.snapshot(), health)
        tick += 1
        stop.wait(0.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stack", choices=["px4", "ardupilot"], required=True)
    parser.add_argument("--source", choices=["live", "demo"], default="live")
    parser.add_argument("--control-mode", choices=["flight", "observe"], default="flight")
    parser.add_argument("--config", type=Path, default=ROOT / "config.example.json")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()

    if args.source == "demo" and args.control_mode == "flight":
        parser.error("Fake demo source cannot be used with --control-mode flight. Use --source live for real FC/SITL testing.")

    token = os.environ.get("DALOFT_TOKEN") or "daloft_aero"
    if not token.isascii() or not token.isprintable():
        parser.error("DALOFT_TOKEN must be printable ASCII")

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    if args.source == "demo":
        mission = Mission(args.source, args.stack, control_mode="observe")
        workers = [(demo_loop, (mission,))]
    else:
        try:
            settings = live_settings(args.config)
        except (ValueError, OSError) as err:
            parser.error(str(err))
        if (
            args.control_mode == "flight" and os.environ.get("DALOFT_SIM") != "1"
            and args.bind not in ("127.0.0.1", "localhost", "::1")
            and token in ("daloft_aero", "CHANGE_ME_BEFORE_FLIGHT")
        ):
            parser.error("Set a private DALOFT_TOKEN before exposing flight control on the network (the default pass is public)")
        nav_mode = settings.get("nav_mode", "gnss")
        mission = Mission(
            args.source,
            args.stack,
            timeout=settings.get("telemetry_timeout_s", 2.5),
            camera_timeout=settings.get("camera_timeout_s", 1.5),
            control_mode=args.control_mode,
            nav_mode=nav_mode,
            min_battery_pct=settings.get("min_battery_pct", 20),
            require_gps_fix=settings.get("require_gps_fix", True),
            require_rc_link=settings.get("require_rc_link", True),
            geofence_radius_m=settings.get("geofence_radius_m", 150.0),
            max_altitude_m=settings.get("max_altitude_m", 90.0),
            min_follow_alt_m=settings.get("min_follow_alt_m", 3.0),
            takeoff_alt_m=settings.get("takeoff_alt_m", 25.0),
            coarse_approach_alt_m=settings.get("coarse_approach_alt_m", 12.0),
            search_zoom_factor=settings.get("search_zoom_factor", 3.0),
            commit_height_m=settings.get("commit_height_m", 1.2),
            max_follow_speed_mps=settings.get("max_follow_speed_mps", 2.5),
            max_descent_speed_mps=settings.get("max_descent_speed_mps", 0.6),
            px4_prime_delay_s=settings.get("px4_prime_delay_s", 0.6),
            kp=settings.get("kp", 0.75),
            ki=settings.get("ki", 0.05),
            kd=settings.get("kd", 0.12),
            max_accel_mps2=settings.get("max_accel_mps2", 1.8),
            obstacle_stop_m=settings.get("obstacle_stop_m", 1.8),
            allow_disarmed_bench_takeover=settings.get("allow_disarmed_bench_takeover", False),
            allow_auto_takeoff=settings.get("allow_auto_takeoff", False),
            allow_auto_landing=settings.get("allow_auto_landing", False),
            precision_landing=settings.get("precision_landing", False),
            reacquire_timeout_s=settings.get("reacquire_timeout_s", 6.0),
            min_camera_fps=settings.get("min_camera_fps", 5.0),
            adapt_sim_time=settings.get("adapt_sim_time", False),
        )
        cam_src = (os.environ.get("DALOFT_RTSP_URL") or os.environ.get("DALOFT_CAMERA_SOURCE") or settings.get("camera") or "").strip()
        mission.set_link_info(telemetry_endpoint=settings["telemetry"], camera_source=cam_src)
        ext_bridge = None
        workers = [(camera_loop, (mission, settings))]
        if nav_mode == "vio_external":
            ext_host, ext_port = str(settings.get("ext_nav_udp", "127.0.0.1:14600")).rsplit(":", 1)
            ext_bridge = ExternalNavBridge(ext_host, int(ext_port), timeout_s=float(settings.get("ext_nav_timeout_s", 0.35)))
            workers.append((external_nav_loop, (ext_bridge, mission)))
        workers.append((telemetry_loop, (mission, settings, ext_bridge)))

    recorder = None
    if args.source == "live" and settings.get("record_blackbox", True):
        recorder = BlackboxRecorder(ROOT / "logs")
    workers.append((blackbox_loop, (mission, recorder)))

    stop = Event()
    with ThreadingHTTPServer((args.bind, args.port), partial(Handler, mission=mission, token=token)) as httpd:
        for target, arguments in workers:
            if target is telemetry_loop and len(arguments) == 3:
                t_args = (arguments[0], arguments[1], stop, arguments[2])
            else:
                t_args = (*arguments, stop)
            Thread(target=target, args=t_args, daemon=True).start()
        logging.info(
            "Daloft GCS listening on %s:%s (stack=%s, source=%s, control=%s)",
            *httpd.server_address, args.stack, args.source, args.control_mode,
        )
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            if recorder is not None:
                recorder.close()


if __name__ == "__main__":
    main()
