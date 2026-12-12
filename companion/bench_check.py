"""Pre-flight real-hardware & camera-sign verifier for Daloft props-off bench sessions.

Run before any field/flight test to validate config safety posture, Pi 5 health,
SIYI A8 Mini RTSP/UDP link, live AprilTag 3D FRD axis signs, and MAVLink FC gates.
"""
import argparse
import json
from pathlib import Path
import time

from blackbox import read_pi_health
from inputs import open_camera_capture, rotate_frame_if_needed
from mission import Mission
from pose_estimator import MarkerPoseEstimator
from siyi_gimbal import make_gimbal_client


def audit_config(settings: dict) -> tuple[list[str], list[str]]:
    """Return (errors, warnings) for hardware configuration sanity checks."""
    errors, warnings = [], []
    if not isinstance(settings, dict):
        return ["Config file is not a JSON object"], []
    for key in ("telemetry", "tag_id", "qr_payload", "tag_edge_mm", "qr_edge_mm"):
        if key not in settings:
            errors.append(f"Missing required config key: {key}")
    if settings.get("tag_family") != "DICT_APRILTAG_36h11":
        errors.append("tag_family must be 'DICT_APRILTAG_36h11'")
    if settings.get("allow_auto_takeoff"):
        warnings.append("allow_auto_takeoff=true (verify SITL & field range clearance first!)")
    if settings.get("allow_auto_landing"):
        warnings.append("allow_auto_landing=true (moving-deck descent unlocked!)")
    if settings.get("allow_disarmed_bench_takeover"):
        warnings.append("allow_disarmed_bench_takeover=true (MUST be false before real flight!)")
    if not settings.get("require_gps_fix") and settings.get("nav_mode", "gnss") == "gnss":
        warnings.append("require_gps_fix=false while nav_mode=gnss (desk testing only!)")
    if "camera_calibration" not in settings:
        warnings.append("No 'camera_calibration' block found — run companion/calibrate_camera.py for [CAL] 3D accuracy")
    if float(settings.get("commit_height_m", 1.2)) < 0.8:
        warnings.append("commit_height_m < 0.8m risks late native LAND handover near deck")
    if float(settings.get("obstacle_stop_m", 1.8)) < 1.0:
        warnings.append("obstacle_stop_m < 1.0m gives very tight LiDAR stopping margin")
    return errors, warnings


def probe_camera_signs(settings: dict, seconds: float = 8.0) -> bool:
    import cv2

    cam = str(settings.get("camera", "0")).strip()
    rotate_deg = int(settings.get("camera_rotate_deg", 0))
    cap = open_camera_capture(cam, settings, cv2)
    if not cap.isOpened():
        print(f"[FAIL] Could not open camera source: {cam}")
        return False

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, settings["tag_family"]))
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    qr = cv2.QRCodeDetector()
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
    )
    pitch = float(settings.get("default_gimbal_pitch_deg", -45.0))
    print(f"\n[CAMERA SIGN CHECK] Hold AprilTag ID {settings['tag_id']} in view for {seconds:.0f}s.")
    print("Verify physical sign: +Forward in front of nose, +Right to starboard, +Down below drone.\n")
    end_ts = time.monotonic() + seconds
    seen = False
    try:
        while time.monotonic() < end_ts:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            if rotate_deg:
                frame = rotate_frame_if_needed(frame, rotate_deg, cv2)
            est = pose_est.detect_and_estimate(
                frame, detector, qr, settings["tag_id"], settings["qr_payload"],
                gimbal_pitch_deg=pitch, allow_standalone_qr=True,
            )
            if est["tag_ok"] or est["qr_ok"]:
                seen = True
                print(
                    f"  TAG #{est['active_tag_id']} margin={est['decision_margin']} "
                    f"TAG_FRD={est['tag_body_frd']} QR={est['qr_ok']} QR_FRD={est['qr_body_frd']} "
                    f"[{est['detector_backend']}]"
                )
            time.sleep(0.15)
    finally:
        cap.release()
    return seen


def probe_mavlink(settings: dict, stack: str, seconds: float = 5.0) -> bool:
    from pymavlink import mavutil

    endpoint = settings["telemetry"]
    baud = int(settings.get("baud", 921600))
    print(f"\n[MAVLINK CHECK] Listening on {endpoint} (baud={baud}, stack={stack}) for {seconds:.0f}s...")
    link = mavutil.mavlink_connection(endpoint, baud=baud, autoreconnect=False)
    mission = Mission(
        "live", stack,
        min_battery_pct=int(settings.get("min_battery_pct", 20)),
        require_gps_fix=bool(settings.get("require_gps_fix", True)),
        require_rc_link=bool(settings.get("require_rc_link", True)),
    )
    end_ts = time.monotonic() + seconds
    try:
        while time.monotonic() < end_ts:
            msg = link.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype == "HEARTBEAT" and msg.get_srcSystem() == settings["system_id"] and msg.get_srcComponent() == 1:
                st_code = getattr(msg, "autopilot", -1)
                obs_stack = "px4" if st_code == 12 else ("ardupilot" if st_code == 3 else None)
                if obs_stack:
                    mission.telemetry(obs_stack, bool(msg.base_mode & 128), mavutil.mode_string_v10(msg))
            elif mtype == "SYS_STATUS":
                mission.update_sys_status(
                    battery_mv=getattr(msg, "voltage_battery", None),
                    battery_pct=getattr(msg, "battery_remaining", None),
                )
            elif mtype == "GPS_RAW_INT":
                mission.update_gps(getattr(msg, "fix_type", 0), getattr(msg, "satellites_visible", 0), getattr(msg, "eph", None))
            elif mtype == "DISTANCE_SENSOR":
                mission.update_rangefinder(int(getattr(msg, "current_distance", 0)) / 100.0)
            elif mtype == "RC_CHANNELS":
                mission.update_rc(getattr(msg, "rssi", 255), getattr(msg, "chancount", 0))
    finally:
        link.close()
    snap = mission.snapshot()
    print(
        f"  FC={snap['connected']} observed_stack={snap['observed_stack']} mode={snap['mode']} "
        f"batt={snap['battery_pct']}% gps={snap['gps_fix']} rf={snap['rangefinder_m']}m"
    )
    print(f"  Gates: {snap['gates']}")
    return bool(snap["connected"])


def main():
    parser = argparse.ArgumentParser(description="Daloft pre-flight hardware bench verifier")
    parser.add_argument("--config", type=Path, default=Path("companion/config.example.json"))
    parser.add_argument("--stack", choices=("px4", "ardupilot"), default="px4")
    parser.add_argument("--config-only", action="store_true", help="Audit JSON config and Pi health without live probes")
    parser.add_argument("--probe-gimbal", action="store_true", help="Test SIYI A8 Mini UDP attitude query")
    parser.add_argument("--camera-sign-check", action="store_true", help="Run live AprilTag 3D FRD sign verification")
    parser.add_argument("--probe-mavlink", action="store_true", help="Listen for live FC MAVLink heartbeat & telemetry")
    args = parser.parse_args()

    settings = json.loads(args.config.read_text(encoding="utf-8-sig"))
    errors, warnings = audit_config(settings)
    health = read_pi_health()
    print(f"=== Daloft Hardware Bench Audit ({args.config}) ===")
    print(f"Pi Health: temp={health['cpu_temp_c']}C throttled={health['throttled']} fault={health['undervoltage_or_throttled']}")
    for w in warnings:
        print(f"  [WARN] {w}")
    for e in errors:
        print(f"  [ERROR] {e}")
    if errors:
        raise SystemExit(1)

    if args.config_only:
        print("[OK] Config & Pi health audit passed.")
        return

    if args.probe_gimbal:
        g = make_gimbal_client(settings)
        ok, pitch, yaw, _ = g.poll_and_command(timeout_s=0.3)
        print(f"[GIMBAL] type={settings.get('gimbal_type', 'siyi')} connected={ok} pitch={pitch} deg yaw={yaw} deg")

    if args.camera_sign_check:
        if not probe_camera_signs(settings):
            raise SystemExit(2)

    if args.probe_mavlink:
        if not probe_mavlink(settings, args.stack):
            raise SystemExit(3)


if __name__ == "__main__":
    main()
