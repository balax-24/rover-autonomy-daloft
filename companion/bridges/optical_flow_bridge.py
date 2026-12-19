"""Downward-camera Optical Flow + Rangefinder bridge -> Daloft ExternalNavBridge.

BENCH / EXPERIMENTAL ONLY - DO NOT FLY ON THIS. It uses a fixed height, no gyro/tilt
compensation, identity attitude and a constant z, which a flight controller fusing external
vision will trust. For flight use an FC-attached flow sensor + rangefinder or real VIO.

Estimates horizontal ground-track velocity from sparse Lucas-Kanade feature flow
scaled by downward rangefinder AGL, integrates dead-reckoned NED displacement,
and streams UDP odometry packets to ExternalNavBridge (default 127.0.0.1:14600).
"""
import argparse
import json
import math
import socket
import time


def flow_px_to_velocity_mps(
    mean_dx_px: float,
    mean_dy_px: float,
    dt_s: float,
    agl_m: float,
    focal_px: float,
) -> tuple[float, float]:
    """Convert mean image-plane displacement (px) into ground velocity (vx_n, vy_e) m/s."""
    if dt_s <= 1e-4 or agl_m <= 0.05 or focal_px <= 1.0:
        return 0.0, 0.0
    # Nadir mount: top of image is nose (+forward), right is starboard (+right). Flying forward moves
    # ground features toward the image bottom (+dy), flying right moves them left (-dx).
    vx = (float(mean_dy_px) / float(focal_px)) * float(agl_m) / float(dt_s)
    vy = (-float(mean_dx_px) / float(focal_px)) * float(agl_m) / float(dt_s)
    return round(vx, 4), round(vy, 4)


def run_camera_flow_bridge(
    camera_src: str,
    udp_host: str,
    udp_port: int,
    hfov_deg: float,
    default_agl_m: float,
) -> None:
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError("OpenCV + numpy are required for camera optical-flow tracking.") from exc

    print("WARNING: optical_flow_bridge is BENCH ONLY (fixed AGL, no tilt compensation); never fly on it.")
    src = int(camera_src) if camera_src.isdigit() else camera_src
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open optical-flow video source: {camera_src}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (udp_host, int(udp_port))
    prev_gray = None
    prev_pts = None
    prev_ts = time.monotonic()
    pos_n, pos_e = 0.0, 0.0

    try:
        while True:
            ok, frame = cap.read()
            now = time.monotonic()
            if not ok or frame is None:
                time.sleep(0.02)
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            h, w = gray.shape[:2]
            focal_px = (w / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
            dt = max(1e-3, now - prev_ts)
            vx, vy = 0.0, 0.0
            quality = 0.25

            if prev_gray is not None and prev_pts is not None and len(prev_pts) >= 6:
                next_pts, status, _ = cv2.calcOpticalFlowPyrLK(prev_gray, gray, prev_pts, None)
                good_mask = status.reshape(-1) == 1 if status is not None else None
                if good_mask is not None and int(np.sum(good_mask)) >= 5:
                    delta = next_pts[good_mask].reshape(-1, 2) - prev_pts[good_mask].reshape(-1, 2)
                    med_dx, med_dy = float(np.median(delta[:, 0])), float(np.median(delta[:, 1]))
                    vx, vy = flow_px_to_velocity_mps(med_dx, med_dy, dt, default_agl_m, focal_px)
                    pos_n += vx * dt
                    pos_e += vy * dt
                    quality = min(1.0, float(np.sum(good_mask)) / 25.0)

            pkt = {
                "frame": "ned",
                "position_ned": [round(pos_n, 4), round(pos_e, 4), round(-default_agl_m, 4)],
                "velocity_ned": [vx, vy, 0.0],
                "q": [1.0, 0.0, 0.0, 0.0],
                "quality": round(quality, 3),
                "cov_xy": round(max(0.05, 0.5 * (1.0 - quality)), 3),
            }
            sock.sendto(json.dumps(pkt).encode("utf-8"), target)

            if prev_pts is None or len(prev_pts) < 12 or int(now * 2) != int(prev_ts * 2):
                prev_pts = cv2.goodFeaturesToTrack(gray, maxCorners=40, qualityLevel=0.05, minDistance=12)
            prev_gray = gray
            prev_ts = now
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        sock.close()


def run_self_test(udp_host: str, udp_port: int) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (udp_host, int(udp_port))
    try:
        vx, vy = flow_px_to_velocity_mps(12.0, -8.0, 0.05, 10.0, 500.0)
        pkt = {
            "frame": "ned",
            "position_ned": [round(vx * 0.5, 4), round(vy * 0.5, 4), -10.0],
            "velocity_ned": [vx, vy, 0.0],
            "q": [1.0, 0.0, 0.0, 0.0],
            "quality": 0.9,
            "cov_xy": 0.05,
        }
        sock.sendto(json.dumps(pkt).encode("utf-8"), target)
    finally:
        sock.close()


def main():
    parser = argparse.ArgumentParser(description="Downward optical-flow UDP bridge for Daloft")
    parser.add_argument("--camera", default="0", help="Camera index or RTSP stream")
    parser.add_argument("--udp", default="127.0.0.1:14600", help="Target ExternalNavBridge host:port")
    parser.add_argument("--hfov-deg", type=float, default=81.0)
    parser.add_argument("--agl-m", type=float, default=5.0, help="Fallback AGL in meters if rangefinder unavailable")
    parser.add_argument("--self-test", action="store_true", help="Emit one synthetic NED optical-flow sample")
    args = parser.parse_args()
    host, port_str = args.udp.rsplit(":", 1)
    if args.self_test:
        run_self_test(host, int(port_str))
    else:
        run_camera_flow_bridge(args.camera, host, int(port_str), args.hfov_deg, args.agl_m)


if __name__ == "__main__":
    main()
