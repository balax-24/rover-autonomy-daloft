"""GPS-denied external navigation bridge (VIO / LIO / Optical-Flow ingress -> MAVLink ODOMETRY #331)."""
import json
import math
import socket
from threading import Lock
from time import monotonic


_S = math.sqrt(0.5)


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_flu_enu_to_frd_ned(q):
    """ROS (body FLU -> world ENU) quaternion w,x,y,z -> MAVLink (body FRD -> world NED), w >= 0."""
    out = _qmul(_qmul((0.0, _S, _S, 0.0), q), (0.0, 1.0, 0.0, 0.0))
    norm = math.sqrt(sum(c * c for c in out)) or 1.0
    out = [c / norm for c in out]
    return [-c for c in out] if out[0] < 0.0 else out


class ExternalNavBridge:
    """Receives timestamped local odometry (NED meters, m/s, quaternion) over UDP JSON and checks freshness."""

    def __init__(self, listen_addr: str = "127.0.0.1", port: int = 14600, timeout_s: float = 0.25, clock=monotonic):
        self.listen_addr = listen_addr
        self.port = int(port)
        self.timeout_s = float(timeout_s)
        self.clock = clock
        self.lock = Lock()
        self.last_rx_ts = None
        self.sample_count = 0
        self.latest = None  # dict: x, y, z, vx, vy, vz, q, quality, cov_xy

    def ingest_dict(self, data: dict) -> bool:
        """Validate and store an odometry sample (supports NED directly or ROS/OpenVINS ENU)."""
        try:
            frame = str(data.get("frame", "ned")).lower()
            if frame == "enu" or "position_enu" in data:
                pe = data.get("position_enu", data.get("position_ned"))
                ve = data.get("velocity_enu", data.get("velocity_ned", [0.0, 0.0, 0.0]))
                if len(pe) != 3 or len(ve) != 3:
                    return False
                # Convert ROS ENU (East, North, Up) -> MAVLink NED (North, East, Down)
                pos = [float(pe[1]), float(pe[0]), -float(pe[2])]
                vel = [float(ve[1]), float(ve[0]), -float(ve[2])]
            else:
                pos = data["position_ned"]
                vel = data.get("velocity_ned", [0.0, 0.0, 0.0])
            quat = data.get("q", [1.0, 0.0, 0.0, 0.0])
            if (frame == "enu" or "position_enu" in data) and data.get("q_frame") != "frd_ned" and len(quat) == 4:
                quat = quat_flu_enu_to_frd_ned([float(c) for c in quat])
            quality = float(data.get("quality", 1.0))
            cov_xy = float(data.get("cov_xy", 0.02))
            if len(pos) != 3 or len(vel) != 3 or len(quat) != 4:
                return False
            vals = [float(v) for v in (*pos, *vel, *quat, quality, cov_xy)]
            if any(not math.isfinite(v) for v in vals):
                return False
            if quality <= 0.2 or cov_xy > 2.0:
                return False
            with self.lock:
                self.latest = {
                    "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]),
                    "vx": float(vel[0]), "vy": float(vel[1]), "vz": float(vel[2]),
                    "q": [float(q) for q in quat],
                    "quality": quality,
                    "cov_xy": cov_xy,
                }
                self.last_rx_ts = self.clock()
                self.sample_count += 1
            return True
        except (KeyError, TypeError, ValueError):
            return False

    def fresh_sample(self):
        with self.lock:
            if self.latest is None or self.last_rx_ts is None:
                return None
            age = self.clock() - self.last_rx_ts
            if not (0.0 <= age <= self.timeout_s):
                return None
            return dict(self.latest), round(age * 1000.0, 1)


def send_mavlink_odometry(mav, sample: dict) -> None:
    """Publish MAVLink 2 ODOMETRY (#331) in LOCAL_NED to PX4 EKF2 or ArduPilot EKF3."""
    cov = float(sample.get("cov_xy", 0.02))
    pose_cov = [cov] + [0.0] * 20
    pose_cov[6] = cov
    pose_cov[11] = cov
    pose_cov[15] = cov
    pose_cov[18] = cov
    pose_cov[20] = cov
    vel_cov = [cov] + [0.0] * 20
    vel_cov[6] = cov
    vel_cov[11] = cov
    mav.odometry_send(
        0,                  # time_usec
        1,                  # MAV_FRAME_LOCAL_NED (pose)
        1,                  # MAV_FRAME_LOCAL_NED (velocities are in local NED)
        sample["x"], sample["y"], sample["z"],
        sample["q"],
        sample["vx"], sample["vy"], sample["vz"],
        0.0, 0.0, 0.0,      # rollspeed, pitchspeed, yawspeed
        pose_cov,
        vel_cov,
        0,                  # reset_counter
        3,                  # estimator_type: MAV_ESTIMATOR_TYPE_VIO
        int(round(sample["quality"] * 100)),
    )


def external_nav_loop(bridge: ExternalNavBridge, mission, stop):
    """Background UDP listener feeding ExternalNavBridge."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)
    try:
        sock.bind((bridge.listen_addr, bridge.port))
        while not stop.is_set():
            try:
                raw, _ = sock.recvfrom(2048)
                payload = json.loads(raw.decode("utf-8"))
                if isinstance(payload, dict) and bridge.ingest_dict(payload):
                    res = bridge.fresh_sample()
                    if res is not None:
                        s, age_ms = res
                        mission.update_external_nav(True, age_ms, s["quality"], s["cov_xy"])
            except (TimeoutError, OSError, ValueError, UnicodeDecodeError):
                continue
    finally:
        sock.close()
