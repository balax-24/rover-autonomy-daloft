"""Crash-safe JSONL blackbox flight recorder and Raspberry Pi 5 thermal/throttle monitor."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
from threading import Lock
from time import monotonic


def read_pi_health():
    """Read Linux/Pi 5 CPU temperature (C) and vcgencmd throttled flags when available."""
    temp_c = None
    throttled_hex = None
    thermal_path = Path("/sys/class/thermal/thermal_zone0/temp")
    try:
        if thermal_path.is_file():
            raw = thermal_path.read_text(encoding="utf-8").strip()
            temp_c = round(int(raw) / 1000.0, 1)
    except (OSError, ValueError):
        temp_c = None

    try:
        proc = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=0.4)
        if proc.returncode == 0 and "=" in proc.stdout:
            throttled_hex = proc.stdout.strip().split("=", 1)[1]
    except (OSError, subprocess.SubprocessError):
        throttled_hex = None

    undervoltage = False
    if throttled_hex:
        try:
            flags = int(throttled_hex, 16)
            undervoltage = bool(flags & 0x01 or flags & 0x04)
        except ValueError:
            pass
    return {"cpu_temp_c": temp_c, "throttled": throttled_hex, "undervoltage_or_throttled": undervoltage}


class BlackboxRecorder:
    """Periodic fsync-backed JSONL logger for telemetry, pose, gates, setpoints, and Pi health."""

    def __init__(self, log_dir: Path, prefix: str = "sortie", flush_every: int = 10):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.path = self.log_dir / f"{prefix}_{stamp}.jsonl"
        self.flush_every = max(1, int(flush_every))
        self.lock = Lock()
        self._count = 0
        self._fh = self.path.open("a", encoding="utf-8")

    def write(self, snapshot: dict, pi_health: dict = None) -> None:
        record = {
            "ts_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "t_mono": round(monotonic(), 4),
            "phase": snapshot.get("phase"),
            "control_owner": snapshot.get("control_owner"),
            "connected": snapshot.get("connected"),
            "armed": snapshot.get("armed"),
            "mode": snapshot.get("mode"),
            "nav_mode": snapshot.get("nav_mode"),
            "camera_ok": snapshot.get("camera_ok"),
            "camera_fps": snapshot.get("camera_fps"),
            "altitude_m": snapshot.get("altitude_m"),
            "rangefinder_m": snapshot.get("rangefinder_m"),
            "obstacle_min_m": snapshot.get("obstacle_min_m"),
            "geofence_dist_m": snapshot.get("geofence_dist_m"),
            "tag_body_frd": snapshot.get("tag_body_frd"),
            "qr_body_frd": snapshot.get("qr_body_frd"),
            "setpoint": snapshot.get("setpoint"),
            "gates": snapshot.get("gates"),
            "reason": snapshot.get("reason"),
            "pi_health": pi_health,
        }
        line = json.dumps(record, separators=(",", ":")) + "\n"
        with self.lock:
            if self._fh.closed:
                return
            self._fh.write(line)
            self._count += 1
            if self._count % self.flush_every == 0:
                self._fh.flush()
                os.fsync(self._fh.fileno())

    def close(self) -> None:
        with self.lock:
            if not self._fh.closed:
                self._fh.flush()
                os.fsync(self._fh.fileno())
                self._fh.close()
