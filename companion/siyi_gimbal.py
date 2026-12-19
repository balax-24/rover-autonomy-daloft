"""SIYI A8 Mini Ethernet/UDP gimbal control and attitude client."""
import socket
import struct
from threading import Lock
from time import monotonic


def crc16_xmodem(data: bytes) -> int:
    """Compute 16-bit XMODEM CRC (poly 0x1021, init 0x0000)."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def build_siyi_packet(cmd_id: int, payload: bytes = b"", seq: int = 0) -> bytes:
    """Build a framed SIYI binary UDP command packet."""
    header = struct.pack("<HBHHB", 0x6655, 0x01, len(payload), seq & 0xFFFF, cmd_id & 0xFF)
    body = header + payload
    return body + struct.pack("<H", crc16_xmodem(body))


def parse_siyi_attitude(packet: bytes):
    """Parse SIYI 0x0D attitude response -> (yaw_deg, pitch_deg, roll_deg) or None."""
    if len(packet) < 16 or packet[:2] != b"\x55\x66":
        return None
    data_len = struct.unpack_from("<H", packet, 3)[0]
    cmd_id = packet[7]
    if cmd_id != 0x0D or len(packet) < 10 + data_len or data_len < 6:
        return None
    expected_crc = struct.unpack_from("<H", packet, 8 + data_len)[0]
    if crc16_xmodem(packet[: 8 + data_len]) != expected_crc:
        return None
    yaw_raw, pitch_raw, roll_raw = struct.unpack_from("<hhh", packet, 8)
    return yaw_raw / 10.0, pitch_raw / 10.0, roll_raw / 10.0


class SiyiGimbalClient:
    """Non-blocking UDP interface to SIYI A8 Mini (default 192.168.144.25:37260)."""

    def __init__(self, host: str = "192.168.144.25", port: int = 37260, default_pitch_deg: float = -45.0):
        self.host = host
        self.port = int(port)
        self.default_pitch_deg = float(default_pitch_deg)
        self.lock = Lock()
        self.seq = 0
        self.connected = False
        self.pitch_deg = float(default_pitch_deg)
        self.roll_deg = 0.0
        self.yaw_deg = 0.0
        self.last_rx_ts = None
        self._target_pitch_deg = None
        self._target_yaw_deg = 0.0
        self._sock = None
        self._target_zoom_step = None
        self._center_requested = False
        self.zoom_level = 1.0

    def request_center(self) -> None:
        with self.lock:
            self._center_requested = True

    def request_pitch(self, pitch_deg: float, yaw_deg: float = 0.0) -> None:
        with self.lock:
            self._target_pitch_deg = max(-90.0, min(25.0, float(pitch_deg)))
            self._target_yaw_deg = max(-135.0, min(135.0, float(yaw_deg)))

    def request_zoom(self, zoom_factor: float) -> None:
        """Request SIYI A8 Mini zoom (1.0x to 6.0x)."""
        with self.lock:
            clamped = max(1.0, min(6.0, float(zoom_factor)))
            self._target_zoom_step = clamped
            self.zoom_level = clamped

    def poll_and_command(self, timeout_s: float = 0.05) -> tuple:
        """Query gimbal attitude and apply any pending center/pitch/zoom target."""
        with self.lock:
            self.seq = (self.seq + 1) & 0xFFFF
            seq = self.seq
            pending = self._target_pitch_deg
            yaw = getattr(self, "_target_yaw_deg", 0.0)
            zoom_req = self._target_zoom_step
            center_req = self._center_requested
            self._target_pitch_deg = None
            self._target_zoom_step = None
            self._center_requested = False

        if self._sock is None:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock = self._sock
        try:
            sock.setblocking(False)
            try:
                while True:  # drop stale replies from earlier polls
                    sock.recvfrom(256)
            except (BlockingIOError, OSError):
                pass
            dest = (self.host, self.port)
            if center_req:
                sock.sendto(build_siyi_packet(0x08, b"\x01", seq), dest)
            if pending is not None:
                payload = struct.pack("<hh", round(yaw * 10), round(pending * 10))
                sock.sendto(build_siyi_packet(0x0E, payload, seq), dest)
            if zoom_req is not None:
                # SIYI 0x0F absolute zoom: integer + fractional tenths
                z_int = int(zoom_req)
                z_frac = round((zoom_req - z_int) * 10)
                sock.sendto(build_siyi_packet(0x0F, struct.pack("<BB", z_int, z_frac), seq + 1), dest)
            sock.sendto(build_siyi_packet(0x0D, b"", seq + 2), dest)
            deadline = monotonic() + timeout_s
            sock.settimeout(timeout_s)
            while monotonic() < deadline:
                # command ACKs arrive first; keep reading until the 0x0D attitude reply shows up
                data, _ = sock.recvfrom(256)
                parsed = parse_siyi_attitude(data)
                if parsed is not None:
                    with self.lock:
                        self.yaw_deg, self.pitch_deg, self.roll_deg = parsed
                        self.connected = True
                        self.last_rx_ts = monotonic()
                        return True, self.pitch_deg, self.roll_deg, self.yaw_deg
                sock.settimeout(max(0.001, deadline - monotonic()))
        except OSError:
            pass

        with self.lock:
            if self.last_rx_ts is not None and (monotonic() - self.last_rx_ts) > 2.5:
                self.connected = False
            return self.connected, self.pitch_deg, self.roll_deg, self.yaw_deg


class FixedMountGimbal:
    """Zero-network gimbal stub for fixed-mount cameras (e.g. Waveshare IMX219-83 CSI)."""

    def __init__(self, default_pitch_deg: float = -90.0):
        self.default_pitch_deg = float(default_pitch_deg)
        self.pitch_deg = float(default_pitch_deg)
        self.roll_deg = 0.0
        self.yaw_deg = 0.0
        self.connected = True
        self.zoom_level = 1.0

    def request_center(self) -> None:
        pass

    def request_pitch(self, pitch_deg: float, yaw_deg: float = 0.0) -> None:
        pass

    def request_zoom(self, zoom_factor: float) -> None:
        pass

    def poll_and_command(self, timeout_s: float = 0.05) -> tuple:
        return True, self.pitch_deg, self.roll_deg, self.yaw_deg


def make_gimbal_client(settings: dict):
    """Instantiate SIYI A8 Mini UDP gimbal or FixedMountGimbal from config settings."""
    gtype = str(settings.get("gimbal_type", "siyi")).strip().lower()
    pitch = float(settings.get("default_gimbal_pitch_deg", -90.0 if gtype in ("fixed", "none", "static") else -45.0))
    if gtype in ("fixed", "none", "static"):
        return FixedMountGimbal(default_pitch_deg=pitch)
    return SiyiGimbalClient(
        host=settings.get("siyi_host", "192.168.144.25"),
        port=int(settings.get("siyi_port", 37260)),
        default_pitch_deg=pitch,
    )
