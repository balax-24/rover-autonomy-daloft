"""Constant-velocity Kalman tracker and PID + acceleration slew-rate velocity controller."""
import math
from typing import Optional, Tuple


class TargetVelocityTracker:
    """Tracks 3D target pose in UAV body FRD frame, rejecting jumps and estimating relative velocity."""

    def __init__(self, alpha: float = 0.55, beta: float = 0.25, max_jump_m: float = 3.0, coast_timeout_s: float = 0.4):
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.max_jump_m = float(max_jump_m)
        self.coast_timeout_s = float(coast_timeout_s)
        self.pos: Optional[Tuple[float, float, float]] = None
        self.vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_ts: Optional[float] = None
        self.rejected_jumps = 0

    def reset(self) -> None:
        self.pos = None
        self.vel = (0.0, 0.0, 0.0)
        self.last_ts = None

    def update(self, meas_frd: Optional[Tuple[float, float, float]], now_s: float) -> Optional[dict]:
        """Update with new FRD measurement or coast briefly across single-frame outdoor blur."""
        if meas_frd is None:
            if self.pos is None or self.last_ts is None:
                return None
            dt = now_s - self.last_ts
            if dt <= 0.0 or dt > self.coast_timeout_s:
                return None
            pred = (
                round(self.pos[0] + self.vel[0] * dt, 3),
                round(self.pos[1] + self.vel[1] * dt, 3),
                round(self.pos[2] + self.vel[2] * dt, 3),
            )
            return {"pos_frd": pred, "vel_frd": self.vel, "coasting": True}

        mx, my, mz = float(meas_frd[0]), float(meas_frd[1]), float(meas_frd[2])
        if self.pos is None or self.last_ts is None:
            self.pos = (mx, my, mz)
            self.vel = (0.0, 0.0, 0.0)
            self.last_ts = now_s
            return {"pos_frd": self.pos, "vel_frd": self.vel, "coasting": False}

        dt = max(1e-3, min(1.0, now_s - self.last_ts))
        px = self.pos[0] + self.vel[0] * dt
        py = self.pos[1] + self.vel[1] * dt
        pz = self.pos[2] + self.vel[2] * dt

        rx, ry, rz = mx - px, my - py, mz - pz
        jump = math.sqrt(rx * rx + ry * ry + rz * rz)
        if jump > self.max_jump_m and dt < 0.5:
            self.rejected_jumps += 1
            return {"pos_frd": (round(px, 3), round(py, 3), round(pz, 3)), "vel_frd": self.vel, "coasting": True}

        nx = px + self.alpha * rx
        ny = py + self.alpha * ry
        nz = pz + self.alpha * rz
        vx = max(-5.0, min(5.0, self.vel[0] + (self.beta / dt) * rx))
        vy = max(-5.0, min(5.0, self.vel[1] + (self.beta / dt) * ry))
        vz = max(-3.0, min(3.0, self.vel[2] + (self.beta / dt) * rz))

        self.pos = (round(nx, 3), round(ny, 3), round(nz, 3))
        self.vel = (round(vx, 3), round(vy, 3), round(vz, 3))
        self.last_ts = now_s
        return {"pos_frd": self.pos, "vel_frd": self.vel, "coasting": False}


class VelocityPIDController:
    """2D horizontal PID + feedforward + acceleration slew-rate limiter for smooth UAV tracking."""

    def __init__(self, kp: float = 0.75, ki: float = 0.05, kd: float = 0.12, max_speed: float = 2.5, max_accel: float = 1.8):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_speed = float(max_speed)
        self.max_accel = float(max_accel)
        self._int_x = 0.0
        self._int_y = 0.0
        self._prev_err = None
        self._prev_cmd = (0.0, 0.0)
        self._prev_ts = None

    def reset(self) -> None:
        self._int_x = 0.0
        self._int_y = 0.0
        self._prev_err = None
        self._prev_cmd = (0.0, 0.0)
        self._prev_ts = None

    def step(self, err_x: float, err_y: float, now_s: float, ff_vx: float = 0.0, ff_vy: float = 0.0) -> Tuple[float, float]:
        if self._prev_ts is None:
            dt = 0.1
            dx, dy = 0.0, 0.0
        else:
            dt = max(0.02, min(0.5, now_s - self._prev_ts))
            dx = (err_x - self._prev_err[0]) / dt if self._prev_err else 0.0
            dy = (err_y - self._prev_err[1]) / dt if self._prev_err else 0.0

        self._int_x = max(-1.5, min(1.5, self._int_x + err_x * dt))
        self._int_y = max(-1.5, min(1.5, self._int_y + err_y * dt))

        raw_vx = self.kp * err_x + self.ki * self._int_x + self.kd * dx + ff_vx
        raw_vy = self.kp * err_y + self.ki * self._int_y + self.kd * dy + ff_vy

        # Clamp total horizontal speed vector
        mag = math.hypot(raw_vx, raw_vy)
        if mag > self.max_speed and mag > 1e-6:
            scale = self.max_speed / mag
            raw_vx *= scale
            raw_vy *= scale

        # Apply acceleration slew-rate limit
        max_dv = self.max_accel * dt
        dvx = raw_vx - self._prev_cmd[0]
        dvy = raw_vy - self._prev_cmd[1]
        dv_mag = math.hypot(dvx, dvy)
        if dv_mag > max_dv and dv_mag > 1e-6:
            s = max_dv / dv_mag
            raw_vx = self._prev_cmd[0] + dvx * s
            raw_vy = self._prev_cmd[1] + dvy * s

        self._prev_err = (err_x, err_y)
        self._prev_cmd = (round(raw_vx, 3), round(raw_vy, 3))
        self._prev_ts = now_s
        return self._prev_cmd
