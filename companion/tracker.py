"""Constant-velocity 6-state Kalman tracker (with latency buffer) and anti-windup slew-limited PID controller.

Implements decoupled 3-axis constant-velocity Kalman filtering with process/measurement
covariance propagation, out-of-order capture-timestamp compensation, and engaged-only
anti-windup PID control inspired by ROS/PX4 offboard vehicle-tracking patterns.
"""
from collections import deque
import math
from typing import List, Optional, Tuple


class TargetVelocityTracker:
    """Tracks 3D target pose & velocity in UAV body FRD using a 3-axis Constant-Velocity Kalman Filter."""

    def __init__(
        self,
        alpha: float = 0.55,
        beta: float = 0.25,
        max_jump_m: float = 3.0,
        coast_timeout_s: float = 0.4,
        q_std: float = 1.6,
        r_std: float = 0.08,
        buffer_len: int = 40,
    ):
        # Retain alpha/beta signature for config compatibility; q_std/r_std drive exact KF gains
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.max_jump_m = float(max_jump_m)
        self.coast_timeout_s = float(coast_timeout_s)
        self.q_std = max(1e-3, float(q_std))
        self.r_std = max(1e-3, float(r_std))

        self.pos: Optional[Tuple[float, float, float]] = None
        self.vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        # Per-axis 2x2 covariance (p00, p01, p11)
        self._cov: List[Tuple[float, float, float]] = [(0.25, 0.0, 0.25) for _ in range(3)]
        self.last_ts: Optional[float] = None
        self.last_meas_ts: Optional[float] = None
        self.rejected_jumps = 0
        self._history: deque = deque(maxlen=max(4, int(buffer_len)))

    def reset(self) -> None:
        self.pos = None
        self.vel = (0.0, 0.0, 0.0)
        self._cov = [(0.25, 0.0, 0.25) for _ in range(3)]
        self.last_ts = None
        self.last_meas_ts = None
        self._history.clear()

    def _predict_state(
        self,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        cov: List[Tuple[float, float, float]],
        dt: float,
    ) -> Tuple[Tuple[float, float, float], List[Tuple[float, float, float]]]:
        q2 = self.q_std * self.q_std
        dt2 = dt * dt
        dt3 = dt2 * dt
        q00 = q2 * (dt3 / 3.0)
        q01 = q2 * (dt2 / 2.0)
        q11 = q2 * dt

        px = pos[0] + vel[0] * dt
        py = pos[1] + vel[1] * dt
        pz = pos[2] + vel[2] * dt
        new_cov = []
        for p00, p01, p11 in cov:
            np00 = p00 + 2.0 * dt * p01 + dt2 * p11 + q00
            np01 = p01 + dt * p11 + q01
            np11 = p11 + q11
            new_cov.append((np00, np01, np11))
        return (px, py, pz), new_cov

    def _save_snapshot(self, ts: float) -> None:
        if self.pos is not None:
            self._history.append((ts, self.pos, self.vel, list(self._cov)))

    def update(
        self,
        meas_frd: Optional[Tuple[float, float, float]],
        now_s: float,
        capture_ts: Optional[float] = None,
    ) -> Optional[dict]:
        """Update Kalman filter with FRD measurement (supports capture_ts lag) or coast on blur."""
        if meas_frd is None:
            if self.pos is None or self.last_meas_ts is None:
                return None
            dt = now_s - self.last_meas_ts
            if dt <= 0.0 or dt > self.coast_timeout_s:
                if dt > max(self.coast_timeout_s * 3.0, 1.5):
                    self.reset()
                return None
            pred, _ = self._predict_state(self.pos, self.vel, self._cov, dt)
            return {
                "pos_frd": (round(pred[0], 3), round(pred[1], 3), round(pred[2], 3)),
                "vel_frd": self.vel,
                "coasting": True,
            }

        mx, my, mz = float(meas_frd[0]), float(meas_frd[1]), float(meas_frd[2])
        if not all(math.isfinite(v) for v in (mx, my, mz)) or max(abs(mx), abs(my), abs(mz)) > 1000.0:
            self.rejected_jumps += 1
            return None

        eff_ts = float(capture_ts) if capture_ts is not None else float(now_s)
        if self.pos is None or self.last_ts is None:
            self.pos = (round(mx, 3), round(my, 3), round(mz, 3))
            self.vel = (0.0, 0.0, 0.0)
            self._cov = [(0.15, 0.0, 0.5) for _ in range(3)]
            self.last_ts = now_s
            self.last_meas_ts = now_s
            self._save_snapshot(eff_ts)
            return {"pos_frd": self.pos, "vel_frd": self.vel, "coasting": False}

        # Roll back to matching buffered snapshot when capture_ts trails latest filter state
        base_ts = self.last_ts
        base_pos = self.pos
        base_vel = self.vel
        base_cov = list(self._cov)
        if capture_ts is not None and eff_ts < self.last_ts:
            best = None
            for entry in self._history:
                if entry[0] <= eff_ts and (now_s - entry[0]) <= 1.5:
                    best = entry
            if best is not None:
                base_ts, base_pos, base_vel, base_cov = best
            else:
                eff_ts = max(eff_ts, self.last_ts)

        dt = max(1e-3, min(1.0, eff_ts - base_ts)) if eff_ts >= base_ts else 1e-3
        pred_pos, pred_cov = self._predict_state(base_pos, base_vel, base_cov, dt)

        rx = mx - pred_pos[0]
        ry = my - pred_pos[1]
        rz = mz - pred_pos[2]
        jump = math.sqrt(rx * rx + ry * ry + rz * rz)
        if jump > self.max_jump_m and (now_s - base_ts) < 0.5:
            self.rejected_jumps += 1
            return {
                "pos_frd": (round(pred_pos[0], 3), round(pred_pos[1], 3), round(pred_pos[2], 3)),
                "vel_frd": self.vel,
                "coasting": True,
            }

        r2 = self.r_std * self.r_std
        resids = (rx, ry, rz)
        vmax = (5.0, 5.0, 3.0)
        upd_pos = []
        upd_vel = []
        upd_cov = []
        for idx in range(3):
            p00, p01, p11 = pred_cov[idx]
            innov_cov = max(1e-6, p00 + r2)
            k0 = p00 / innov_cov
            k1 = p01 / innov_cov
            xi = pred_pos[idx] + k0 * resids[idx]
            vi = max(-vmax[idx], min(vmax[idx], base_vel[idx] + k1 * resids[idx]))
            np00 = max(1e-6, (1.0 - k0) * p00)
            np01 = (1.0 - k0) * p01
            np11 = max(1e-6, p11 - k1 * p01)
            upd_pos.append(xi)
            upd_vel.append(vi)
            upd_cov.append((np00, np01, np11))

        # Project delayed capture update forward to now_s
        fwd_dt = max(0.0, min(0.5, now_s - eff_ts))
        if fwd_dt > 1e-4:
            final_pos, final_cov = self._predict_state(
                (upd_pos[0], upd_pos[1], upd_pos[2]),
                (upd_vel[0], upd_vel[1], upd_vel[2]),
                upd_cov,
                fwd_dt,
            )
        else:
            final_pos, final_cov = (upd_pos[0], upd_pos[1], upd_pos[2]), upd_cov

        self.pos = (round(final_pos[0], 3), round(final_pos[1], 3), round(final_pos[2], 3))
        self.vel = (round(upd_vel[0], 3), round(upd_vel[1], 3), round(upd_vel[2], 3))
        self._cov = final_cov
        self.last_ts = now_s
        self.last_meas_ts = now_s
        self._save_snapshot(now_s)
        return {"pos_frd": self.pos, "vel_frd": self.vel, "coasting": False}


class VelocityPIDController:
    """2D horizontal PID + feedforward + conditional anti-windup + acceleration slew-rate limiter."""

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
        self._d_err = (0.0, 0.0)
        self._prev_meas_ts = None

    def set_gains(
        self,
        kp: Optional[float] = None,
        ki: Optional[float] = None,
        kd: Optional[float] = None,
        max_speed: Optional[float] = None,
        max_accel: Optional[float] = None,
    ) -> None:
        """Runtime non-negative PID gain update with integrator reset when switching tuning."""
        if kp is not None and kp >= 0.0:
            self.kp = float(kp)
        if ki is not None and ki >= 0.0:
            self.ki = float(ki)
        if kd is not None and kd >= 0.0:
            self.kd = float(kd)
        if max_speed is not None and max_speed > 0.0:
            self.max_speed = float(max_speed)
        if max_accel is not None and max_accel > 0.0:
            self.max_accel = float(max_accel)

    def reset(self) -> None:
        self._int_x = 0.0
        self._int_y = 0.0
        self._prev_err = None
        self._prev_cmd = (0.0, 0.0)
        self._prev_ts = None
        self._d_err = (0.0, 0.0)
        self._prev_meas_ts = None

    def step(
        self,
        err_x: float,
        err_y: float,
        now_s: float,
        ff_vx: float = 0.0,
        ff_vy: float = 0.0,
        engaged: bool = True,
    ) -> Tuple[float, float]:
        if self._prev_ts is None:
            dt = 0.1
            dx, dy = 0.0, 0.0
            self._prev_meas_ts = now_s
        else:
            dt = max(0.02, min(0.5, now_s - self._prev_ts))
            if self._prev_err is not None and (abs(err_x - self._prev_err[0]) > 1e-6 or abs(err_y - self._prev_err[1]) > 1e-6):
                dt_m = max(0.04, min(0.5, now_s - (self._prev_meas_ts if self._prev_meas_ts is not None else self._prev_ts)))
                raw_dx = max(-5.0, min(5.0, (err_x - self._prev_err[0]) / dt_m))
                raw_dy = max(-5.0, min(5.0, (err_y - self._prev_err[1]) / dt_m))
                dx = 0.5 * self._d_err[0] + 0.5 * raw_dx
                dy = 0.5 * self._d_err[1] + 0.5 * raw_dy
                self._d_err = (dx, dy)
                self._prev_meas_ts = now_s
            else:
                dx = 0.85 * self._d_err[0]
                dy = 0.85 * self._d_err[1]
                self._d_err = (dx, dy)

        raw_vx = self.kp * err_x + self.ki * self._int_x + self.kd * dx + ff_vx
        raw_vy = self.kp * err_y + self.ki * self._int_y + self.kd * dy + ff_vy

        # Clamp total horizontal speed vector & freeze integrator when saturated or disengaged
        mag = math.hypot(raw_vx, raw_vy)
        saturated = mag > self.max_speed
        if saturated and mag > 1e-6:
            scale = self.max_speed / mag
            raw_vx *= scale
            raw_vy *= scale
        elif engaged:
            self._int_x = max(-1.5, min(1.5, self._int_x + err_x * dt))
            self._int_y = max(-1.5, min(1.5, self._int_y + err_y * dt))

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
