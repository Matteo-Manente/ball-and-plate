"""State estimation (one Kalman filter per axis) and PID controller with delay predictor.

Model of each axis (identified from the logs):   p'' = G * (u(t - tau) - u_eq)
  p   ball position (mm)            u    applied servo pulse width (us)
  G   gain (mm/s^2 per us)          tau  actuation + vision delay
The controller works in terms of "desired acceleration" and converts it to a pulse width with G,
so both axes (CH1 has about half the gain of CH0) have the same closed-loop dynamics.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np


class AxisKalman:
    """Position-velocity Kalman filter with a known input (the commanded acceleration)."""

    def __init__(self, measurement_noise, process_noise, outlier_threshold):
        self.r = measurement_noise ** 2
        self.qa = process_noise ** 2
        self.threshold = outlier_threshold
        self.x = None              # [p, v]
        self.P = None
        self.t = None
        self.rejects = 0

    def reset(self, p, t):
        self.x = np.array([p, 0.0])
        self.P = np.diag([self.r, 200.0 ** 2])
        self.t = t
        self.rejects = 0

    def predict(self, t, a):
        dt = t - self.t
        if dt <= 0:
            return
        F = np.array([[1, dt], [0, 1]])
        B = np.array([0.5 * dt * dt, dt])
        Q = self.qa * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt * dt]])
        self.x = F @ self.x + B * a
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def correct(self, z):
        S = self.P[0, 0] + self.r
        innov = z - self.x[0]
        if abs(innov) > self.threshold and self.rejects < 3:
            self.rejects += 1
            return False
        self.rejects = 0
        K = self.P[:, 0] / S
        self.x = self.x + K * innov
        self.P = self.P - np.outer(K, self.P[0, :])
        return True


@dataclass
class Output:
    pwm: tuple                 # command (us) for CH0, CH1
    accel: tuple               # desired acceleration (mm/s^2)
    estimate: tuple            # (px, py, vx, vy) at the time of the measurement
    predicted: tuple           # (px, py, vx, vy) at the time the command will take effect
    integral: tuple            # integral contribution (mm/s^2)
    measurement_rejected: bool


class Controller:
    def __init__(self, cfg, eeprom_center=(1535, 1205)):
        self.cfg = cfg
        c, s = cfg.control, cfg.estimation
        self.axes = (cfg.x, cfg.y)
        self.center = eeprom_center
        self.kf = [AxisKalman(s.measurement_noise_mm, s.process_noise_mm_s2, s.outlier_threshold_mm)
                   for _ in range(2)]
        self.history = deque(maxlen=200)   # (t_command, ax, ay) accelerations actually commanded
        self.integ = [0.0, 0.0]
        self.last_pwm = None
        self.t_last = None
        self.target = (0.0, 0.0)
        self.unstick = [0.0, 0.0]
        self._last_base = None
        self._n_steps = 0

    # acceleration acting on the ball at time t (command sent tau seconds earlier)
    def _active_accel(self, t, axis):
        tau = self.cfg.control.actuation_delay_s
        tc = t - tau
        a = 0.0
        for (tt, ax, ay) in self.history:
            if tt <= tc:
                a = ax if axis == 0 else ay
            else:
                break
        return a * self.cfg.estimation.model_trust

    def _propagate_model(self, p, v, t0, t1, axis, step=0.005):
        """Propagate p, v from t0 to t1 with the accelerations already commanded (Smith predictor)."""
        t = t0
        while t < t1 - 1e-9:
            dt = min(step, t1 - t)
            a = self._active_accel(t, axis)
            p += v * dt + 0.5 * a * dt * dt
            v += a * dt
            t += dt
        return p, v

    def reset(self, also_integral=False):
        """Forget the track (e.g. ball lost). The integral = learned level position, so it is kept."""
        for k in self.kf:
            k.x = None
        if also_integral:
            self.integ = [0.0, 0.0]
        self.history.clear()
        self.last_pwm = None
        self._last_base = None
        self.unstick = [0.0, 0.0]

    def level(self):
        """Pulse widths for a plate that is level "for the ball": estimated level position corrected by the integral."""
        return tuple(self._pwm_from_accel(i, -self.integ[i]) for i in range(2))

    def _pwm_from_accel(self, i, a):
        ax = self.axes[i]
        u = ax.pwm_level + a / ax.gain
        lo, hi = self.center[i] - ax.limit_us, self.center[i] + ax.limit_us
        return min(hi, max(lo, u))

    def step(self, t_measurement, pos_mm, t_now) -> Output:
        c = self.cfg.control
        rejected = False
        estimate, pred, acc = [], [], []
        for i in range(2):
            kf = self.kf[i]
            if pos_mm is not None:
                if kf.x is None:
                    kf.reset(pos_mm[i], t_measurement)
                else:
                    kf.predict(t_measurement, self._active_accel(t_measurement, i))
                    if not kf.correct(pos_mm[i]):
                        rejected = True
            elif kf.x is not None:
                kf.predict(t_measurement, self._active_accel(t_measurement, i))
            p, v = kf.x
            estimate.append((p, v))
            # time at which the new command will start to act
            t_eff = t_now + c.actuation_delay_s
            pp, vp = self._propagate_model(p, v, t_measurement, t_eff, i)
            pred.append((pp, vp))

        dt = 0.0 if self.t_last is None else min(0.1, max(0.0, t_now - self.t_last))
        self.t_last = t_now
        pwm, base = [], []
        for i in range(2):
            pp, vp = pred[i]
            e = pp - self.target[i]
            # conditional integral: only near the target and when not saturated
            # total ball speed, not the speed along this axis: a diagonal throw must pause both integrals
            slow = (c.integral_max_speed_mm_s <= 0
                    or math.hypot(estimate[0][1], estimate[1][1]) < c.integral_max_speed_mm_s)
            if abs(e) < c.integral_zone_mm and abs(e) > c.deadband_mm and slow:
                self.integ[i] += c.ki * e * dt
            lim_i = c.integral_max_mm_s2
            self.integ[i] = max(-lim_i, min(lim_i, self.integ[i]))
            a = -c.kp * e - c.kd * vp - self.integ[i]
            # friction compensation: push towards the target only when the ball is almost still
            comp = 0.0
            if c.friction_comp_mm_s2 > 0 and abs(e) > c.deadband_mm:
                f = min(1.0, (abs(e) - c.deadband_mm) / max(c.friction_ramp_mm, 1e-6))
                # measured (Kalman) velocity, not the predicted one: when the ball is stuck, the predictor
                # believes it is already moving because of the commanded tilt
                w = max(0.0, 1.0 - abs(estimate[i][1]) / c.friction_still_speed_mm_s)
                comp = -math.copysign(c.friction_comp_mm_s2 * f * w, e)
            a = max(-c.accel_max_mm_s2, min(c.accel_max_mm_s2, a + comp))
            u = self._pwm_from_accel(i, a)
            ax = self.axes[i]
            # unstick: ball still far from the target -> tilt beyond the normal limit, growing over
            # time; as soon as the ball moves the extra goes back to zero
            e_meas = estimate[i][0] - self.target[i]
            if (c.unstick_extra_us > 0 and abs(e_meas) > c.unstick_distance_mm
                    and abs(estimate[i][1]) < c.unstick_speed_mm_s):
                self.unstick[i] = min(c.unstick_extra_us, self.unstick[i] + c.unstick_ramp_us_s * dt)
            else:
                self.unstick[i] = 0.0
            if self.unstick[i] > 0:
                # sign of the command that pushes the ball towards the target (G < 0: sign of e)
                u += math.copysign(self.unstick[i], -e_meas / ax.gain)
            if self._last_base is not None:
                du = u - self._last_base[i]
                u = self._last_base[i] + max(-c.max_step_us, min(c.max_step_us, du))
            lim = min(ax.limit_us + self.unstick[i], ax.limit_max_us, c.firmware_limit_us)
            lo, hi = self.center[i] - lim, self.center[i] + lim
            u = min(hi, max(lo, u))
            base.append(u)
            # part of the command beyond the normal limit (unstick): like the dither, it is not fed to
            # the predictor
            u_norm = min(self.center[i] + ax.limit_us, max(self.center[i] - ax.limit_us, u))
            # Acceleration expected on the ball after saturation (used by the predictor).
            # The integral estimates the offset b of the level position: a_true = G*(u - u_eq) + b, b ~ integ.
            # The dither is not fed to the predictor: its mean is zero, it only breaks static friction.
            # The friction compensation is "eaten" by friction: like the dither, it is not fed to the
            # predictor (otherwise it would predict a motion that the still ball does not make).
            acc.append((u_norm - ax.pwm_level) * ax.gain + self.integ[i] - comp)
            if c.dither_us > 0:
                if c.dither_hz > 0:
                    phase = 2 * math.pi * c.dither_hz * t_now + (math.pi / 2 if i else 0)
                    s = math.copysign(1.0, math.sin(phase))
                else:
                    # sign alternates every frame (15 Hz at 30 fps), axes in antiphase
                    s = 1.0 if (self._n_steps + i) % 2 == 0 else -1.0
                u = min(hi, max(lo, u + c.dither_us * s))
            pwm.append(int(round(u)))
        self._n_steps += 1
        self._last_base = tuple(base)
        self.last_pwm = tuple(pwm)
        self.history.append((t_now, acc[0], acc[1]))
        return Output(pwm=tuple(pwm), accel=tuple(acc),
                      estimate=(estimate[0][0], estimate[1][0], estimate[0][1], estimate[1][1]),
                      predicted=(pred[0][0], pred[1][0], pred[0][1], pred[1][1]),
                      integral=tuple(self.integ), measurement_rejected=rejected)
