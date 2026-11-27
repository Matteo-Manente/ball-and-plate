"""Ball & plate simulator, used to tune the controller without hardware.

Model of each axis:
  - ARM DIRECT firmware: max step 60 us every 20 ms, PCA9685 output updated at the next PWM cycle;
  - servo: first order (time constant tau_servo) + backlash (dead band) in the linkage;
  - ball: p'' = G_true*(servo - u_eq_true) + surface unevenness - rolling friction,
    with static friction (it stays still below a threshold push);
  - camera: 30 fps, exposure->reception delay, measurement noise; processing ~17 ms.

Usage:  python simulate.py           (nominal scenario + robustness test)
        python simulate.py --plot    (also saves a PNG plot of the nominal scenario)
"""
from __future__ import annotations

import argparse
import math
import sys

import numpy as np

sys.dont_write_bytecode = True
from bp.config import load
from bp.controller import Controller


class Plant:
    def __init__(self, cfg, rng, G=(-2.3, -1.1), u_eq=(1540, 1215), backlash=(4, 12), tau_servo=0.035,
                 static_friction=35.0, camera_delay=0.040, noise=0.15, unevenness=25.0,
                 rolling_resistance=0.0, trap=None):
        self.cfg, self.rng = cfg, rng
        self.G, self.u_eq, self.backlash = G, u_eq, backlash
        self.tau_servo, self.a_stat = tau_servo, static_friction
        self.a_roll = rolling_resistance     # constant rolling resistance (mm/s^2), e.g. cardboard
        # trap=(y_min, threshold): beyond y_min a still ball restarts only above this push (mm/s^2),
        # like the spot near the top edge of the glued cardboard
        self.trap = trap
        self.D_c, self.noise = camera_delay, noise
        self.center = (1535, 1205)
        self.target = list(self.center)      # command received by the firmware
        self.fw = list(self.center)          # firmware output (after the max step)
        self.pca = list(self.center)         # actual pulse (updated every 20 ms)
        self.servo = [float(c) for c in self.center]
        self.link = [float(c) for c in self.center]   # position after the backlash
        self.p = np.zeros(2); self.v = np.zeros(2)
        # field of surface unevenness (small local slopes, mm/s^2)
        k = rng.normal(size=(2, 6)); ph = rng.uniform(0, 2 * np.pi, size=(2, 6))
        self.bumps = (k, ph, unevenness)

    def _uneven(self, p):
        k, ph, amp = self.bumps
        out = np.zeros(2)
        for i in range(2):
            out[i] = amp / 6 * sum(math.sin(k[i, j] * p[0] / 25 + 1.3 * k[(i + 1) % 2, j] * p[1] / 25 + ph[i, j]) for j in range(6))
        return out

    def command(self, us):
        self.target = list(us)
        for i in range(2):
            d = max(-60, min(60, self.target[i] - self.fw[i])); self.fw[i] += d

    def tick_fw(self):
        for i in range(2):
            d = max(-60, min(60, self.target[i] - self.fw[i])); self.fw[i] += d

    def update_pca(self):
        self.pca = list(self.fw)

    def integrate(self, dt):
        for i in range(2):
            self.servo[i] += (self.pca[i] - self.servo[i]) * dt / self.tau_servo
            g = self.backlash[i] / 2
            if self.servo[i] > self.link[i] + g: self.link[i] = self.servo[i] - g
            elif self.servo[i] < self.link[i] - g: self.link[i] = self.servo[i] + g
        a = np.array([self.G[i] * (self.link[i] - self.u_eq[i]) for i in range(2)]) + self._uneven(self.p)
        sp = np.linalg.norm(self.v)
        threshold = self.a_stat
        if self.trap and self.p[1] > self.trap[0]:
            threshold = max(threshold, self.trap[1])
        if sp < 1.0 and np.linalg.norm(a) < threshold:
            self.v[:] = 0; return
        a -= 0.4 * self.v                       # viscous rolling friction
        if sp > 1e-6:
            a -= self.a_roll * self.v / sp         # constant rolling resistance
        self.p += self.v * dt + 0.5 * a * dt * dt
        self.v += a * dt

    def measure(self):
        return tuple(self.p + self.rng.normal(scale=self.noise, size=2))


def simulate(cfg, p0=(60.0, -40.0), duration=20.0, seed=1, v0=(0.0, 0.0), **plant):
    rng = np.random.default_rng(seed)
    pl = Plant(cfg, rng, **plant)
    pl.p = np.array(p0, float)
    pl.v = np.array(v0, float)     # initial speed, e.g. a ball rolled or thrown onto the plate
    ctl = Controller(cfg, eeprom_center=pl.center)
    dt = 0.001
    frame_dt = 1 / 30
    next_frame, next_pca, next_fw = 0.0, 0.0, 0.0
    in_flight = []      # (t_delivery, kind, data)
    trace = []
    t = 0.0
    while t < duration:
        if t >= next_frame:
            # frame exposed now, received D_c later, command ready 17 ms after reception
            m = pl.measure()
            t_rx = t + pl.D_c
            in_flight.append((t_rx + 0.017, "frame", (t_rx, m, pl.p.copy())))
            next_frame += frame_dt
        for item in [x for x in in_flight if x[0] <= t]:
            in_flight.remove(item)
            _, kind, data = item
            if kind == "frame":
                t_rx, m, true_pos = data
                if np.max(np.abs(m)) > cfg.geometry.exit_radius_mm:
                    return trace, "off plate"
                out = ctl.step(t_rx, m, t)
                in_flight.append((t + 0.003, "set", out.pwm))
                trace.append((t, *true_pos, *out.pwm, *out.predicted[:2]))
            elif kind == "set":
                pl.command(data)
        if t >= next_fw:
            pl.tick_fw(); next_fw += 0.02
        if t >= next_pca:
            pl.update_pca(); next_pca += 0.02
        pl.integrate(dt)
        t += dt
    return trace, "ok"


def metrics(trace, outcome):
    a = np.array(trace)
    if outcome != "ok" or len(a) == 0:
        return dict(outcome=outcome)
    r = np.hypot(a[:, 1], a[:, 2])
    t = a[:, 0]
    last = r[t > t[-1] - 10]
    # time after which the ball stays within 2 mm
    outside = np.flatnonzero(r > 2.0)
    t_settle = t[outside[-1]] if len(outside) and outside[-1] < len(t) - 1 else (t[-1] if len(outside) else 0.0)
    return dict(outcome=outcome, rms_last10=float(np.sqrt(np.mean(last ** 2))), max_last10=float(last.max()),
                within2mm_after_s=float(t_settle), pwm_x=(int(a[:, 3].min()), int(a[:, 3].max())),
                pwm_y=(int(a[:, 4].min()), int(a[:, 4].max())))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--config")
    args = ap.parse_args()
    cfg = load(args.config)

    print("Nominal scenario:")
    tr, oc = simulate(cfg)
    print("  ", metrics(tr, oc))

    print("Robustness (8 starting points x plant variants):")
    variants = {
        "nominal": {},
        "camera delay +40 ms": dict(camera_delay=0.080),
        "slow servo": dict(tau_servo=0.07),
        "gain -35%": dict(G=(-1.5, -0.7)),
        "gain +35%": dict(G=(-3.1, -1.5)),
        "level off by 15 us": dict(u_eq=(1555, 1200)),
        "double backlash + high friction": dict(backlash=(8, 24), static_friction=60.0),
    }
    starts = [(60, -40), (-70, 30), (0, 75), (-50, -60), (80, 0), (30, 30), (-20, 10), (65, 65)]
    for name, kw in variants.items():
        res = [metrics(*simulate(cfg, p0=p, seed=s, **kw)) for s, p in enumerate(starts)]
        ok = [r for r in res if r["outcome"] == "ok"]
        if ok:
            print(f"  {name:32s} succeeded {len(ok)}/{len(res)}  RMS last 10 s {np.mean([r['rms_last10'] for r in ok]):5.2f} mm"
                  f"  max {max(r['max_last10'] for r in ok):5.2f} mm  within 2 mm after {np.median([r['within2mm_after_s'] for r in ok]):5.1f} s (median)")
        else:
            print(f"  {name:32s} succeeded 0/{len(res)}")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        a = np.array(simulate(cfg)[0])
        fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        ax[0].plot(a[:, 0], a[:, 1], label="x"); ax[0].plot(a[:, 0], a[:, 2], label="y"); ax[0].set_ylabel("ball position [mm]"); ax[0].legend()
        ax[1].plot(a[:, 0], a[:, 3], label="CH0"); ax[1].set_ylabel("servo command [µs]"); ax[1].legend()
        ax[2].plot(a[:, 0], a[:, 4], label="CH1", color="C1"); ax[2].set_ylabel("servo command [µs]"); ax[2].legend(); ax[2].set_xlabel("time [s]")
        fig.suptitle("Simulated run")
        fig.savefig("simulation.png", dpi=110)
        print("saved simulation.png")


if __name__ == "__main__":
    main()
