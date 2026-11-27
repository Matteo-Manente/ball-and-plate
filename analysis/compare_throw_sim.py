"""Thrown-ball starts in simulation: effect of pausing the integral while the ball moves fast.

Usage:  python -B analysis/compare_throw_sim.py
The ball enters the plate near the edge already moving (150-250 mm/s), like with balance.py --on-sight.
Same "cardboard" plant (high friction), level offsets and seeds for every variant of
control.integral_max_speed_mm_s (0 = off, the current behaviour).
"""
import copy
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bp.config import load  # noqa: E402
from simulate import simulate  # noqa: E402

base = load()
eq = (base.x.pwm_level, base.y.pwm_level)
# (start position mm, initial speed mm/s)
throws = [((-55, -55), (150, 170)), ((60, -50), (-200, 120)), ((-20, 75), (60, -230)),
          ((70, 20), (-210, 40)), ((-65, 30), (180, -90)), ((40, 60), (-120, -200))]
level_offsets = [(0, 0), (-25, 25), (30, -30)]
plant = dict(G=(-2.05, -1.75), backlash=(4, 12), camera_delay=0.040, noise=0.03,
             static_friction=80.0, rolling_resistance=30.0, unevenness=25.0)
variants = {"off (current)": 0.0, "20 mm/s": 20.0, "40 mm/s": 40.0, "80 mm/s": 80.0}

print(f"{'integral pause above':22s} {'5-15 s median':>13s} {'<2mm':>5s} {'15-30 s median':>14s} {'<2mm':>5s}"
      f" {'exits':>5s}")
for name, vmax in variants.items():
    cfg = copy.deepcopy(base)
    cfg.control.integral_max_speed_mm_s = vmax
    early, early2, late, late2, exits = [], [], [], [], 0
    for k, (dx, dy) in enumerate(level_offsets):
        for s, (p0, v0) in enumerate(throws):
            tr, oc = simulate(cfg, p0=p0, v0=v0, duration=30.0, seed=10 * k + s,
                              u_eq=(eq[0] + dx, eq[1] + dy), **plant)
            if oc != "ok":
                exits += 1
                continue
            a = np.array(tr)
            r = np.hypot(a[:, 1], a[:, 2])
            m1 = (a[:, 0] > 5) & (a[:, 0] <= 15)
            m2 = a[:, 0] > 15
            early.append(np.median(r[m1])); early2.append(np.mean(r[m1] < 2))
            late.append(np.median(r[m2])); late2.append(np.mean(r[m2] < 2))
    print(f"{name:22s} {np.mean(early):10.2f} mm {np.mean(early2):5.0%} {np.mean(late):11.2f} mm {np.mean(late2):5.0%}"
          f" {exits:5d}", flush=True)
