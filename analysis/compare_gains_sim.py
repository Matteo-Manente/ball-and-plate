"""Compare a few controller variants in simulation on the "cardboard" plant (high friction).

Usage:  python -B analysis/compare_gains_sim.py
Each variant changes config.json values; same plant, starting points and seeds for all.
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
starts = [(-93, -95), (93, -96), (66, 94), (-90, 60)]
level_offsets = [(0, 0), (-25, 25), (30, -30)]
plant = dict(G=(-2.05, -1.75), backlash=(4, 12), camera_delay=0.040, noise=0.03,
             static_friction=80.0, rolling_resistance=30.0, unevenness=25.0)
variants = {
    "current (kp24 kd8 ki1.5)": {},
    "kp 30": dict(kp=30.0),
    "ki 3": dict(ki=3.0),
    "kp 30 + kd 9": dict(kp=30.0, kd=9.0),
    "friction comp 80": dict(friction_comp_mm_s2=80.0),
}
for name, changes in variants.items():
    cfg = copy.deepcopy(base)
    for k, v in changes.items():
        setattr(cfg.control, k, v)
    med, p90, e2, du, exits = [], [], [], [], 0
    for k, (dx, dy) in enumerate(level_offsets):
        for s, p0 in enumerate(starts):
            tr, oc = simulate(cfg, p0=p0, duration=30.0, seed=10 * k + s, u_eq=(eq[0] + dx, eq[1] + dy), **plant)
            if oc != "ok":
                exits += 1
                continue
            a = np.array(tr)
            m = a[:, 0] > 5
            r = np.hypot(a[m, 1], a[m, 2])
            med.append(np.median(r)); p90.append(np.percentile(r, 90)); e2.append(np.mean(r < 2))
            du.append(np.median(np.abs(np.diff(a[m, 3:5], axis=0))))
    print(f"{name:26s} median {np.mean(med):4.2f} mm  p90 {np.mean(p90):4.2f} mm  within 2 mm {np.mean(e2):4.0%}"
          f"  command change {np.mean(du):4.1f} us/frame  exits {exits}", flush=True)
