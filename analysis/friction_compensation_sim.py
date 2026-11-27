"""Simulated comparison of friction compensation values (control.friction_comp_mm_s2).

"Cardboard" plant: re-measured gains, high static friction and rolling resistance, true level position
shifted with respect to config.json (as in the real runs, where it varies by +-40 us).
Usage:  python -B analysis/friction_compensation_sim.py [values...]     e.g. 0 40 60 80
"""
import copy
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bp.config import load  # noqa: E402
from simulate import simulate  # noqa: E402

values = [float(v) for v in sys.argv[1:]] or [0.0, 40.0, 60.0, 80.0]
base = load()
eq = (base.x.pwm_level, base.y.pwm_level)
starts = [(-93, -95), (93, -96), (66, 94), (-90, 60), (95, 0), (0, -95)]
level_offsets = [(0, 0), (-25, 25), (30, -30)]      # true level - level in config (us)
plant = dict(G=(-2.05, -1.75), backlash=(4, 12), camera_delay=0.040, noise=0.05,
             static_friction=80.0, rolling_resistance=30.0, unevenness=25.0)

print(f"config: kp {base.control.kp} kd {base.control.kd} ki {base.control.ki} "
      f"dither {base.control.dither_us} us; plant {plant}")
for comp in values:
    cfg = copy.deepcopy(base)
    cfg.control.friction_comp_mm_s2 = comp
    med, e2, e4, arrival, mx, exits = [], [], [], [], [], 0
    for k, (dx, dy) in enumerate(level_offsets):
        for s, p0 in enumerate(starts):
            tr, oc = simulate(cfg, p0=p0, duration=30.0, seed=10 * k + s,
                              u_eq=(eq[0] + dx, eq[1] + dy), **plant)
            if oc != "ok":
                exits += 1
                continue
            a = np.array(tr)
            t, r = a[:, 0], np.hypot(a[:, 1], a[:, 2])
            m = t > 10
            med.append(np.median(r[m])); e2.append((r[m] < 2).mean()); e4.append((r[m] < 4).mean())
            mx.append(r[m].max())
            inside = np.flatnonzero(r < 3)
            arrival.append(t[inside[0]] if len(inside) else 30.0)
    print(f"compensation {comp:4.0f} mm/s^2: median error (t>10 s) {np.mean(med):4.2f} mm, within 2 mm "
          f"{100 * np.mean(e2):3.0f}%, within 4 mm {100 * np.mean(e4):3.0f}%, max {np.max(mx):4.1f} mm, "
          f"first arrival within 3 mm {np.median(arrival):4.1f} s (median), exits {exits}")
