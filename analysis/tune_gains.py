"""Grid search of the controller gains on the simulator (difficult scenarios).

The output of the first search is in tune_gains_output.txt.
"""
import copy, itertools, sys
from pathlib import Path
sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from bp.config import load
from simulate import simulate, metrics

base = load()
scenarios = {"nom": {}, "slow": dict(tau_servo=0.07, camera_delay=0.06), "G-35": dict(G=(-1.5, -0.7)),
             "friction": dict(backlash=(8, 24), static_friction=60.0)}
starts = [(60, -40), (-70, 30), (0, 75), (-50, -60)]
res = []
for kp, kd, ki, dith in itertools.product([7, 9, 12, 15], [4, 5, 6.5], [2, 4, 7], [0, 6]):
    cfg = copy.deepcopy(base)
    c = cfg.control; c.kp, c.kd, c.ki, c.dither_us = kp, kd, ki, dith
    fail, settle = 0, []
    det = {}
    for name, kw in scenarios.items():
        ms = [metrics(*simulate(cfg, p0=p, seed=s, duration=16, **kw)) for s, p in enumerate(starts)]
        ok = [m for m in ms if m["outcome"] == "ok"]
        fail += len(ms) - len(ok)
        det[name] = np.mean([m["rms_last10"] for m in ok]) if ok else 99
        settle += [m["within2mm_after_s"] for m in ok]
    score = sum(det.values()) + 5 * fail + 0.1 * np.median(settle)
    res.append((score, kp, kd, ki, dith, fail, det, np.median(settle)))
    print(f"kp={kp:4} kd={kd:4} ki={ki:3} dith={dith}  fail={fail} " + " ".join(f"{k}={v:.2f}" for k, v in det.items()) + f"  t2mm={np.median(settle):.1f}  score={score:.2f}", flush=True)
res.sort(key=lambda r: r[0])
print("\nBEST:")
for r in res[:8]:
    print(r)
