"""Identification of G, delay and level position from balance.py logs (ARM DIRECT commands).

Usage:  python analysis/identify_from_logs.py [log/xxx_active.jsonl ...]   (no argument: the latest)
"""
import glob, json, sys
from pathlib import Path
sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from identify_model import derivatives
files = sys.argv[1:] or [sorted(glob.glob("log/*_active.jsonl"))[-1]]
blocks = []
for f in files:
    r = [json.loads(l) for l in open(f, encoding="utf-8")]
    r = [x for x in r if "t" in x and x.get("pos")]
    tf = np.array([x["t_frame"] for x in r]); tc = tf + np.array([x["lat_ms"] for x in r]) / 1000
    blocks.append((tf - tf[0], tc - tf[0], np.array([x["pos"] for x in r]), np.array([x["pwm"] for x in r], float)))
for i, name in enumerate(("X (CH0)", "Y (CH1)")):
    best = []
    for d in np.arange(0.0, 0.25, 0.01):
        A, b = [], []
        for tf, tc, p, u in blocks:
            v, acc = derivatives(tf, p[:, i], half=3)
            # pulse width in force at time tf-d (step command from time tc)
            idx = np.searchsorted(tc, tf - d, side="right") - 1
            ok = np.isfinite(acc) & (idx >= 0) & (np.abs(v) > 3)
            A.append(np.column_stack([u[idx[ok], i], np.ones(ok.sum())])); b.append(acc[ok])
        A = np.vstack(A); b = np.concatenate(b)
        c, *_ = np.linalg.lstsq(A, b, rcond=None); pr = A @ c
        best.append((1 - ((b - pr) ** 2).sum() / ((b - b.mean()) ** 2).sum(), d, c[0], -c[1] / c[0], len(b)))
    best.sort(reverse=True)
    r2, d, G, ueq, n = best[0]
    print(f"{name}: delay {d*1000:.0f} ms  G={G:+.2f} mm/s^2/us  level {ueq:.0f} us  R2={r2:.2f}  n={n}")
