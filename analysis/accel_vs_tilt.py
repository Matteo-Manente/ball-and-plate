"""Comparison: is the ball acceleration explained better by the pulse width or by the tilt measured from the markers?

Reads the logs of the first experiments (see identify_model.py).
"""
import glob, json, sys
from pathlib import Path
import numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).parent))
from identify_model import ORIGINAL, UNITS_PER_MM, derivatives


def load(path):
    d = json.load(open(path, encoding="utf-8"))
    if d.get("preview") or not d.get("samples"): return None
    rows = []
    for r in d["samples"]:
        tl = r.get("refinedTilt") or r.get("tilt")
        if r.get("actual") is None or tl is None or r.get("raw") is None or r.get("captureTime") is None: continue
        rows.append((r["captureTime"], r["raw"][0], r["raw"][1], r["actual"][0], r["actual"][1], tl[0], tl[1]))
    if len(rows) < 60: return None
    a = np.array(rows, float); a[:, 1:3] /= UNITS_PER_MM; a[:, 0] -= a[0, 0]; return a


data = [x for x in map(load, sorted(glob.glob(str(ORIGINAL / "bilanciamento_v022_*.json")))) if x is not None]
print("logs:", len(data))
for name, cp, cu, ct in (("X", 1, 3, 5), ("Y", 2, 4, 6)):
    for label, col, d in (("PWM", cu, 0.06 if name == "X" else 0.04), ("marker tilt", ct, 0.0), ("marker tilt", ct, 0.03)):
        A, b = [], []
        for arr in data:
            t = arr[:, 0]; v, acc = derivatives(t, arr[:, cp])
            u = np.interp(t - d, t, arr[:, col], left=np.nan)
            ok = np.isfinite(acc) & np.isfinite(u) & (np.abs(v) > 4)
            A.append(np.column_stack([u[ok], np.ones(ok.sum())])); b.append(acc[ok])
        A = np.vstack(A); b = np.concatenate(b)
        c, *_ = np.linalg.lstsq(A, b, rcond=None); p = A @ c
        r2 = 1 - ((b - p) ** 2).sum() / ((b - b.mean()) ** 2).sum()
        print(f"{name} from {label:11s} delay {d*1000:3.0f} ms: R2={r2:.3f} k={c[0]:+.3f} zero={-c[1]/c[0]:.2f}")
    # pulse width -> tilt relation (backlash)
    allu = np.concatenate([a[:, cu] for a in data]); allt = np.concatenate([a[:, ct] for a in data])
    c = np.polyfit(allu, allt, 1); res = allt - np.polyval(c, allu)
    print(f"{name}: tilt = {c[0]:+.4f}*PWM + ..., RMS residual {res.std():.2f} (equivalent to {res.std()/abs(c[0]):.1f} us)")
