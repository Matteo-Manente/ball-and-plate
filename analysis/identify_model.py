"""Identification of the ball-plate model from the logs of the first experiments.

Reads (READ ONLY) the bilanciamento_v022_*.json logs written by the earlier test tool and estimates,
for each axis:
  - the effective delay between applied pulse width and ball acceleration;
  - the gain (acceleration per us of deviation from the level pulse width);
  - the level pulse width (plate level "as seen by the ball").

Log coordinates: "rectified px" (830 x 660 between the marker centres), about 3.55 units per mm.
Everything is converted to mm here.

These values (identified_model_old_logs.json; y axis pointing down) were superseded by the runs with
ARM DIRECT: see identify_from_logs.py and config.json. The old logs are not in the repository.

Usage:  python analysis/identify_model.py [folder with the logs]   (default: BALL_PLATE_OLD_LOGS or old_logs/)
"""
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np

ORIGINAL = Path(os.environ.get("BALL_PLATE_OLD_LOGS", "old_logs"))
UNITS_PER_MM = 3.55


def load(path):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    if d.get("preview") or not d.get("samples"):
        return None
    s = d["samples"]
    rows = []
    for r in s:
        a = r.get("actual")
        if a is None or r.get("captureTime") is None or r.get("x") is None:
            continue
        rows.append((r["captureTime"], r["raw"][0] if r.get("raw") else r["x"],
                     r["raw"][1] if r.get("raw") else r["y"], a[0], a[1]))
    if len(rows) < 60:
        return None
    arr = np.array(rows, dtype=float)
    arr[:, 1:3] /= UNITS_PER_MM
    arr[:, 0] -= arr[0, 0]
    return arr


def derivatives(t, p, half=4):
    """Velocity and acceleration from a local 2nd-order polynomial fit."""
    n = len(t)
    v = np.full(n, np.nan)
    a = np.full(n, np.nan)
    for i in range(half, n - half):
        tt = t[i - half:i + half + 1] - t[i]
        if tt[-1] - tt[0] > (2 * half + 2) / 30.0:  # gaps in the data
            continue
        c = np.polyfit(tt, p[i - half:i + half + 1], 2)
        v[i] = c[1]
        a[i] = 2 * c[0]
    return v, a


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else ORIGINAL
    files = sorted(glob.glob(str(folder / "bilanciamento_v022_*.json")))
    data = [x for x in (load(f) for f in files) if x is not None]
    print(f"usable logs: {len(data)} of {len(files)}")
    delays = np.arange(0, 0.42, 0.02)
    results = {}
    for axis, col_p, col_u in (("X (CH0)", 1, 3), ("Y (CH1)", 2, 4)):
        best = []
        for d in delays:
            A, b = [], []
            for arr in data:
                t = arr[:, 0]
                v, acc = derivatives(t, arr[:, col_p])
                u_del = np.interp(t - d, t, arr[:, col_u], left=np.nan)
                ok = np.isfinite(acc) & np.isfinite(u_del) & (np.abs(v) > 4.0)  # ball moving
                A.append(np.column_stack([u_del[ok], np.ones(ok.sum())]))
                b.append(acc[ok])
            A = np.vstack(A)
            b = np.concatenate(b)
            coef, res, *_ = np.linalg.lstsq(A, b, rcond=None)
            pred = A @ coef
            r2 = 1 - np.sum((b - pred) ** 2) / np.sum((b - b.mean()) ** 2)
            best.append((r2, d, coef[0], -coef[1] / coef[0], len(b)))
        best.sort(reverse=True)
        r2, d, k, u0, n = best[0]
        results[axis] = dict(delay_s=d, gain_mm_s2_per_us=k, pwm_level=u0, r2=r2, samples=n)
        print(f"\n{axis}: best delay {d*1000:.0f} ms, R2={r2:.3f}, samples={n}")
        print(f"   accel = {k:+.3f} mm/s^2 per us * (PWM - {u0:.1f})")
        for r2_, d_, k_, u0_, _ in sorted(best, key=lambda m: m[1]):
            print(f"   delay {d_*1000:4.0f} ms  R2={r2_:.3f}  k={k_:+.3f}  u0={u0_:.1f}")

    # Static friction: how often the ball is still with the plate away from level
    print("\nBall still (|v|<2 mm/s) as a function of the pulse-width deviation from level:")
    for axis, col_p, col_u in (("X", 1, 3), ("Y", 2, 4)):
        u0 = results[f"{axis} (CH{col_u-3})"]["pwm_level"]
        tot = {}
        for arr in data:
            v, _ = derivatives(arr[:, 0], arr[:, col_p])
            dev = np.abs(arr[:, col_u] - u0)
            for lo, hi in ((0, 10), (10, 20), (20, 35), (35, 60), (60, 200)):
                sel = np.isfinite(v) & (dev >= lo) & (dev < hi)
                f = tot.setdefault((lo, hi), [0, 0])
                f[0] += int(np.sum(sel & (np.abs(v) < 2)))
                f[1] += int(np.sum(sel))
        print("  " + axis + ": " + "  ".join(f"{lo}-{hi}us: {a/b*100:4.0f}% (n={b})" for (lo, hi), (a, b) in tot.items() if b))

    out = Path(__file__).with_name("identified_model_old_logs.json")
    out.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print("\nsaved", out)


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    main()
