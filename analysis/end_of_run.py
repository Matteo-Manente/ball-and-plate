"""What happens at the end of a run: ramp to the final position, servos off, 3 s of observation.

Usage:  python -B analysis/end_of_run.py log/<file>_active.jsonl
For every half second it prints the ball position, the applied command and the plate tilt measured from
the markers (X from h, Y from w, in px). If the tilt changes after switch-off, the plate is settling.
"""
import json
import sys

import numpy as np

R = [json.loads(l) for l in open(sys.argv[1], encoding="utf-8")]
F = [r for r in R if r.get("phase") == "end"]
if not F:
    sys.exit("No end-of-run records in this log")
print("final destination:", F[0]["destination"])


def tilt(r):
    c = r.get("centers_px")
    if not c or len(c) != 4:
        return np.nan, np.nan
    C = {int(k): v for k, v in c.items()}
    return (C[3][1] - C[0][1]) - (C[2][1] - C[1][1]), (C[1][0] - C[0][0]) - (C[2][0] - C[3][0])


t_off = next((r["t_end"] for r in F if r["servos_off"]), None)
for t0 in np.arange(0, F[-1]["t_end"] + 0.5, 0.5):
    S = [r for r in F if t0 <= r["t_end"] < t0 + 0.5]
    if not S:
        continue
    P = np.array([r["pos"] for r in S if r["pos"]]) if any(r["pos"] for r in S) else None
    h, w = np.nanmean([tilt(r) for r in S], axis=0)
    state = "off" if S[0]["servos_off"] else "on"
    pos = f"({P[:, 0].mean():+6.1f}, {P[:, 1].mean():+6.1f}) mm" if P is not None else "not seen"
    print(f"t {t0:4.1f}-{t0 + 0.5:4.1f} s  servos {state:3s}  ball {pos}  applied {S[-1]['applied']}"
          f"  tilt X {h:6.1f}  Y {w:6.1f} px")
if t_off is not None:
    print(f"servos switched off at t = {t_off:.2f} s")
