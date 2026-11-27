"""Summary statistics of one or more active runs, for comparing configurations.

Usage:  python -B analysis/run_stats.py log/<run1>.jsonl [log/<run2>.jsonl ...]
For each run, from t = 5 s to the end of the run: median and 90th percentile of the distance from the
target, share of frames within 2 and 4 mm, RMS per axis, dominant oscillation frequency per axis and the
median command change per frame.
"""
import json
import sys

import numpy as np

print(f"{'run':24s} {'kp':>4s} {'kd':>4s} {'ki':>4s} {'dith':>4s} {'median':>6s} {'p90':>5s} {'<2mm':>5s} {'<4mm':>5s}"
      f" {'rms x':>5s} {'rms y':>5s} {'f x':>5s} {'f y':>5s} {'du':>4s}")
for f in sys.argv[1:]:
    R = [json.loads(l) for l in open(f, encoding="utf-8")]
    head = next(r for r in R if r.get("type") == "header")
    c = head["config"]["control"]
    duration = head["args"]["duration"]
    r = [x for x in R if "t" in x and x.get("pos") and 5.0 <= x["t"] <= duration]
    t = np.array([x["t"] for x in r]); p = np.array([x["pos"] for x in r]); b = np.array([x["target"] for x in r])
    u = np.array([x["pwm"] for x in r], float)
    e = p - b; d = np.hypot(*e.T)
    freqs = []
    for i in range(2):
        tt = np.arange(t[0], t[-1], 1 / 30); y = np.interp(tt, t, e[:, i]); y -= y.mean()
        sp = np.abs(np.fft.rfft(y * np.hanning(len(y)))); fr = np.fft.rfftfreq(len(y), 1 / 30)
        k = (fr > 0.1) & (fr < 5); freqs.append(fr[k][np.argmax(sp[k])])
    du = np.median(np.abs(np.diff(u, axis=0)))
    name = f.replace("\\", "/").split("/")[-1].replace("_active.jsonl", "")
    print(f"{name:24s} {c['kp']:4.0f} {c['kd']:4.1f} {c['ki']:4.1f} {c['dither_us']:4.0f} {np.median(d):6.2f} "
          f"{np.percentile(d, 90):5.2f} {np.mean(d < 2):5.0%} {np.mean(d < 4):5.0%} {np.sqrt(np.mean(e[:, 0]**2)):5.2f} "
          f"{np.sqrt(np.mean(e[:, 1]**2)):5.2f} {freqs[0]:5.2f} {freqs[1]:5.2f} {du:4.0f}")
