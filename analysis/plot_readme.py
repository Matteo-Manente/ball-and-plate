"""English figure of one run for the README.

python analysis/plot_readme.py data/run_20261127_160923_hold60s.jsonl docs/images/run_hold60s_response.png
python analysis/plot_readme.py data/run_20261127_163730_settle.jsonl docs/images/run_settle_response.png
For a run of fixed duration the statistics use its last 10 s. For a run that ended by itself
(--until-settled), the figure shows when the ball came to rest and where it was after the servos were
switched off.
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

src = sys.argv[1] if len(sys.argv) > 1 else "data/run_20261127_160923_hold60s.jsonl"
out = sys.argv[2] if len(sys.argv) > 2 else "docs/images/run_hold60s_response.png"

rows = [json.loads(l) for l in open(src, encoding="utf-8")]
header = next(x for x in rows if x.get("type") == "header")
r = [x for x in rows if "t" in x and x.get("pos")]
t = np.array([x["t"] for x in r])
p = np.array([x["pos"] for x in r])
b = np.array([x["target"] for x in r])
u = np.array([x["pwm"] for x in r])
e = np.hypot(*(p - b).T)

summary = next((x for x in rows if x.get("type") == "summary"), {})
settled = summary.get("settled_after_s")

fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True,
                       gridspec_kw={"height_ratios": [1.2, 1, 1]})
ax[0].plot(t, p[:, 0], label="x")
ax[0].plot(t, p[:, 1], label="y")
ax[0].set_ylabel("ball position [mm]")
ax[0].legend(loc="upper right")

ax[1].plot(t, e, color="k", lw=1.2)
ax[1].set_ylim(0, 15)
ax[1].set_ylabel("distance from target [mm]")
if settled is None:
    # fixed duration: statistics of the last 10 s
    duration = min(float(header["args"]["duration"]), float(t[-1]))
    last = (t > duration - 10) & (t <= duration)
    med, mx, q2 = np.median(e[last]), e[last].max(), np.mean(e[last] < 2.0)
    ax[1].axhline(2, color="tab:green", ls="--", lw=1, label="2 mm")
    ax[1].axvspan(duration - 10, duration, color="tab:green", alpha=.08)
    ax[1].set_title(f"last 10 s (shaded): median {med:.1f} mm, max {mx:.1f} mm, "
                    f"{q2:.0%} of frames within 2 mm", fontsize=10)
    stats = f"median {med:.2f} max {mx:.2f} within2 {q2:.3f}"
else:
    # the run ended by itself once the ball had stayed within 3 mm for the hold time
    hold = float(header["args"].get("until_settled") or 2.0)
    end = [x for x in rows if x.get("phase") == "end" and x.get("pos")]
    after = np.hypot(*np.array(end[-1]["pos"])) if end else float("nan")
    ax[1].axhline(3, color="tab:green", ls="--", lw=1, label="3 mm")
    ax[1].axvspan(settled, t[-1], color="tab:green", alpha=.08)
    ax[1].set_ylim(0, 30)
    ax[1].set_title(f"within 3 mm from {settled:.1f} s (shaded); after {hold:.0f} s at rest the run ends by itself\n"
                    f"with the servos off, the ball stays {after:.1f} mm from the centre", fontsize=10)
    stats = f"at rest from {settled:.1f} s, end {t[-1]:.1f} s, after servos off {after:.2f} mm"
ax[1].legend(loc="upper right")

ax[2].plot(t, u[:, 0], label="servo X (CH0)", lw=.8)
ax[2].plot(t, u[:, 1], label="servo Y (CH1)", lw=.8)
ax[2].set_ylabel("servo command [µs]")
ax[2].set_xlabel("time [s]")
ax[2].set_ylim(1000, 1800)
ax[2].legend(loc="upper right", ncol=2, framealpha=1)

for a in ax:
    a.grid(alpha=.3)
fig.suptitle(f"Closed-loop run: ball rolled onto the plate {e[0]:.0f} mm from the centre")
fig.tight_layout()
fig.savefig(out, dpi=110)
print(out, stats)
