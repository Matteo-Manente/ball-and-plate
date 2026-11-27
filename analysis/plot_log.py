"""Plot of a run: python analysis/plot_log.py [log/xxx.jsonl]  (no argument: the latest)."""
import glob, json, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
f = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob("log/*.jsonl"))[-1]
L = [json.loads(l) for l in open(f, encoding="utf-8")]
r = [x for x in L if "t" in x and x.get("pos")]
t = np.array([x["t"] for x in r]); p = np.array([x["pos"] for x in r]); b = np.array([x["target"] for x in r])
u = np.array([x["pwm"] for x in r])
ig = np.array([x.get("integ", [0, 0]) for x in r])
e = np.hypot(*(p - b).T)
fig, ax = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
ax[0].plot(t, p[:, 0], label="x"); ax[0].plot(t, p[:, 1], label="y"); ax[0].set_ylabel("position [mm]"); ax[0].legend(); ax[0].grid(alpha=.3)
ax[1].plot(t, e, color="k"); ax[1].axhline(2, color="g", ls="--", label="2 mm"); ax[1].set_ylabel("error [mm]"); ax[1].legend(); ax[1].grid(alpha=.3)
ax[2].plot(t, u[:, 0], label="CH0 command"); ax[2].plot(t, u[:, 1], label="CH1 command"); ax[2].set_ylabel("PWM [µs]"); ax[2].legend(); ax[2].grid(alpha=.3)
ax[3].plot(t, ig[:, 0], label="integral x"); ax[3].plot(t, ig[:, 1], label="integral y"); ax[3].set_ylabel("[mm/s²]"); ax[3].set_xlabel("time [s]"); ax[3].legend(); ax[3].grid(alpha=.3)
fig.suptitle(f.split("/")[-1].split("\\")[-1]); fig.tight_layout()
out = f.replace(".jsonl", ".png"); fig.savefig(out, dpi=100); print(out)
du = np.abs(np.diff(u, axis=0)); print("command change per frame (median us):", np.median(du, 0), " p95:", np.percentile(du, 95, axis=0))
print("PWM min", u.min(0), "max", u.max(0), " final integral", ig[-1])
