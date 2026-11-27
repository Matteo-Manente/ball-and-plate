"""Trade-off between accuracy and command agitation, as the estimation filter changes (simulation)."""
import copy, sys
from pathlib import Path
sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from bp.config import load
from simulate import simulate, metrics
base = load()
starts = [(60, -40), (-70, 30), (0, 75), (-50, -60)]
for qa, dith in ((200, 5), (120, 6), (120, 10)):
    for name, kw in (("nom", {}), ("friction", dict(backlash=(8, 24), static_friction=60.0)), ("slow", dict(tau_servo=0.07, camera_delay=0.06))):
        cfg = copy.deepcopy(base); cfg.estimation.process_noise_mm_s2 = qa; cfg.control.dither_us = dith
        rms, agit, t2 = [], [], []
        for s, p in enumerate(starts):
            tr, oc = simulate(cfg, p0=p, seed=s, duration=16, **kw)
            m = metrics(tr, oc)
            if oc != "ok": rms.append(99); continue
            a = np.array(tr); last = a[a[:, 0] > 6]
            agit.append(np.std(np.diff(last[:, 3])) + np.std(np.diff(last[:, 4])))
            rms.append(m["rms_last10"]); t2.append(m["within2mm_after_s"])
        print(f"q={qa:4} dith={dith:2} {name:8s} RMS {np.mean(rms):5.2f} mm  agitation {np.mean(agit):5.1f} us/frame  t2mm {np.median(t2):4.1f} s", flush=True)
