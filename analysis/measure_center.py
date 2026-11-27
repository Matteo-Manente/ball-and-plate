"""Measure where the webcam sees a ball at rest (servos off or still).

Usage: place the ball on the physical centre of the plate (e.g. on a washer), then
    python -B analysis/measure_center.py [seconds]
Prints mean position and noise in mm, and the brightness of the image and of the plate.
Writes nothing to config.json: a correction, if needed, goes into geometry.target_offset_mm.
"""
import sys
import time
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bp.config import load  # noqa: E402
from bp.vision import CameraSource, Detector  # noqa: E402

duration = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
cfg = load()
cfg.geometry.target_offset_mm = (0.0, 0.0)   # raw measurement, no corrections
cam = CameraSource(cfg.camera).start()
det = Detector(cfg.geometry, cfg.estimation.marker_filter, cfg.estimation.marker_jump_px)
P, D, img, centers = [], [], None, None
t0 = time.time()
try:
    while time.time() - t0 < duration + 1.0:
        f = cam.next(1.0)
        if f is None:
            continue
        img, t = f
        o = det.process(img, t)
        if time.time() - t0 > 1.0 and o.pos_mm:
            P.append(o.pos_mm); D.append(o.diameter_px); centers = o.centers_px
finally:
    cam.close()

if img is None:
    sys.exit("No frames from the webcam")
q = np.array([centers[i] for i in range(4)]).astype(int) if centers else None
plate = img[q[:, 1].min():q[:, 1].max(), q[:, 0].min():q[:, 0].max()].mean() if q is not None else float("nan")
print(f"image brightness {img.mean():.1f}/255, plate {plate:.1f}/255")
if not P:
    sys.exit("Ball not seen")
P = np.array(P)
print(f"frames {len(P)}  mean ball x {P[:, 0].mean():+.2f} mm  y {P[:, 1].mean():+.2f} mm"
      f"  (noise {P[:, 0].std():.2f} / {P[:, 1].std():.2f} mm, diameter {np.mean(D):.0f} px)")
